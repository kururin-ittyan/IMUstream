// BMI270 特徴エンジン + AUX 拡張ホストテスト (検証層1: モック輸送)
// ビルド: g++ -std=c++11 -Wall -Wextra -Werror
//   -fsanitize=address,undefined -Isrc
//   tests/test_bmi270_feature_aux.cpp
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "IMUstream.h"
#include "IMUstreamBmi270.h"
#include "IMUstreamBmi270Feature.h"
#include "IMUstreamBmi270Aux.h"

static int checks = 0;
static int failures = 0;

#define CHECK(cond)                                                     \
    do {                                                                \
        ++checks;                                                       \
        if (!(cond)) {                                                  \
            ++failures;                                                 \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
        }                                                               \
    } while (0)

// モック輸送: レジスタファイル + FEATURES ページ別保持 +
// AUX 外部センサー模擬 + 書き込み記録 + 失敗注入。
// - FEATURES (0x30..0x3F) は FEAT_PAGE (0x2F) で切り替わる
//   ページ別ファイルへ振り分ける。
// - INT_STATUS_0 (0x1C) は clear-on-read。
// - manual mode 中の AUX_RD_ADDR 書き込みで外部センサーから
//   DATA_0.. へ読み込み、AUX_WR_ADDR 書き込みで外部
//   センサーへ書く。どちらも aux_busy を1回分立てる。
// - data mode 開始 (PWR_CTRL.aux_en=1, manual_en=0) で
//   trigger 書き込みと DATA_0..7 充填を模擬する。
// - Page6 SC_26 の reset_counter を書くと歩数 (Page0) を
//   ゼロ化する (ビット自体は自動クリアしない最悪ケース)。
struct MockTransport {
    uint8_t regs[256];
    uint8_t feat[16][16];
    uint8_t feat_page;
    uint8_t aux_regs[256];
    struct Write { uint8_t reg; uint8_t value; };
    Write writes[1024];
    int write_count;
    int burst_count;
    int read_count;
    uint32_t delay_total_ms;
    bool fail_feature_write;
    bool aux_busy_stuck;
    int busy_polls;
    int rd_addr_triggers;
    int wr_addr_triggers;

    MockTransport()
        : feat_page(0), write_count(0), burst_count(0),
          read_count(0), delay_total_ms(0),
          fail_feature_write(false), aux_busy_stuck(false),
          busy_polls(0), rd_addr_triggers(0), wr_addr_triggers(0) {
        memset(regs, 0, sizeof(regs));
        memset(feat, 0, sizeof(feat));
        memset(aux_regs, 0, sizeof(aux_regs));
        regs[0x00] = 0x24;  // CHIP_ID
        regs[0x21] = 0x01;  // INTERNAL_STATUS: init ok
    }

    uint8_t get_reg(uint8_t reg) const {
        if (reg >= 0x30 && reg <= 0x3F)
            return feat[feat_page][reg - 0x30];
        if (reg == 0x03 && aux_busy_stuck)
            return static_cast<uint8_t>(regs[reg] | 0x04);
        return regs[reg];
    }
    void set_reg(uint8_t reg, uint8_t value) {
        if (reg >= 0x30 && reg <= 0x3F)
            feat[feat_page][reg - 0x30] = value;
        else
            regs[reg] = value;
    }
    uint16_t get_word(uint8_t page, uint8_t offset) const {
        return static_cast<uint16_t>(
            feat[page][offset] |
            (static_cast<uint16_t>(feat[page][offset + 1]) << 8));
    }
    void set_word(uint8_t page, uint8_t offset, uint16_t word) {
        feat[page][offset] = static_cast<uint8_t>(word & 0xFF);
        feat[page][offset + 1] =
            static_cast<uint8_t>((word >> 8) & 0xFF);
    }

    // 全ページに番兵値を入れ、out_conf / Reserved の初期値を
    // 実機相当に置く。
    void preset_pages() {
        for (int page = 0; page < 16; ++page)
            for (int word = 0; word < 8; ++word)
                set_word(static_cast<uint8_t>(page),
                         static_cast<uint8_t>(word * 2),
                         static_cast<uint16_t>(0xA000 |
                                               (page << 8) | word));
        set_word(1, 0x0E, 7 << 11);    // ANYMO_2 out_conf=7
        set_word(1, 0x04, 0xFE00);     // GEN_SET_1 他ビット=1
        set_word(2, 0x02, 6 << 11);    // NOMO_2 out_conf=6
        set_word(2, 0x0E, 0xFFE2);     // SIGMO_2 out_conf=1+Reserved
        set_word(6, 0x02, 0xC000);     // SC_26 Reserved bit15:14
        set_word(6, 0x04, 0xBEEF);     // SC_27 (out_conf)
        set_word(6, 0x06, 0xFFC5);     // WR_GEST_1 out_conf=5
        set_word(7, 0x00, 0xFFE4);     // WR_WAKEUP_1 out_conf=4
    }

    static uint8_t burst_len(uint8_t code) {
        static const uint8_t lengths[4] = {1, 2, 6, 8};
        return lengths[code & 0x03];
    }
    void set_busy() {
        regs[0x03] = static_cast<uint8_t>(regs[0x03] | 0x04);
        busy_polls = 1;
    }

    bool writeReg(uint8_t reg, uint8_t value) {
        if (write_count < 1024) {
            writes[write_count].reg = reg;
            writes[write_count].value = value;
        }
        ++write_count;
        if (reg == 0x2F) feat_page = static_cast<uint8_t>(value & 0x0F);
        set_reg(reg, value);
        const bool manual = (regs[0x4C] & 0x80) != 0;
        if (reg == 0x4D && manual) {  // AUX_RD_ADDR: 手動読み起動
            ++rd_addr_triggers;
            const uint8_t len = burst_len(
                static_cast<uint8_t>((regs[0x4C] >> 2) & 0x03));
            for (uint8_t i = 0; i < len; ++i)
                regs[0x04 + i] =
                    aux_regs[static_cast<uint8_t>(value + i)];
            set_busy();
        } else if (reg == 0x4E && manual) {  // AUX_WR_ADDR: 手動書き
            ++wr_addr_triggers;
            aux_regs[value] = regs[0x4F];
            set_busy();
        } else if (reg == 0x7D && (value & 0x01) != 0 && !manual) {
            // data mode 開始: trigger 書き + データ充填
            aux_regs[regs[0x4E]] = regs[0x4F];
            for (int i = 0; i < 8; ++i)
                regs[0x04 + i] =
                    aux_regs[static_cast<uint8_t>(regs[0x4D] + i)];
            regs[0x03] = static_cast<uint8_t>(regs[0x03] | 0x20);
        }
        return true;
    }
    bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
        ++read_count;
        bool read_status = false;
        bool read_int = false;
        for (uint8_t i = 0; i < len; ++i) {
            const uint8_t addr = static_cast<uint8_t>(reg + i);
            buf[i] = get_reg(addr);
            if (addr == 0x03) read_status = true;
            if (addr == 0x1C) read_int = true;
        }
        if (read_int) regs[0x1C] = 0;  // clear-on-read
        if (read_status && busy_polls > 0) {
            if (--busy_polls == 0)
                regs[0x03] =
                    static_cast<uint8_t>(regs[0x03] & ~0x04);
        }
        return true;
    }
    bool writeRegs(uint8_t reg, const uint8_t *buf, uint16_t len) {
        ++burst_count;
        if (fail_feature_write && reg == 0x30) return false;
        for (uint16_t i = 0; i < len; ++i)
            set_reg(static_cast<uint8_t>(reg + i), buf[i]);
        if (reg == 0x30 && feat_page == 6 &&
            (get_word(6, 0x02) & 0x0400) != 0)
            memset(feat[0], 0, 4);  // 歩数リセット模擬
        return true;
    }
    bool writeRegsProgmem(uint8_t reg, const uint8_t *buf,
                          uint16_t len) {
        return writeRegs(reg, buf, len);
    }
    void delayMs(uint16_t ms) { delay_total_ms += ms; }

    int count_writes_to(uint8_t reg) const {
        int count = 0;
        for (int i = 0; i < write_count && i < 1024; ++i)
            if (writes[i].reg == reg) ++count;
        return count;
    }
};

typedef imustream::Bmi270<> Backend;
typedef imustream::Imu<MockTransport, Backend> Imu;

struct Fixture {
    MockTransport t;
    Imu imu;
    Fixture() : imu(t) {
        t.preset_pages();
        CHECK(imu.begin());
        CHECK(t.regs[0x7C] == 0x02);  // APS 無効
        CHECK(t.regs[0x7D] == 0x0E);  // temp+acc+gyr
    }
};

using imustream::Error;

static void test_any_no_motion() {
    Fixture f;
    // APS 有効状態から any-motion: 無効化→2ms→復元される
    f.t.regs[0x7C] = 0x03;
    const uint32_t delay_before = f.t.delay_total_ms;
    imustream::Bmi270MotionConfig cfg;
    cfg.duration_samples = 50;
    cfg.threshold = 100;
    cfg.select_x = true;
    cfg.select_z = true;
    cfg.enable = true;
    CHECK(imustream::bmi270_feature_any_motion(f.imu, cfg));
    CHECK(f.t.get_word(1, 0x0C) == 0xA032);  // 50 + x + z
    CHECK(f.t.get_word(1, 0x0E) == 0xB864);  // 100 + out_conf7 + en
    CHECK(f.t.regs[0x7C] == 0x03);           // APS 復元
    CHECK(f.t.delay_total_ms >= delay_before + 2);
    CHECK(f.t.feat_page == 1);
    // 他ワード (番兵) は不変
    CHECK(f.t.get_word(1, 0x00) == 0xA100);
    CHECK(f.t.get_word(1, 0x08) == 0xA104);
    // 無効化 (軸選択なしでも可)。out_conf 保持
    cfg.enable = false;
    cfg.select_x = cfg.select_z = false;
    cfg.threshold = 0;
    cfg.duration_samples = 0;
    CHECK(imustream::bmi270_feature_any_motion(f.imu, cfg));
    CHECK(f.t.get_word(1, 0x0E) == (7 << 11));

    // no-motion: APS 無効時は PWR_CONF に書かない
    f.t.regs[0x7C] = 0x02;
    const int conf_writes = f.t.count_writes_to(0x7C);
    imustream::Bmi270NoMotionConfig ncfg;
    ncfg.duration_samples = 10;
    ncfg.threshold = 2047;
    ncfg.select_y = true;
    ncfg.enable = true;
    CHECK(imustream::bmi270_feature_no_motion(f.imu, ncfg));
    CHECK(f.t.get_word(2, 0x00) == 0x400A);  // 10 + y
    CHECK(f.t.get_word(2, 0x02) == 0xB7FF);  // 2047+out_conf6+en
    CHECK(f.t.count_writes_to(0x7C) == conf_writes);
    CHECK(f.t.feat_page == 2);

    // 引数不正: 輸送に触れず false、good のまま
    const int writes_before = f.t.write_count;
    const int bursts_before = f.t.burst_count;
    cfg.enable = true;
    cfg.select_x = true;
    cfg.threshold = 2048;
    CHECK(!imustream::bmi270_feature_any_motion(f.imu, cfg));
    cfg.threshold = 100;
    cfg.duration_samples = 8192;
    CHECK(!imustream::bmi270_feature_any_motion(f.imu, cfg));
    cfg.duration_samples = 50;
    cfg.select_x = false;  // 対象軸なしで enable
    CHECK(!imustream::bmi270_feature_any_motion(f.imu, cfg));
    CHECK(f.t.write_count == writes_before);
    CHECK(f.t.burst_count == bursts_before);
    CHECK(f.imu.good());
    // 閾値換算の目安
    CHECK(fabs(imustream::bmi270_motion_threshold_mg(1000) -
               488.28125) < 0.01);
}

static void test_significant_motion() {
    Fixture f;
    const uint16_t mid6 = f.t.get_word(2, 0x06);
    const uint16_t mid12 = f.t.get_word(2, 0x0C);
    CHECK(imustream::bmi270_feature_significant_motion(f.imu, true,
                                                       300));
    CHECK(f.t.get_word(2, 0x04) == 300);     // SIGMO_1
    CHECK(f.t.get_word(2, 0x0E) == 0xFFE3);  // enable + 保持
    CHECK(((f.t.get_word(2, 0x0E) >> 1) & 0x0F) == 1);  // out_conf
    CHECK(f.t.get_word(2, 0x06) == mid6);    // Reserved 保持
    CHECK(f.t.get_word(2, 0x0C) == mid12);
    CHECK(imustream::bmi270_feature_significant_motion(f.imu, false,
                                                       300));
    CHECK(f.t.get_word(2, 0x0E) == 0xFFE2);
    const int writes_before = f.t.write_count;
    CHECK(!imustream::bmi270_feature_significant_motion(f.imu, true,
                                                        0));
    CHECK(f.t.write_count == writes_before);
    CHECK(f.imu.good());
}

static void test_step_and_gesture() {
    Fixture f;
    const uint16_t sc_head = f.t.get_word(6, 0x00);
    imustream::Bmi270StepConfig cfg;
    cfg.en_detector = true;
    cfg.en_counter = true;
    cfg.en_activity = true;
    cfg.watermark_steps = 100;
    CHECK(imustream::bmi270_feature_step(f.imu, cfg));
    // Reserved bit15:14 + en 3bit + watermark 5 (=100/20)
    CHECK(f.t.get_word(6, 0x02) == 0xF805);
    CHECK(f.t.get_word(6, 0x04) == 0xBEEF);  // SC_27 不変
    CHECK(f.t.get_word(6, 0x00) == sc_head);  // 感度パラメータ不変

    // watermark 不正 (丸めず拒否)
    const int writes_before = f.t.write_count;
    cfg.watermark_steps = 101;
    CHECK(!imustream::bmi270_feature_step(f.imu, cfg));
    cfg.watermark_steps = 20480;  // 1024*20 で範囲外
    CHECK(!imustream::bmi270_feature_step(f.imu, cfg));
    CHECK(f.t.write_count == writes_before);
    CHECK(f.t.get_word(6, 0x02) == 0xF805);
    CHECK(f.imu.good());
    cfg.watermark_steps = 20460;  // 上限は可
    CHECK(imustream::bmi270_feature_step(f.imu, cfg));
    CHECK((f.t.get_word(6, 0x02) & 0x03FF) == 1023);
    cfg.watermark_steps = 100;
    CHECK(imustream::bmi270_feature_step(f.imu, cfg));

    // 歩数読み (Page0 32bit LE)
    f.t.feat[0][0] = 0x45; f.t.feat[0][1] = 0x23;
    f.t.feat[0][2] = 0x01; f.t.feat[0][3] = 0x00;
    uint32_t count = 0;
    CHECK(imustream::bmi270_feature_step_count(f.imu, count));
    CHECK(count == 0x00012345u);
    CHECK(f.t.feat_page == 0);

    // リセット: 歩数ゼロ化、設定ビット保持
    CHECK(imustream::bmi270_feature_step_reset(f.imu));
    CHECK(f.t.get_word(6, 0x02) == 0xFC05);  // reset bit + 設定
    CHECK(imustream::bmi270_feature_step_count(f.imu, count));
    CHECK(count == 0);

    // reset ビット残留があっても gesture 設定で再発火しない
    f.t.feat[0][0] = 0x39; f.t.feat[0][1] = 0x30;  // 12345
    f.t.feat[0][2] = 0; f.t.feat[0][3] = 0;
    CHECK(imustream::bmi270_feature_wrist_gesture(f.imu, true,
                                                  true));
    CHECK(f.t.get_word(6, 0x06) == 0xFFF5);  // out_conf5+右腕+en
    CHECK(f.t.get_word(6, 0x02) == 0xF805);  // reset 残留消去
    CHECK(imustream::bmi270_feature_step_count(f.imu, count));
    CHECK(count == 12345);
    CHECK(imustream::bmi270_feature_wrist_gesture(f.imu, false,
                                                  false));
    CHECK(f.t.get_word(6, 0x06) == 0xFFC5);

    // 活動分類 / ジェスチャ
    f.t.regs[0x20] = static_cast<uint8_t>((2 << 3) | 4);
    imustream::Bmi270WristActivity activity =
        imustream::Bmi270WristActivity::Unknown;
    imustream::Bmi270WristGesture gesture =
        imustream::Bmi270WristGesture::FlickOut;
    CHECK(imustream::bmi270_feature_activity_gesture(
        f.imu, activity, gesture));
    CHECK(activity == imustream::Bmi270WristActivity::Running);
    CHECK(gesture == imustream::Bmi270WristGesture::FlickIn);
    f.t.regs[0x20] = 0;
    CHECK(imustream::bmi270_feature_activity_gesture(
        f.imu, activity, gesture));
    CHECK(activity == imustream::Bmi270WristActivity::Still &&
          gesture == imustream::Bmi270WristGesture::None);

    // wrist wear wakeup
    CHECK(imustream::bmi270_feature_wrist_wear_wakeup(f.imu, true));
    CHECK(f.t.get_word(7, 0x00) == 0xFFF4);  // out_conf4 保持+en
    CHECK(f.t.feat_page == 7);
    CHECK(imustream::bmi270_feature_wrist_wear_wakeup(f.imu,
                                                      false));
    CHECK(f.t.get_word(7, 0x00) == 0xFFE4);
}

static void test_axis_remap_and_int_status() {
    Fixture f;
    // x←実y反転, y←実x, z←実z反転。他ビット保持
    CHECK(imustream::bmi270_feature_axis_remap(
        f.imu, 1, true, 0, false, 2, true));
    CHECK(f.t.get_word(1, 0x04) == 0xFF85);
    CHECK((f.t.get_word(1, 0x04) & 0xFE00) == 0xFE00);
    // 恒等リマップ
    CHECK(imustream::bmi270_feature_axis_remap(
        f.imu, 0, false, 1, false, 2, false));
    CHECK(f.t.get_word(1, 0x04) == 0xFE88);
    // 不正組合せは拒否し書かない
    const int writes_before = f.t.write_count;
    CHECK(!imustream::bmi270_feature_axis_remap(
        f.imu, 1, false, 1, false, 2, false));  // 重複
    CHECK(!imustream::bmi270_feature_axis_remap(
        f.imu, 3, false, 1, false, 2, false));  // 範囲外
    CHECK(f.t.write_count == writes_before);
    CHECK(f.t.get_word(1, 0x04) == 0xFE88);
    CHECK(f.imu.good());

    // INT_STATUS_0: 読みクリア
    f.t.regs[0x1C] = 0x55;
    uint8_t status = 0;
    CHECK(imustream::bmi270_feature_int_status(f.imu, status));
    CHECK(status == 0x55);
    CHECK((status & imustream::bmi270_int_any_motion) != 0);
    CHECK((status & imustream::bmi270_int_step) == 0);
    CHECK(imustream::bmi270_feature_int_status(f.imu, status));
    CHECK(status == 0);
    CHECK((imustream::bmi270_int_significant_motion |
           imustream::bmi270_int_step |
           imustream::bmi270_int_activity |
           imustream::bmi270_int_wrist_wear_wakeup |
           imustream::bmi270_int_wrist_gesture |
           imustream::bmi270_int_no_motion |
           imustream::bmi270_int_any_motion) == 0x7F);
}

static void test_feature_failure_and_not_begun() {
    // FEATURES 書き込み失敗でも APS は復元され sticky になる
    Fixture f;
    f.t.regs[0x7C] = 0x03;  // APS 有効
    f.t.fail_feature_write = true;
    imustream::Bmi270MotionConfig cfg;
    cfg.duration_samples = 50;
    cfg.threshold = 100;
    cfg.select_x = true;
    cfg.enable = true;
    CHECK(!imustream::bmi270_feature_any_motion(f.imu, cfg));
    CHECK(f.imu.fail());
    CHECK(f.imu.last_error() == Error::Transport);
    CHECK(f.t.regs[0x7C] == 0x03);  // APS 復元済み
    CHECK(f.t.get_word(1, 0x0C) != 0x2032);  // 書けていない
    f.imu.clear();
    f.t.fail_feature_write = false;
    CHECK(f.imu.begin());
    CHECK(imustream::bmi270_feature_any_motion(f.imu, cfg));
    CHECK(f.t.get_word(1, 0x0C) == 0x2032);

    // begin 前は輸送に触れず NotBegun
    MockTransport t;
    t.preset_pages();
    Imu imu(t);
    CHECK(!imustream::bmi270_feature_any_motion(imu, cfg));
    CHECK(imu.last_error() == Error::NotBegun);
    CHECK(t.write_count == 0 && t.burst_count == 0);
}

static imustream::Bmi270AuxConfig aux_config() {
    imustream::Bmi270AuxConfig cfg;
    cfg.i2c_addr = 0x0C;
    cfg.odr_code = 8;
    cfg.offset = 2;
    cfg.burst_len = 8;
    cfg.fcu_write_en = true;
    cfg.data_addr = 0x42;
    cfg.trigger_addr = 0x4B;
    cfg.trigger_data = 0x03;
    return cfg;
}

static void test_aux_setup_and_manual() {
    Fixture f;
    for (int i = 0; i < 256; ++i)
        f.t.aux_regs[i] = static_cast<uint8_t>(i ^ 0x5A);
    f.t.regs[0x6B] = 0xC0;  // IF_CONF Reserved
    f.t.regs[0x4C] = 0x30;  // AUX_IF_CONF Reserved
    f.t.regs[0x4D] = 0xEE;
    f.t.regs[0x4E] = 0xEE;
    f.t.regs[0x7C] = 0x03;  // APS 有効 → setup で無効化
    const imustream::Bmi270AuxConfig cfg = aux_config();
    CHECK(imustream::bmi270_aux_setup(f.imu, cfg));
    CHECK(f.t.regs[0x6B] == 0xE0);  // aux_en + Reserved 保持
    CHECK(f.t.regs[0x44] == 0x28);  // offset2 <<4 | odr8
    CHECK(f.t.regs[0x4B] == 0x18);  // 0x0C << 1
    CHECK(f.t.regs[0x4C] == 0xFF);  // manual+fcu+res+burst3/3
    CHECK(f.t.regs[0x7D] == 0x0E);  // aux_en=0、他ビット保持
    CHECK(f.t.regs[0x7C] == 0x02);  // APS 無効化 (復元しない)
    CHECK(f.t.regs[0x4D] == 0xEE);  // RD/WR_ADDR は書かない
    CHECK(f.t.regs[0x4E] == 0xEE);
    CHECK(f.t.rd_addr_triggers == 0 && f.t.wr_addr_triggers == 0);

    // 手動書き
    CHECK(imustream::bmi270_aux_write(f.imu, 0x4B, 0x01));
    CHECK(f.t.aux_regs[0x4B] == 0x01);
    CHECK(f.t.regs[0x4F] == 0x01);
    CHECK(f.t.regs[0x4E] == 0x4B);
    CHECK(f.t.wr_addr_triggers == 1);

    // 手動読み 8B (1トランザクション)
    uint8_t buf[16];
    memset(buf, 0, sizeof(buf));
    CHECK(imustream::bmi270_aux_read(f.imu, 0x42, buf, 8));
    CHECK(f.t.rd_addr_triggers == 1);
    for (int i = 0; i < 8; ++i)
        CHECK(buf[i] == f.t.aux_regs[0x42 + i]);
    // 手動読み 10B (burst 8 で 8+2 に分割)
    CHECK(imustream::bmi270_aux_read(f.imu, 0x42, buf, 10));
    CHECK(f.t.rd_addr_triggers == 3);
    for (int i = 0; i < 10; ++i)
        CHECK(buf[i] == f.t.aux_regs[0x42 + i]);

    // burst 2 で再 setup → 5B は 2+2+1 に分割
    imustream::Bmi270AuxConfig cfg2 = cfg;
    cfg2.burst_len = 2;
    cfg2.fcu_write_en = false;
    CHECK(imustream::bmi270_aux_setup(f.imu, cfg2));
    CHECK(f.t.regs[0x4C] == 0xB5);  // manual+res+burst code1/1
    CHECK(imustream::bmi270_aux_read(f.imu, 0x42, buf, 5));
    CHECK(f.t.rd_addr_triggers == 6);
    for (int i = 0; i < 5; ++i)
        CHECK(buf[i] == f.t.aux_regs[0x42 + i]);

    // 引数不正は輸送に触れず拒否
    const int writes_before = f.t.write_count;
    imustream::Bmi270AuxConfig bad = cfg;
    bad.odr_code = 0;
    CHECK(!imustream::bmi270_aux_setup(f.imu, bad));
    bad = cfg; bad.odr_code = 12;
    CHECK(!imustream::bmi270_aux_setup(f.imu, bad));
    bad = cfg; bad.burst_len = 3;
    CHECK(!imustream::bmi270_aux_setup(f.imu, bad));
    bad = cfg; bad.i2c_addr = 0;
    CHECK(!imustream::bmi270_aux_setup(f.imu, bad));
    bad = cfg; bad.i2c_addr = 0x80;
    CHECK(!imustream::bmi270_aux_setup(f.imu, bad));
    bad = cfg; bad.offset = 16;
    CHECK(!imustream::bmi270_aux_setup(f.imu, bad));
    CHECK(!imustream::bmi270_aux_read(f.imu, 0x42, buf, 0));
    CHECK(!imustream::bmi270_aux_read(f.imu, 0x42, 0, 4));
    CHECK(!imustream::bmi270_aux_read(f.imu, 250, buf, 10));
    CHECK(!imustream::bmi270_aux_sample(f.imu, 0));
    CHECK(f.t.write_count == writes_before);
    CHECK(f.imu.good());

    // aux_busy タイムアウトは NotReady (sticky でない)
    f.t.aux_busy_stuck = true;
    CHECK(!imustream::bmi270_aux_read(f.imu, 0x42, buf, 4));
    CHECK(f.imu.good());
    CHECK(f.imu.last_error() == Error::NotReady);
    f.t.aux_busy_stuck = false;
    CHECK(imustream::bmi270_aux_read(f.imu, 0x42, buf, 4));
    CHECK(f.imu.last_error() == Error::None);
}

static void test_aux_data_mode() {
    Fixture f;
    for (int i = 0; i < 256; ++i)
        f.t.aux_regs[i] = static_cast<uint8_t>(i + 0x11);
    f.t.regs[0x4C] = 0x30;
    const imustream::Bmi270AuxConfig cfg = aux_config();
    CHECK(imustream::bmi270_aux_setup(f.imu, cfg));
    CHECK(imustream::bmi270_aux_start(f.imu, cfg));
    CHECK(f.t.regs[0x4C] == 0x7F);  // manual=0, fcu+res+burst
    CHECK(f.t.regs[0x4D] == 0x42);  // AUX_RD_ADDR
    CHECK(f.t.regs[0x4E] == 0x4B);  // AUX_WR_ADDR
    CHECK(f.t.regs[0x4F] == 0x03);  // AUX_WR_DATA
    CHECK(f.t.regs[0x7D] == 0x0F);  // aux_en=1、他ビット保持
    CHECK(f.t.aux_regs[0x4B] == 0x03);  // trigger 書き模擬
    CHECK(f.t.wr_addr_triggers == 0);   // manual 即時書きなし

    // data mode 中の手動アクセスは NotReady
    uint8_t buf[8];
    CHECK(!imustream::bmi270_aux_read(f.imu, 0x42, buf, 4));
    CHECK(f.imu.good());
    CHECK(f.imu.last_error() == Error::NotReady);
    CHECK(!imustream::bmi270_aux_write(f.imu, 0x4B, 0x01));
    CHECK(f.imu.good());

    // サンプル読み
    uint8_t sample[8];
    memset(sample, 0, sizeof(sample));
    CHECK(imustream::bmi270_aux_sample(f.imu, sample));
    for (int i = 0; i < 8; ++i)
        CHECK(sample[i] == f.t.aux_regs[0x42 + i]);

    // 停止 → manual mode へ戻り手動読みできる
    CHECK(imustream::bmi270_aux_stop(f.imu));
    CHECK(f.t.regs[0x7D] == 0x0E);
    CHECK((f.t.regs[0x4C] & 0x80) != 0);  // manual_en=1
    CHECK((f.t.regs[0x6B] & 0x20) != 0);  // IF_CONF.aux_en 維持
    CHECK(imustream::bmi270_aux_read(f.imu, 0x42, buf, 8));
    for (int i = 0; i < 8; ++i)
        CHECK(buf[i] == f.t.aux_regs[0x42 + i]);

    // start の引数不正も拒否
    imustream::Bmi270AuxConfig bad = cfg;
    bad.burst_len = 4;
    const int writes_before = f.t.write_count;
    CHECK(!imustream::bmi270_aux_start(f.imu, bad));
    CHECK(f.t.write_count == writes_before);
    CHECK(f.imu.good());
}

static void test_aux_not_begun() {
    MockTransport t;
    t.preset_pages();
    Imu imu(t);
    const imustream::Bmi270AuxConfig cfg = aux_config();
    CHECK(!imustream::bmi270_aux_setup(imu, cfg));
    CHECK(imu.last_error() == Error::NotBegun);
    CHECK(t.write_count == 0);
}

int main() {
    test_any_no_motion();
    test_significant_motion();
    test_step_and_gesture();
    test_axis_remap_and_int_status();
    test_feature_failure_and_not_begun();
    test_aux_setup_and_manual();
    test_aux_data_mode();
    test_aux_not_begun();
    printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
