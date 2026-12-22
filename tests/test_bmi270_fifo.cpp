// IMUstream BMI270 FIFO + 割り込み拡張ホストテスト
// ビルド: g++ -std=c++11 -Wall -Wextra -Werror
//           -fsanitize=address,undefined -Isrc
//           tests/test_bmi270_fifo.cpp && ./a.out
#include <stdio.h>
#include <string.h>

#include "IMUstreamBmi270Fifo.h"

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

using imustream::Bmi270FifoConfig;
using imustream::Bmi270FifoFrame;
using imustream::Bmi270FifoReader;
using imustream::Bmi270InterruptConfig;
using imustream::Error;

// モック輸送: レジスタファイル + 書き込み記録 + フレーム単位の
// FIFO キュー。実デバイスの仕様を模す:
//  - FIFO_DATA バーストがフレーム途中で終わると、そのフレームは
//    次回アクセスで頭から完全再送される (部分読みフレームの再送)
//  - FIFO_LENGTH は counted なフレームの合計 (sensortime は
//    数えない、skip はシナリオにより counted を切り替える)
//  - キューが空の状態で FIFO_DATA を読むと overread 0x80,0x00 が
//    繰り返し返る
//  - INT_STATUS_0/1 は clear-on-read
//  - CMD fifo_flush (0x7E=0xB0) で FIFO が空になる
struct MockTransport {
    uint8_t regs[256];
    struct Write { uint8_t reg; uint8_t value; };
    Write writes[512];
    int write_count;
    int read_count;
    int fifo_data_read_count;
    bool fail_writes;
    bool fail_reads;
    bool length_override;
    uint16_t length_override_value;

    struct FifoFrame {
        uint8_t data[32];
        uint8_t len;
        bool counted;
    };
    FifoFrame frames[64];
    int frame_count;
    int frame_index;  // 次に送るフレーム
    int frame_pos;    // 現在フレーム内の送信位置 (バースト内のみ)

    MockTransport()
        : write_count(0), read_count(0), fifo_data_read_count(0),
          fail_writes(false), fail_reads(false),
          length_override(false), length_override_value(0),
          frame_count(0), frame_index(0), frame_pos(0) {
        memset(regs, 0, sizeof(regs));
        memset(frames, 0, sizeof(frames));
    }

    void push(const uint8_t *data, int len, bool counted = true) {
        FifoFrame &frame = frames[frame_count++];
        memcpy(frame.data, data, len);
        frame.len = static_cast<uint8_t>(len);
        frame.counted = counted;
    }

    uint16_t fifo_length() const {
        uint16_t total = 0;
        for (int i = frame_index; i < frame_count; ++i)
            if (frames[i].counted)
                total = static_cast<uint16_t>(total + frames[i].len);
        return total;
    }

    bool writeReg(uint8_t reg, uint8_t value) {
        if (write_count < 512) {
            writes[write_count].reg = reg;
            writes[write_count].value = value;
        }
        ++write_count;
        if (fail_writes) return false;
        regs[reg] = value;
        if (reg == 0x7E && value == 0xB0) {  // fifo_flush
            frame_count = 0;
            frame_index = 0;
            frame_pos = 0;
        }
        return true;
    }
    bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
        ++read_count;
        if (fail_reads) return false;
        if (reg == 0x26) {  // FIFO_DATA
            ++fifo_data_read_count;
            int overread_phase = 0;
            for (int i = 0; i < len; ++i) {
                if (frame_index < frame_count) {
                    FifoFrame &frame = frames[frame_index];
                    buf[i] = frame.data[frame_pos++];
                    if (frame_pos >= frame.len) {
                        ++frame_index;
                        frame_pos = 0;
                    }
                } else {
                    buf[i] = (overread_phase++ % 2 == 0) ? 0x80 : 0x00;
                }
            }
            // 部分読みフレームは次回完全再送
            frame_pos = 0;
            return true;
        }
        if (reg == 0x24) {  // FIFO_LENGTH_0/1
            const uint16_t length = length_override
                                        ? length_override_value
                                        : fifo_length();
            for (int i = 0; i < len; ++i)
                buf[i] = static_cast<uint8_t>(
                    i == 0 ? (length & 0xFF) : (length >> 8));
            return true;
        }
        for (int i = 0; i < len; ++i) {
            const uint8_t addr = static_cast<uint8_t>(reg + i);
            buf[i] = regs[addr];
            if (addr == 0x1C || addr == 0x1D) regs[addr] = 0;
        }
        return true;
    }
    bool writeRegs(uint8_t, const uint8_t *, uint16_t) {
        return !fail_writes;
    }
    bool writeRegsProgmem(uint8_t, const uint8_t *, uint16_t) {
        return !fail_writes;
    }
    void delayMs(uint16_t) {}

    bool wrote(uint8_t reg, uint8_t value) const {
        for (int i = 0; i < write_count && i < 512; ++i)
            if (writes[i].reg == reg && writes[i].value == value)
                return true;
        return false;
    }
    void clear_write_log() { write_count = 0; }
};

typedef imustream::Bmi270<> Backend;
typedef imustream::Imu<MockTransport, Backend> ImuType;

// CHIP_ID と INTERNAL_STATUS=init_ok を返し、GYR_CAS (0x3C) に
// cas_factor を入れて begin する (CAS は begin 経由でしか入らない)。
static bool begin_imu(MockTransport &t, ImuType &imu, int cas_factor) {
    t.regs[0x00] = 0x24;  // CHIP_ID
    t.regs[0x21] = 0x01;  // INTERNAL_STATUS: init ok
    t.regs[0x3C] = static_cast<uint8_t>(cas_factor & 0x7F);
    return imu.begin();
}

static void put_le16(uint8_t *buf, int pos, int value) {
    const uint16_t bits = static_cast<uint16_t>(value);
    buf[pos] = static_cast<uint8_t>(bits & 0xFF);
    buf[pos + 1] = static_cast<uint8_t>(bits >> 8);
}

// ヘッダ + GYR(6B) + ACC(6B) = 13バイト
static int make_acc_gyr_frame(uint8_t *buf, uint8_t header,
                              int gx, int gy, int gz,
                              int ax, int ay, int az) {
    buf[0] = header;
    put_le16(buf, 1, gx);
    put_le16(buf, 3, gy);
    put_le16(buf, 5, gz);
    put_le16(buf, 7, ax);
    put_le16(buf, 9, ay);
    put_le16(buf, 11, az);
    return 13;
}

static void test_defaults_and_constants() {
    Bmi270FifoConfig cfg;
    CHECK(cfg.acc_en && cfg.gyr_en && !cfg.aux_en);
    CHECK(cfg.aux_burst_len == 0);
    CHECK(cfg.header_en && !cfg.stop_on_full && cfg.time_en);
    CHECK(cfg.watermark == 512);
    CHECK(cfg.acc_downs == 0 && cfg.gyr_downs == 0);
    CHECK(cfg.acc_filt && cfg.gyr_filt);
    CHECK(cfg.tag_int1 == 0 && cfg.tag_int2 == 0);

    Bmi270FifoFrame frame;
    CHECK(!frame.has_acc && !frame.has_gyr && !frame.has_aux);
    CHECK(frame.accel_x == 0 && frame.gyro_z == 0);
    CHECK(frame.aux_len == 0 && frame.aux[0] == 0 && frame.aux[7] == 0);
    CHECK(frame.tag == 0 && frame.skipped == 0);
    CHECK(!frame.has_sensor_time && frame.sensor_time == 0);
    CHECK(!frame.config_changed && frame.config_change == 0);

    Bmi270InterruptConfig icfg;
    CHECK(!icfg.int1_output_en && !icfg.int2_input_en && !icfg.latched);
    CHECK(icfg.map_data == 0 && icfg.map_feat_int1 == 0);
    CHECK(icfg.map_feat_int2 == 0 && icfg.err_mask == 0);

    CHECK(imustream::BMI270_INT_FFULL1 == 0x01);
    CHECK(imustream::BMI270_INT_FWM1 == 0x02);
    CHECK(imustream::BMI270_INT_DRDY1 == 0x04);
    CHECK(imustream::BMI270_INT_ERR1 == 0x08);
    CHECK(imustream::BMI270_INT_FFULL2 == 0x10);
    CHECK(imustream::BMI270_INT_FWM2 == 0x20);
    CHECK(imustream::BMI270_INT_DRDY2 == 0x40);
    CHECK(imustream::BMI270_INT_ERR2 == 0x80);
    CHECK(imustream::BMI270_FEAT_INT_SIG == 0x01);
    CHECK(imustream::BMI270_FEAT_INT_STEP == 0x02);
    CHECK(imustream::BMI270_FEAT_INT_ACTIVITY == 0x04);
    CHECK(imustream::BMI270_FEAT_INT_WRIST_WAKEUP == 0x08);
    CHECK(imustream::BMI270_FEAT_INT_WRIST_GESTURE == 0x10);
    CHECK(imustream::BMI270_FEAT_INT_NO_MOTION == 0x20);
    CHECK(imustream::BMI270_FEAT_INT_ANY_MOTION == 0x40);
}

static void test_configure_registers() {
    MockTransport t;
    ImuType imu(t);
    CHECK(begin_imu(t, imu, 0));
    t.clear_write_log();
    Bmi270FifoConfig cfg;  // 既定
    CHECK(imustream::bmi270_fifo_configure(imu, cfg));
    CHECK(t.regs[0x45] == 0x88);  // FIFO_DOWNS: acc_filt|gyr_filt
    CHECK(t.regs[0x46] == 0x00);  // FIFO_WTM_0: 512
    CHECK(t.regs[0x47] == 0x02);  // FIFO_WTM_1
    CHECK(t.regs[0x48] == 0x02);  // FIFO_CONFIG_0: time_en
    CHECK(t.regs[0x49] == 0xD0);  // FIFO_CONFIG_1: gyr|acc|header
    CHECK(t.write_count == 5);

    // カスタム設定
    cfg.gyr_en = false;
    cfg.aux_en = true;
    cfg.aux_burst_len = 6;
    cfg.header_en = false;
    cfg.stop_on_full = true;
    cfg.time_en = false;
    cfg.watermark = 0x0123;
    cfg.acc_downs = 3;
    cfg.gyr_downs = 5;
    cfg.acc_filt = false;
    cfg.gyr_filt = true;
    cfg.tag_int1 = 2;
    cfg.tag_int2 = 1;
    CHECK(imustream::bmi270_fifo_configure(imu, cfg));
    CHECK(t.regs[0x45] == 0x3D);  // gyr_downs5|gyr_filt|acc_downs3<<4
    CHECK(t.regs[0x46] == 0x23);
    CHECK(t.regs[0x47] == 0x01);
    CHECK(t.regs[0x48] == 0x01);  // stop_on_full
    CHECK(t.regs[0x49] == 0x66);  // acc|aux|tag2=1<<2|tag1=2

    // 境界値: watermark 8191, downs 7
    Bmi270FifoConfig edge;
    edge.watermark = 8191;
    edge.acc_downs = 7;
    edge.gyr_downs = 7;
    edge.acc_filt = false;
    edge.gyr_filt = false;
    CHECK(imustream::bmi270_fifo_configure(imu, edge));
    CHECK(t.regs[0x45] == 0x77);
    CHECK(t.regs[0x46] == 0xFF);
    CHECK(t.regs[0x47] == 0x1F);
}

static void test_invalid_config_rejected() {
    MockTransport t;
    ImuType imu(t);
    CHECK(begin_imu(t, imu, 0));
    // 各不正設定: 引数不正として輸送に触れず false (非 sticky)、
    // レジスタは書かない。
    for (int i = 0; i < 5; ++i) {
        Bmi270FifoConfig cfg;
        switch (i) {
        case 0: cfg.acc_downs = 8; break;
        case 1: cfg.gyr_downs = 8; break;
        case 2: cfg.tag_int2 = 4; break;
        case 3: cfg.watermark = 8192; break;
        default:
            cfg.aux_en = true;
            cfg.aux_burst_len = 3;  // 1/2/6/8 以外
            break;
        }
        t.clear_write_log();
        CHECK(!imustream::bmi270_fifo_configure(imu, cfg));
        CHECK(imu.last_error() == Error::None);
        CHECK(imu.good());
        CHECK(t.write_count == 0);
    }
    // aux_en で burst_len=0 (既定のまま) も不正
    Bmi270FifoConfig cfg;
    cfg.aux_en = true;
    t.clear_write_log();
    CHECK(!imustream::bmi270_fifo_configure(imu, cfg));
    CHECK(imu.good());
    CHECK(t.write_count == 0);
    // 全センサー無効は FIFO 無効化として configure では許す
    Bmi270FifoConfig off;
    off.acc_en = false;
    off.gyr_en = false;
    CHECK(imustream::bmi270_fifo_configure(imu, off));
    CHECK(t.regs[0x49] == 0x10);  // header のみ
    // ただし reader では不正
    Bmi270FifoReader<> reader;
    Bmi270FifoFrame frame;
    CHECK(!reader.read_frame(imu, off, frame));
    CHECK(imu.good());
    CHECK(imu.last_error() == Error::None);
}

static void test_flush_and_length() {
    MockTransport t;
    ImuType imu(t);
    CHECK(begin_imu(t, imu, 0));
    uint8_t buf[16];
    const int len = make_acc_gyr_frame(buf, 0x8C, 1, 2, 3, 4, 5, 6);
    t.push(buf, len);
    // sensortime フレームは FIFO_LENGTH に含まれない
    const uint8_t sensortime[4] = {0x44, 0x01, 0x02, 0x03};
    t.push(sensortime, 4, false);
    uint16_t length = 0;
    CHECK(imustream::bmi270_fifo_length(imu, length));
    CHECK(length == 13);
    t.clear_write_log();
    CHECK(imustream::bmi270_fifo_flush(imu));
    CHECK(t.wrote(0x7E, 0xB0));
    CHECK(imustream::bmi270_fifo_length(imu, length));
    CHECK(length == 0);
    // 14bit マスク
    t.length_override = true;
    t.length_override_value = 0xFFFF;
    CHECK(imustream::bmi270_fifo_length(imu, length));
    CHECK(length == 0x3FFF);
    t.length_override = false;
    // 失敗時は out を変更しない
    length = 777;
    t.fail_reads = true;
    CHECK(!imustream::bmi270_fifo_length(imu, length));
    CHECK(imu.last_error() == Error::Transport);
    CHECK(length == 777);
}

static void test_header_acc_gyr_and_cas() {
    MockTransport t;
    ImuType imu(t);
    // CAS factor=32 を GYR_CAS 経由で入れる
    CHECK(begin_imu(t, imu, 32));
    CHECK(imu.backend_state().cas_valid);
    CHECK(imu.backend_state().cas_factor == 32);
    Bmi270FifoConfig cfg;
    CHECK(imustream::bmi270_fifo_configure(imu, cfg));
    uint8_t buf[16];
    // tag=3 (INT1+INT2), gyro(1000,-200,512), accel(16384,-16384,0)
    const int len = make_acc_gyr_frame(buf, 0x8F, 1000, -200, 512,
                                       16384, -16384, 0);
    t.push(buf, len);
    Bmi270FifoReader<> reader;
    Bmi270FifoFrame frame;
    CHECK(reader.read_frame(imu, cfg, frame));
    CHECK(frame.has_acc && frame.has_gyr && !frame.has_aux);
    CHECK(frame.tag == 3);
    // CAS: x = 1000 - 32*512/512 = 968
    CHECK(frame.gyro_x == 968);
    CHECK(frame.gyro_y == -200);
    CHECK(frame.gyro_z == 512);
    CHECK(frame.accel_x == 16384);
    CHECK(frame.accel_y == -16384);
    CHECK(frame.accel_z == 0);
    CHECK(frame.skipped == 0 && !frame.has_sensor_time);
    CHECK(!frame.config_changed);

    // 負の CAS factor
    MockTransport t2;
    ImuType imu2(t2);
    CHECK(begin_imu(t2, imu2, -16));
    CHECK(imu2.backend_state().cas_factor == -16);
    t2.push(buf, len);
    Bmi270FifoReader<> reader2;
    CHECK(reader2.read_frame(imu2, cfg, frame));
    CHECK(frame.gyro_x == 1016);  // 1000 - (-16)*512/512
}

static void test_header_single_sensor_and_aux() {
    MockTransport t;
    ImuType imu(t);
    CHECK(begin_imu(t, imu, 0));
    Bmi270FifoConfig cfg;
    Bmi270FifoReader<> reader;
    Bmi270FifoFrame frame;
    // ACC のみ 0x84
    uint8_t acc_only[7] = {0x84};
    put_le16(acc_only, 1, 100);
    put_le16(acc_only, 3, -200);
    put_le16(acc_only, 5, 300);
    t.push(acc_only, 7);
    // GYR のみ 0x88
    uint8_t gyr_only[7] = {0x88};
    put_le16(gyr_only, 1, 400);
    put_le16(gyr_only, 3, 500);
    put_le16(gyr_only, 5, -600);
    t.push(gyr_only, 7);
    CHECK(reader.read_frame(imu, cfg, frame));
    CHECK(frame.has_acc && !frame.has_gyr);
    CHECK(frame.accel_x == 100 && frame.accel_z == 300);
    CHECK(reader.read_frame(imu, cfg, frame));
    CHECK(!frame.has_acc && frame.has_gyr);
    CHECK(frame.gyro_x == 400 && frame.gyro_z == -600);

    // AUX(6B)+GYR+ACC: ヘッダ parm=111 -> 0x9C、順序 AUX->GYR->ACC
    Bmi270FifoConfig aux_cfg;
    aux_cfg.aux_en = true;
    aux_cfg.aux_burst_len = 6;
    uint8_t buf[32];
    buf[0] = 0x9C;
    for (int i = 0; i < 6; ++i) buf[1 + i] = static_cast<uint8_t>(0xA0 + i);
    put_le16(buf, 7, 10);
    put_le16(buf, 9, 20);
    put_le16(buf, 11, 30);
    put_le16(buf, 13, 40);
    put_le16(buf, 15, 50);
    put_le16(buf, 17, 60);
    t.push(buf, 19);
    Bmi270FifoReader<> aux_reader;
    CHECK(aux_reader.read_frame(imu, aux_cfg, frame));
    CHECK(frame.has_aux && frame.has_gyr && frame.has_acc);
    CHECK(frame.aux_len == 6);
    CHECK(frame.aux[0] == 0xA0 && frame.aux[5] == 0xA5);
    CHECK(frame.aux[6] == 0 && frame.aux[7] == 0);
    CHECK(frame.gyro_x == 10 && frame.accel_z == 60);

    // AUX のみ burst8: parm=100 -> 0x90
    Bmi270FifoConfig aux8_cfg;
    aux8_cfg.acc_en = false;
    aux8_cfg.gyr_en = false;
    aux8_cfg.aux_en = true;
    aux8_cfg.aux_burst_len = 8;
    uint8_t aux_only[9] = {0x90, 1, 2, 3, 4, 5, 6, 7, 8};
    t.push(aux_only, 9);
    Bmi270FifoReader<> aux8_reader;
    CHECK(aux8_reader.read_frame(imu, aux8_cfg, frame));
    CHECK(frame.has_aux && !frame.has_acc && !frame.has_gyr);
    CHECK(frame.aux_len == 8 && frame.aux[7] == 8);
}

static void test_control_frames() {
    MockTransport t;
    ImuType imu(t);
    CHECK(begin_imu(t, imu, 0));
    Bmi270FifoConfig cfg;
    cfg.time_en = false;
    Bmi270FifoReader<> reader;
    Bmi270FifoFrame frame;
    uint8_t buf[16];
    const int len = make_acc_gyr_frame(buf, 0x8C, 1, 2, 3, 4, 5, 6);

    // skip x2 は合計されて次の通常フレームに載る
    const uint8_t skip3[2] = {0x40, 3};
    const uint8_t skip4[2] = {0x40, 4};
    t.push(skip3, 2);
    t.push(skip4, 2);
    t.push(buf, len);
    CHECK(reader.read_frame(imu, cfg, frame));
    CHECK(frame.skipped == 7);
    CHECK(frame.has_acc && frame.has_gyr);

    // skip が FIFO_LENGTH に含まれない場合も、部分読み再送で
    // 取りこぼさない
    t.push(skip3, 2, false);
    t.push(buf, len);
    CHECK(reader.read_frame(imu, cfg, frame));
    CHECK(frame.skipped == 3);

    // skip だけ来てデータが尽きたら NotReady、保留は保持される
    t.push(skip4, 2);
    frame.accel_x = 12345;
    CHECK(!reader.read_frame(imu, cfg, frame));
    CHECK(imu.last_error() == Error::NotReady);
    CHECK(imu.good());
    CHECK(frame.accel_x == 12345);  // 失敗時は out 不変
    t.push(buf, len);
    CHECK(reader.read_frame(imu, cfg, frame));
    CHECK(frame.skipped == 4);

    // input config x2: 変更ビットは OR、sensortime は後勝ちで
    // 次の通常フレームに載る
    const uint8_t config1[5] = {0x48, 0x01, 0x11, 0x22, 0x33};
    const uint8_t config2[5] = {0x48, 0x04, 0x44, 0x55, 0x66};
    t.push(config1, 5);
    t.push(config2, 5);
    t.push(buf, len);
    CHECK(reader.read_frame(imu, cfg, frame));
    CHECK(frame.config_changed);
    CHECK(frame.config_change == 0x05);
    CHECK(frame.has_sensor_time);
    CHECK(frame.sensor_time == 0x665544);
}

static void test_sensortime_and_overread() {
    MockTransport t;
    ImuType imu(t);
    CHECK(begin_imu(t, imu, 0));
    Bmi270FifoConfig cfg;  // time_en=true
    Bmi270FifoReader<> reader;
    Bmi270FifoFrame frame;
    uint8_t buf[16];
    const int len = make_acc_gyr_frame(buf, 0x8C, 1, 2, 3, 4, 5, 6);
    t.push(buf, len);
    const uint8_t sensortime[4] = {0x44, 0x56, 0x34, 0x12};
    t.push(sensortime, 4, false);  // 長さに含まれない
    CHECK(reader.read_frame(imu, cfg, frame));
    CHECK(frame.has_acc && !frame.has_sensor_time);
    // sensortime は単独フレームで返る
    CHECK(reader.read_frame(imu, cfg, frame));
    CHECK(!frame.has_acc && !frame.has_gyr && !frame.has_aux);
    CHECK(frame.has_sensor_time);
    CHECK(frame.sensor_time == 0x123456);
    // 空: overread を読んで NotReady (一過性)
    CHECK(!reader.read_frame(imu, cfg, frame));
    CHECK(imu.last_error() == Error::NotReady);
    CHECK(imu.good());
    // 空確認後は FIFO_LENGTH=0 の間 FIFO_DATA を読みに行かない
    const int reads = t.fifo_data_read_count;
    CHECK(!reader.read_frame(imu, cfg, frame));
    CHECK(imu.last_error() == Error::NotReady);
    CHECK(t.fifo_data_read_count == reads);
    // 新しいデータが来れば再開する
    t.push(buf, len);
    CHECK(reader.read_frame(imu, cfg, frame));
    CHECK(frame.has_acc);

    // time_en=false の空読みは FIFO_DATA に触れない
    MockTransport t2;
    ImuType imu2(t2);
    CHECK(begin_imu(t2, imu2, 0));
    Bmi270FifoConfig cfg2;
    cfg2.time_en = false;
    Bmi270FifoReader<> reader2;
    CHECK(!reader2.read_frame(imu2, cfg2, frame));
    CHECK(imu2.last_error() == Error::NotReady);
    CHECK(imu2.good());
    CHECK(t2.fifo_data_read_count == 0);
}

static void test_partial_refill() {
    MockTransport t;
    ImuType imu(t);
    CHECK(begin_imu(t, imu, 0));
    Bmi270FifoConfig cfg;
    // 容量24: 13バイトフレーム2件は補充境界をまたぐ。
    // 部分読みフレームの完全再送をモックが模し、reader は
    // 断片を捨てて読み直す。
    Bmi270FifoReader<24> reader;
    Bmi270FifoFrame frame;
    uint8_t buf[16];
    int len = make_acc_gyr_frame(buf, 0x8C, 10, 0, 0, 100, 0, 0);
    t.push(buf, len);
    len = make_acc_gyr_frame(buf, 0x8C, 20, 0, 0, 200, 0, 0);
    t.push(buf, len);
    CHECK(reader.read_frame(imu, cfg, frame));
    CHECK(frame.gyro_x == 10 && frame.accel_x == 100);
    CHECK(reader.read_frame(imu, cfg, frame));
    CHECK(frame.gyro_x == 20 && frame.accel_x == 200);
    CHECK(!reader.read_frame(imu, cfg, frame));
    CHECK(imu.last_error() == Error::NotReady);
    CHECK(imu.good());

    // 制御フレーム + 部分通常フレームをまたぐ場合も保留が残る
    // (config 5B + AUX8+GYR+ACC 21B = 26B > 容量24)
    const uint8_t config_frame[5] = {0x48, 0x02, 0x01, 0x00, 0x00};
    t.push(config_frame, 5);
    uint8_t aux_buf[32];
    aux_buf[0] = 0x9C;
    memset(aux_buf + 1, 0x5A, 8);
    put_le16(aux_buf, 9, 30);
    put_le16(aux_buf, 11, 0);
    put_le16(aux_buf, 13, 0);
    put_le16(aux_buf, 15, 300);
    put_le16(aux_buf, 17, 0);
    put_le16(aux_buf, 19, 0);
    t.push(aux_buf, 21);
    Bmi270FifoConfig aux_cfg;
    aux_cfg.aux_en = true;
    aux_cfg.aux_burst_len = 8;
    Bmi270FifoReader<24> reader2;
    CHECK(reader2.read_frame(imu, aux_cfg, frame));
    CHECK(frame.has_aux && frame.aux_len == 8);
    CHECK(frame.gyro_x == 30 && frame.accel_x == 300);
    CHECK(frame.config_changed && frame.config_change == 0x02);
    CHECK(frame.has_sensor_time && frame.sensor_time == 1);
}

static void test_large_and_min_capacity() {
    MockTransport t;
    ImuType imu(t);
    CHECK(begin_imu(t, imu, 0));
    Bmi270FifoConfig cfg;
    Bmi270FifoFrame frame;
    uint8_t buf[32];
    // Capacity>255 でも readRegs の len (uint8_t) 制限で255分割され、
    // 部分フレーム再送で取りこぼさない
    for (int i = 0; i < 30; ++i) {
        const int len =
            make_acc_gyr_frame(buf, 0x8C, i, 0, 0, 1000 + i, 0, 0);
        t.push(buf, len);
    }
    Bmi270FifoReader<2048> reader;
    for (int i = 0; i < 30; ++i) {
        CHECK(reader.read_frame(imu, cfg, frame));
        CHECK(frame.gyro_x == i && frame.accel_x == 1000 + i);
    }
    CHECK(!reader.read_frame(imu, cfg, frame));
    CHECK(imu.last_error() == Error::NotReady);

    // 最小容量21で最大フレーム (AUX8+GYR+ACC) がちょうど入る
    Bmi270FifoConfig aux_cfg;
    aux_cfg.aux_en = true;
    aux_cfg.aux_burst_len = 8;
    buf[0] = 0x9C;
    memset(buf + 1, 0x11, 8);
    put_le16(buf, 9, 7);
    put_le16(buf, 11, 0);
    put_le16(buf, 13, 0);
    put_le16(buf, 15, 8);
    put_le16(buf, 17, 0);
    put_le16(buf, 19, 0);
    t.push(buf, 21);
    Bmi270FifoReader<21> min_reader;
    CHECK(min_reader.read_frame(imu, aux_cfg, frame));
    CHECK(frame.has_aux && frame.gyro_x == 7 && frame.accel_x == 8);
}

static void test_headerless() {
    MockTransport t;
    ImuType imu(t);
    CHECK(begin_imu(t, imu, 32));
    Bmi270FifoFrame frame;
    // acc+gyr 12バイト、順序 GYR->ACC、CAS 適用
    Bmi270FifoConfig cfg;
    cfg.header_en = false;
    cfg.time_en = false;
    uint8_t buf[32];
    put_le16(buf, 0, 1000);
    put_le16(buf, 2, -200);
    put_le16(buf, 4, 512);
    put_le16(buf, 6, 16384);
    put_le16(buf, 8, 0);
    put_le16(buf, 10, -16384);
    t.push(buf, 12);
    Bmi270FifoReader<> reader;
    CHECK(reader.read_frame(imu, cfg, frame));
    CHECK(frame.has_acc && frame.has_gyr && !frame.has_aux);
    CHECK(frame.gyro_x == 968);  // CAS
    CHECK(frame.accel_x == 16384 && frame.accel_z == -16384);
    CHECK(frame.tag == 0);

    // AUX burst2 は4バイトへパディングされる
    Bmi270FifoConfig aux_cfg;
    aux_cfg.header_en = false;
    aux_cfg.time_en = false;
    aux_cfg.aux_en = true;
    aux_cfg.aux_burst_len = 2;
    buf[0] = 0xAA;
    buf[1] = 0xBB;
    buf[2] = 0xEE;  // パディング (不定値)
    buf[3] = 0xEE;
    put_le16(buf, 4, 10);
    put_le16(buf, 6, 20);
    put_le16(buf, 8, 30);
    put_le16(buf, 10, 40);
    put_le16(buf, 12, 50);
    put_le16(buf, 14, 60);
    t.push(buf, 16);
    Bmi270FifoReader<> aux_reader;
    CHECK(aux_reader.read_frame(imu, aux_cfg, frame));
    CHECK(frame.has_aux && frame.aux_len == 2);
    CHECK(frame.aux[0] == 0xAA && frame.aux[1] == 0xBB);
    CHECK(frame.gyro_x == 9 && frame.accel_z == 60);  // CAS: 10-32*30/512

    // フレーム長未満しか無ければ FIFO_DATA を読まず NotReady
    // (overread 0x8000 の誤認防止の長さゲート)
    MockTransport t2;
    ImuType imu2(t2);
    CHECK(begin_imu(t2, imu2, 0));
    const uint8_t partial[6] = {0x80, 0x00, 0x80, 0x00, 0x80, 0x00};
    t2.push(partial, 6);
    Bmi270FifoReader<> reader2;
    CHECK(!reader2.read_frame(imu2, cfg, frame));
    CHECK(imu2.last_error() == Error::NotReady);
    CHECK(imu2.good());
    CHECK(t2.fifo_data_read_count == 0);
}

static void test_invalid_header_resync() {
    const uint8_t invalid_headers[] = {0x00, 0xC4, 0x4C, 0xA4, 0x81};
    for (int i = 0; i < 5; ++i) {
        MockTransport t;
        ImuType imu(t);
        CHECK(begin_imu(t, imu, 0));
        Bmi270FifoConfig cfg;
        const uint8_t bad[4] = {invalid_headers[i], 0x11, 0x22, 0x33};
        t.push(bad, 4);
        Bmi270FifoReader<> reader;
        Bmi270FifoFrame frame;
        CHECK(!reader.read_frame(imu, cfg, frame));
        CHECK(imu.last_error() == Error::DeviceError);
        CHECK(imu.fail());
        CHECK(reader.buffered_bytes() == 0);  // バッファ破棄済み
        // 回復手順: clear -> begin。同じ reader で再同期できる
        imu.clear();
        CHECK(begin_imu(t, imu, 0));
        uint8_t buf[16];
        const int len =
            make_acc_gyr_frame(buf, 0x8C, 1, 2, 3, 4, 5, 6);
        t.push(buf, len);
        CHECK(reader.read_frame(imu, cfg, frame));
        CHECK(frame.has_acc && frame.accel_x == 4);
    }
    // config で無効な AUX を含むフレームも不正
    MockTransport t;
    ImuType imu(t);
    CHECK(begin_imu(t, imu, 0));
    Bmi270FifoConfig cfg;  // aux_en=false
    uint8_t buf[16];
    buf[0] = 0x94;  // parm=101: AUX+ACC
    memset(buf + 1, 0, 12);
    t.push(buf, 13);
    Bmi270FifoReader<> reader;
    Bmi270FifoFrame frame;
    CHECK(!reader.read_frame(imu, cfg, frame));
    CHECK(imu.last_error() == Error::DeviceError);
    CHECK(reader.buffered_bytes() == 0);
}

static void test_reset_discards_buffer() {
    MockTransport t;
    ImuType imu(t);
    CHECK(begin_imu(t, imu, 0));
    Bmi270FifoConfig cfg;
    Bmi270FifoReader<> reader;
    Bmi270FifoFrame frame;
    uint8_t buf[16];
    int len = make_acc_gyr_frame(buf, 0x8C, 10, 0, 0, 100, 0, 0);
    t.push(buf, len);
    len = make_acc_gyr_frame(buf, 0x8C, 20, 0, 0, 200, 0, 0);
    t.push(buf, len);
    CHECK(reader.read_frame(imu, cfg, frame));
    CHECK(reader.buffered_bytes() > 0);  // 2件目がバッファ内
    reader.reset();
    CHECK(reader.buffered_bytes() == 0);
    // デバイス側は読み済みなので、reset 後はデータなし
    CHECK(!reader.read_frame(imu, cfg, frame));
    CHECK(imu.last_error() == Error::NotReady);
}

static void test_interrupt_configure_and_status() {
    MockTransport t;
    ImuType imu(t);
    CHECK(begin_imu(t, imu, 0));
    Bmi270InterruptConfig cfg;
    cfg.int1_output_en = true;
    cfg.int1_active_high = true;
    cfg.int2_open_drain = true;
    cfg.int2_input_en = true;
    cfg.latched = true;
    cfg.map_data = imustream::BMI270_INT_FWM1 |
                   imustream::BMI270_INT_FFULL2;
    cfg.map_feat_int1 = imustream::BMI270_FEAT_INT_SIG |
                        imustream::BMI270_FEAT_INT_STEP;
    cfg.map_feat_int2 = imustream::BMI270_FEAT_INT_ANY_MOTION;
    cfg.err_mask = 0xC1;
    t.clear_write_log();
    CHECK(imustream::bmi270_interrupt_configure(imu, cfg));
    CHECK(t.regs[0x53] == 0x0A);  // INT1_IO_CTRL: lvl|output_en
    CHECK(t.regs[0x54] == 0x14);  // INT2_IO_CTRL: od|input_en
    CHECK(t.regs[0x55] == 0x01);  // INT_LATCH
    CHECK(t.regs[0x52] == 0xC1);  // ERR_REG_MSK
    CHECK(t.regs[0x56] == 0x03);  // INT1_MAP_FEAT
    CHECK(t.regs[0x57] == 0x40);  // INT2_MAP_FEAT
    CHECK(t.regs[0x58] == 0x12);  // INT_MAP_DATA: FWM1|FFULL2
    CHECK(t.write_count == 7);

    // 予約ビットは拒否
    Bmi270InterruptConfig bad;
    bad.map_feat_int1 = 0x80;
    t.clear_write_log();
    CHECK(!imustream::bmi270_interrupt_configure(imu, bad));
    CHECK(imu.good());
    CHECK(imu.last_error() == Error::None);
    CHECK(t.write_count == 0);

    // ステータス読み (clear-on-read)
    t.regs[0x1C] = 0xA5;
    t.regs[0x1D] = 0xC3;  // acc_drdy|gyr_drdy|err|fwm
    uint8_t status0 = 0, status1 = 0;
    CHECK(imustream::bmi270_interrupt_status(imu, status0, status1));
    CHECK(status0 == 0xA5);
    CHECK(status1 == 0xC3);
    CHECK((status1 & imustream::BMI270_INT_STATUS1_FWM) != 0);
    CHECK((status1 & imustream::BMI270_INT_STATUS1_ACC_DRDY) != 0);
    CHECK(t.regs[0x1C] == 0 && t.regs[0x1D] == 0);  // クリア済み
    CHECK(imustream::bmi270_interrupt_status(imu, status0, status1));
    CHECK(status0 == 0 && status1 == 0);
}

static void test_not_begun_and_transport_failure() {
    // begin 前は輸送に触れず NotBegun (sticky)
    {
        MockTransport t;
        ImuType imu(t);
        Bmi270FifoConfig cfg;
        CHECK(!imustream::bmi270_fifo_configure(imu, cfg));
        CHECK(imu.last_error() == Error::NotBegun);
        CHECK(t.write_count == 0 && t.read_count == 0);
    }
    {
        MockTransport t;
        ImuType imu(t);
        Bmi270FifoConfig cfg;
        Bmi270FifoReader<> reader;
        Bmi270FifoFrame frame;
        CHECK(!reader.read_frame(imu, cfg, frame));
        CHECK(imu.last_error() == Error::NotBegun);
        CHECK(t.read_count == 0);
    }
    // 輸送失敗は Transport (sticky)
    {
        MockTransport t;
        ImuType imu(t);
        CHECK(begin_imu(t, imu, 0));
        Bmi270FifoConfig cfg;
        Bmi270FifoReader<> reader;
        Bmi270FifoFrame frame;
        t.fail_reads = true;
        CHECK(!reader.read_frame(imu, cfg, frame));
        CHECK(imu.last_error() == Error::Transport);
        CHECK(imu.fail());
    }
    {
        MockTransport t;
        ImuType imu(t);
        CHECK(begin_imu(t, imu, 0));
        Bmi270FifoConfig cfg;
        t.fail_writes = true;
        CHECK(!imustream::bmi270_fifo_configure(imu, cfg));
        CHECK(imu.last_error() == Error::Transport);
        CHECK(imu.fail());
    }
}

int main() {
    test_defaults_and_constants();
    test_configure_registers();
    test_invalid_config_rejected();
    test_flush_and_length();
    test_header_acc_gyr_and_cas();
    test_header_single_sensor_and_aux();
    test_control_frames();
    test_sensortime_and_overread();
    test_partial_refill();
    test_large_and_min_capacity();
    test_headerless();
    test_invalid_header_resync();
    test_reset_discards_buffer();
    test_interrupt_configure_and_status();
    test_not_begun_and_transport_failure();
    printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
