// BMI270 校正・自己診断・NVM・SPI 拡張ホストテスト
// ビルド: g++ -std=c++11 -Wall -Wextra -Werror
//   -fsanitize=address,undefined -Isrc
//   tests/test_bmi270_calib_spi.cpp
//   && ASAN_OPTIONS=detect_leaks=0 ./a.out
// IMUSTREAM_BMI270_NO_BUNDLED_CONFIG 定義時も通ること
// (ダウンロード経路は DeviceError 期待に切り替わる)。
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "IMUstream.h"
#include "IMUstreamBmi270.h"
#include "IMUstreamBmi270Calib.h"
#include "IMUstreamBmi270Spi.h"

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

using imustream::Error;

// ---------- モック輸送 (校正系) ----------
// レジスタファイル + FEATURES ページ窓 + DATA サンプル列 +
// 副作用 (cmd_rdy / crt_running / rdy_for_dl / gain enable) +
// INIT_DATA ダウンロード捕捉 + 書き込みログ。
struct MockTransport {
    uint8_t regs[256];
    uint8_t page0[16];
    uint8_t page1[16];
    uint8_t feat_page;
    struct Log {
        uint8_t reg;
        uint8_t value;
        uint16_t len;
        bool burst;
    };
    Log logs[8192];
    int log_count;
    int write_count;
    int read_count;
    uint32_t delay_total_ms;
    int16_t acc_samples[4][3];
    int acc_count;
    int acc_index;
    int16_t gyr_samples[4][3];
    int gyr_count;
    int gyr_index;
    int cmd_rdy_delay_reads;
    int crt_running_reads;
    int cmd02_count;
    int cmd03_count;
    int cmd_a0_count;
    uint8_t pwr_ctrl_at_cmd03;
    uint8_t nv_conf_at_acc_read;
    uint8_t pwr_conf_at_feat_write;
    uint16_t init_word_addr;
    uint8_t download[2048];
    int download_bytes;
    int init_data_bursts;
    uint16_t first_init_addr;
    uint16_t last_init_addr;
    uint16_t max_init_burst;
    bool fail_burst_once;
    uint8_t fail_burst_reg;

    MockTransport()
        : feat_page(0), log_count(0), write_count(0), read_count(0),
          delay_total_ms(0), acc_count(1), acc_index(0), gyr_count(1),
          gyr_index(0), cmd_rdy_delay_reads(0), crt_running_reads(0),
          cmd02_count(0), cmd03_count(0), cmd_a0_count(0),
          pwr_ctrl_at_cmd03(0), nv_conf_at_acc_read(0),
          pwr_conf_at_feat_write(0), init_word_addr(0),
          download_bytes(0), init_data_bursts(0), first_init_addr(0),
          last_init_addr(0), max_init_burst(0), fail_burst_once(false),
          fail_burst_reg(0) {
        memset(regs, 0, sizeof(regs));
        memset(page0, 0, sizeof(page0));
        memset(page1, 0, sizeof(page1));
        memset(acc_samples, 0, sizeof(acc_samples));
        memset(gyr_samples, 0, sizeof(gyr_samples));
        memset(download, 0, sizeof(download));
        regs[0x00] = 0x24;  // CHIP_ID
        regs[0x21] = 0x01;  // INTERNAL_STATUS init_ok (転送済み)
        regs[0x03] = 0xF0;  // STATUS drdy 全 + cmd_rdy
    }

    uint8_t &reg_ref(uint8_t reg) {
        if (reg >= 0x30 && reg <= 0x3F) {
            const uint8_t index = static_cast<uint8_t>(reg - 0x30);
            return feat_page == 0 ? page0[index] : page1[index];
        }
        return regs[reg];
    }

    void clear_log() {
        log_count = 0;
        write_count = 0;
        delay_total_ms = 0;
        cmd02_count = cmd03_count = cmd_a0_count = 0;
    }

    void set_acc_sample(int16_t x, int16_t y, int16_t z) {
        acc_samples[0][0] = x;
        acc_samples[0][1] = y;
        acc_samples[0][2] = z;
        acc_count = 1;
        acc_index = 0;
    }
    void set_acc_samples2(int16_t x0, int16_t y0, int16_t z0,
                          int16_t x1, int16_t y1, int16_t z1) {
        acc_samples[0][0] = x0;
        acc_samples[0][1] = y0;
        acc_samples[0][2] = z0;
        acc_samples[1][0] = x1;
        acc_samples[1][1] = y1;
        acc_samples[1][2] = z1;
        acc_count = 2;
        acc_index = 0;
    }
    void set_gyr_sample(int16_t x, int16_t y, int16_t z) {
        gyr_samples[0][0] = x;
        gyr_samples[0][1] = y;
        gyr_samples[0][2] = z;
        gyr_count = 1;
        gyr_index = 0;
    }

    void log_write(uint8_t reg, uint8_t value, uint16_t len,
                   bool burst) {
        if (log_count < 8192) {
            logs[log_count].reg = reg;
            logs[log_count].value = value;
            logs[log_count].len = len;
            logs[log_count].burst = burst;
            ++log_count;
        }
        ++write_count;
    }

    void side_effect(uint8_t reg, uint8_t value) {
        if (reg == 0x2F) feat_page = value;
        if (reg == 0x59 && value == 0x01) regs[0x21] = 0x01;
        if (reg == 0x7E && value == 0x02) {  // g_trigger
            ++cmd02_count;
            regs[0x69] = static_cast<uint8_t>(regs[0x69] ^ 0x08);
            regs[0x69] = static_cast<uint8_t>(regs[0x69] | 0x04);
            crt_running_reads = 3;
        }
        if (reg == 0x7E && value == 0x03) {  // usr_gain
            ++cmd03_count;
            pwr_ctrl_at_cmd03 = regs[0x7D];
            page1[0x0B] = static_cast<uint8_t>(page1[0x0B] & ~0x08);
        }
        if (reg == 0x7E && value == 0xA0) {  // nvm prog
            ++cmd_a0_count;
            regs[0x03] = static_cast<uint8_t>(regs[0x03] & ~0x10);
            cmd_rdy_delay_reads = 2;
        }
    }

    bool writeReg(uint8_t reg, uint8_t value) {
        log_write(reg, value, 1, false);
        reg_ref(reg) = value;
        side_effect(reg, value);
        return true;
    }

    static void put_sample(uint8_t *buf, const int16_t sample[3]) {
        for (int axis = 0; axis < 3; ++axis) {
            const uint16_t bits =
                static_cast<uint16_t>(sample[axis]);
            buf[axis * 2] = static_cast<uint8_t>(bits & 0xFF);
            buf[axis * 2 + 1] = static_cast<uint8_t>(bits >> 8);
        }
    }

    bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
        ++read_count;
        if (reg == 0x0C && len >= 6) {
            put_sample(buf, acc_samples[acc_index]);
            nv_conf_at_acc_read = regs[0x70];
            if (acc_index + 1 < acc_count) ++acc_index;
            for (uint8_t i = 6; i < len; ++i)
                buf[i] = reg_ref(static_cast<uint8_t>(reg + i));
        } else if (reg == 0x12 && len >= 6) {
            put_sample(buf, gyr_samples[gyr_index]);
            if (gyr_index + 1 < gyr_count) ++gyr_index;
            for (uint8_t i = 6; i < len; ++i)
                buf[i] = reg_ref(static_cast<uint8_t>(reg + i));
        } else {
            for (uint8_t i = 0; i < len; ++i)
                buf[i] = reg_ref(static_cast<uint8_t>(reg + i));
        }
        if (reg == 0x03 && cmd_rdy_delay_reads > 0) {
            if (--cmd_rdy_delay_reads == 0)
                regs[0x03] = static_cast<uint8_t>(regs[0x03] | 0x10);
        }
        if (reg == 0x69 && crt_running_reads > 0) {
            if (--crt_running_reads == 0)
                regs[0x69] = static_cast<uint8_t>(regs[0x69] & ~0x04);
        }
        return true;
    }

    bool burst(uint8_t reg, const uint8_t *buf, uint16_t len) {
        log_write(reg, len > 0 ? buf[0] : 0, len, true);
        if (fail_burst_once && reg == fail_burst_reg) {
            fail_burst_once = false;
            return false;
        }
        if (reg == 0x5E) {  // INIT_DATA
            const int offset =
                static_cast<int>(init_word_addr) * 2 - 0x1800;
            if (offset >= 0 && offset + len <= 2048)
                memcpy(download + offset, buf, len);
            download_bytes += len;
            ++init_data_bursts;
            if (len > max_init_burst) max_init_burst = len;
            return true;
        }
        for (uint16_t i = 0; i < len; ++i)
            reg_ref(static_cast<uint8_t>(reg + i)) = buf[i];
        if (reg == 0x2F && len > 0) feat_page = buf[0];
        if (reg == 0x30) pwr_conf_at_feat_write = regs[0x7C];
        if (reg == 0x5B && len >= 2) {
            init_word_addr =
                static_cast<uint16_t>(buf[0] | (buf[1] << 4));
            if (init_data_bursts == 0 && download_bytes == 0)
                first_init_addr = init_word_addr;
            last_init_addr = init_word_addr;
        }
        return true;
    }
    bool writeRegs(uint8_t reg, const uint8_t *buf, uint16_t len) {
        return burst(reg, buf, len);
    }
    bool writeRegsProgmem(uint8_t reg, const uint8_t *buf,
                          uint16_t len) {
        return burst(reg, buf, len);
    }
    void delayMs(uint16_t ms) { delay_total_ms += ms; }

    bool wrote(uint8_t reg, uint8_t value) const {
        for (int i = 0; i < log_count; ++i)
            if (!logs[i].burst && logs[i].reg == reg &&
                logs[i].value == value)
                return true;
        return false;
    }
    int log_index_of(uint8_t reg, uint8_t value, bool burst) const {
        for (int i = 0; i < log_count; ++i)
            if (logs[i].burst == burst && logs[i].reg == reg &&
                (burst || logs[i].value == value))
                return i;
        return -1;
    }
};

typedef imustream::Bmi270<> Backend;
typedef imustream::Imu<MockTransport, Backend> MockImu;

// ---------- オフセット get/set ----------
static void test_offsets() {
    MockTransport t;
    MockImu imu(t);
    CHECK(imu.begin());
    t.regs[0x70] = 0x01;  // spi_en のみ
    imustream::Bmi270AccelOffset acc = {10, -20, 127};
    CHECK(imustream::bmi270_accel_offset_set(imu, acc, true));
    CHECK(t.regs[0x71] == 10);
    CHECK(t.regs[0x72] == static_cast<uint8_t>(-20));
    CHECK(t.regs[0x73] == 127);
    CHECK(t.regs[0x70] == 0x09);  // spi_en 保持 + acc_off_en
    imustream::Bmi270AccelOffset acc_out = {0, 0, 0};
    bool enable = false;
    CHECK(imustream::bmi270_accel_offset_get(imu, acc_out, enable));
    CHECK(acc_out.x == 10 && acc_out.y == -20 && acc_out.z == 127);
    CHECK(enable);
    CHECK(imustream::bmi270_accel_offset_set(imu, acc, false));
    CHECK(t.regs[0x70] == 0x01);

    t.regs[0x77] = 0x80;  // gyr_gain_en 保持確認
    imustream::Bmi270GyroOffset gyr = {511, -512, 100};
    CHECK(imustream::bmi270_gyro_offset_set(imu, gyr, true));
    CHECK(t.regs[0x74] == 0xFF);        // 511 下位
    CHECK(t.regs[0x75] == 0x00);        // -512 下位
    CHECK(t.regs[0x76] == 100);
    // gain_en + off_en + z上位0 + y上位2 + x上位1
    CHECK(t.regs[0x77] == (0x80 | 0x40 | (2 << 2) | 1));
    imustream::Bmi270GyroOffset gyr_out = {0, 0, 0};
    CHECK(imustream::bmi270_gyro_offset_get(imu, gyr_out, enable));
    CHECK(gyr_out.x == 511 && gyr_out.y == -512 &&
          gyr_out.z == 100);
    CHECK(enable);
    // 範囲外は輸送に触れず false、sticky にしない
    const int writes_before = t.write_count;
    imustream::Bmi270GyroOffset bad = {512, 0, 0};
    CHECK(!imustream::bmi270_gyro_offset_set(imu, bad, true));
    CHECK(t.write_count == writes_before);
    CHECK(imu.good());
}

// ---------- IOC ----------
static void test_ioc() {
    MockTransport t;
    MockImu imu(t);
    CHECK(imu.begin());
    t.page1[4] = 0xA5;  // GEN_SET_1 下位 (保持確認)
    t.page1[5] = 0xF0;  // GEN_SET_1 上位 (bit9 以外保持)
    t.regs[0x7C] = 0x03;  // APS 有効状態から
    t.clear_log();
    CHECK(imustream::bmi270_gyro_ioc_set(imu, true));
    CHECK(t.page1[4] == 0xA5);
    CHECK(t.page1[5] == 0xF2);  // gyr_self_off (bit9)
    CHECK((t.regs[0x77] & 0x40) != 0);  // gyr_off_en 連動
    CHECK(t.regs[0x7C] == 0x03);        // APS 復元
    CHECK(t.pwr_conf_at_feat_write == 0x02);  // 書込時は APS 無効
    CHECK(t.delay_total_ms >= 2);
    CHECK(imustream::bmi270_gyro_ioc_set(imu, false));
    CHECK(t.page1[5] == 0xF0);
    CHECK((t.regs[0x77] & 0x40) == 0);
}

// ---------- 加速度 FOC ----------
static void test_accel_foc() {
    MockTransport t;
    MockImu imu(t);
    CHECK(imu.begin());  // ±2g, ACC_CONF=0xA8
    t.regs[0x70] = 0x01;  // spi_en
    // 平均 (128,-64,16384+256): delta (128,-64,256)/64
    t.set_acc_sample(128, -64, 16384 + 256);
    imustream::Bmi270AccelOffset result = {0, 0, 0};
    CHECK(imustream::bmi270_accel_foc(imu, 2, false, result));
    CHECK(result.x == -2 && result.y == 1 && result.z == -4);
    CHECK(t.regs[0x71] == static_cast<uint8_t>(-2));
    CHECK(t.regs[0x70] == 0x09);  // 有効化 + spi_en 保持
    CHECK(t.regs[0x40] == 0xA8);  // ACC_CONF 復元
    CHECK((t.nv_conf_at_acc_read & 0x08) == 0);  // 測定中は無効

    // negative 軸 + 丸め: 平均 (-16384-128, 100, -100)
    MockTransport t2;
    MockImu imu2(t2);
    CHECK(imu2.begin());
    t2.set_acc_sample(-16384 - 128, 100, -100);
    CHECK(imustream::bmi270_accel_foc(imu2, 0, true, result));
    // x: delta -128 -> +2、y: 100/64=1.56->2 -> -2、z: -100/64 -> +2
    CHECK(result.x == 2 && result.y == -2 && result.z == 2);

    // ±16g レジスタ状態: 除数 8、平均 (16,0,2048+16)
    MockTransport t3;
    MockImu imu3(t3);
    CHECK(imu3.begin());
    t3.regs[0x41] = 0x03;  // ACC_RANGE ±16g (維持される)
    t3.set_acc_sample(16, 0, 2048 + 16);
    CHECK(imustream::bmi270_accel_foc(imu3, 2, false, result));
    CHECK(result.x == -2 && result.y == 0 && result.z == -2);
    CHECK(t3.regs[0x41] == 0x03);

    // 姿勢不正: z=10000 は +1g±2% 外。オフセット不変・設定復元
    MockTransport t4;
    MockImu imu4(t4);
    CHECK(imu4.begin());
    t4.regs[0x70] = 0x09;
    t4.regs[0x71] = 5;
    t4.set_acc_sample(0, 0, 10000);
    result.x = result.y = result.z = 9;
    CHECK(!imustream::bmi270_accel_foc(imu4, 2, false, result));
    CHECK(imu4.last_error() == Error::DeviceError);
    CHECK(t4.regs[0x71] == 5);
    CHECK(t4.regs[0x70] == 0x09);  // acc_off_en 元の状態へ
    CHECK(t4.regs[0x40] == 0xA8);
    CHECK(result.x == 9);  // 失敗時は result 不変
    imu4.clear();
    CHECK(imu4.begin());

    // 軸番号不正は輸送に触れない
    const int writes_before = t4.write_count;
    CHECK(!imustream::bmi270_accel_foc(imu4, 3, false, result));
    CHECK(t4.write_count == writes_before);
    CHECK(imu4.good());

    // オフセット書込で輸送失敗: 設定復元 + sticky
    MockTransport t5;
    MockImu imu5(t5);
    CHECK(imu5.begin());
    t5.regs[0x70] = 0x01;
    t5.set_acc_sample(0, 0, 16384);
    t5.fail_burst_once = true;
    t5.fail_burst_reg = 0x71;
    CHECK(!imustream::bmi270_accel_foc(imu5, 2, false, result));
    CHECK(imu5.last_error() == Error::Transport);
    CHECK(t5.regs[0x40] == 0xA8);
    CHECK(t5.regs[0x70] == 0x01);  // 有効化されず元のまま
}

// ---------- ジャイロ FOC ----------
static void test_gyro_foc() {
    MockTransport t;
    MockImu imu(t);
    CHECK(imu.begin());  // GYR_CONF=0xA9
    t.regs[0x77] = 0x80;  // gyr_gain_en 保持
    t.set_gyr_sample(100, -200, 600);
    t.clear_log();
    imustream::Bmi270GyroOffset result = {0, 0, 0};
    CHECK(imustream::bmi270_gyro_foc(imu, result));
    CHECK(result.x == -100 && result.y == 200 &&
          result.z == -512);  // 飽和
    CHECK(t.regs[0x74] == 0x9C);  // -100 = 0x39C 下位
    CHECK(t.regs[0x75] == 200);
    CHECK(t.regs[0x76] == 0x00);  // -512 下位
    // gain_en + off_en + z上位2 + y上位0 + x上位3 (-100=0x39C)
    CHECK(t.regs[0x77] == (0x80 | 0x40 | (2 << 4) | 3));
    CHECK(t.regs[0x42] == 0xA9);  // GYR_CONF 復元
    CHECK(t.regs[0x43] == 0x00);  // GYR_RANGE 復元 (元も0)
    CHECK(t.delay_total_ms >= 128 * 50);

    // 負側飽和: 平均 -600 -> オフセット 511 (512 にならない)
    MockTransport t2;
    MockImu imu2(t2);
    CHECK(imu2.begin());
    t2.set_gyr_sample(-600, 0, 0);
    CHECK(imustream::bmi270_gyro_foc(imu2, result));
    CHECK(result.x == 511 && result.y == 0 && result.z == 0);
}

// ---------- 加速度自己診断 ----------
static void test_accel_self_test() {
    MockTransport t;
    MockImu imu(t);
    CHECK(imu.begin());
    // sign=1: (20000,-19000,15000), sign=0: (-20000,19000,-10000)
    t.set_acc_samples2(20000, -19000, 15000, -20000, 19000, -10000);
    t.clear_log();
    imustream::Bmi270SelfTestResult result;
    CHECK(imustream::bmi270_accel_self_test(imu, result));
    CHECK(result.passed);
    CHECK(result.diff_x_mg == 19531);   // 40000*1000/2048
    CHECK(result.diff_y_mg == -18555);  // -38000*1000/2048
    CHECK(result.diff_z_mg == 12207);   // 25000*1000/2048
    CHECK(imu.good() && !imu.begun());  // 成功時は clear 済み
    CHECK(t.regs[0x41] == 0x03);  // ±16g のまま (復旧は呼び出し側)
    CHECK(t.regs[0x40] == 0xAC);
    CHECK(t.regs[0x6D] == 0x00);  // en=0
    CHECK(t.wrote(0x6D, 0x08));   // amp=1
    CHECK(t.wrote(0x6D, 0x0D));   // sign=1+en=1
    CHECK(t.wrote(0x6D, 0x09));   // sign=0+en=1
    CHECK(t.delay_total_ms >= 3 + 51 + 51);
    // clear→begin で復旧できる
    imu.clear();
    CHECK(imu.begin());
    CHECK(t.regs[0x40] == 0xA8);

    // 不合格: 差分小。true で返り passed=false
    MockTransport t2;
    MockImu imu2(t2);
    CHECK(imu2.begin());
    t2.set_acc_samples2(100, -100, 100, -100, 100, -100);
    CHECK(imustream::bmi270_accel_self_test(imu2, result));
    CHECK(!result.passed);
}

// ---------- ジャイロ自己診断 (max_burst_len=0) ----------
static void test_gyro_self_test_no_download() {
    MockTransport t;
    MockImu imu(t);
    CHECK(imu.begin());
    t.page1[2] = 0;       // max_burst_len=0
    t.page1[3] = 0x03;    // select=1, block=1 (select は落とす)
    t.regs[0x49] = 0xFF;  // FIFO_CONFIG_1
    t.regs[0x6E] = 0x0F;  // done + x/y/z ok
    t.page0[8] = 0xC0;    // g_trig_status=0 (他ビット保持確認用)
    t.regs[0x7C] = 0x03;  // APS 有効から
    t.clear_log();
    imustream::Bmi270GyroSelfTestResult result;
    CHECK(imustream::bmi270_gyro_self_test(imu, result));
    CHECK(result.passed);
    CHECK(result.axis_x_ok && result.axis_y_ok && result.axis_z_ok);
    CHECK(result.g_trig_status == 0);
    CHECK(t.cmd02_count == 1);
    CHECK(t.page1[3] == 0x02);         // select=0, block 保持
    CHECK(t.regs[0x49] == 0x1F);       // FIFO en クリア
    CHECK(t.regs[0x7D] == 0x0C);       // gyr_en=0, acc_en=1
    CHECK(t.regs[0x7C] == 0x02);       // APS 無効のまま
    CHECK(t.download_bytes == 0);
    CHECK(imu.good() && !imu.begun());  // 成功時は clear 済み
    CHECK(imu.begin());
    CHECK(t.regs[0x7D] == 0x0E);  // 復旧

    // 軸不合格: done + x/z ok, y ng -> true + passed=false
    MockTransport t2;
    MockImu imu2(t2);
    CHECK(imu2.begin());
    t2.regs[0x6E] = 0x0B;
    CHECK(imustream::bmi270_gyro_self_test(imu2, result));
    CHECK(!result.passed);
    CHECK(result.axis_x_ok && !result.axis_y_ok &&
          result.axis_z_ok);

    // g_trig_status=2: result を埋めて DeviceError
    MockTransport t3;
    MockImu imu3(t3);
    CHECK(imu3.begin());
    t3.regs[0x6E] = 0x0F;
    t3.page0[8] = static_cast<uint8_t>(2 << 3);
    CHECK(!imustream::bmi270_gyro_self_test(imu3, result));
    CHECK(imu3.last_error() == Error::DeviceError);
    CHECK(result.g_trig_status == 2);
    CHECK(!result.passed);
}

// ---------- ジャイロ自己診断 (ダウンロード経路) ----------
static void test_gyro_self_test_download() {
    MockTransport t;
    MockImu imu(t);
    CHECK(imu.begin());
    t.page1[2] = 8;  // max_burst_len=8 ワード
    t.regs[0x6E] = 0x0F;
    t.clear_log();
    imustream::Bmi270GyroSelfTestResult result;
#if defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
    // opt-out: blob が無くダウンロード経路で DeviceError
    CHECK(!imustream::bmi270_gyro_self_test(imu, result));
    CHECK(imu.last_error() == Error::DeviceError);
    CHECK(t.download_bytes == 0);
#else
    CHECK(imustream::bmi270_gyro_self_test(imu, result));
    CHECK(result.passed);
    CHECK(t.download_bytes == 2048);
    CHECK(t.init_data_bursts == 128);      // 16B チャンク
    CHECK(t.max_init_burst == 16);
    CHECK(t.cmd02_count == 1 + 128);       // 初回 + チャンク毎
    CHECK(t.first_init_addr == 0x0C00);    // 0x1800/2
    CHECK(t.last_init_addr == 0x0FF8);     // (0x1800+2032)/2
    CHECK(t.page1[2] == 8);                // chunk ワード数設定
    CHECK(memcmp(t.download,
                 imustream::detail::Bmi270BundledConfig<void>::data +
                     0x1800,
                 2048) == 0);
#endif

    // max_burst_len が輸送保証 (ChunkSize=32B) を超える場合は
    // チャンクを 16 ワードに抑える
    MockTransport t2;
    MockImu imu2(t2);
    CHECK(imu2.begin());
    t2.page1[2] = 255;
    t2.regs[0x6E] = 0x0F;
    t2.clear_log();
#if defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
    CHECK(!imustream::bmi270_gyro_self_test(imu2, result));
    CHECK(t2.download_bytes == 0);
#else
    CHECK(imustream::bmi270_gyro_self_test(imu2, result));
    CHECK(result.passed);
    CHECK(t2.download_bytes == 2048);
    CHECK(t2.max_init_burst == 32);
    CHECK(t2.init_data_bursts == 64);
    CHECK(t2.cmd02_count == 1 + 64);
    CHECK(t2.page1[2] == 16);
    CHECK(memcmp(t2.download,
                 imustream::detail::Bmi270BundledConfig<void>::data +
                     0x1800,
                 2048) == 0);
#endif
}

// ---------- ゲイン更新 ----------
static void test_gain_update() {
    MockTransport t;
    MockImu imu(t);
    CHECK(imu.begin());
    t.page1[7] = 0xF8;   // GYR_GAIN_UPD x 上位 (他ビット保持)
    t.page1[9] = 0xF8;   // y
    t.page1[11] = 0xF0;  // z
    t.clear_log();
    CHECK(imustream::bmi270_gyro_gain_update(imu, 1.001f, 0.75f,
                                             1.25f));
    // Q1.10: 1025 / 768 / 1280
    CHECK(t.page1[6] == 1 && t.page1[7] == (0xF8 | 4));
    CHECK(t.page1[8] == 0 && t.page1[9] == (0xF8 | 3));
    CHECK(t.page1[10] == 0 && t.page1[11] == (0xF0 | 5));
    // enable (bit11) は CMD 後にデバイスがクリア済み
    CHECK((t.page1[11] & 0x08) == 0);
    CHECK(t.cmd03_count == 1);
    CHECK((t.pwr_ctrl_at_cmd03 & 0x02) == 0);  // CMD 時ジャイロ無効
    CHECK(t.regs[0x7D] == 0x0E);               // 復元
    CHECK(t.delay_total_ms >= 45);              // 再起動待ち

    const int writes_before = t.write_count;
    CHECK(!imustream::bmi270_gyro_gain_update(imu, 1.3f, 1.0f,
                                              1.0f));
    CHECK(!imustream::bmi270_gyro_gain_update(imu, NAN, 1.0f,
                                              1.0f));
    CHECK(t.write_count == writes_before);
    CHECK(imu.good());
}

// ---------- NVM 保存 ----------
static void test_nvm_save() {
    MockTransport t;
    MockImu imu(t);
    CHECK(imu.begin());
    // トークン不一致は輸送に触れず拒否、sticky にしない
    const int writes_before = t.write_count;
    CHECK(!imustream::bmi270_nvm_save(
        imu, imustream::Bmi270NvmSaveConfirm(13)));
    CHECK(t.write_count == writes_before);
    CHECK(imu.good());

    t.page1[5] = 0x02;  // GEN_SET_1 他ビット (gyr_self_off) 保持
    t.regs[0x7C] = 0x03;  // APS 有効から
    t.clear_log();
    CHECK(imustream::bmi270_nvm_save(
        imu, imustream::Bmi270NvmSaveConfirm(14)));
    CHECK(t.page1[5] == 0x06);  // nvm_prog_prep (bit10) + 保持
    CHECK(t.regs[0x6A] == 0x02);
    CHECK(t.cmd_a0_count == 1);
    CHECK(t.regs[0x7C] == 0x02);  // APS 無効のまま (復元しない)
    // 手順順序: ページ書込 → NVM_CONF → CMD
    const int page_idx = t.log_index_of(0x30, 0, true);
    const int conf_idx = t.log_index_of(0x6A, 0x02, false);
    const int cmd_idx = t.log_index_of(0x7E, 0xA0, false);
    CHECK(page_idx >= 0 && conf_idx > page_idx &&
          cmd_idx > conf_idx);
    CHECK(t.delay_total_ms >= 40 + 20 * 3);  // 40ms + cmd_rdy 待ち
    CHECK(imu.good() && !imu.begun());  // 成功時は clear 済み
    CHECK(imu.begin());
}

// ---------- モック SPI バス ----------
struct SpiDevice {
    uint8_t regs[256];
    uint8_t page0[16];
    uint8_t page1[16];
    uint8_t feat_page;
    int init_bytes;
    SpiDevice() : feat_page(0), init_bytes(0) { reset(); }
    void reset() {
        memset(regs, 0, sizeof(regs));
        memset(page0, 0, sizeof(page0));
        memset(page1, 0, sizeof(page1));
        feat_page = 0;
        init_bytes = 0;
        regs[0x00] = 0x24;
    }
    uint8_t &reg_ref(uint8_t reg) {
        if (reg >= 0x30 && reg <= 0x3F) {
            const uint8_t index = static_cast<uint8_t>(reg - 0x30);
            return feat_page == 0 ? page0[index] : page1[index];
        }
        return regs[reg];
    }
};

static SpiDevice spi_dev;

struct MockDelay {
    static uint32_t total_ms;
    static void delay_ms(uint16_t ms) { total_ms += ms; }
};
uint32_t MockDelay::total_ms = 0;

struct MockSpi {
    struct Event {
        int type;  // 0=CS low, 1=CS high, 2=MOSI byte
        uint8_t byte;
    };
    static Event events[65536];
    static int event_count;
    static int byte_pos;
    static uint8_t addr;
    static uint8_t start_addr;
    static bool reading;

    static void reset() {
        event_count = 0;
        byte_pos = 0;
    }
    static void select(bool active) {
        if (event_count < 65536) {
            events[event_count].type = active ? 0 : 1;
            events[event_count].byte = 0;
            ++event_count;
        }
        if (active) byte_pos = 0;
    }
    static uint8_t transfer(uint8_t byte) {
        if (event_count < 65536) {
            events[event_count].type = 2;
            events[event_count].byte = byte;
            ++event_count;
        }
        if (byte_pos == 0) {
            addr = static_cast<uint8_t>(byte & 0x7F);
            start_addr = addr;
            reading = (byte & 0x80) != 0;
            ++byte_pos;
            return 0x00;
        }
        ++byte_pos;
        if (reading) {
            if (byte_pos == 2) return 0xA5;  // ダミーバイト
            const uint8_t value = spi_dev.reg_ref(addr);
            addr = static_cast<uint8_t>(addr + 1);
            return value;
        }
        if (start_addr == 0x5E) {
            ++spi_dev.init_bytes;  // INIT_DATA ストリーム
        } else {
            spi_dev.reg_ref(addr) = byte;
            if (addr == 0x2F) spi_dev.feat_page = byte;
            if (addr == 0x59 && byte == 0x01)
                spi_dev.regs[0x21] = 0x01;
            addr = static_cast<uint8_t>(addr + 1);
        }
        return 0x00;
    }
    // フレーム (CS low..high) の数と中身
    static int frame_count() {
        int count = 0;
        for (int i = 0; i < event_count; ++i)
            if (events[i].type == 0) ++count;
        return count;
    }
    static int frame_len(int frame) {
        int current = -1;
        int len = 0;
        for (int i = 0; i < event_count; ++i) {
            if (events[i].type == 0) {
                ++current;
                if (current == frame) len = 0;
            } else if (events[i].type == 2 && current == frame) {
                ++len;
            } else if (events[i].type == 1 && current == frame) {
                break;
            }
        }
        return len;
    }
    static uint8_t frame_byte(int frame, int index) {
        int current = -1;
        int pos = 0;
        for (int i = 0; i < event_count; ++i) {
            if (events[i].type == 0) {
                ++current;
                if (current == frame) pos = 0;
            } else if (events[i].type == 2 && current == frame) {
                if (pos == index) return events[i].byte;
                ++pos;
            } else if (events[i].type == 1 && current == frame) {
                break;
            }
        }
        return 0;
    }
};
MockSpi::Event MockSpi::events[65536];
int MockSpi::event_count = 0;
int MockSpi::byte_pos = 0;
uint8_t MockSpi::addr = 0;
uint8_t MockSpi::start_addr = 0;
bool MockSpi::reading = false;

typedef imustream::Bmi270SpiTransport<MockSpi, MockDelay>
    SpiTransport;

static void test_spi_frames() {
    spi_dev.reset();
    MockSpi::reset();
    MockDelay::total_ms = 0;
    SpiTransport transport;
    CHECK(transport.begin());
    // ダミー CHIP_ID 読みフレーム
    CHECK(MockSpi::frame_count() == 1);
    CHECK(MockSpi::frame_len(0) == 3);
    CHECK(MockSpi::frame_byte(0, 0) == 0x80);
    CHECK(MockDelay::total_ms >= 1);

    CHECK(transport.writeReg(0x40, 0xA8));
    CHECK(MockSpi::frame_len(1) == 2);
    CHECK(MockSpi::frame_byte(1, 0) == 0x40);
    CHECK(MockSpi::frame_byte(1, 1) == 0xA8);
    CHECK(spi_dev.regs[0x40] == 0xA8);

    const uint8_t data[6] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06};
    memcpy(&spi_dev.regs[0x0C], data, 6);
    uint8_t buf[6] = {0, 0, 0, 0, 0, 0};
    CHECK(transport.readRegs(0x0C, buf, 6));
    CHECK(memcmp(buf, data, 6) == 0);  // ダミー 0xA5 は破棄
    CHECK(MockSpi::frame_len(2) == 8);  // addr + dummy + 6
    CHECK(MockSpi::frame_byte(2, 0) == 0x8C);
    CHECK(MockSpi::frame_byte(2, 1) == 0x00);

    const uint8_t addr_buf[2] = {0x0F, 0xF0};
    CHECK(transport.writeRegs(0x5B, addr_buf, 2));
    CHECK(MockSpi::frame_len(3) == 3);
    CHECK(spi_dev.regs[0x5B] == 0x0F && spi_dev.regs[0x5C] == 0xF0);
    CHECK(transport.writeRegsProgmem(0x5B, addr_buf, 2));
    CHECK(MockSpi::frame_len(4) == 3);

    // ソフトリセット後はダミー読みで SPI 再選択される
    const uint32_t delay_before = MockDelay::total_ms;
    CHECK(transport.writeReg(0x7E, 0xB6));
    CHECK(MockSpi::frame_count() == 7);
    CHECK(MockSpi::frame_byte(5, 0) == 0x7E);
    CHECK(MockSpi::frame_byte(5, 1) == 0xB6);
    CHECK(MockSpi::frame_len(6) == 3);
    CHECK(MockSpi::frame_byte(6, 0) == 0x80);  // ダミー読み
    CHECK(MockDelay::total_ms - delay_before >= 3);
    // 再選択後の読みは通常フレーム (追加ダミーなし)
    uint8_t id = 0;
    CHECK(transport.readRegs(0x00, &id, 1));
    CHECK(id == 0x24);
    CHECK(MockSpi::frame_count() == 8);
}

static void test_spi_auto_select_and_imu() {
    // begin() 省略時は初回アクセスで自動ダミー読み
    spi_dev.reset();
    MockSpi::reset();
    SpiTransport transport;
    CHECK(transport.writeReg(0x40, 0xA8));
    CHECK(MockSpi::frame_count() == 2);
    CHECK(MockSpi::frame_byte(0, 0) == 0x80);
    CHECK(MockSpi::frame_byte(1, 0) == 0x40);

    // Imu<Bmi270SpiTransport, Bmi270> で begin→read
    spi_dev.reset();
    MockSpi::reset();
    MockDelay::total_ms = 0;
#if defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
    spi_dev.regs[0x21] = 0x01;  // 転送済み状態から
#endif
    // accel x=16384, gyro z=-164, temp=512
    spi_dev.regs[0x0C] = 0x00;
    spi_dev.regs[0x0D] = 0x40;
    spi_dev.regs[0x16] = 0x5C;
    spi_dev.regs[0x17] = 0xFF;
    spi_dev.regs[0x22] = 0x00;
    spi_dev.regs[0x23] = 0x02;
    SpiTransport transport2;
    imustream::Imu<SpiTransport, Backend> imu(transport2);
    CHECK(imu.begin());
#if !defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
    CHECK(spi_dev.init_bytes == 8192);  // config 転送が SPI 経由
#endif
    imustream::RawSample raw = imustream::RawSample();
    CHECK(imu.read(raw));
    CHECK(raw.accel_x == 16384);
    CHECK(raw.gyro_z == -164);
    CHECK(raw.temp == 512);
}

int main() {
    test_offsets();
    test_ioc();
    test_accel_foc();
    test_gyro_foc();
    test_accel_self_test();
    test_gyro_self_test_no_download();
    test_gyro_self_test_download();
    test_gain_update();
    test_nvm_save();
    test_spi_frames();
    test_spi_auto_select_and_imu();
    printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
