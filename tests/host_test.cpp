// IMUstream ホストテスト (検証層1: モック輸送)
// ビルド: g++ -std=c++11 -Wall -Wextra -Werror -I../src host_test.cpp
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "IMUstream.h"
#include "IMUstreamBmi270.h"
#include "IMUstreamBno055.h"
#include "IMUstreamMpu6xxx.h"
#include "IMUstreamMpu9xxx.h"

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

#define CHECK_NEAR(actual, expected, eps)                               \
    do {                                                                \
        ++checks;                                                       \
        const double a_ = (actual), e_ = (expected);                    \
        if (fabs(a_ - e_) > (eps)) {                                    \
            ++failures;                                                 \
            printf("FAIL %s:%d: %s = %f, expected %f\n",                \
                   __FILE__, __LINE__, #actual, a_, e_);                \
        }                                                               \
    } while (0)

// モック輸送: レジスタファイル + 書き込み記録 + 失敗注入 +
// バースト書き込み記録 + delay 記録
struct MockTransport {
    uint8_t regs[256];
    struct Write { uint8_t reg; uint8_t value; };
    Write writes[512];
    int write_count;
    int read_count;
    int burst_write_count;
    uint16_t burst_bytes_total;
    uint8_t burst_last_reg;
    uint16_t burst_last_len;
    bool burst_last_progmem;
    uint8_t burst_data[8192];
    int delay_count;
    uint32_t delay_total_ms;
    bool fail_writes;
    bool fail_reads;
    int fail_write_at;  // この回数目の writeReg だけ失敗 (-1 無効)
    // ページ付きデバイス (BNO055) 用: page1 のレジスタファイル。
    // PAGE_ID (0x07) 書き込みで切り替える場合に page_aware=true。
    bool page_aware;
    uint8_t page;
    uint8_t page1_regs[256];
    bool bmi_auto_init;  // INIT_CTRL=1 で INTERNAL_STATUS=1 にする
    uint16_t init_addr_log[512];
    int init_addr_count;

    MockTransport()
        : write_count(0), read_count(0), burst_write_count(0),
          burst_bytes_total(0), burst_last_reg(0), burst_last_len(0),
          burst_last_progmem(false), delay_count(0), delay_total_ms(0),
          fail_writes(false), fail_reads(false), fail_write_at(-1),
          page_aware(false), page(0), bmi_auto_init(true),
          init_addr_count(0) {
        memset(regs, 0, sizeof(regs));
        memset(page1_regs, 0, sizeof(page1_regs));
        memset(burst_data, 0, sizeof(burst_data));
    }

    uint8_t *file() { return (page_aware && page == 1) ? page1_regs
                                                        : regs; }

    bool writeReg(uint8_t reg, uint8_t value) {
        const int index = write_count++;
        if (index < 512) {
            writes[index].reg = reg;
            writes[index].value = value;
        }
        if (fail_writes || index == fail_write_at) return false;
        if (page_aware && reg == 0x07) page = value;
        file()[reg] = value;
        if (bmi_auto_init && reg == 0x59 && value == 0x01)
            regs[0x21] = 0x01;
        return true;
    }
    bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
        ++read_count;
        if (fail_reads) return false;
        for (uint8_t i = 0; i < len; ++i)
            buf[i] = file()[static_cast<uint8_t>(reg + i)];
        return true;
    }
    bool writeRegs(uint8_t reg, const uint8_t *buf, uint16_t len) {
        return burst(reg, buf, len, false);
    }
    bool writeRegsProgmem(uint8_t reg, const uint8_t *buf,
                          uint16_t len) {
        return burst(reg, buf, len, true);
    }
    bool burst(uint8_t reg, const uint8_t *buf, uint16_t len,
               bool progmem) {
        ++burst_write_count;
        burst_last_reg = reg;
        burst_last_len = len;
        burst_last_progmem = progmem;
        if (fail_writes) return false;
        if (reg == 0x5E) {  // BMI270 INIT_DATA: 中身を蓄積
            if (burst_bytes_total + len <= 8192)
                memcpy(burst_data + burst_bytes_total, buf, len);
            burst_bytes_total =
                static_cast<uint16_t>(burst_bytes_total + len);
        } else {
            for (uint16_t i = 0; i < len; ++i)
                file()[static_cast<uint8_t>(reg + i)] = buf[i];
            if (reg == 0x5B && init_addr_count < 512) {
                init_addr_log[init_addr_count++] =
                    static_cast<uint16_t>(buf[0] |
                                          (buf[1] << 4));
            }
            // INIT_ADDR 書き込みも記録として残す
            if (write_count < 512) {
                writes[write_count].reg = reg;
                writes[write_count].value = buf[0];
            }
            ++write_count;
        }
        return true;
    }
    void delayMs(uint16_t ms) {
        ++delay_count;
        delay_total_ms += ms;
    }
    bool wrote(uint8_t reg, uint8_t value) const {
        for (int i = 0; i < write_count && i < 512; ++i)
            if (writes[i].reg == reg && writes[i].value == value)
                return true;
        return false;
    }
};

using imustream::Error;
using imustream::RawSample;

// ---------- MPU6xxx ----------
static void test_mpu6050() {
    MockTransport t;
    t.regs[0x75] = 0x68;
    imustream::Imu<MockTransport, imustream::Mpu6050<2, 250> > imu(t);
    RawSample raw;
    CHECK(!imu.read(raw));  // begin 前
    CHECK(imu.last_error() == Error::NotBegun);
    CHECK(imu.fail());
    imu.clear();
    CHECK(imu.good());
    CHECK(imu.begin());
    CHECK(t.wrote(0x6B, 0x01));       // SLEEP 解除 + CLKSEL=1
    CHECK(t.wrote(0x6C, 0x00));       // PWR_MGMT_2 正規化
    CHECK(t.wrote(0x1A, 0x00));       // CONFIG 正規化
    CHECK(t.wrote(0x19, 0x00));       // SMPLRT_DIV 正規化
    CHECK(t.delay_total_ms >= 100);   // 起動待ち
    CHECK(t.wrote(0x1B, 0x00));       // FS_SEL=0
    CHECK(t.wrote(0x1C, 0x00));       // AFS_SEL=0
    // サンプル: accel (16384, -16384, 0), temp 0, gyro (131, -262, 32767)
    const uint8_t sample[14] = {0x40, 0x00, 0xC0, 0x00, 0x00, 0x00,
                                0x00, 0x00, 0x00, 0x83, 0xFE, 0xFA,
                                0x7F, 0xFF};
    memcpy(&t.regs[0x3B], sample, 14);
    CHECK(imu.read(raw));
    CHECK(raw.accel_x == 16384 && raw.accel_y == -16384);
    CHECK(raw.gyro_x == 131 && raw.gyro_y == -262);
    CHECK(raw.gyro_z == 32767);
    imustream::PhysicalSample phys;
    imustream::Imu<MockTransport, imustream::Mpu6050<2, 250> >::
        to_physical(raw, phys);
    CHECK_NEAR(phys.accel_x_g, 1.0, 1e-6);
    CHECK_NEAR(phys.gyro_x_dps, 1.0, 0.01);
    CHECK_NEAR(phys.temp_c, 36.53, 1e-4);
    // 輸送エラー → sticky、輸送に触れない
    t.fail_reads = true;
    const int reads_before = t.read_count;
    CHECK(!imu.read(raw));
    CHECK(imu.last_error() == Error::Transport);
    CHECK(!imu.read(raw));
    CHECK(t.read_count == reads_before + 1);  // 2回目は触れない
    imu.clear();
    t.fail_reads = false;
    // clear() 後は begin() なしで読めない (回復手順の強制)
    CHECK(!imu.read(raw));
    CHECK(imu.last_error() == Error::NotBegun);
    imu.clear();
    CHECK(imu.begin());  // clear 後再試行
    CHECK(imu.last_error() == Error::None);  // 成功でエラー消去
    // 失敗時に出力引数を変えない
    raw.accel_x = 12345;
    t.fail_reads = true;
    CHECK(!imu.read(raw));
    CHECK(raw.accel_x == 12345);
    imu.clear();
    t.fail_reads = false;
    CHECK(imu.begin());
    CHECK(imu.read(raw));
}

static void test_mpu6_identity_and_ranges() {
    // ID 不一致では設定を書かない
    MockTransport t;
    t.regs[0x75] = 0x70;  // 6500 なのに 6050 として開く
    imustream::Imu<MockTransport, imustream::Mpu6050<> > imu(t);
    CHECK(!imu.begin());
    CHECK(imu.last_error() == Error::IdentityMismatch);
    CHECK(t.write_count == 0);
    // 6500 / 6886 の ID と温度式、レンジ設定ビット
    MockTransport t2;
    t2.regs[0x75] = 0x70;
    typedef imustream::Mpu6xxx<imustream::Mpu6Chip::Mpu6500, 16, 2000>
        B6500;
    imustream::Imu<MockTransport, B6500> imu2(t2);
    CHECK(imu2.begin());
    CHECK(t2.wrote(0x1B, 0x18));  // FS_SEL=3 << 3
    CHECK(t2.wrote(0x1C, 0x18));  // AFS_SEL=3 << 3
    CHECK(B6500::accel_lsb_per_g == 2048);
    CHECK_NEAR(B6500::temperature_c(0), 21.0, 1e-6);
    MockTransport t3;
    t3.regs[0x75] = 0x19;
    typedef imustream::Mpu6xxx<imustream::Mpu6Chip::Mpu6886> B6886;
    imustream::Imu<MockTransport, B6886> imu3(t3);
    CHECK(imu3.begin());
    CHECK(t3.wrote(0x1A, 0x00));  // CONFIG bit7=0
    CHECK(t3.wrote(0x69, 0x02));  // ACCEL_INTEL_CTRL bit1=1
    CHECK_NEAR(B6886::temperature_c(0), 25.0, 1e-6);
}

// ---------- MPU9xxx ----------
static void test_mpu9250_mag() {
    MockTransport main_t, mag_t;
    main_t.regs[0x75] = 0x71;
    mag_t.regs[0x00] = 0x48;        // WIA
    mag_t.regs[0x10] = 128 + 16;    // ASAX
    mag_t.regs[0x11] = 128;         // ASAY
    mag_t.regs[0x12] = 128 - 32;    // ASAZ
    typedef imustream::Mpu9xxxTransport<MockTransport, MockTransport>
        Transport;
    typedef imustream::Mpu9xxx<imustream::Mpu9Chip::Mpu9250, 2, 250,
                               100>
        Backend;
    Transport transport(main_t, mag_t);
    imustream::Imu<Transport, Backend> imu(transport);
    CHECK(imu.begin());
    CHECK(main_t.wrote(0x6A, 0x00));  // I2C_MST_EN=0
    CHECK(main_t.wrote(0x37, 0x02));  // BYPASS_EN=1
    CHECK(mag_t.wrote(0x0A, 0x0F));   // ヒューズROM
    CHECK(mag_t.wrote(0x0A, 0x16));   // 16bit 連続100Hz
    // 磁気データ: ST1 DRDY=1, x=1000, y=-1000, z=500 (LE), ST2=0
    mag_t.regs[0x02] = 0x01;
    mag_t.regs[0x03] = 0xE8; mag_t.regs[0x04] = 0x03;
    mag_t.regs[0x05] = 0x18; mag_t.regs[0x06] = 0xFC;
    mag_t.regs[0x07] = 0xF4; mag_t.regs[0x08] = 0x01;
    mag_t.regs[0x09] = 0x00;
    imustream::MagSample mag;
    CHECK(imu.readExtension(mag));
    // ASA 補正: x=1000*(256+16)/256=1063(丸め), y=-1000, z=500*224/256=438
    CHECK(mag.x == 1063);
    CHECK(!mag.data_skipped);
    CHECK(mag.y == -1000);
    CHECK(mag.z == 438);
    imustream::MagPhysicalSample mphys;
    Backend::mag_to_physical(mag, mphys);
    CHECK_NEAR(mphys.y_ut, -150.0, 1e-4);
    // DOR が立てば data_skipped に残る
    mag_t.regs[0x02] = 0x03;
    CHECK(imu.readExtension(mag));
    CHECK(mag.data_skipped);
    // DRDY なし → NotReady (sticky にならない、データに触れない)
    mag_t.regs[0x02] = 0x00;
    CHECK(!imu.readExtension(mag));
    CHECK(imu.last_error() == Error::NotReady);
    CHECK(imu.good());
    // HOFL → Overflow (sticky にならない)
    mag_t.regs[0x02] = 0x01;
    mag_t.regs[0x09] = 0x08;
    CHECK(!imu.readExtension(mag));
    CHECK(imu.last_error() == Error::Overflow);
    CHECK(imu.good());
    // 6軸読みも通る
    RawSample raw;
    CHECK(imu.read(raw));
}

static void test_mpu9150_mag_and_identity() {
    MockTransport main_t, mag_t;
    main_t.regs[0x75] = 0x68;
    mag_t.regs[0x00] = 0x48;
    mag_t.regs[0x10] = mag_t.regs[0x11] = mag_t.regs[0x12] = 128;
    typedef imustream::Mpu9xxxTransport<MockTransport, MockTransport>
        Transport;
    typedef imustream::Mpu9xxx<imustream::Mpu9Chip::Mpu9150> Backend;
    Transport transport(main_t, mag_t);
    imustream::Imu<Transport, Backend> imu(transport);
    CHECK(imu.begin());
    CHECK(!mag_t.wrote(0x0A, 0x16));  // 連続モードは設定しない
    mag_t.regs[0x02] = 0x01;
    mag_t.regs[0x03] = 0x64;  // x=100
    imustream::MagSample mag;
    CHECK(imu.readExtension(mag));
    CHECK(mag_t.wrote(0x0A, 0x01));  // 単発測定起動
    CHECK(mag.x == 100);
    CHECK_NEAR(Backend::mag_ut_per_lsb(), 0.3, 1e-6);
    // 本体 ID 不一致では何も書かない
    MockTransport m2, g2;
    m2.regs[0x75] = 0x71;
    Transport tr2(m2, g2);
    imustream::Imu<Transport, Backend> imu2(tr2);
    CHECK(!imu2.begin());
    CHECK(imu2.last_error() == Error::IdentityMismatch);
    CHECK(m2.write_count == 0 && g2.write_count == 0);
    // 磁気 WIA 不一致
    MockTransport m3, g3;
    m3.regs[0x75] = 0x68;
    g3.regs[0x00] = 0x00;
    Transport tr3(m3, g3);
    imustream::Imu<Transport, Backend> imu3(tr3);
    CHECK(!imu3.begin());
    CHECK(imu3.last_error() == Error::IdentityMismatch);
}

// ---------- BMI270 ----------
static uint8_t fake_config[8192];

static void test_bmi270() {
    for (int i = 0; i < 8192; ++i)
        fake_config[i] = static_cast<uint8_t>(i & 0xFF);
    MockTransport t;
    t.regs[0x00] = 0x24;
    // INTERNAL_STATUS は未初期化 (0)。INIT_CTRL=1 でモックが立てる
    typedef imustream::Bmi270<2, 2000, 100, 200, 32> Backend;
    imustream::Imu<MockTransport, Backend> imu(t);
#if defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
    // opt-out: config 未転送の begin は DeviceError で何も書かない
    CHECK(!Backend::has_bundled_config);
    CHECK(!imu.begin());
    CHECK(imu.last_error() == Error::DeviceError);
    CHECK(t.write_count == 0);
    imu.clear();
    CHECK(imu.beginWithConfig(fake_config, 8192, true));
#else
    // 既定: 無設定 begin() で同梱 blob が自動転送される
    CHECK(Backend::has_bundled_config);
    CHECK(imu.begin());
#endif
    CHECK(t.wrote(0x7C, 0x00));  // adv_power_save 無効
    CHECK(t.wrote(0x59, 0x00));  // INIT_CTRL 準備
    CHECK(t.wrote(0x59, 0x01));  // INIT_CTRL 完了
    CHECK(t.burst_bytes_total == 8192);
#if defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
    CHECK(memcmp(t.burst_data, fake_config, 8192) == 0);
#else
    CHECK(memcmp(t.burst_data,
                 imustream::detail::Bmi270BundledConfig<void>::data, 8192) == 0);
    // ChunkSize=32 なので INIT_ADDR + INIT_DATA が 256 回ずつ
    CHECK(t.burst_write_count == 512);
#endif
    CHECK(t.burst_last_progmem);
    CHECK(t.delay_total_ms >= 67);  // 2ms + 20ms + ジャイロ起動45ms
    // INIT_ADDR は word addressing で 0,16,32,... と進む
    CHECK(t.init_addr_count == 256);
    CHECK(t.init_addr_log[0] == 0);
    CHECK(t.init_addr_log[1] == 16);
    CHECK(t.init_addr_log[255] == 4080);
    CHECK(t.wrote(0x41, 0x00));     // ACC_RANGE 2g
    CHECK(t.wrote(0x43, 0x00));     // GYR_RANGE 2000dps
    CHECK(t.wrote(0x40, 0xA8));     // ACC_CONF 100Hz
    CHECK(t.wrote(0x42, 0xA9));     // GYR_CONF 200Hz
    CHECK(t.wrote(0x7D, 0x0E));     // PWR_CTRL temp+acc+gyr
    // サンプル解析 (LE): accel x=16384, gyro z=-164, temp=512
    t.regs[0x0C] = 0x00; t.regs[0x0D] = 0x40;
    t.regs[0x16] = 0x5C; t.regs[0x17] = 0xFF;  // gyro z = -164
    t.regs[0x22] = 0x00; t.regs[0x23] = 0x02;  // temp raw 512
    RawSample raw;
    CHECK(imu.read(raw));
    CHECK(raw.accel_x == 16384);
    CHECK(raw.gyro_z == -164);
    CHECK(raw.temp == 512);
    CHECK_NEAR(Backend::temperature_c(raw.temp), 24.0, 1e-6);
    CHECK(isnan(Backend::temperature_c(-32768)));  // 無効値は NaN
    CHECK(Backend::temperature_valid(raw.temp));
    CHECK(!Backend::temperature_valid(-32768));
    // 転送済みセッションでは begin() で設定再適用でき、再転送しない
    const int burst_before = t.burst_write_count;
    const uint16_t bytes_before = t.burst_bytes_total;
    CHECK(imu.begin());
    CHECK(t.burst_write_count == burst_before);
    CHECK(t.burst_bytes_total == bytes_before);
    // センサーだけ電源断 (INTERNAL_STATUS が戻る) → 再転送する
    t.regs[0x21] = 0x00;
    t.burst_bytes_total = 0;
#if defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
    CHECK(imu.beginWithConfig(fake_config, 8192, true));
#else
    CHECK(imu.begin());
#endif
    CHECK(t.burst_bytes_total == 8192);
    // MCU だけ再起動 (デバイスは初期化済み) → 再転送しない
    {
        MockTransport t6;
        t6.regs[0x00] = 0x24;
        t6.regs[0x21] = 0x01;
        imustream::Imu<MockTransport, Backend> imu6(t6);
        CHECK(imu6.begin());
        CHECK(t6.burst_bytes_total == 0);
    }
#if !defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
    // 同梱時でも自前 blob を beginWithConfig で渡せる
    MockTransport t5;
    t5.regs[0x00] = 0x24;
    imustream::Imu<MockTransport, Backend> imu5(t5);
    CHECK(imu5.beginWithConfig(fake_config, 8192, false));
    CHECK(memcmp(t5.burst_data, fake_config, 8192) == 0);
    CHECK(!t5.burst_last_progmem);
#endif
}

static void test_bmi270_failures() {
    // ID 不一致では何も書かない
    MockTransport t;
    t.regs[0x00] = 0x00;
    typedef imustream::Bmi270<> Backend;
    imustream::Imu<MockTransport, Backend> imu(t);
#if defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
    CHECK(!imu.beginWithConfig(fake_config, 8192, false));
#else
    CHECK(!imu.begin());  // 同梱でも ID 不一致では転送しない
#endif
    CHECK(imu.last_error() == Error::IdentityMismatch);
    CHECK(t.write_count == 0 && t.burst_write_count == 0);
    // INTERNAL_STATUS 異常 → DeviceError、設定は適用しない
    MockTransport t2;
    t2.regs[0x00] = 0x24;
    t2.regs[0x21] = 0x02;  // init_err
    t2.bmi_auto_init = false;
    imustream::Imu<MockTransport, Backend> imu2(t2);
#if defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
    CHECK(!imu2.beginWithConfig(fake_config, 8192, false));
#else
    CHECK(!imu2.begin());
    // ソフトリセットして1回再試行するので転送は2回分
    CHECK(t2.burst_bytes_total == 16384);
    CHECK(t2.wrote(0x7E, 0xB6));  // CMD ソフトリセット
#endif
    CHECK(imu2.last_error() == Error::DeviceError);
    CHECK(!t2.wrote(0x7D, 0x0E));
    // 不正 len は何も書かない
    MockTransport t3;
    t3.regs[0x00] = 0x24;
    imustream::Imu<MockTransport, Backend> imu3(t3);
    CHECK(!imu3.beginWithConfig(fake_config, 8191, false));
    CHECK(t3.write_count == 0);
    imu3.clear();
    CHECK(!imu3.beginWithConfig(fake_config, 4096, false));
    CHECK(t3.write_count == 0);  // 部分転送も拒否
    // 転送中の輸送エラー
    MockTransport t4;
    t4.regs[0x00] = 0x24;
    t4.fail_writes = true;
    imustream::Imu<MockTransport, Backend> imu4(t4);
    CHECK(!imu4.beginWithConfig(fake_config, 8192, false));
    CHECK(imu4.last_error() == Error::Transport);
}


static void test_bmi270_v02() {
    // CAS 補正: factor_zx=32、gyro_x 生値1000、gyro_z=512
    // -> 1000 - 32*512/512 = 968
    MockTransport t;
    t.regs[0x00] = 0x24;
    t.regs[0x21] = 0x01;  // 初期化済み
    t.regs[0x3C] = 32;    // GYR_CAS factor_zx
    typedef imustream::Bmi270<> Backend;
    imustream::Imu<MockTransport, Backend> imu(t);
    CHECK(imu.begin());
    CHECK(imu.backend_state().cas_valid);
    CHECK(imu.backend_state().cas_factor == 32);
    CHECK(imu.backend_state().settings_applied);
    t.regs[0x03] = 0xC0;  // STATUS drdy acc+gyr
    t.regs[0x12] = 0xE8; t.regs[0x13] = 0x03;  // gyro x = 1000
    t.regs[0x16] = 0x00; t.regs[0x17] = 0x02;  // gyro z = 512
    t.regs[0x18] = 0x00; t.regs[0x19] = 0x64; t.regs[0x1A] = 0x00;
    RawSample raw;
    CHECK(imu.read(raw));
    CHECK(raw.gyro_x == 968);
    CHECK(raw.gyro_z == 512);
    // 拡張サンプル: センサータイム 0x6400 = 25600 tick = 1秒
    imustream::Bmi270Sample sample;
    CHECK(imu.readExtension(sample));
    CHECK(sample.sensor_time == 25600);
    CHECK(Backend::sensor_time_us(sample.sensor_time) == 1000000);
    CHECK(sample.status == 0xC0);
    CHECK(sample.raw.gyro_x == 968);
    // ステータス一式
    t.regs[0x02] = 0x41;  // ERR_REG fatal+fifo
    t.regs[0x1B] = 0x05;  // EVENT por + error_code=1
    t.regs[0x4A] = 0x09;  // SATURATION acc_x + gyr_x
    imustream::Bmi270Status status;
    CHECK(imu.readExtension(status));
    CHECK(status.drdy_acc() && status.drdy_gyr());
    CHECK(status.fatal_err() && status.fifo_err());
    CHECK(status.por_detected());
    CHECK(status.config_error_code() == 1);
    CHECK(status.init_ok());
    CHECK(status.saturated_acc() && status.saturated_gyr());
    // 電源モード: suspend -> normal で設定再適用
    CHECK(imustream::bmi270_set_power(
        imu, imustream::Bmi270PowerMode::Suspend));
    CHECK(t.regs[0x7D] == 0x00);
    CHECK(!imu.backend_state().settings_applied);
    // suspend 中の読みはリセット値/保持値を正常扱いせず NotReady
    CHECK(!imu.read(raw));
    CHECK(imu.good());
    CHECK(imu.last_error() == Error::NotReady);
    // filter_perf=1 では LowPower を引数不正として非 sticky 拒否
    CHECK(!imustream::bmi270_set_power(
        imu, imustream::Bmi270PowerMode::LowPower));
    CHECK(imu.good());
    CHECK(imu.last_error() == Error::NotReady);
    CHECK(!imustream::bmi270_set_power(
        imu, static_cast<imustream::Bmi270PowerMode>(99)));
    CHECK(imu.good());
    CHECK(imustream::bmi270_set_power(
        imu, imustream::Bmi270PowerMode::Normal));
    CHECK(t.regs[0x7D] == 0x0E);
    CHECK(imu.read(raw));
    // fast power-up
    CHECK(imustream::bmi270_set_fast_power_up(imu, true));
    CHECK((t.regs[0x7C] & 0x04) != 0);
    CHECK(imu.backend_state().fast_power_up);
    // soft reset 成功時は clear まで行い、begin() で再初期化できる
    t.regs[0x21] = 0x01;  // mock は転送済み状態を維持する
    CHECK(imustream::bmi270_soft_reset(imu));
    CHECK(imu.good());
    CHECK(!imu.begun());
    CHECK(imu.begin());

    // フィルタ設定のコンパイル時選択
    MockTransport t2;
    t2.regs[0x00] = 0x24;
    t2.regs[0x21] = 0x01;
    typedef imustream::Bmi270<4, 500, 50, 100, 32,
                              false, 3, false, true, 1> UlpBackend;
    imustream::Imu<MockTransport, UlpBackend> imu2(t2);
    CHECK(imu2.begin());
    CHECK(t2.wrote(0x40, 0x37));  // acc ulp, avg8, 50Hz
    CHECK(t2.wrote(0x42, 0x58));  // gyr ulp, noise hp, OSR2, 100Hz
    CHECK(imustream::bmi270_set_power(
        imu2, imustream::Bmi270PowerMode::LowPower));
    CHECK((t2.regs[0x7C] & 0x01) != 0);  // APS 有効
    CHECK(imu2.backend_state().settings_applied);

    // beginWithConfig: 別 blob の後出しは拒否、同一ポインタは可
    MockTransport t3;
    t3.regs[0x00] = 0x24;
    imustream::Imu<MockTransport, Backend> imu3(t3);
    CHECK(imu3.beginWithConfig(fake_config, 8192, false));
    static uint8_t other_config[8192];
    CHECK(!imu3.beginWithConfig(other_config, 8192, false));
    CHECK(imu3.last_error() == Error::DeviceError);
    imu3.clear();
    CHECK(imu3.beginWithConfig(fake_config, 8192, false));

    // 診断取得: init_err で diag が残る
    MockTransport t4;
    t4.regs[0x00] = 0x24;
    t4.regs[0x21] = 0x02;
    t4.regs[0x02] = 0x01;
    t4.bmi_auto_init = false;
    imustream::Imu<MockTransport, Backend> imu4(t4);
    CHECK(!imu4.beginWithConfig(fake_config, 8192, false));
    CHECK(imu4.backend_state().diag_valid);
    CHECK((imu4.backend_state().diag_internal_status & 0x0F) == 2);
    CHECK((imu4.backend_state().diag_err_reg & 0x01) != 0);
}

// ---------- BNO055 ----------
static void test_bno055() {
    MockTransport t;
    t.page_aware = true;
    t.regs[0x00] = 0xA0;
    t.regs[0x01] = 0xFB; t.regs[0x02] = 0x32; t.regs[0x03] = 0x0F;
    t.page1_regs[0x08] = 0xE0;  // 前回設定残留 (正規化される)
    t.page1_regs[0x0A] = 0x00;
    typedef imustream::Bno055<imustream::Bno055Mode::Ndof, 4, 2000>
        Backend;
    imustream::Imu<MockTransport, Backend> imu(t);
    CHECK(imu.begin());
    CHECK(t.wrote(0x3D, 0x00));  // CONFIG
    CHECK(t.wrote(0x3B, 0x01));  // UNIT_SEL mg/dps/deg/C
    CHECK(t.wrote(0x3E, 0x00));  // PWR_MODE Normal
    CHECK(t.page == 0);         // ページ0へ戻っている
    CHECK(t.page1_regs[0x08] == 0x0D);  // Normal/62.5Hz/4g へ正規化
    CHECK(t.page1_regs[0x0A] == 0x38);  // 32Hz/2000dps へ正規化
    CHECK(t.regs[0x3D] == 0x0C);        // NDOF
    CHECK(t.delay_total_ms == 20 + 1 + 8);  // モード遷移待ち+余裕
    // 生値: accel x=1000mg, gyro y=160 (10dps), temp=-5
    t.regs[0x08] = 0xE8; t.regs[0x09] = 0x03;
    t.regs[0x16] = 0xA0; t.regs[0x17] = 0x00;
    t.regs[0x34] = 0xFB;
    RawSample raw;
    CHECK(imu.read(raw));
    CHECK(raw.accel_x == 1000);
    CHECK(raw.gyro_y == 160);
    CHECK(raw.temp == -5);
    imustream::PhysicalSample phys;
    imustream::Imu<MockTransport, Backend>::to_physical(raw, phys);
    CHECK_NEAR(phys.accel_x_g, 1.0, 1e-6);
    CHECK_NEAR(phys.gyro_y_dps, 10.0, 1e-4);
    CHECK_NEAR(phys.temp_c, -5.0, 1e-6);
    // フュージョン: heading=90deg(1440), quat_w=16384,
    // linear x=500mg, gravity z=1000mg, calib=0xFF
    t.regs[0x1A] = 0xA0; t.regs[0x1B] = 0x05;
    t.regs[0x20] = 0x00; t.regs[0x21] = 0x40;
    t.regs[0x28] = 0xF4; t.regs[0x29] = 0x01;
    t.regs[0x32] = 0xE8; t.regs[0x33] = 0x03;
    t.regs[0x35] = 0xFF;
    imustream::Bno055FusionSample fusion;
    CHECK(imu.readExtension(fusion));
    CHECK(fusion.euler_heading == 1440);
    CHECK(fusion.quat_w == 16384);
    CHECK(fusion.calib_stat == 0xFF);
    imustream::Bno055FusionPhysical fphys;
    Backend::fusion_to_physical(fusion, fphys);
    CHECK_NEAR(fphys.heading_deg, 90.0, 1e-6);
    CHECK_NEAR(fphys.quat_w, 1.0, 1e-6);
    CHECK_NEAR(fphys.linear_accel_x_g, 0.5, 1e-6);
    CHECK_NEAR(fphys.gravity_z_g, 1.0, 1e-6);
    CHECK(fphys.calib_sys == 3 && fphys.calib_mag == 3);
}

static void test_bno055_identity_and_amg() {
    MockTransport t;
    t.page_aware = true;
    t.regs[0x00] = 0x00;
    imustream::Imu<MockTransport, imustream::Bno055<> > imu(t);
    CHECK(!imu.begin());
    CHECK(imu.last_error() == Error::IdentityMismatch);
    // ページ回復の PAGE_ID=0 書き込み1回だけ許容
    CHECK(t.write_count == 1);
    CHECK(t.wrote(0x07, 0x00));
    // AMG モード (非フュージョン) の begin
    MockTransport t2;
    t2.page_aware = true;
    t2.regs[0x00] = 0xA0;
    t2.regs[0x01] = 0xFB; t2.regs[0x02] = 0x32; t2.regs[0x03] = 0x0F;
    typedef imustream::Bno055<imustream::Bno055Mode::Amg, 16, 125>
        AmgBackend;
    imustream::Imu<MockTransport, AmgBackend> imu2(t2);
    CHECK(imu2.begin());
    CHECK(t2.regs[0x3D] == 0x07);
    CHECK(t2.page1_regs[0x08] == 0x0F);  // 62.5Hz/16g
    CHECK(t2.page1_regs[0x0A] == 0x3C);  // 32Hz/125dps
    CHECK(!AmgBackend::is_fusion_mode);
    // ページ1で失敗しても clear→begin で回復できる
    MockTransport t3;
    t3.page_aware = true;
    t3.regs[0x00] = 0xA0;
    t3.regs[0x01] = 0xFB; t3.regs[0x02] = 0x32; t3.regs[0x03] = 0x0F;
    imustream::Imu<MockTransport, imustream::Bno055<> > imu3(t3);
    // ページ1切替後の ACC_CONFIG 書き込みで失敗させる
    // 書き込み順: OPR,PWR,PAGE0,UNIT,TEMP,AXIS_CFG,AXIS_SIGN,
    // PAGE1,ACC_CONFIG(8番目 index)
    t3.fail_write_at = 8;
    CHECK(!imu3.begin());
    CHECK(t3.page == 1);  // ページ1に残っている
    imu3.clear();
    t3.fail_write_at = -1;
    CHECK(imu3.begin());  // ページを戻して再試行できる
    CHECK(t3.page == 0);
    // 磁気拡張読み
    t3.regs[0x0E] = 0x00; t3.regs[0x0F] = 0x02;  // x=512 -> 32uT
    imustream::Bno055MagSample bmag;
    CHECK(imu3.readExtension(bmag));
    CHECK(bmag.x == 512);
    imustream::Bno055MagPhysical bmp;
    imustream::Bno055<>::mag_to_physical(bmag, bmp);
    CHECK_NEAR(bmp.x_ut, 32.0, 1e-6);
}

int main() {
    test_mpu6050();
    test_mpu6_identity_and_ranges();
    test_mpu9250_mag();
    test_mpu9150_mag_and_identity();
    test_bmi270();
    test_bmi270_failures();
    test_bmi270_v02();
    test_bno055();
    test_bno055_identity_and_amg();
    printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
