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

    MockTransport()
        : write_count(0), read_count(0), burst_write_count(0),
          burst_bytes_total(0), burst_last_reg(0), burst_last_len(0),
          burst_last_progmem(false), delay_count(0), delay_total_ms(0),
          fail_writes(false), fail_reads(false), fail_write_at(-1),
          page_aware(false), page(0) {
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
    CHECK(imu.begin());  // clear 後再試行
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
    CHECK(mag.y == -1000);
    CHECK(mag.z == 438);
    imustream::MagPhysicalSample mphys;
    Backend::mag_to_physical(mag, mphys);
    CHECK_NEAR(mphys.y_ut, -150.0, 1e-4);
    // DRDY なし → NotReady (sticky にならない)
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
    t.regs[0x21] = 0x01;  // INTERNAL_STATUS init_ok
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
                 imustream::detail::bmi270_bundled_config, 8192) == 0);
    // ChunkSize=32 なので INIT_ADDR + INIT_DATA が 256 回ずつ
    CHECK(t.burst_write_count == 512);
#endif
    CHECK(t.burst_last_progmem);
    CHECK(t.delay_total_ms >= 21);  // 1ms + 20ms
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
    CHECK(Backend::temperature_valid(raw.temp));
    CHECK(!Backend::temperature_valid(-32768));
    // 転送済みセッションでは begin() で設定再適用でき、再転送しない
    const int burst_before = t.burst_write_count;
    const uint16_t bytes_before = t.burst_bytes_total;
    CHECK(imu.begin());
    CHECK(t.burst_write_count == burst_before);
    CHECK(t.burst_bytes_total == bytes_before);
#if !defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
    // 同梱時でも自前 blob を beginWithConfig で渡せる
    MockTransport t5;
    t5.regs[0x00] = 0x24;
    t5.regs[0x21] = 0x01;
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
    imustream::Imu<MockTransport, Backend> imu2(t2);
#if defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
    CHECK(!imu2.beginWithConfig(fake_config, 8192, false));
#else
    CHECK(!imu2.begin());
    CHECK(t2.burst_bytes_total == 8192);  // 転送自体は行われた
#endif
    CHECK(imu2.last_error() == Error::DeviceError);
    CHECK(!t2.wrote(0x7D, 0x0E));
    // 不正 len は何も書かない
    MockTransport t3;
    t3.regs[0x00] = 0x24;
    imustream::Imu<MockTransport, Backend> imu3(t3);
    CHECK(!imu3.beginWithConfig(fake_config, 8191, false));
    CHECK(t3.write_count == 0);
    // 転送中の輸送エラー
    MockTransport t4;
    t4.regs[0x00] = 0x24;
    t4.regs[0x21] = 0x01;
    t4.fail_writes = true;
    imustream::Imu<MockTransport, Backend> imu4(t4);
    CHECK(!imu4.beginWithConfig(fake_config, 8192, false));
    CHECK(imu4.last_error() == Error::Transport);
}

// ---------- BNO055 ----------
static void test_bno055() {
    MockTransport t;
    t.page_aware = true;
    t.regs[0x00] = 0xA0;
    t.page1_regs[0x08] = 0xE0;  // ACC_CONFIG 他ビット保持の確認用
    t.page1_regs[0x0A] = 0x38;  // GYR_CONFIG_0 他ビット保持
    typedef imustream::Bno055<imustream::Bno055Mode::Ndof, 4, 2000>
        Backend;
    imustream::Imu<MockTransport, Backend> imu(t);
    CHECK(imu.begin());
    CHECK(t.wrote(0x3D, 0x00));  // CONFIG
    CHECK(t.wrote(0x3B, 0x01));  // UNIT_SEL mg/dps/deg/C
    CHECK(t.wrote(0x3E, 0x00));  // PWR_MODE Normal
    CHECK(t.page == 0);         // ページ0へ戻っている
    CHECK(t.page1_regs[0x08] == 0xE1);  // range=4g(1)、他ビット保持
    CHECK(t.page1_regs[0x0A] == 0x38);  // range=2000(0)、他ビット保持
    CHECK(t.regs[0x3D] == 0x0C);        // NDOF
    CHECK(t.delay_total_ms == 19 + 7);  // モード遷移待ち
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
    CHECK(t.write_count == 0);
    // AMG モード (非フュージョン) の begin
    MockTransport t2;
    t2.page_aware = true;
    t2.regs[0x00] = 0xA0;
    typedef imustream::Bno055<imustream::Bno055Mode::Amg, 16, 125>
        AmgBackend;
    imustream::Imu<MockTransport, AmgBackend> imu2(t2);
    CHECK(imu2.begin());
    CHECK(t2.regs[0x3D] == 0x07);
    CHECK(t2.page1_regs[0x08] == 0x03);  // 16g
    CHECK(t2.page1_regs[0x0A] == 0x04);  // 125dps
    CHECK(!AmgBackend::is_fusion_mode);
}

int main() {
    test_mpu6050();
    test_mpu6_identity_and_ranges();
    test_mpu9250_mag();
    test_mpu9150_mag_and_identity();
    test_bmi270();
    test_bmi270_failures();
    test_bno055();
    test_bno055_identity_and_amg();
    printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
