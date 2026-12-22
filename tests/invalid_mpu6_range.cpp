// 不正レンジは static_assert で拒否される (コンパイル失敗が正しい)
#include "IMUstreamMpu6xxx.h"
typedef imustream::Mpu6050<3, 250> Bad;
static const int probe = Bad::accel_lsb_per_g;
int main() { return probe; }
