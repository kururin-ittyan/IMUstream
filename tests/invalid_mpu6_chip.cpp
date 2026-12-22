// 不正な Mpu6Chip が static_assert で拒否されることの確認用
#include "IMUstreamMpu6xxx.h"
typedef imustream::Mpu6xxx<static_cast<imustream::Mpu6Chip>(99)> Bad;
static const int x = Bad::accel_lsb_per_g;
int main() { return x; }
