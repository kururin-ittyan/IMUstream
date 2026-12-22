// 不正な Mpu9Chip が static_assert で拒否されることの確認用
#include "IMUstreamMpu9xxx.h"
typedef imustream::Mpu9xxx<static_cast<imustream::Mpu9Chip>(99)> Bad;
static const int x = Bad::accel_lsb_per_g;
int main() { return x; }
