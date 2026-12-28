// 不正な Bno055Mode (CONFIG=0x00 は意図的に列挙外) が
// static_assert で拒否されることの確認用
#include "IMUstreamBno055.h"
typedef imustream::Bno055<static_cast<imustream::Bno055Mode>(0)> Bad;
static const int x = Bad::accel_lsb_per_g;
int main() { return x; }
