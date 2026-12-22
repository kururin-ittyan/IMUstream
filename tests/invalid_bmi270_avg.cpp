// 平均サンプル数が ODR 周期を超える組合せはコンパイル拒否される
#include "IMUstreamBmi270.h"
typedef imustream::Bmi270<2, 2000, 100, 200, 32, false, 7> Bad;
static const int probe = Bad::accel_lsb_per_g;
int main() { return probe; }
