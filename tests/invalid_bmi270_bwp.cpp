// 不正な AccelBwp (filter_perf 時は 0..3) はコンパイル拒否される
#include "IMUstreamBmi270.h"
typedef imustream::Bmi270<2, 2000, 100, 200, 32, true, 4> Bad;
static const int probe = Bad::accel_lsb_per_g;
int main() { return probe; }
