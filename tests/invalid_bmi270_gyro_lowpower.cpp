// ジャイロ低電力で ODR 200Hz はコンパイル拒否される
#include "IMUstreamBmi270.h"
typedef imustream::Bmi270<2, 2000, 100, 200, 32, true, 2, false> Bad;
static const int probe = Bad::accel_lsb_per_g;
int main() { return probe; }
