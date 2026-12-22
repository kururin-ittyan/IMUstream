#include "IMUstreamBmi270.h"
typedef imustream::Bmi270<2, 300> Bad;
static const int probe = Bad::accel_lsb_per_g;
int main() { return probe; }
