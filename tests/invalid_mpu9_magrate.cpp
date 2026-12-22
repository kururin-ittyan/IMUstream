#include "IMUstreamMpu9xxx.h"
typedef imustream::Mpu9xxx<imustream::Mpu9Chip::Mpu9250, 2, 250, 50> Bad;
static const int probe = Bad::accel_lsb_per_g;
int main() { return probe; }
