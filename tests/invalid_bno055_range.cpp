#include "IMUstreamBno055.h"
typedef imustream::Bno055<imustream::Bno055Mode::Ndof, 5> Bad;
static const int probe = Bad::accel_lsb_per_g;
int main() { return probe; }
