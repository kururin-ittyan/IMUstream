// フュージョンモードで非既定レンジが static_assert で拒否される確認用
#include "IMUstreamBno055.h"
typedef imustream::Bno055<imustream::Bno055Mode::Ndof, 16, 125> Bad;
static const int x = Bad::accel_lsb_per_g;
int main() { return x; }
