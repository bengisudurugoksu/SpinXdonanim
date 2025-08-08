#include <iostream>
#include "mock_imu.h"

int main() {
    MockIMU imu;

    std::cout << "Yaw: " << imu.getYaw() << "°" << std::endl;
    std::cout << "Pitch: " << imu.getPitch() << "°" << std::endl;
    std::cout << "Roll: " << imu.getRoll() << "°" << std::endl;
    std::cout << "Accel X: " << imu.getAccelX() << " m/s²" << std::endl;
    std::cout << "Accel Y: " << imu.getAccelY() << " m/s²" << std::endl;
    std::cout << "Accel Z: " << imu.getAccelZ() << " m/s²" << std::endl;

    return 0;
}
