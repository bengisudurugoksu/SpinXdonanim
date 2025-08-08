#include "mock_imu.h"
#include <cstdlib>
#include <ctime>

MockIMU::MockIMU() : filter(0.1f, 100.0f) {
    std::srand(std::time(nullptr));
    update(); // ilk değerleri ver
}

float MockIMU::randomFloat(float min, float max) const {
    return min + static_cast<float>(std::rand()) / (static_cast<float>(RAND_MAX / (max - min)));
}

void MockIMU::update() {
    // Sahte gyro verileri (rad/s)
    gx = randomFloat(-1.5f, 1.5f);
    gy = randomFloat(-1.5f, 1.5f);
    gz = randomFloat(-1.5f, 1.5f);

    // Sahte accel verileri (m/s^2)
    ax = randomFloat(-1.0f, 1.0f);
    ay = randomFloat(-1.0f, 1.0f);
    az = randomFloat(9.0f, 10.0f); // gravity etkisi

    // Madgwick güncelle
    filter.update(gx, gy, gz, ax, ay, az);
}

float MockIMU::getYaw() const {
    return filter.getYaw();
}

float MockIMU::getPitch() const {
    return filter.getPitch();
}

float MockIMU::getRoll() const {
    return filter.getRoll();
}

float MockIMU::getAccelX() const { return ax; }
float MockIMU::getAccelY() const { return ay; }
float MockIMU::getAccelZ() const { return az; }

float MockIMU::getGyroX() const { return gx; }
float MockIMU::getGyroY() const { return gy; }
float MockIMU::getGyroZ() const { return gz; }
