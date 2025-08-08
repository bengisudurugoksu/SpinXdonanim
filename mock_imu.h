#ifndef MOCK_IMU_H
#define MOCK_IMU_H

#include "madgwick_ahrs.h"

class MockIMU {
public:
    MockIMU();

    float getYaw() const;
    float getPitch() const;
    float getRoll() const;

    float getAccelX() const;
    float getAccelY() const;
    float getAccelZ() const;

    float getGyroX() const;
    float getGyroY() const;
    float getGyroZ() const;

    void update(); // her çağrıldığında yeni veri üretir ve Madgwick'e verir

private:
    float ax, ay, az;
    float gx, gy, gz;

    MadgwickAHRS filter;

    float randomFloat(float min, float max) const;
};

#endif
