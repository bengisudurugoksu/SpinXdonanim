#include "madgwick_ahrs.h"
#include <cmath>

MadgwickAHRS::MadgwickAHRS(float beta_, float sampleFreq_)
    : beta(beta_), sampleFreq(sampleFreq_), q0(1), q1(0), q2(0), q3(0) {}

void MadgwickAHRS::update(float gx, float gy, float gz,
                          float ax, float ay, float az) {
    float recipNorm;
    float s0, s1, s2, s3;
    float qDot1, qDot2, qDot3, qDot4;
    float _2q0 = 2.0f * q0;
    float _2q1 = 2.0f * q1;
    float _2q2 = 2.0f * q2;
    float _2q3 = 2.0f * q3;
    float _4q0 = 4.0f * q0;
    float _4q1 = 4.0f * q1;
    float _4q2 = 4.0f * q2;
    float _8q1 = 8.0f * q1;
    float _8q2 = 8.0f * q2;
    float q0q0 = q0 * q0;
    float q1q1 = q1 * q1;
    float q2q2 = q2 * q2;
    float q3q3 = q3 * q3;

    // Normalize accelerometer
    recipNorm = std::sqrt(ax * ax + ay * ay + az * az);
    if (recipNorm == 0.0f) return;
    ax /= recipNorm;
    ay /= recipNorm;
    az /= recipNorm;

    // Gradient descent algorithm corrective step
    s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;
    recipNorm = std::sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    if (recipNorm == 0.0f) return;
    s0 /= recipNorm;
    s1 /= recipNorm;
    s2 /= recipNorm;
    s3 /= recipNorm;

    // Rate of change of quaternion
    qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz) - beta * s0;
    qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy) - beta * s1;
    qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx) - beta * s2;
    qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx) - beta * s3;

    // Integrate to yield quaternion
    q0 += qDot1 * (1.0f / sampleFreq);
    q1 += qDot2 * (1.0f / sampleFreq);
    q2 += qDot3 * (1.0f / sampleFreq);
    q3 += qDot4 * (1.0f / sampleFreq);

    // Normalize quaternion
    recipNorm = std::sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 /= recipNorm;
    q1 /= recipNorm;
    q2 /= recipNorm;
    q3 /= recipNorm;
}

float MadgwickAHRS::getYaw() const {
    return std::atan2(2.0f * (q1 * q2 + q0 * q3),
                      q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3) * (180.0f / M_PI);
}

float MadgwickAHRS::getPitch() const {
    float val = -2.0f * (q1 * q3 - q0 * q2);
    val = std::fmax(std::fmin(val, 1.0f), -1.0f);  // Clamp to [-1, 1]
    return std::asin(val) * (180.0f / M_PI);
}

float MadgwickAHRS::getRoll() const {
    return std::atan2(2.0f * (q2 * q3 + q0 * q1),
                      q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * (180.0f / M_PI);
}
