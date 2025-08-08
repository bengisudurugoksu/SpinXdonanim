#ifndef MADGWICK_AHRS_H
#define MADGWICK_AHRS_H

class MadgwickAHRS {
public:
    MadgwickAHRS(float beta = 0.1f, float sampleFreq = 100.0f);

    void update(float gx, float gy, float gz,
                float ax, float ay, float az);

    float getYaw() const;
    float getPitch() const;
    float getRoll() const;

private:
    float beta;
    float sampleFreq;

    // Quaternion of sensor frame relative to auxiliary frame
    float q0, q1, q2, q3;
};

#endif
