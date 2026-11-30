#ifndef TiltFilter_h
#define TiltFilter_h

#include <stdint.h>
#include "ImuSample.h"

// Pitch and roll from the accelerometer and the gyroscope (complementary filter).
// No magnetometer, so no yaw: a hoverboard only needs the tilt.
//
// Each update, per axis:
//   - the angle follows the gyroscope (fast, but drifts with the gyro bias),
//   - it is pulled towards the angle of gravity seen by the accelerometer
//     (no drift, but disturbed when the board accelerates); timeConstant sets
//     how fast,
//   - an error that lasts means the gyroscope has a bias: it is learnt slowly
//     (over about biasTimeConstant) and removed, so at rest the angle matches
//     the accelerometer instead of staying off by bias × timeConstant.
//   - at startup the bias is measured directly: during the first STARTUP_TIME
//     the angle follows the accelerometer and the gyroscope is averaged. If the
//     board was at rest (small spread of the gyro readings), the average is the
//     starting bias; otherwise it starts at 0 and is learnt as above.
//
// Same angle convention as the Madgwick filter used before:
//   pitch = asin(-ax / |a|), rotation rate gy;  roll = atan2(ay, az), rotation rate gx
class TiltFilter{
  public:
    void begin(float sampleFrequency, float timeConstant, float biasTimeConstant);   // [Hz], [s], [s]
    void update(const ImuSample &sample);
    float getPitch(){ return _pitch.angle; }       // [deg]
    float getRoll(){ return _roll.angle; }         // [deg]
    float getPitchRateBias(){ return _pitch.bias; } // [deg/s] learnt gyro bias
    float getRollRateBias(){ return _roll.bias; }   // [deg/s]

  private:
    struct Axis{
      float angle = 0.0f;    // [deg]
      float bias = 0.0f;     // [deg/s]
      float rateSum = 0.0f;  // [deg/s] startup: sum of the gyro readings
      float rateMin = 0.0f;  // [deg/s] startup: spread of the gyro readings
      float rateMax = 0.0f;
    };
    void updateAxis(Axis &axis, float rate, float accelAngle);
    void startupAxis(Axis &axis, float rate, float accelAngle);

    float _dt = 0.01f;       // [s]
    float _gain = 0.02f;     // share of the accelerometer correction per update
    float _biasGain = 0.0f;  // bias learning per update and per degree of error
    Axis _pitch, _roll;
    uint16_t _startupSamples = 0;   // number of samples in STARTUP_TIME
    uint16_t _sampleCount = 0;      // samples seen so far (stops counting after startup)
};

#endif
