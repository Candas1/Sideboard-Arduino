#ifdef AHRS

#include <Arduino.h>
#include <math.h>
#include "TiltFilter.h"

#define RAD_TO_DEG_F  57.29578f
#define MAX_BIAS      10.0f        // [deg/s] limit of the learnt gyro bias (MPU6050 spec: ±20 °/s)

void TiltFilter::begin(float sampleFrequency, float timeConstant, float biasTimeConstant){
  _dt = 1.0f / sampleFrequency;
  _gain = _dt / (timeConstant + _dt);
  _biasGain = _dt / (timeConstant * biasTimeConstant);
  _started = false;
}

// Difference between two angles, in -180..180 deg (roll can go past ±180)
static float angleDifference(float a, float b){
  float d = a - b;
  if (d > 180.0f)  d -= 360.0f;
  if (d < -180.0f) d += 360.0f;
  return d;
}

void TiltFilter::updateAxis(Axis &axis, float rate, float accelAngle){
  axis.angle += (rate - axis.bias) * _dt;              // follow the gyroscope, minus its learnt bias
  float error = angleDifference(accelAngle, axis.angle);
  axis.angle += _gain * error;                         // pull towards the accelerometer
  axis.bias -= _biasGain * error;                      // a lasting error means a gyro bias: learn it slowly
  axis.bias = constrain(axis.bias, -MAX_BIAS, MAX_BIAS);
  axis.angle = angleDifference(axis.angle, 0.0f);      // keep in -180..180
}

void TiltFilter::update(const ImuSample &s){
  // Angles of gravity seen by the accelerometer
  float accelPitch = atan2f(-s.ax, sqrtf(s.ay * s.ay + s.az * s.az)) * RAD_TO_DEG_F;
  float accelRoll  = atan2f(s.ay, s.az) * RAD_TO_DEG_F;

  if (!_started){                  // start from the accelerometer, not from 0
    _pitch.angle = accelPitch;
    _roll.angle  = accelRoll;
    _started = true;
    return;
  }

  updateAxis(_pitch, s.gy * RAD_TO_DEG_F, accelPitch);
  updateAxis(_roll,  s.gx * RAD_TO_DEG_F, accelRoll);
}

#endif // AHRS
