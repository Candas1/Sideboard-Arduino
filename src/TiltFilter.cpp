#ifdef AHRS

#include <Arduino.h>
#include <math.h>
#include "TiltFilter.h"

#define RAD_TO_DEG_F  57.29578f
#define MAX_BIAS      10.0f        // [deg/s] limit of the learnt gyro bias (MPU6050 spec: ±20 °/s)
#define STARTUP_TIME  1.0f         // [s] gyro averaged at startup to measure the bias
#define REST_RATE_RANGE 2.0f       // [deg/s] max spread of the gyro readings at rest during startup

void TiltFilter::begin(float sampleFrequency, float timeConstant, float biasTimeConstant){
  _dt = 1.0f / sampleFrequency;
  _gain = _dt / (timeConstant + _dt);
  _biasGain = _dt / (timeConstant * biasTimeConstant);
  _startupSamples = (uint16_t)(STARTUP_TIME * sampleFrequency);
  _sampleCount = 0;
  _pitch = Axis();
  _roll = Axis();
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

// Startup: follow the accelerometer and collect the gyro readings
void TiltFilter::startupAxis(Axis &axis, float rate, float accelAngle){
  axis.angle = accelAngle;
  if (_sampleCount == 0){
    axis.rateMin = rate;
    axis.rateMax = rate;
  }
  axis.rateSum += rate;
  if (rate < axis.rateMin) axis.rateMin = rate;
  if (rate > axis.rateMax) axis.rateMax = rate;
}

void TiltFilter::update(const ImuSample &s){
  // Angles of gravity seen by the accelerometer
  float accelPitch = atan2f(-s.ax, sqrtf(s.ay * s.ay + s.az * s.az)) * RAD_TO_DEG_F;
  float accelRoll  = atan2f(s.ay, s.az) * RAD_TO_DEG_F;

  float pitchRate = s.gy * RAD_TO_DEG_F;
  float rollRate  = s.gx * RAD_TO_DEG_F;

  if (_sampleCount < _startupSamples){
    startupAxis(_pitch, pitchRate, accelPitch);
    startupAxis(_roll,  rollRate,  accelRoll);
    _sampleCount++;
    if (_sampleCount == _startupSamples){
      // At rest the spread is only noise: the average is the gyro bias
      bool atRest = (_pitch.rateMax - _pitch.rateMin < REST_RATE_RANGE) &&
                    (_roll.rateMax  - _roll.rateMin  < REST_RATE_RANGE);
      if (atRest){
        _pitch.bias = constrain(_pitch.rateSum / _sampleCount, -MAX_BIAS, MAX_BIAS);
        _roll.bias  = constrain(_roll.rateSum  / _sampleCount, -MAX_BIAS, MAX_BIAS);
      }
    }
    return;
  }

  updateAxis(_pitch, pitchRate, accelPitch);
  updateAxis(_roll,  rollRate,  accelRoll);
}

#endif // AHRS
