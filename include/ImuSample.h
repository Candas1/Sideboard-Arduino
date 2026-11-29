#ifndef ImuSample_h
#define ImuSample_h

// One IMU reading, in the units the AHRS filter and the telemetry use
typedef struct{
  float ax, ay, az;   // acceleration [m/s²]
  float gx, gy, gz;   // angular rate [rad/s]
  float temp;         // chip temperature [°C]
}ImuSample;

#endif
