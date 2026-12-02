#ifndef GYRO_H
#define GYRO_H
/*
 * Z gyro of the Zumo's LSM6DSO IMU (I2C0: SDA GP4, SCL GP5, address 0x6B), 208 Hz, +-500 deg/s.
 * Heading for the camera-less localization: the tracks slip when turning in place, so the encoders
 * get the rotation wrong by 10-30 %; the gyro measures the body rotation itself (REQ-ZUM-05).
 */
#include <stdbool.h>

bool gyro_init(void);                 /* false if the IMU does not answer (WHO_AM_I) */
bool gyro_read_dps(float *z_dps);     /* angular rate around Z, deg/s, + = CCW; false on an I2C error */

#endif
