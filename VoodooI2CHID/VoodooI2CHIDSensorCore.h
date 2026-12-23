//
//  VoodooI2CHIDSensorCore.h
//  VoodooI2CHID
//
//  The arithmetic of the sensor hub drivers (Sensors/), implemented in VoodooI2CHIDCoreRust (src/sensor.rs).
//

#ifndef VoodooI2CHIDSensorCore_h
#define VoodooI2CHIDSensorCore_h

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bytes a field of a feature report takes, 0 if its layout cannot be written from one 32-bit value */
uint32_t i2chid_sensor_field_length(uint32_t report_size_bits, uint32_t report_count);

/* The display rotation an accelerometer sample asks for: kIOScaleRotate0, 90, 180, 270 or flat */
uint32_t i2chid_sensor_orientation(int16_t x, int16_t y, int16_t z);

#ifdef __cplusplus
}
#endif

#endif /* VoodooI2CHIDSensorCore_h */
