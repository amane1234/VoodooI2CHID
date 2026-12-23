//
//  VoodooI2CHIDMultitouchCore.h
//  VoodooI2CHID
//
//  The arithmetic and decisions of VoodooI2CMultitouchHIDEventDriver that work on numbers taken from the
//  device's HID descriptor and reports, with no IOKit object in them: the physical size of an axis with its
//  unit exponent, the calibration range, how many reports one frame is spread over, which wrapper a report
//  belongs to and the button bit arithmetic. They are implemented in VoodooI2CHIDCoreRust (src/mt.rs); the
//  driver keeps the IOKit side (IOHIDElement, OSArray). Tests/MtReference.hpp holds the original code they
//  replaced and Tests/MtDiff.cpp compares the two.
//

#ifndef VoodooI2CHIDMultitouchCore_h
#define VoodooI2CHIDMultitouchCore_h

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Physical maximum of an axis in 0.01 mm units: physical_max scaled by 10^unit_exponent, where the exponent
 * is the 4-bit signed value of the HID unit exponent (only the low 8 bits of unit_exponent are used) and unit
 * is the HID length unit (0x11 centimeter, 0x13 inch; other units are taken as they are). Wraps like unsigned
 * 32-bit arithmetic. */
uint32_t i2chid_mt_physical_max(uint32_t physical_max, uint32_t unit_exponent, uint32_t unit);

/* Both ends of [min, max] moved inwards by removal_percentage/2 percent of the range each. */
void i2chid_mt_calibrate_range(int32_t min, int32_t max, int32_t removal_percentage, int32_t* out_min, int32_t* out_max);

/* A contact count of 0 changes nothing and returns false. Otherwise the 8-bit current count and the number
 * of reports (ceil(count / finger_count), 1 without finger collections) are stored and true is returned. */
bool i2chid_mt_report_plan(uint32_t contact_count, uint8_t finger_count, uint8_t* current_contact_count, uint8_t* report_count);

/* After a report was handled: true when it was the last one of the frame (nothing is changed), otherwise
 * *current_report advances and the result is false. */
bool i2chid_mt_report_step(uint8_t* current_report, uint8_t report_count);

/* The contact count maximum to set up for: the device's answer (8 bits of it). The feature is optional and some
 * devices answer 0: then the logical maximum, at least the fingers of one report, at most assumed_limit. */
uint8_t i2chid_mt_contact_maximum(uint32_t reported, uint32_t logical_max, uint32_t finger_count, uint32_t assumed_limit);

/* How many of the finger collections to keep: fewer only when the maximum is below their number */
uint32_t i2chid_mt_finger_count(uint8_t contact_count_maximum, uint32_t finger_count);

/* Reports per frame, rounded up; 0 without finger collections */
uint32_t i2chid_mt_wrapper_count(uint8_t contact_count_maximum, uint32_t finger_count);

/* Index of the wrapper that the first contact identifier belongs to: ceil((first_identifier + 1) / finger_count) - 1.
 * 0 when finger_count is 0 (the caller does not ask then). */
uint8_t i2chid_mt_wrapper_index(uint8_t first_identifier, uint8_t finger_count);

/* What a Button page usage sets */
#define I2CHID_MT_BUTTON_NONE     0 /* ignored: not button 1, 2 or 3 (usage 0 included) */
#define I2CHID_MT_BUTTON_PHYSICAL 1 /* button 1, the button integrated with the digitizer: bit 0 of the transducer's button */
#define I2CHID_MT_BUTTON_EXTERNAL 2 /* buttons 2 and 3: bit 0 and 1 of the external buttons */

int i2chid_mt_button_target(uint32_t usage, uint32_t* bit);

/* current with bit set (value != 0) or cleared, as a 16-bit value; a bit above 31 changes nothing */
uint16_t i2chid_mt_button_apply(uint16_t current, uint32_t bit, uint32_t value);

/* What an element of a transducer collection reports, by its usage page and usage */
enum {
    I2CHID_MT_FIELD_NONE,
    I2CHID_MT_FIELD_X,
    I2CHID_MT_FIELD_Y,
    I2CHID_MT_FIELD_Z,
    I2CHID_MT_FIELD_BUTTON,
    I2CHID_MT_FIELD_IDENTIFIER,
    I2CHID_MT_FIELD_TIP_SWITCH,
    I2CHID_MT_FIELD_IN_RANGE,
    I2CHID_MT_FIELD_CONFIDENCE,
    I2CHID_MT_FIELD_PRESSURE,
    I2CHID_MT_FIELD_X_TILT,
    I2CHID_MT_FIELD_Y_TILT,
    I2CHID_MT_FIELD_AZIMUTH,
    I2CHID_MT_FIELD_ALTITUDE,
    I2CHID_MT_FIELD_TWIST,
    I2CHID_MT_FIELD_WIDTH,
    I2CHID_MT_FIELD_HEIGHT,
    I2CHID_MT_FIELD_DATA_VALID,
    I2CHID_MT_FIELD_BARREL_PRESSURE,
    I2CHID_MT_FIELD_BARREL_SWITCH,
    I2CHID_MT_FIELD_BATTERY,
    I2CHID_MT_FIELD_ERASER,
    I2CHID_MT_FIELD_INVERT,
};

uint32_t i2chid_mt_field(uint32_t usage_page, uint32_t usage);

#ifdef __cplusplus
}
#endif

#endif /* VoodooI2CHIDMultitouchCore_h */
