//! The numeric core of VoodooI2CMultitouchHIDEventDriver (VoodooI2CHIDMultitouchCore.h): arithmetic on values
//! from the device's HID descriptor and reports. Every operation is a pure function of its arguments; arithmetic
//! that wraps in the C++ it replaced wraps here (`wrapping_*`), and nothing can panic.

use core::ffi::c_int;

const LENGTH_UNIT_CENTIMETER: u32 = 0x11;
const LENGTH_UNIT_INCH: u32 = 0x13;

pub const I2CHID_MT_BUTTON_NONE: c_int = 0;
pub const I2CHID_MT_BUTTON_PHYSICAL: c_int = 1;
pub const I2CHID_MT_BUTTON_EXTERNAL: c_int = 2;

/// significand * 10^exponent in 32-bit unsigned arithmetic (at most about 130 steps: the exponent is an 8-bit value)
fn scientific_pow10(significand: u32, mut exponent: i32) -> u32 {
    let mut ret = significand;
    while exponent > 0 {
        ret = ret.wrapping_mul(10);
        exponent -= 1;
    }
    while exponent < 0 {
        ret /= 10;
        exponent += 1;
    }
    ret
}

#[no_mangle]
pub extern "C" fn i2chid_mt_physical_max(physical_max: u32, unit_exponent: u32, unit: u32) -> u32 {
    let mut physical_max = physical_max;
    let mut raw_unit_exponent = unit_exponent as u8;

    if raw_unit_exponent >> 3 != 0 {
        raw_unit_exponent |= 0xf0; // Raise the 4-bit int to an 8-bit int
    }

    let mut exponent = raw_unit_exponent as i8 as i32;

    // Scale to 0.01 mm units
    if unit == LENGTH_UNIT_CENTIMETER {
        exponent += 3;
    } else if unit == LENGTH_UNIT_INCH {
        physical_max = physical_max.wrapping_mul(254);
        exponent += 1;
    }

    scientific_pow10(physical_max, exponent)
}

/// The calibrated (min, max): `removal_percentage / 2` percent of the range is cut from each end
fn calibrate_range(min: i32, max: i32, removal_percentage: i32) -> (i32, i32) {
    // The logical range is signed and (range * percentage) can exceed 32 bits
    let diff = ((max as i64 - min as i64).wrapping_mul(removal_percentage as i64) / 200) as i32;
    (min.wrapping_add(diff), max.wrapping_sub(diff))
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_mt_calibrate_range(min: i32, max: i32, removal_percentage: i32, out_min: *mut i32, out_max: *mut i32) {
    let (lo, hi) = calibrate_range(min, max, removal_percentage);
    // SAFETY: the caller passes two writable i32
    unsafe {
        *out_min = lo;
        *out_max = hi;
    }
}

/// (current contact count, report count), or None without contacts
fn report_plan(contact_count: u32, finger_count: u8) -> Option<(u8, u8)> {
    if contact_count == 0 {
        return None;
    }
    let current = contact_count as u8;
    let reports = if finger_count != 0 {
        // Round up the result of division by finger_count
        ((current as u32 + finger_count as u32 - 1) / finger_count as u32) as u8
    } else {
        // Stylus-only digitiser: there are no finger collections to spread the contacts over
        1
    };
    Some((current, reports))
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_mt_report_plan(
    contact_count: u32,
    finger_count: u8,
    current_contact_count: *mut u8,
    report_count: *mut u8,
) -> bool {
    let Some((current, reports)) = report_plan(contact_count, finger_count) else {
        return false;
    };
    // SAFETY: the caller passes two writable bytes
    unsafe {
        *current_contact_count = current;
        *report_count = reports;
    }
    true
}

/// True when the frame is complete; otherwise moves to the next report
fn report_step(current_report: &mut u8, report_count: u8) -> bool {
    if *current_report == report_count {
        return true;
    }
    *current_report = current_report.wrapping_add(1);
    false
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_mt_report_step(current_report: *mut u8, report_count: u8) -> bool {
    // SAFETY: the caller passes a readable and writable byte
    report_step(unsafe { &mut *current_report }, report_count)
}

/// The reported maximum, or for a device that reports 0 the logical maximum clamped to what is plausible
#[no_mangle]
pub extern "C" fn i2chid_mt_contact_maximum(reported: u32, logical_max: u32, finger_count: u32, assumed_limit: u32) -> u8 {
    match reported as u8 {
        0 => logical_max.max(finger_count).min(assumed_limit) as u8,
        maximum => maximum,
    }
}

/// With a maximum below the number of finger collections, only that many are kept
#[no_mangle]
pub extern "C" fn i2chid_mt_finger_count(contact_count_maximum: u8, finger_count: u32) -> u32 {
    let maximum = u32::from(contact_count_maximum);
    if maximum != 0 && maximum < finger_count {
        maximum
    } else {
        finger_count
    }
}

#[no_mangle]
pub extern "C" fn i2chid_mt_wrapper_count(contact_count_maximum: u8, finger_count: u32) -> u32 {
    if finger_count == 0 {
        return 0;
    }
    u32::from(contact_count_maximum).wrapping_add(finger_count - 1) / finger_count
}

#[no_mangle]
pub extern "C" fn i2chid_mt_wrapper_index(first_identifier: u8, finger_count: u8) -> u8 {
    if finger_count == 0 {
        return 0;
    }
    // Round up the result of division
    ((first_identifier as u32 + finger_count as u32) / finger_count as u32 - 1) as u8
}

/// Where a Button page usage goes, with its bit for a physical or external button
fn button_target(usage: u32) -> (c_int, Option<u32>) {
    if usage == 1 {
        // Button 1 is the button integrated with the digitizer (the clickpad itself)
        (I2CHID_MT_BUTTON_PHYSICAL, Some(0))
    } else if usage == 2 || usage == 3 {
        // Button 2/3 are external buttons, shifted down by one so the value can be sent through the
        // trackpoint device as plain mouse buttons
        (I2CHID_MT_BUTTON_EXTERNAL, Some(usage - 2))
    } else {
        (I2CHID_MT_BUTTON_NONE, None)
    }
}

/// `*bit` is written only for a physical or external button
#[no_mangle]
pub unsafe extern "C" fn i2chid_mt_button_target(usage: u32, bit: *mut u32) -> c_int {
    let (target, value) = button_target(usage);
    if let Some(value) = value {
        // SAFETY: the caller passes a writable u32
        unsafe { *bit = value };
    }
    target
}

#[no_mangle]
pub extern "C" fn i2chid_mt_button_apply(current: u16, bit: u32, value: u32) -> u16 {
    let mask = if bit < 32 { 1u32 << bit } else { 0 };
    if value != 0 {
        (current as u32 | mask) as u16
    } else {
        (current as u32 & !mask) as u16
    }
}

/// The `I2CHID_MT_FIELD_*` values, in the order of the header's enum
mod field {
    pub const NONE: u32 = 0;
    pub const X: u32 = 1;
    pub const Y: u32 = 2;
    pub const Z: u32 = 3;
    pub const BUTTON: u32 = 4;
    pub const IDENTIFIER: u32 = 5;
    pub const TIP_SWITCH: u32 = 6;
    pub const IN_RANGE: u32 = 7;
    pub const CONFIDENCE: u32 = 8;
    pub const PRESSURE: u32 = 9;
    pub const X_TILT: u32 = 10;
    pub const Y_TILT: u32 = 11;
    pub const AZIMUTH: u32 = 12;
    pub const ALTITUDE: u32 = 13;
    pub const TWIST: u32 = 14;
    pub const WIDTH: u32 = 15;
    pub const HEIGHT: u32 = 16;
    pub const DATA_VALID: u32 = 17;
    pub const BARREL_PRESSURE: u32 = 18;
    pub const BARREL_SWITCH: u32 = 19;
    pub const BATTERY: u32 = 20;
    pub const ERASER: u32 = 21;
    pub const INVERT: u32 = 22;
}

/// What an element of a transducer collection reports
#[no_mangle]
pub extern "C" fn i2chid_mt_field(usage_page: u32, usage: u32) -> u32 {
    match (usage_page, usage) {
        (0x01, 0x30) => field::X,
        (0x01, 0x31) => field::Y,
        (0x01, 0x32) => field::Z,
        (0x09, _) => field::BUTTON,
        (0x0D, 0x38 | 0x51) => field::IDENTIFIER, // transducer index, contact identifier
        (0x0D, 0x33 | 0x42) => field::TIP_SWITCH, // touch, tip switch
        (0x0D, 0x32) => field::IN_RANGE,
        (0x0D, 0x47 | 0x36) => field::CONFIDENCE, // touch valid, quality
        (0x0D, 0x30 | 0x43) => field::PRESSURE, // tip pressure, secondary tip switch
        (0x0D, 0x3D) => field::X_TILT,
        (0x0D, 0x3E) => field::Y_TILT,
        (0x0D, 0x3F) => field::AZIMUTH,
        (0x0D, 0x40) => field::ALTITUDE,
        (0x0D, 0x41) => field::TWIST,
        (0x0D, 0x48) => field::WIDTH,
        (0x0D, 0x49) => field::HEIGHT,
        (0x0D, 0x37) => field::DATA_VALID,
        (0x0D, 0x31) => field::BARREL_PRESSURE,
        (0x0D, 0x44) => field::BARREL_SWITCH,
        (0x0D, 0x3B) => field::BATTERY,
        (0x0D, 0x45) => field::ERASER,
        (0x0D, 0x3C) => field::INVERT,
        _ => field::NONE,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn physical_max_units() {
        // 10 cm = 100 mm = 10000 units of 0.01 mm: physical_max 10, exponent 0, centimeter => 10 * 10^3
        assert_eq!(i2chid_mt_physical_max(10, 0, 0x11), 10_000);
        // 1 inch = 25.4 mm = 2540 units: 1 * 254 * 10^(0+1) = 2540
        assert_eq!(i2chid_mt_physical_max(1, 0, 0x13), 2540);
        // exponent -1 (raw 0x0F), no unit scaling
        assert_eq!(i2chid_mt_physical_max(1000, 0x0F, 0), 100);
        // only the low 8 bits of the exponent are used
        assert_eq!(i2chid_mt_physical_max(5, 0x100, 0), 5);
        // the multiplication wraps
        assert_eq!(i2chid_mt_physical_max(u32::MAX, 0, 0x13), (u32::MAX.wrapping_mul(254)).wrapping_mul(10));
    }

    #[test]
    fn plan_and_step() {
        let (mut cc, mut rc) = (0u8, 0u8);
        unsafe {
            assert!(!i2chid_mt_report_plan(0, 5, &mut cc, &mut rc));
            assert!(i2chid_mt_report_plan(7, 5, &mut cc, &mut rc));
            assert_eq!((cc, rc), (7, 2));
            assert!(i2chid_mt_report_plan(7, 0, &mut cc, &mut rc));
            assert_eq!((cc, rc), (7, 1));
            // 256 contacts do not fit the 8-bit field: kept as the driver always did
            assert!(i2chid_mt_report_plan(256, 5, &mut cc, &mut rc));
            assert_eq!((cc, rc), (0, 0));
            let mut cur = 1u8;
            assert!(!i2chid_mt_report_step(&mut cur, 2));
            assert_eq!(cur, 2);
            assert!(i2chid_mt_report_step(&mut cur, 2));
            assert_eq!(cur, 2);
            cur = 255;
            assert!(!i2chid_mt_report_step(&mut cur, 0));
            assert_eq!(cur, 0);
        }
    }

    #[test]
    fn wrapper_index() {
        assert_eq!(i2chid_mt_wrapper_index(0, 5), 0);
        assert_eq!(i2chid_mt_wrapper_index(4, 5), 0);
        assert_eq!(i2chid_mt_wrapper_index(5, 5), 1);
        assert_eq!(i2chid_mt_wrapper_index(255, 1), 255);
        assert_eq!(i2chid_mt_wrapper_index(7, 0), 0);
    }

    #[test]
    fn buttons() {
        let mut bit = 99;
        unsafe {
            assert_eq!(i2chid_mt_button_target(1, &mut bit), I2CHID_MT_BUTTON_PHYSICAL);
            assert_eq!(bit, 0);
            assert_eq!(i2chid_mt_button_target(2, &mut bit), I2CHID_MT_BUTTON_EXTERNAL);
            assert_eq!(bit, 0);
            assert_eq!(i2chid_mt_button_target(3, &mut bit), I2CHID_MT_BUTTON_EXTERNAL);
            assert_eq!(bit, 1);
            // usage 0 used to shift by usage - 2 (undefined); it is ignored now
            assert_eq!(i2chid_mt_button_target(0, &mut bit), I2CHID_MT_BUTTON_NONE);
            assert_eq!(i2chid_mt_button_target(4, &mut bit), I2CHID_MT_BUTTON_NONE);
        }
        assert_eq!(i2chid_mt_button_apply(0, 1, 1), 2);
        assert_eq!(i2chid_mt_button_apply(3, 0, 0), 2);
        assert_eq!(i2chid_mt_button_apply(3, 40, 1), 3);
    }

    #[test]
    fn calibration() {
        let (mut a, mut b) = (0, 0);
        unsafe { i2chid_mt_calibrate_range(0, 1000, 10, &mut a, &mut b) };
        assert_eq!((a, b), (50, 950));
        unsafe { i2chid_mt_calibrate_range(i32::MIN, i32::MAX, i32::MAX, &mut a, &mut b) };
    }
}
