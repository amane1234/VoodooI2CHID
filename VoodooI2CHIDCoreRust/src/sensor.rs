//! The arithmetic of the sensor hub drivers (VoodooI2CHIDSensorCore.h). Tests/SensorDiff.cpp compares it with the
//! original C++.

// kIOScaleRotate* of IOGraphicsTypes.h, and the driver's "flat"
const ROTATE_0: u32 = 0x00;
const ROTATE_90: u32 = 0x30;
const ROTATE_180: u32 = 0x60;
const ROTATE_270: u32 = 0x50;
const ROTATE_FLAT: u32 = 0x70;

/// Scalar, byte aligned fields of at most 32 bits in all
#[no_mangle]
pub extern "C" fn i2chid_sensor_field_length(report_size_bits: u32, report_count: u32) -> u32 {
    let (bits, count) = (report_size_bits, report_count);
    if bits == 0 || bits > 32 || bits % 8 != 0 || count == 0 || count > 32 / bits {
        return 0;
    }
    bits / 8 * count
}

/// Gravity along z: lying flat. Otherwise the axis it pulls along decides, y from a slope of 2/3 on.
#[no_mangle]
pub extern "C" fn i2chid_sensor_orientation(x: i16, y: i16, z: i16) -> u32 {
    let (ax, ay, az) = (i32::from(x.unsigned_abs()), i32::from(y.unsigned_abs()), i32::from(z.unsigned_abs()));
    if az > 4 * ax && az > 4 * ay {
        ROTATE_FLAT
    } else if 3 * ay > 2 * ax {
        if y > 0 {
            ROTATE_180
        } else {
            ROTATE_0
        }
    } else if x > 0 {
        ROTATE_90
    } else {
        ROTATE_270
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layouts_and_orientations() {
        assert_eq!(i2chid_sensor_field_length(16, 2), 4);
        assert_eq!(i2chid_sensor_field_length(16, 3), 0);
        assert_eq!(i2chid_sensor_field_length(4, 1), 0);
        assert_eq!(i2chid_sensor_orientation(0, 0, i16::MIN), ROTATE_FLAT);
        assert_eq!(i2chid_sensor_orientation(0, -1000, 0), ROTATE_0);
        assert_eq!(i2chid_sensor_orientation(1000, 0, 0), ROTATE_90);
    }
}
