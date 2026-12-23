// The numeric parts of VoodooI2CMultitouchHIDEventDriver.cpp as they were before they moved to
// VoodooI2CHIDMultitouchCore (commit 125e7bc), transcribed with the IOKit calls replaced by arguments. The
// differential test (MtDiff.cpp) requires the Rust port to give the same results.
//
// Where the original had undefined behavior (signed overflow in the calibration, the shift by usage - 2 for
// Button usage 0) the transcription uses the unsigned/wrapping equivalent that clang gives it, and MtDiff.cpp
// leaves the undefined inputs out.

#ifndef MT_REFERENCE_HPP
#define MT_REFERENCE_HPP

#include <stdint.h>

namespace ref {

typedef uint8_t UInt8;
typedef uint16_t UInt16;
typedef uint32_t UInt32;
typedef int8_t SInt8;
typedef int32_t SInt32;
typedef int64_t SInt64;

static const UInt32 kHIDUsage_LengthUnitCentimeter = 0x11;
static const UInt32 kHIDUsage_LengthUnitInch = 0x13;
static const UInt32 kHIDUsage_Button_1 = 1, kHIDUsage_Button_2 = 2, kHIDUsage_Button_3 = 3;

// The result is stored in a UInt32 by every caller, so don't squeeze it through an (signed) int
static UInt32 scientific_pow(UInt32 significand, UInt32 base, SInt32 exponent) {
    UInt32 ret = significand;

    while (exponent > 0) {
        ret *= base;
        exponent--;
    }

    while (exponent < 0) {
        ret /= base;
        exponent++;
    }

    return ret;
}

// parseElementPhysicalMax() with the element's getters as arguments
static UInt32 parseElementPhysicalMax(UInt32 getPhysicalMax, UInt32 getUnitExponent, UInt32 getUnit) {
    UInt32 physical_max = getPhysicalMax;
    UInt8 raw_unit_exponent = getUnitExponent;

    if (raw_unit_exponent >> 3) {
        raw_unit_exponent = raw_unit_exponent | 0xf0; // Raise the 4-bit int to an 8-bit int
    }

    SInt32 unit_exponent = static_cast<SInt8>(raw_unit_exponent);

    // Scale to 0.01 mm units
    UInt32 unit = getUnit;

    if (unit == kHIDUsage_LengthUnitCentimeter) {
        unit_exponent += 3;
    } else if (unit == kHIDUsage_LengthUnitInch) {
        physical_max *= 254;
        unit_exponent += 1;
    }

    physical_max = scientific_pow(physical_max, 10, unit_exponent);

    return physical_max;
}

// calibrateJustifiedPreferredStateElement() up to setCalibration()
static void calibrate(SInt32 logical_min, SInt32 logical_max, SInt32 removal_percentage, SInt32* out_min, SInt32* out_max) {
    SInt32 sat_min = logical_min;
    SInt32 sat_max = logical_max;

    SInt32 diff = static_cast<SInt32>(((static_cast<SInt64>(sat_max) - sat_min) * removal_percentage) / 200);

    // signed overflow in the original; unsigned here
    sat_min = static_cast<SInt32>(static_cast<UInt32>(sat_min) + static_cast<UInt32>(diff));
    sat_max = static_cast<SInt32>(static_cast<UInt32>(sat_max) - static_cast<UInt32>(diff));

    *out_min = sat_min;
    *out_max = sat_max;
}

struct Digitiser {
    UInt8 current_contact_count = 1;
    UInt8 report_count = 1;
    UInt8 current_report = 1;
};

// handleInterruptReport() before the forwarding
static void plan(Digitiser& digitiser, UInt32 contact_count, UInt8 finger_count) {
    if (contact_count) {
        digitiser.current_contact_count = contact_count;

        if (finger_count) {
            digitiser.report_count = (digitiser.current_contact_count + finger_count - 1) / finger_count;
        } else {
            digitiser.report_count = 1;
        }

        digitiser.current_report = 1;
    }
}

// the end of handleInterruptReport(): true when the event is forwarded
static bool step(Digitiser& digitiser) {
    if (digitiser.current_report == digitiser.report_count) {
        digitiser.report_count = 1;
        digitiser.current_report = 1;
        return true;
    }
    digitiser.current_report++;
    return false;
}

// parseElements(): the finger bookkeeping. fingers is digitiser.fingers->getCount(), which the loop reduces.
struct Frame {
    UInt8 contact_count_maximum;
    UInt32 fingers;
    int wrapper_count;
};

static Frame frame(UInt32 element_value, UInt32 logical_max, UInt32 fingers) {
    static const UInt32 kMaxAssumedContacts = 10;
    UInt8 contact_count_maximum = element_value;
    if (!contact_count_maximum) {
        const UInt32 lower = logical_max > fingers ? logical_max : fingers;
        contact_count_maximum = lower < kMaxAssumedContacts ? lower : kMaxAssumedContacts;
    }
    if (contact_count_maximum % fingers != 0) {
        if (contact_count_maximum < fingers) {
            while (contact_count_maximum % fingers != 0)
                fingers--;
        }
    }
    int wrapper_count = (contact_count_maximum + fingers - 1) / fingers;
    return {contact_count_maximum, fingers, wrapper_count};
}

// The usage switch of handleDigitizerTransducerReport(): which case a usage page and usage ran
static const char* transducer_case(UInt32 usage_page, UInt32 usage) {
    switch (usage_page) {
        case 0x01: // kHIDPage_GenericDesktop
            switch (usage) {
                case 0x30: return "X";
                case 0x31: return "Y";
                case 0x32: return "Z";
            }
            break;
        case 0x09: // kHIDPage_Button
            return "BUTTON";
        case 0x0D: // kHIDPage_Digitizer
            switch (usage) {
                case 0x38: // TransducerIndex
                case 0x51: // ContactIdentifier
                    return "IDENTIFIER";
                case 0x33: // Touch
                case 0x42: // TipSwitch
                    return "TIP_SWITCH";
                case 0x32: return "IN_RANGE";
                case 0x47: // Confidence (TouchValid)
                case 0x36: // Quality
                    return "CONFIDENCE";
                case 0x30: // TipPressure
                case 0x43: // SecondaryTipSwitch
                    return "PRESSURE";
                case 0x3D: return "X_TILT";
                case 0x3E: return "Y_TILT";
                case 0x3F: return "AZIMUTH";
                case 0x40: return "ALTITUDE";
                case 0x41: return "TWIST";
                case 0x48: return "WIDTH";
                case 0x49: return "HEIGHT";
                case 0x37: return "DATA_VALID";
                case 0x31: return "BARREL_PRESSURE";
                case 0x44: return "BARREL_SWITCH";
                case 0x3B: return "BATTERY";
                case 0x45: return "ERASER";
                case 0x3C: return "INVERT";
                default: break;
            }
            break;
    }
    return "NONE";
}

// handleDigitizerReport()
static UInt8 wrapper_index(UInt8 first_identifier, UInt8 finger_count) {
    return (first_identifier + finger_count) / finger_count - 1;
}

struct ButtonState {
    UInt16 value = 0;      // current.value
    UInt16 last = 0;       // last.value
};

static void update(ButtonState& s, UInt16 value) {
    s.last = s.value;
    s.value = value;
}

// setButtonState()
static void setButtonState(ButtonState& state, UInt32 bit, UInt32 value) {
    UInt32 buttonMask = (1U << bit);

    if (value != 0) {
        UInt16 v = (state.value |= buttonMask);
        update(state, v);
    } else {
        UInt16 v = (state.value &= ~buttonMask);
        update(state, v);
    }
}

struct Buttons {
    ButtonState physical, external;
    bool has_secondary_button = false;
};

// setButtonStateForUsage()
static void setButtonStateForUsage(Buttons& b, UInt32 usage, UInt32 value) {
    if (usage == kHIDUsage_Button_1) {
        setButtonState(b.physical, 0, value);
    } else if (usage <= kHIDUsage_Button_3) {
        b.has_secondary_button = true;
        setButtonState(b.external, usage - kHIDUsage_Button_2, value);
    }
}

} // namespace ref

#endif
