//
//  VoodooI2CPrecisionTouchpadHIDEventDriver.cpp
//  VoodooI2CHID
//
//  Created by Alexandre on 21/09/2017.
//  Copyright © 2017 Alexandre Daoud. All rights reserved.
//

#include "VoodooI2CPrecisionTouchpadHIDEventDriver.hpp"

#include <IOKit/hid/IOHIDInterface.h>

#define super VoodooI2CMultitouchHIDEventDriver
OSDefineMetaClassAndStructors(VoodooI2CPrecisionTouchpadHIDEventDriver, VoodooI2CMultitouchHIDEventDriver);

void VoodooI2CPrecisionTouchpadHIDEventDriver::enterPrecisionTouchpadMode() {
    ready = false;

    // input_mode is set by parseElements() in handleStart(), before the power driver is
    // registered, and is never cleared, so it cannot appear later. handleStart() fails
    // without it; this guard only keeps a stray call from dereferencing NULL.
    if (!digitiser.input_mode) {
        IOLog("%s::%s No Input Mode element, cannot enter Precision Touchpad Mode\n", getName(), name);
        return;
    }

    UInt8 inputMode[] = { INPUT_MODE_TOUCHPAD };
    OSData *value;

    // Linux hid-multitouch sets Latency Mode to high (power saving) when the touchpad
    // is closed, which happens at every shutdown, and the touchpad keeps it while it
    // stays powered. Windows and Linux set it back to normal (0) when they start.
    if (digitiser.latency_mode) {
        UInt8 normal[] = { 0 };
        value = OSData::withBytes(normal, sizeof(normal));
        if (value)
            digitiser.latency_mode->setDataValue(value);
        OSSafeReleaseNULL(value);
    }

    // Use setDataValue as it does not check for duplicate writes
    value = OSData::withBytes(inputMode, sizeof(inputMode));
    if (!value) {
        IOLog("%s::%s Could not allocate the Input Mode report\n", getName(), name);
        return;
    }
    digitiser.input_mode->setDataValue(value);
    OSSafeReleaseNULL(value);

    // Some touchpads (e.g. Samsung Galaxy Book3 IMG4100) power up with surface and button
    // reporting off and stay silent in PTP mode until the host turns them on, like Windows and Linux do.
    UInt8 on[] = { 1 };
    if (digitiser.surface_switch) {
        value = OSData::withBytes(on, sizeof(on));
        if (value)
            digitiser.surface_switch->setDataValue(value);
        OSSafeReleaseNULL(value);
    }
    if (digitiser.button_switch) {
        value = OSData::withBytes(on, sizeof(on));
        if (value)
            digitiser.button_switch->setDataValue(value);
        OSSafeReleaseNULL(value);
    }
    ready = true;
}

void VoodooI2CPrecisionTouchpadHIDEventDriver::handleInterruptReport(AbsoluteTime timestamp, IOMemoryDescriptor *report, IOHIDReportType report_type, UInt32 report_id) {
    if (!ready)
        return;

    super::handleInterruptReport(timestamp, report, report_type, report_id);
}

bool VoodooI2CPrecisionTouchpadHIDEventDriver::handleStart(IOService* provider) {
    if (!super::handleStart(provider))
        return false;

    if (!digitiser.input_mode)
        goto fail;

    IOLog("%s::%s Putting device into Precision Touchpad Mode\n", getName(), name);

    enterPrecisionTouchpadMode();
    if (ready)
        return true;
fail:
    if (hid_interface) {
        hid_interface->close(this);
        hid_interface = NULL;
    }
    super::handleStop(provider);
    return false;
}

IOReturn VoodooI2CPrecisionTouchpadHIDEventDriver::parseElements(UInt32) {
    return super::parseElements(kHIDUsage_Dig_TouchPad);
}

IOReturn VoodooI2CPrecisionTouchpadHIDEventDriver::setPowerState(unsigned long whichState, IOService* whatDevice) {
    // The return value is an acknowledgement delay in microseconds, not an IOReturn
    if (whatDevice != this)
        return kIOPMAckImplied;
    if (!whichState) {
        if (awake)
            awake = false;
        ready = false;
    } else {
        if (!awake) {
            ready = false;
            IOSleep(10);
            enterPrecisionTouchpadMode();

            awake = true;
        }
    }
    return kIOPMAckImplied;
}
