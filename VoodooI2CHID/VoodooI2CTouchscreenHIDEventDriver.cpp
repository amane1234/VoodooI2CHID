//
//  VoodooI2CTouchscreenHIDEventDriver.cpp
//  VoodooI2CHID
//
//  Created by blankmac on 9/30/17.
//  Copyright © 2017 Alexandre Daoud. All rights reserved.
//

#include "VoodooI2CTouchscreenHIDEventDriver.hpp"

#include <IOKit/hid/IOHIDInterface.h>

#define super VoodooI2CMultitouchHIDEventDriver

OSDefineMetaClassAndStructors(VoodooI2CTouchscreenHIDEventDriver, VoodooI2CMultitouchHIDEventDriver);

// Override of VoodooI2CMultitouchHIDEventDriver

// [gestures]  Tests/TouchDiff.cpp compiles the code between these two markers (see Tests/Makefile).
// The gestures themselves are in Rust (VoodooI2CHIDTouchCore.h); here the transducers are read and the result is done.

/* The first fingers on the surface. A device that reports one finger at a time is sorted by contact identifier, and
 * the others keep their last position, so these are not always the first transducers. */
static UInt32 findContacts(OSArray* transducers, i2chid_touch_contact* contacts, UInt32 limit) {
    UInt32 found = 0;

    for (unsigned int index = 0; index < transducers->getCount() && found < limit; index++) {
        VoodooI2CDigitiserTransducer* transducer = OSDynamicCast(VoodooI2CDigitiserTransducer, transducers->getObject(index));

        if (transducer && transducer->type == kDigitiserTransducerFinger && transducer->tip_switch.value() &&
            transducer->logical_max_x > 0 && transducer->logical_max_y > 0)
            contacts[found++] = {transducer->coordinates.x.value(), transducer->coordinates.y.value(),
                                 transducer->logical_max_x, transducer->logical_max_y, transducer->secondary_id};
    }
    return found;
}

void VoodooI2CTouchscreenHIDEventDriver::perform(AbsoluteTime timestamp, const i2chid_touch_actions& actions) {
    IOTimerEventSource* const timers[] = {timer_source, drag_timer_source, scroll_timer_source};

    for (UInt32 i = 0; i < actions.count; ++i) {
        const i2chid_touch_action& action = actions.action[i];

        if (action.kind == I2CHID_TOUCH_DISPATCH) {
            // Every gesture event is in range: an event out of range does not release the button
            if (action.pen)
                dispatchDigitizerEventWithTiltOrientation(timestamp, action.id, action.type, 0x1, action.buttons, action.x, action.y, action.z, action.pressure, stylus_barrel_pressure, stylus_twist, stylus_x_tilt, stylus_y_tilt);
            else
                dispatchDigitizerEventWithTiltOrientation(timestamp, action.id, action.type, 0x1, action.buttons, action.x, action.y);
        } else if (IOTimerEventSource* timer = timers[action.timer]) {
            if (action.kind == I2CHID_TOUCH_ARM)
                timer->setTimeoutMS(action.milliseconds);
            else
                timer->cancelTimeout();
        }
    }
}

bool VoodooI2CTouchscreenHIDEventDriver::checkFingerTouch(AbsoluteTime timestamp, VoodooI2CMultitouchEvent event) {
    uint64_t now_ns;
    absolutetime_to_nanoseconds(timestamp, &now_ns);

    // Inspect the available collections; ContactCount is optional.
    i2chid_touch_contact contact;
    const bool found = event.transducers && findContacts(event.transducers, &contact, 1);

    i2chid_touch_actions actions;
    const bool handled = i2chid_touch_finger_report(&touch, now_ns, found ? &contact : nullptr, &actions);
    perform(timestamp, actions);
    return handled;
}

bool VoodooI2CTouchscreenHIDEventDriver::checkStylus(AbsoluteTime timestamp, VoodooI2CMultitouchEvent event) {
    //  Check the current transducers for stylus operation, dispatch the pointer events and return true.
    //  At this time, Apple has removed all methods of handling additional information from the event driver.  Only x, y, buttonstate, and
    //  inrange are valid for macOS Sierra +.  10.11 still makes use of extended functions.

    if (!event.transducers)
        return false;

    // parseElements() puts the only stylus at index zero in our own array.
    // A caller supplying its own transducers may use a different order.
    unsigned int count = event.transducers->getCount();
    if (event.transducers == digitiser.transducers && count > 1)
        count = 1;

    for (unsigned int index = 0; index < count; ++index) {
        auto* stylus = OSDynamicCast(VoodooI2CDigitiserStylus, event.transducers->getObject(index));

        if (!stylus || stylus->type != kDigitiserTransducerStylus)
            continue;

        const i2chid_touch_pen pen = {
            stylus->coordinates.x.value(), stylus->coordinates.y.value(), stylus->coordinates.z.value(),
            stylus->tip_pressure.value(), stylus->tip_switch.value(), stylus->barrel_switch.value(), stylus->eraser.value(),
            stylus->secondary_id,
            stylus->logical_max_x, stylus->logical_max_y, stylus->logical_max_z, stylus->pressure_physical_max,
            stylus->in_range,
        };
        i2chid_touch_actions actions;
        const bool handled = i2chid_touch_pen_report(&touch, &pen, &actions);
        perform(timestamp, actions);
        if (handled)
            return true;
    }

    return false;
}

void VoodooI2CTouchscreenHIDEventDriver::fingerLift() {
    //  Here we execute a single touch pointer lift event.  Finger based digitizer events have no in_range
    // component.  Greater accuracy / error rejection is achieved by filtering by tip_switch vs transducer id in the
    //  checkFingerTouch function, however, this has the side effect of not releasing the pointer.  This watchdog
    //  timer is needed regardless so the pointer release is best done here.

    uint64_t now_abs;
    uint64_t now_ns;
    clock_get_uptime(&now_abs);
    absolutetime_to_nanoseconds(now_abs, &now_ns);

    i2chid_touch_actions actions;
    i2chid_touch_lift(&touch, now_ns, &actions);
    perform(now_abs, actions);
}

void VoodooI2CTouchscreenHIDEventDriver::forwardReport(VoodooI2CMultitouchEvent event, AbsoluteTime timestamp) {
    if (!timer_source || !drag_timer_source || !scroll_timer_source ||
        !multitouch_interface || !event.transducers)
        return;

    updateRotation();

    if (event.contact_count >= 2) {
        // Cancels a pending click; with two contacts it also places the pointer for scrolling
        uint64_t now_ns;
        absolutetime_to_nanoseconds(timestamp, &now_ns);

        i2chid_touch_contact contacts[2];
        const UInt32 found = findContacts(event.transducers, contacts, 2);

        i2chid_touch_actions actions;
        i2chid_touch_multi_finger(&touch, now_ns, event.contact_count, contacts, found, &actions);
        perform(timestamp, actions);
    } else if (event.contact_count) {
        // Process single touch data
        if (checkStylus(timestamp, event) || checkFingerTouch(timestamp, event))
            return;
    }

    // Send multitouch information to the multitouch interface. The sticky fingers timer releases the contacts
    // with an event without any.
    multitouch_interface->handleInterruptReport(event, timestamp);
}

void VoodooI2CTouchscreenHIDEventDriver::dragStart() {
    uint64_t now_abs;
    clock_get_uptime(&now_abs);

    i2chid_touch_actions actions;
    i2chid_touch_drag(&touch, &actions);
    perform(now_abs, actions);
}

void VoodooI2CTouchscreenHIDEventDriver::resetScroll() {
    touch.is_scrolling = false;
}
// [end of gestures]

IOReturn VoodooI2CTouchscreenHIDEventDriver::parseElements(UInt32) {
    return super::parseElements(kHIDUsage_Dig_TouchScreen);
}

IOFramebuffer* VoodooI2CTouchscreenHIDEventDriver::getFramebuffer() {
    IORegistryEntry* display = NULL;
    IOFramebuffer* framebuffer = NULL;
    
    OSDictionary *match = serviceMatching("IODisplay");
    OSIterator *iterator = getMatchingServices(match);

    if (iterator) {
        display = OSDynamicCast(IORegistryEntry, iterator->getNextObject());
        
        if (display) {
            IORegistryEntry *parent = display->getParentEntry(gIOServicePlane);
            IORegistryEntry *entry = parent ? parent->getParentEntry(gIOServicePlane) : NULL;
            if (entry)
                framebuffer = reinterpret_cast<IOFramebuffer*>(entry->metaCast("IOFramebuffer"));
            // Before the iterator, which may hold the last reference to the display, is gone
            if (framebuffer)
                framebuffer->retain();
        }
        
        iterator->release();
    }
    
    OSSafeReleaseNULL(match);

    return framebuffer;
}

void VoodooI2CTouchscreenHIDEventDriver::updateRotation() {
    if (!active_framebuffer)
        active_framebuffer = getFramebuffer();

    if (active_framebuffer) {
        OSObject* transform = active_framebuffer->copyProperty(kIOFBTransformKey);
        OSNumber* number = OSDynamicCast(OSNumber, transform);
        const UInt8 rotation = number ? number->unsigned8BitValue() / 0x10 : 0;
        OSSafeReleaseNULL(transform);
        if (!rotation_published || rotation != current_rotation) {
            current_rotation = rotation;
            touch.rotation = rotation;
            // The stylus driver has no multitouch interface
            rotation_published = !multitouch_interface || multitouch_interface->setProperty(kIOFBTransformKey, rotation, 8);
        }
    }
}

bool VoodooI2CTouchscreenHIDEventDriver::handleStart(IOService* provider) {
    rotation_published = false;
    if (!super::handleStart(provider))
        return false;
    
    work_loop = getWorkLoop();
    if (!work_loop) {
        IOLog("%s::Unable to get workloop\n", getName());
        goto fail;
    }
    
    work_loop->retain();
    
    timer_source = IOTimerEventSource::timerEventSource(this, OSMemberFunctionCast(IOTimerEventSource::Action, this, &VoodooI2CTouchscreenHIDEventDriver::fingerLift));
    
    if (!timer_source || work_loop->addEventSource(timer_source) != kIOReturnSuccess) {
        IOLog("%s::Could not add timer source to work loop\n", getName());
        goto fail;
    }
    
    drag_timer_source = IOTimerEventSource::timerEventSource(this, OSMemberFunctionCast(IOTimerEventSource::Action, this, &VoodooI2CTouchscreenHIDEventDriver::dragStart));

    if (!drag_timer_source || work_loop->addEventSource(drag_timer_source) != kIOReturnSuccess) {
        IOLog("%s::Could not add timer source to work loop\n", getName());
        goto fail;
    }
    
    scroll_timer_source = IOTimerEventSource::timerEventSource(this, OSMemberFunctionCast(IOTimerEventSource::Action, this, &VoodooI2CTouchscreenHIDEventDriver::resetScroll));

    if (!scroll_timer_source || work_loop->addEventSource(scroll_timer_source) != kIOReturnSuccess) {
        IOLog("%s::Could not add timer source to work loop\n", getName());
        goto fail;
    }

    active_framebuffer = getFramebuffer();

    return true;
fail:
    handleStop(provider);
    return false;
}

void VoodooI2CTouchscreenHIDEventDriver::handleStop(IOService* provider) {
    // Still open when a start failed: no report may use the timers from here on
    if (hid_interface) {
        hid_interface->close(this);
        hid_interface = NULL;
    }

    IOTimerEventSource** timers[] = { &timer_source, &drag_timer_source, &scroll_timer_source };
    for (unsigned int i = 0; i < 3; ++i) {
        IOTimerEventSource* timer = *timers[i];
        if (!timer)
            continue;
        timer->cancelTimeout();
        timer->disable();
        if (timer->getWorkLoop())
            timer->getWorkLoop()->removeEventSource(timer);
        OSSafeReleaseNULL(*timers[i]);
    }

    OSSafeReleaseNULL(work_loop);
    
    if (active_framebuffer) {
        OSSafeReleaseNULL(active_framebuffer);
    }
    
    super::handleStop(provider);
}
