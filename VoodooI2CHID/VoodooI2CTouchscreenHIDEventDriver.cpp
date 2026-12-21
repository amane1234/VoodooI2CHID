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

/* Check if the first set of coordinates is within fat finger distance of the second set
 */
static bool isCloseTo(IOFixed x, IOFixed y, IOFixed other_x, IOFixed other_y) {
   SInt64 diff_x = static_cast<SInt64>(x) - other_x;
   SInt64 diff_y = static_cast<SInt64>(y) - other_y;
   // Bound before squaring, including for malformed coordinates.
   if (diff_x <= -1500 || diff_x >= 1500 || diff_y <= -1500 || diff_y >= 1500)
       return false;
   return  (diff_x * diff_x) +
           (diff_y * diff_y) <
           FAT_FINGER_ZONE;
}

OSDefineMetaClassAndStructors(VoodooI2CTouchscreenHIDEventDriver, VoodooI2CMultitouchHIDEventDriver);

// Override of VoodooI2CMultitouchHIDEventDriver

bool VoodooI2CTouchscreenHIDEventDriver::checkFingerTouch(AbsoluteTime timestamp, VoodooI2CMultitouchEvent event) {
    absolutetime_to_nanoseconds(timestamp, &last_interaction_time);
    
    // Avoid phantom clicks happening after scrolling
    if ((last_interaction_time - last_multitouch_interaction_time) < MULTITOUCH_TIMEOUT) {
        return false;
    }

    if (!event.transducers)
        return false;

    // Inspect the available collections; ContactCount is optional.
    for (unsigned int index = 0; index < event.transducers->getCount(); index++) {
        VoodooI2CDigitiserTransducer* transducer = OSDynamicCast(VoodooI2CDigitiserTransducer, event.transducers->getObject(index));

        if (transducer && transducer->type == kDigitiserTransducerFinger && transducer->tip_switch.value() &&
            transducer->logical_max_x > 0 && transducer->logical_max_y > 0) {
            IOFixed x;
            IOFixed y;
            getCoordinates(transducer, &x, &y);

            if (
                isCloseTo(x, y, last_click_x, last_click_y) &&
                (last_interaction_time - last_click_time) <= DOUBLE_CLICK_TIME
            ) {
                // Double click start
                // If we're clicking again where we just clicked, precisely position the pointer where it was before
                x = last_click_x;
                y = last_click_y;
            }

            if (!is_finger_down) {
                is_finger_down = true;
                touch_start_time = last_interaction_time;
                touch_start_x = x;
                touch_start_y = y;
            } else if (!is_dragging) {
                bool interaction_is_close_to_start = isCloseTo(x, y, touch_start_x, touch_start_y);

                if (
                    !is_right_clicking &&
                     interaction_is_close_to_start &&
                    (last_interaction_time - touch_start_time) >= RIGHT_CLICK_TIME
                ) {
                    // Right click start
                    dispatchDigitizerEventWithTiltOrientation(timestamp, transducer->secondary_id, transducer->type, 0x1, RIGHT_CLICK, x, y);
                    dispatchDigitizerEventWithTiltOrientation(timestamp, transducer->secondary_id, transducer->type, 0x1, HOVER, x, y);
                    is_right_clicking = true;
                }

                if (is_right_clicking) {
                    // Continue right click
                    if (interaction_is_close_to_start) {
                        // Adopt the location of the touch start so we don't stray and close the right click menu
                        x = touch_start_x;
                        y = touch_start_y;
                    }
                    else {
                        // Track if we moved after the right click so we know if we need to click again on release
                        moved_during_right_click = true;
                    }
                } else {
                    // Check for drag start
                    if (!is_dragging && !drag_start_requested && !interaction_is_close_to_start) {
                        scheduleDragStart();
                        drag_start_requested = true;
                    }
                }
            }

            finger_interaction = HOVER;
            if (is_dragging) {
                finger_interaction = LEFT_CLICK;
            }

            dispatchDigitizerEventWithTiltOrientation(timestamp, transducer->secondary_id, transducer->type, 0x1, finger_interaction, x, y);

            // Track last ID and coordinates so that we can send the finger lift event after our watch dog timeout.
            last_x = x;
            last_y = y;
            last_id = transducer->secondary_id;

            scheduleClick();

            return true;
        }
    }
    return false;
}

void VoodooI2CTouchscreenHIDEventDriver::getCoordinates(VoodooI2CDigitiserTransducer* transducer, IOFixed* x, IOFixed* y) {
    // Convert logical coordinates to IOFixed and Scaled;
    *x = ((transducer->coordinates.x.value() * 1.0f) / transducer->logical_max_x) * 65535;
    *y = ((transducer->coordinates.y.value() * 1.0f) / transducer->logical_max_y) * 65535;

    checkRotation(x, y);
}

void VoodooI2CTouchscreenHIDEventDriver::checkRotation(IOFixed* x, IOFixed* y) {
    if (active_framebuffer) {
        if (current_rotation & kIOFBSwapAxes) {
            IOFixed old_x = *x;
            *x = *y;
            *y = old_x;
        }
        if (current_rotation & kIOFBInvertX)
            *x = 65535 - *x;
        if (current_rotation & kIOFBInvertY)
            *y = 65535 - *y;
    }
}

IOReturn VoodooI2CTouchscreenHIDEventDriver::parseElements(UInt32) {
    return super::parseElements(kHIDUsage_Dig_TouchScreen);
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

        if (stylus && stylus->type == kDigitiserTransducerStylus && !stylus->in_range && stylus_buttons != HOVER) {
            // The pen left while pressed (a quick lift can skip the hover reports). An event that is out of range does
            // not release the button, so end the press where it was.
            stylus_buttons = HOVER;
            dispatchDigitizerEventWithTiltOrientation(timestamp, stylus->secondary_id, stylus->type, 0x1, HOVER, last_stylus_x, last_stylus_y);
        }

        if (stylus && stylus->type == kDigitiserTransducerStylus && stylus->in_range &&
            stylus->logical_max_x > 0 && stylus->logical_max_y > 0) {
            IOFixed x = ((stylus->coordinates.x.value() * 1.0f) / stylus->logical_max_x) * 65535;
            IOFixed y = ((stylus->coordinates.y.value() * 1.0f) / stylus->logical_max_y) * 65535;
            IOFixed z = stylus->logical_max_z > 0 ? ((stylus->coordinates.z.value() * 1.0f) / stylus->logical_max_z) * 65535 : 0;
            IOFixed stylus_pressure = stylus->pressure_physical_max > 0 ? ((stylus->tip_pressure.value() * 1.0f) / stylus->pressure_physical_max) * 65535 : 0;
            
            checkRotation(&x, &y);

            // The pen takes over from a finger (or the palm): without this its watchdog clicked at the old position
            if (is_finger_down)
                cancelFingerTouch(timestamp);

            last_stylus_x = x;
            last_stylus_y = y;

            if (stylus->barrel_switch.value() != HOVER && stylus->barrel_switch.value() != RIGHT_CLICK && (stylus->barrel_switch.value()-barrel_switch_offset) != RIGHT_CLICK)
                barrel_switch_offset = stylus->barrel_switch.value();
            if (stylus->eraser.value() != HOVER && stylus->eraser.value() != RIGHT_CLICK && (stylus->eraser.value()-eraser_switch_offset) != ERASE)
                eraser_switch_offset = stylus->eraser.value();
            
            stylus_buttons = stylus->tip_switch.value();
            
            if (stylus->barrel_switch.value() == RIGHT_CLICK || (stylus->barrel_switch.value() - barrel_switch_offset) == RIGHT_CLICK) {
                stylus_buttons = RIGHT_CLICK;
            }
            
            if (stylus->eraser.value() == ERASE || (stylus->eraser.value() - eraser_switch_offset) == ERASE) {
                stylus_buttons = ERASE;
            }
            
            dispatchDigitizerEventWithTiltOrientation(timestamp, stylus->secondary_id, stylus->type, stylus->in_range, stylus_buttons, x, y, z, stylus_pressure, stylus_barrel_pressure, stylus_twist, stylus_x_tilt, stylus_y_tilt);

            return true;
        }
    }
    
    return false;
}

void VoodooI2CTouchscreenHIDEventDriver::fingerLift() {
    //  Here we execute a single touch pointer lift event.  Finger based digitizer events have no in_range
    // component.  Greater accuracy / error rejection is achieved by filtering by tip_switch vs transducer id in the
    //  checkFingerTouch function, however, this has the side effect of not releasing the pointer.  This watchdog
    //  timer is needed regardless so the pointer release is best done here.
    
    uint64_t now_abs;
    clock_get_uptime(&now_abs);

    if (!is_dragging && (!is_right_clicking || moved_during_right_click)) {
        dispatchDigitizerEventWithTiltOrientation(now_abs, last_id, kDigitiserTransducerFinger, 0x1, LEFT_CLICK, last_x, last_y);
    }
    dispatchDigitizerEventWithTiltOrientation(now_abs, last_id, kDigitiserTransducerFinger, 0x1, HOVER, last_x, last_y);
    
    last_click_x = last_x;
    last_click_y = last_y;
    absolutetime_to_nanoseconds(now_abs, &last_click_time);

    resetTouch();
    resetScroll();
}

void VoodooI2CTouchscreenHIDEventDriver::resetTouch() {
    if (drag_timer_source)
        drag_timer_source->cancelTimeout();
    is_finger_down = false;
    is_right_clicking = false;
    moved_during_right_click = false;
    is_dragging = false;
    drag_start_requested = false;
}

void VoodooI2CTouchscreenHIDEventDriver::cancelFingerTouch(AbsoluteTime timestamp) {
    if (timer_source)
        timer_source->cancelTimeout();

    // A drag holds the button down, and only the watchdog that was just cancelled would have released it
    if (is_dragging)
        dispatchDigitizerEventWithTiltOrientation(timestamp, last_id, kDigitiserTransducerFinger, 0x1, HOVER, last_x, last_y);

    resetTouch();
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
            // The stylus driver has no multitouch interface
            rotation_published = !multitouch_interface || multitouch_interface->setProperty(kIOFBTransformKey, rotation, 8);
        }
    }
}

void VoodooI2CTouchscreenHIDEventDriver::forwardReport(VoodooI2CMultitouchEvent event, AbsoluteTime timestamp) {
    if (!timer_source || !drag_timer_source || !scroll_timer_source ||
        !multitouch_interface || !event.transducers)
        return;

    updateRotation();

    if (event.contact_count) {
        // Send multitouch information to the multitouch interface

        if (event.contact_count >= 2) {
            // Immediately cancel any outstanding click
            cancelFingerTouch(timestamp);

            absolutetime_to_nanoseconds(timestamp, &last_multitouch_interaction_time);

            if (event.contact_count == 2) {
                if (!is_scrolling) {
                    scrollPosition(timestamp, event);
                }
                scheduleScrollEnd();
            }

            multitouch_interface->handleInterruptReport(event, timestamp);
        } else {
            // Process single touch data
            if (!checkStylus(timestamp, event)) {
                if (!checkFingerTouch(timestamp, event))
                    multitouch_interface->handleInterruptReport(event, timestamp);
            }
        }
    } else {
        // The sticky fingers timer releases the contacts with an event without any
        multitouch_interface->handleInterruptReport(event, timestamp);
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

void VoodooI2CTouchscreenHIDEventDriver::scrollPosition(AbsoluteTime timestamp, VoodooI2CMultitouchEvent event) {
    // The two fingers that touch are not always the first two transducers: a device that reports one finger at a time
    // is sorted by contact identifier, and the others keep their last position
    VoodooI2CDigitiserTransducer* fingers[2] = {};
    unsigned int found = 0;

    for (unsigned int index = 0; index < event.transducers->getCount() && found < 2; index++) {
        VoodooI2CDigitiserTransducer* candidate = OSDynamicCast(VoodooI2CDigitiserTransducer, event.transducers->getObject(index));

        if (candidate && candidate->type == kDigitiserTransducerFinger && candidate->tip_switch.value() &&
            candidate->logical_max_x > 0 && candidate->logical_max_y > 0)
            fingers[found++] = candidate;
    }

    if (found < 2)
        return;

    VoodooI2CDigitiserTransducer* transducer = fingers[0];

    IOFixed x = ((transducer->coordinates.x.value() * 1.0f) / transducer->logical_max_x) * 65535;
    IOFixed y = ((transducer->coordinates.y.value() * 1.0f) / transducer->logical_max_y) * 65535;
    
    transducer = fingers[1];

    IOFixed x2 = ((transducer->coordinates.x.value() * 1.0f) / transducer->logical_max_x) * 65535;
    IOFixed y2 = ((transducer->coordinates.y.value() * 1.0f) / transducer->logical_max_y) * 65535;
    
    IOFixed cursor_x = (x+x2)/2;
    IOFixed cursor_y = (y+y2)/2;
    
    checkRotation(&cursor_x, &cursor_y);
    
    dispatchDigitizerEventWithTiltOrientation(timestamp, transducer->secondary_id, transducer->type, 0x1, HOVER, cursor_x, cursor_y);

    last_x = cursor_x;
    last_y = cursor_y;
    last_id = transducer->secondary_id;
    
    is_scrolling = true;
}

void VoodooI2CTouchscreenHIDEventDriver::dragStart() {
    // Start dragging where the interaction began
    uint64_t now_abs;
    clock_get_uptime(&now_abs);
    dispatchDigitizerEventWithTiltOrientation(now_abs, last_id, kDigitiserTransducerFinger, 0x1, LEFT_CLICK, touch_start_x, touch_start_y);
    is_dragging = true;
}

void VoodooI2CTouchscreenHIDEventDriver::resetScroll() {
    is_scrolling = false;
}

void VoodooI2CTouchscreenHIDEventDriver::scheduleClick() {
    timer_source->setTimeoutMS(FINGER_LIFT_DELAY);
}

void VoodooI2CTouchscreenHIDEventDriver::scheduleDragStart() {
    drag_timer_source->setTimeoutMS(DRAG_START_DELAY);
}

void VoodooI2CTouchscreenHIDEventDriver::scheduleScrollEnd() {
    scroll_timer_source->setTimeoutMS(FINGER_LIFT_DELAY);
}
