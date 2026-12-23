//
//  VoodooI2CTouchscreenHIDEventDriver.hpp
//  VoodooI2CHID
//
//  Created by blankmac on 9/30/17.
//  Copyright © 2017 Alexandre Daoud. All rights reserved.
//

#ifndef VoodooI2CTouchscreenHIDEventDriver_hpp
#define VoodooI2CTouchscreenHIDEventDriver_hpp

#include <IOKit/IOLib.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/graphics/IOFramebuffer.h>
#include <IOKit/graphics/IODisplay.h>

#include "../../../Multitouch Support/VoodooI2CDigitiserStylus.hpp"
#include "../../../Multitouch Support/VoodooI2CMultitouchInterface.hpp"
#include "../../../Multitouch Support/MultitouchHelpers.hpp"


#include "VoodooI2CMultitouchHIDEventDriver.hpp"
#include "VoodooI2CHIDTouchCore.h"

/* Implements an HID Event Driver for touchscreen devices as well as stylus input.
 */

class EXPORT VoodooI2CTouchscreenHIDEventDriver : public VoodooI2CMultitouchHIDEventDriver {
    OSDeclareDefaultStructors(VoodooI2CTouchscreenHIDEventDriver);
    
 public:
    /* Checks the event contact count and if finger touches >= 2 are detected, the event is immediately dispatched
     * to the multitouch engine interface.  The 'else' convention used vs 'elseif' is intentional and results in
     * smoother gesture recognition and execution.  If single touch is detected, first the transducer is checked for stylus operation
     * and if false, the transducer is checked for finger touch.
     *
     * @inherit
     */
    void forwardReport(VoodooI2CMultitouchEvent event, AbsoluteTime timestamp) override;
    
    /* @inherit */
    bool handleStart(IOService* provider) override;
    
    /* @inherit */
    void handleStop(IOService* provider) override;
    
 protected:
    /* The transducer is checked for stylus operation and pointer event dispatched.  x,y,z & pressure information is
     * obtained in a logical format and converted to IOFixed variables.
     *
     * @timestamp The timestamp of the current event being processed
     *
     * @event The current event
     */

    bool checkStylus(AbsoluteTime timestamp, VoodooI2CMultitouchEvent event);

    /* Reads the rotation of the display, which <checkRotation> applies to the coordinates */
    void updateRotation();
    
    /*
     * Overriden to only check for kHIDUsage_Dig_TouchScreen
     */
    IOReturn parseElements(UInt32) override;

 private:
    IOWorkLoop *work_loop;
    IOTimerEventSource *timer_source;
    IOTimerEventSource *drag_timer_source;
    IOTimerEventSource *scroll_timer_source;
    
    IOFramebuffer* active_framebuffer;
    UInt8 current_rotation = 0;
    bool rotation_published = false;
    
    /* Gesture state, see VoodooI2CHIDTouchCore.h */
    i2chid_touch_state touch = {};
    
    /* Checks if a finger touch is single or multi and branches accordingly
     *
     * @timestamp The timestamp of the current event being processed
     * @event The current event
     * @return `true` if we got a finger touch event, `false` otherwise
     */
    bool checkFingerTouch(AbsoluteTime timestamp, VoodooI2CMultitouchEvent event);

    /* Dispatches the events and sets the timers a gesture asks for */
    void perform(AbsoluteTime timestamp, const i2chid_touch_actions& actions);
    
    /* Execute a singletouch finger based pointer click and lift event */
    void fingerLift();

    /* Start dragging */
    void dragStart();

    /* End scrolling dragging */
    void resetScroll();

    IOFramebuffer* getFramebuffer();
    
};
#endif /* VoodooI2CTouchscreenHIDEventDriver_hpp */
