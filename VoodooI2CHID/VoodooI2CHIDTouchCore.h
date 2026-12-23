//
//  VoodooI2CHIDTouchCore.h
//  VoodooI2CHID
//
//  The gestures of VoodooI2CTouchscreenHIDEventDriver: tap, double tap, hold for a right click, drag, two finger
//  scroll and the pen. Implemented in VoodooI2CHIDCoreRust (src/touch.rs). Each call updates the state and returns
//  what the driver has to do, in order: pointer events to dispatch and timers to arm or cancel. Nothing calls back.
//

#ifndef VoodooI2CHIDTouchCore_h
#define VoodooI2CHIDTouchCore_h

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Zero it before the first call. Coordinates are IOFixed in 0 ... 65535, times are nanoseconds. */
typedef struct {
    uint64_t last_multitouch_interaction_time;
    uint64_t last_interaction_time;
    uint64_t touch_start_time;
    uint64_t last_click_time;
    int32_t last_x, last_y;
    int32_t last_stylus_x, last_stylus_y;
    int32_t last_click_x, last_click_y;
    int32_t touch_start_x, touch_start_y;
    uint32_t finger_interaction;
    uint32_t stylus_buttons;
    uint32_t barrel_switch_offset;
    uint32_t eraser_switch_offset;
    int32_t last_id;
    uint8_t rotation;   /* kIOFBSwapAxes | kIOFBInvertX | kIOFBInvertY of the display; set by the driver */
    bool is_finger_down;
    bool is_right_clicking;
    bool moved_during_right_click;
    bool is_dragging;
    bool drag_start_requested;
    bool is_scrolling;  /* the driver clears it when the scroll timer fires */
} i2chid_touch_state;

/* A finger that is on the surface, with a positive logical maximum on both axes */
typedef struct {
    uint16_t x, y;
    int32_t logical_max_x, logical_max_y;
    uint16_t id;
} i2chid_touch_contact;

/* A stylus transducer as last reported */
typedef struct {
    uint16_t x, y, z;
    uint16_t tip_pressure, tip_switch, barrel_switch, eraser;
    uint16_t id;
    int32_t logical_max_x, logical_max_y, logical_max_z, pressure_max;
    bool in_range;
} i2chid_touch_pen;

#define I2CHID_TOUCH_DISPATCH 0
#define I2CHID_TOUCH_ARM      1
#define I2CHID_TOUCH_CANCEL   2

#define I2CHID_TOUCH_CLICK_TIMER  0
#define I2CHID_TOUCH_DRAG_TIMER   1
#define I2CHID_TOUCH_SCROLL_TIMER 2

typedef struct {
    uint8_t kind;           /* I2CHID_TOUCH_DISPATCH, _ARM or _CANCEL */
    uint8_t timer;          /* _ARM and _CANCEL */
    bool pen;               /* dispatch with the barrel pressure, twist and tilt of the stylus */
    uint32_t milliseconds;  /* _ARM */
    uint32_t type, id, buttons;
    int32_t x, y, z, pressure;
} i2chid_touch_action;

typedef struct {
    uint32_t count;
    i2chid_touch_action action[8];
} i2chid_touch_actions;

/* A report with one contact. contact is NULL if no finger is on the surface. False: not handled as a touch. */
bool i2chid_touch_finger_report(i2chid_touch_state* state, uint64_t now_ns, const i2chid_touch_contact* contact,
                                i2chid_touch_actions* actions);
/* A report with two or more contacts; fingers holds the first (up to two) that are on the surface */
void i2chid_touch_multi_finger(i2chid_touch_state* state, uint64_t now_ns, uint32_t contact_count,
                               const i2chid_touch_contact* fingers, uint32_t finger_count, i2chid_touch_actions* actions);
/* One stylus of a report. True: the pen is in range and the report is handled. */
bool i2chid_touch_pen_report(i2chid_touch_state* state, const i2chid_touch_pen* pen, i2chid_touch_actions* actions);
/* The click timer fired: the finger was lifted */
void i2chid_touch_lift(i2chid_touch_state* state, uint64_t now_ns, i2chid_touch_actions* actions);
/* The drag timer fired */
void i2chid_touch_drag(i2chid_touch_state* state, i2chid_touch_actions* actions);

#ifdef __cplusplus
}
#endif

#endif /* VoodooI2CHIDTouchCore_h */
