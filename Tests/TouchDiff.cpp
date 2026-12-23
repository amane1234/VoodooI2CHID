// Runs the gesture functions of VoodooI2CTouchscreenHIDEventDriver as they are now (TouchGlue.inc, cut from the
// driver by the Makefile, over the Rust state machine) and as they were (TouchReference.hpp) on the same random
// reports and timer firings, and compares everything they do. Build and run with `make test-rust`.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include <array>
#include <vector>

#include "VoodooI2CHIDTouchCore.h"

// ---- stand-ins for IOKit and the transducers ----

typedef int32_t IOFixed;
typedef int32_t SInt32;
typedef int64_t SInt64;
typedef uint32_t UInt32;
typedef uint16_t UInt16;
typedef uint8_t UInt8;
typedef uint64_t UInt64;
typedef uint64_t AbsoluteTime;

static uint64_t clock_now;
static void absolutetime_to_nanoseconds(uint64_t time, uint64_t* out) { *out = time; }
static void clock_get_uptime(uint64_t* out) { *out = clock_now; }

enum DigitiserTransducerType { kDigitiserTransducerFinger, kDigitiserTransducerStylus, kDigitiserTransducerPuck };
static const UInt8 kIOFBSwapAxes = 1, kIOFBInvertX = 2, kIOFBInvertY = 4;

struct Value {
    UInt16 v = 0;
    UInt16 value() const { return v; }
};

struct VoodooI2CDigitiserTransducer {
    virtual ~VoodooI2CDigitiserTransducer() {}
    struct { Value x, y, z; } coordinates;
    Value tip_switch, tip_pressure;
    SInt32 logical_max_x = 0, logical_max_y = 0, logical_max_z = 0, pressure_physical_max = 0;
    UInt16 secondary_id = 0;
    bool in_range = false;
    DigitiserTransducerType type = kDigitiserTransducerFinger;
};

struct VoodooI2CDigitiserStylus : VoodooI2CDigitiserTransducer {
    Value barrel_switch, eraser;
};

struct OSArray {
    std::vector<VoodooI2CDigitiserTransducer*> items;
    unsigned int getCount() const { return (unsigned int) items.size(); }
    VoodooI2CDigitiserTransducer* getObject(unsigned int index) const { return items[index]; }
};

#define OSDynamicCast(type, object) dynamic_cast<type*>(object)

struct VoodooI2CMultitouchEvent {
    UInt8 contact_count;
    OSArray* transducers;
};

typedef std::vector<std::array<int64_t, 14>> Log;
enum { LogDispatch, LogArm, LogCancel, LogForward };

struct IOTimerEventSource {
    Log* log;
    int id;
    void setTimeoutMS(UInt32 ms) { log->push_back({LogArm, id, ms}); }
    void cancelTimeout() { log->push_back({LogCancel, id}); }
};

struct Interface {
    Log* log;
    void handleInterruptReport(VoodooI2CMultitouchEvent event, AbsoluteTime timestamp) {
        log->push_back({LogForward, event.contact_count, (int64_t) timestamp});
    }
};

// What the gesture functions use of the rest of the driver
struct Driver {
    Log log;
    IOTimerEventSource timers[3] = {{&log, 0}, {&log, 1}, {&log, 2}};
    IOTimerEventSource* timer_source = &timers[0];
    IOTimerEventSource* drag_timer_source = &timers[1];
    IOTimerEventSource* scroll_timer_source = &timers[2];
    Interface interface_stub = {&log};
    Interface* multitouch_interface = &interface_stub;
    struct { OSArray* transducers = nullptr; } digitiser;
    IOFixed stylus_x_tilt = 11, stylus_y_tilt = 12, stylus_twist = 13, stylus_barrel_pressure = 14;

    void updateRotation() {}
    void dispatchDigitizerEventWithTiltOrientation(AbsoluteTime timestamp, UInt32 id, UInt32 type, bool in_range,
                                                   UInt32 buttons, IOFixed x, IOFixed y, IOFixed z = 0,
                                                   IOFixed pressure = 0, IOFixed barrel = 0, IOFixed twist = 0,
                                                   IOFixed tilt_x = 0, IOFixed tilt_y = 0) {
        log.push_back({LogDispatch, (int64_t) timestamp, id, type, in_range, buttons, x, y, z, pressure, barrel, twist, tilt_x, tilt_y});
    }
};

namespace ref {
struct VoodooI2CTouchscreenHIDEventDriver : Driver {
    void* active_framebuffer = nullptr;
    UInt8 current_rotation = 0;
    UInt32 finger_interaction = 0, stylus_buttons = 0;
    IOFixed last_x = 0, last_y = 0, last_stylus_x = 0, last_stylus_y = 0, last_click_x = 0, last_click_y = 0;
    IOFixed touch_start_x = 0, touch_start_y = 0;
    UInt32 barrel_switch_offset = 0, eraser_switch_offset = 0;
    SInt32 last_id = 0;
    bool is_finger_down = false, is_right_clicking = false, moved_during_right_click = false;
    bool is_dragging = false, drag_start_requested = false, is_scrolling = false;
    UInt64 last_multitouch_interaction_time = 0, last_interaction_time = 0, touch_start_time = 0, last_click_time = 0;

    bool checkFingerTouch(AbsoluteTime timestamp, VoodooI2CMultitouchEvent event);
    void getCoordinates(VoodooI2CDigitiserTransducer* transducer, IOFixed* x, IOFixed* y);
    void checkRotation(IOFixed* x, IOFixed* y);
    bool checkStylus(AbsoluteTime timestamp, VoodooI2CMultitouchEvent event);
    void fingerLift();
    void resetTouch();
    void cancelFingerTouch(AbsoluteTime timestamp);
    void forwardReport(VoodooI2CMultitouchEvent event, AbsoluteTime timestamp);
    void scrollPosition(AbsoluteTime timestamp, VoodooI2CMultitouchEvent event);
    void dragStart();
    void resetScroll();
    void scheduleClick();
    void scheduleDragStart();
    void scheduleScrollEnd();
};
#include "TouchReference.hpp"
} // namespace ref

namespace now {
struct VoodooI2CTouchscreenHIDEventDriver : Driver {
    i2chid_touch_state touch = {};

    void perform(AbsoluteTime timestamp, const i2chid_touch_actions& actions);
    bool checkFingerTouch(AbsoluteTime timestamp, VoodooI2CMultitouchEvent event);
    bool checkStylus(AbsoluteTime timestamp, VoodooI2CMultitouchEvent event);
    void fingerLift();
    void forwardReport(VoodooI2CMultitouchEvent event, AbsoluteTime timestamp);
    void dragStart();
    void resetScroll();
};
#include "TouchGlue.inc"
} // namespace now

static uint64_t random_state = 0x9E3779B97F4A7C15ULL;
static uint32_t rnd(uint32_t limit) {
    random_state ^= random_state << 13;
    random_state ^= random_state >> 7;
    random_state ^= random_state << 17;
    return (uint32_t) (random_state % limit);
}
template <typename T, size_t N> static T pick(const T (&values)[N]) { return values[rnd(N)]; }

static void change(VoodooI2CDigitiserTransducer& t) {
    static const UInt16 bases[] = {0, 100, 8000, 16000, 32000};
    static const UInt16 jitter[] = {0, 1, 50, 700, 749, 751, 1600};
    static const SInt32 maximums[] = {32767, 32767, 32767, 32767, 4095, 65535, 100, 0, -1};
    static const UInt16 switches[] = {0, 0, 1, 2, 3, 4, 6, 8};
    if (!rnd(3)) t.tip_switch.v = rnd(4) != 0;
    if (!rnd(2)) t.coordinates.x.v = (UInt16) (pick(bases) + pick(jitter));
    if (!rnd(2)) t.coordinates.y.v = (UInt16) (pick(bases) + pick(jitter));
    if (!rnd(4)) t.coordinates.z.v = (UInt16) rnd(65536);
    if (!rnd(4)) t.tip_pressure.v = (UInt16) rnd(65536);
    if (!rnd(6)) t.logical_max_x = pick(maximums);
    if (!rnd(6)) t.logical_max_y = pick(maximums);
    if (!rnd(6)) t.logical_max_z = rnd(2) ? 255 : 0;
    if (!rnd(6)) t.pressure_physical_max = rnd(2) ? 4095 : 0;
    if (!rnd(5)) t.secondary_id = (UInt16) rnd(6);
    if (!rnd(4)) t.in_range = rnd(2) != 0;
    if (auto* stylus = dynamic_cast<VoodooI2CDigitiserStylus*>(&t)) {
        if (!rnd(3)) stylus->barrel_switch.v = pick(switches);
        if (!rnd(3)) stylus->eraser.v = pick(switches);
    }
}

#define CHECK(c) do { ++checks; if (!(c)) { printf("FAIL line %d, scenario %d step %d: %s\n", __LINE__, scenario, step, #c); return 1; } } while (0)

int main(int argc, char** argv) {
    const int scenarios = argc > 1 ? atoi(argv[1]) : 20000;
    long checks = 0, clicks = 0, right_clicks = 0, drags = 0, scrolls = 0, pens = 0;

    for (int scenario = 0; scenario < scenarios; ++scenario) {
        ref::VoodooI2CTouchscreenHIDEventDriver before;
        now::VoodooI2CTouchscreenHIDEventDriver after;

        VoodooI2CDigitiserTransducer fingers[4];
        VoodooI2CDigitiserStylus styluses[2];
        OSArray transducers;
        for (unsigned i = 0, n = rnd(3); i < n; ++i) {
            styluses[i].type = rnd(10) ? kDigitiserTransducerStylus : kDigitiserTransducerFinger;
            transducers.items.push_back(&styluses[i]);
        }
        for (unsigned i = 0, n = 1 + rnd(4); i < n; ++i) {
            fingers[i].type = rnd(20) ? kDigitiserTransducerFinger : kDigitiserTransducerPuck;
            transducers.items.insert(transducers.items.begin() + rnd(transducers.getCount() + 1), &fingers[i]);
        }
        for (auto* t : transducers.items) {
            t->logical_max_x = t->logical_max_y = 32767;
            change(*t);
        }
        before.digitiser.transducers = after.digitiser.transducers = rnd(2) ? &transducers : nullptr;

        const UInt8 rotation = rnd(2) ? (UInt8) rnd(8) : 0;
        before.current_rotation = after.touch.rotation = rotation;
        before.active_framebuffer = rotation || rnd(2) ? &before : nullptr;

        clock_now = 1000000000ULL + rnd(1000000000);
        for (int step = 0; step < 80; ++step) {
            static const uint64_t pauses[] = {0, 1000000, 10000000, 30000000, 249999999, 250000000, 450000000,
                                              450000001, 499999999, 500000000, 1000000000};
            clock_now += pick(pauses);
            // Mostly the same contacts again, as a resting finger reports them
            if (rnd(3))
                for (auto* t : transducers.items)
                    if (!rnd(3))
                        change(*t);
            before.log.clear();
            after.log.clear();

            static const UInt8 counts[] = {0, 1, 1, 1, 1, 1, 2, 2, 3};
            const VoodooI2CMultitouchEvent event = {pick(counts), rnd(50) ? &transducers : nullptr};
            const uint32_t operation = rnd(12);
            if (operation < 7) {
                before.forwardReport(event, clock_now);
                after.forwardReport(event, clock_now);
            } else if (operation < 9) {
                before.fingerLift();
                after.fingerLift();
            } else if (operation == 9) {
                before.dragStart();
                after.dragStart();
            } else if (operation == 10) {
                before.resetScroll();
                after.resetScroll();
            } else {
                CHECK(before.checkStylus(clock_now, event) == after.checkStylus(clock_now, event));
            }

            CHECK(before.log == after.log);
            const i2chid_touch_state& s = after.touch;
            CHECK(before.finger_interaction == s.finger_interaction && before.stylus_buttons == s.stylus_buttons);
            CHECK(before.last_x == s.last_x && before.last_y == s.last_y && before.last_id == s.last_id);
            CHECK(before.last_stylus_x == s.last_stylus_x && before.last_stylus_y == s.last_stylus_y);
            CHECK(before.last_click_x == s.last_click_x && before.last_click_y == s.last_click_y);
            CHECK(before.touch_start_x == s.touch_start_x && before.touch_start_y == s.touch_start_y);
            CHECK(before.barrel_switch_offset == s.barrel_switch_offset && before.eraser_switch_offset == s.eraser_switch_offset);
            CHECK(before.is_finger_down == s.is_finger_down && before.is_right_clicking == s.is_right_clicking);
            CHECK(before.moved_during_right_click == s.moved_during_right_click && before.is_dragging == s.is_dragging);
            CHECK(before.drag_start_requested == s.drag_start_requested && before.is_scrolling == s.is_scrolling);
            CHECK(before.last_multitouch_interaction_time == s.last_multitouch_interaction_time);
            CHECK(before.last_interaction_time == s.last_interaction_time);
            CHECK(before.touch_start_time == s.touch_start_time && before.last_click_time == s.last_click_time);

            for (const auto& entry : after.log) {
                if (entry[0] == LogArm && entry[1] == 1) ++drags;
                if (entry[0] == LogArm && entry[1] == 2) ++scrolls;
                if (entry[0] != LogDispatch) continue;
                if (entry[3] == kDigitiserTransducerStylus) ++pens;
                else if (entry[5] == 1) ++clicks;
                else if (entry[5] == 2) ++right_clicks;
            }
        }
    }
    printf("touch gestures: %ld checks, 0 failures (%ld left clicks, %ld right clicks, %ld drag starts, %ld scrolls, %ld pen events)\n",
           checks, clicks, right_clicks, drags, scrolls, pens);
    return 0;
}
