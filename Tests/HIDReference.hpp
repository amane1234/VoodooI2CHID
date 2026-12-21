// The life cycle code of VoodooI2CHIDDevice as it was before it moved to VoodooI2CHIDCore.c (commit c3f4f99),
// copied from VoodooI2CHIDDevice.cpp and only wrapped in a class with a fake IOKit around it (FakeHID.h
// underneath). The differential tests run it and the C core through the same random event sequences and require
// identical behavior. The method bodies are the old source line for line.

#ifndef HID_REFERENCE_HPP
#define HID_REFERENCE_HPP

#include <stdarg.h>
#include <stdint.h>
#include <string.h>

#include "FakeHID.h"
#include "I2CHIDCompat.hpp"

typedef uint8_t UInt8;
typedef uint16_t UInt16;
typedef uint32_t UInt32;
typedef uint64_t UInt64;
typedef uint64_t AbsoluteTime;
typedef int IOReturn;
typedef unsigned long IOOptionBits;
enum { kIOReturnSuccess = 0, kIOReturnBusy = I2CHID_BUSY, kIOReturnAborted = I2CHID_ABORTED };
enum { THREAD_UNINT = 0, THREAD_AWAKENED = I2CHID_SLEEP_AWAKENED, THREAD_TIMED_OUT = I2CHID_SLEEP_TIMED_OUT };
enum VoodooI2CState { kVoodooI2CStateOff = 0, kVoodooI2CStateOn = 1 };
enum { kIODirectionNone = 0, kIOHIDReportTypeInput = 1, kernel_task = 0 };
#define BIT(nr) (1UL << (nr))

static hfake* g_hf;   // the environment the reference currently runs in

static void IOSleep(unsigned ms) { hf_msleep(g_hf, ms); }
static void clock_get_uptime(AbsoluteTime* t) { *t = g_hf->now; }
static void nanoseconds_to_absolutetime(uint64_t ns, AbsoluteTime* t) { *t = ns; }
static void absolutetime_to_nanoseconds(AbsoluteTime t, uint64_t* ns) { *ns = t; }
static void clock_absolutetime_interval_to_deadline(AbsoluteTime interval, AbsoluteTime* deadline) { *deadline = g_hf->now + interval; }

static void hf_iolog(const char* format, ...) {
    char text[200];
    va_list ap;
    va_start(ap, format);
    vsnprintf(text, sizeof(text), format, ap);
    va_end(ap);
    size_t n = strlen(text);
    if (n && text[n - 1] == '\n')
        text[n - 1] = 0;
    hf_log(g_hf, text);
}
#define IOLog hf_iolog

struct IOBufferMemoryDescriptor {
    int obj;            // 0/1: one of the two input buffers; -1: a copy made for delivery
    uint8_t* data;
    int refs = 1;
    size_t length = 0;
    void retain() { refs++; }
    void release() { refs--; if (refs == 0 && obj < 0) { delete[] data; delete this; } }
    void* getBytesNoCopy() { return data; }
    static IOBufferMemoryDescriptor* withBytes(const void* bytes, size_t n, int) {
        auto* b = new IOBufferMemoryDescriptor();
        b->obj = -1;
        b->data = new uint8_t[n ? n : 1];
        memcpy(b->data, bytes, n);
        b->length = n;
        return b;
    }
    static IOBufferMemoryDescriptor* inTaskWithOptions(int, int, size_t);
};

static IOBufferMemoryDescriptor g_buffers[2];
IOBufferMemoryDescriptor* IOBufferMemoryDescriptor::inTaskWithOptions(int, int, size_t) {
    // the second input buffer; the allocation can fail
    if (!hf_alloc_prev(g_hf))
        return nullptr;
    g_buffers[1].obj = 1;
    g_buffers[1].data = g_hf->buf[1];
    return &g_buffers[1];
}

struct IOTimerEventSource {
    bool fallback;
    void enable() { armed = false; }
    void disable() { armed = false; hf_timer(g_hf, 'X', fallback, 0); }       // the old code cancels first, then disables: one event
    void cancelTimeout() {}
    void setTimeoutMS(unsigned ms) { pending_ms = ms; hf_timer(g_hf, armed ? 'A' : 'T', fallback, ms); armed = true; }
    bool armed = false;
    unsigned pending_ms = 0;
    void startMarker() { armed = false; }
};

struct IOInterruptEventSource {
    void enable() { hf_source(g_hf, true); }
    void disable() { hf_source(g_hf, false); }
};

struct RefGate {
    int commandSleep(void* event, AbsoluteTime deadline, int) {
        AbsoluteTime now = g_hf->now;
        return hf_sleep(g_hf, event, deadline > now ? deadline - now : 1);
    }
    int commandSleep(void* event, int) { return hf_sleep(g_hf, event, 0); }
    void commandWakeup(void* event) { hf_wakeup(g_hf, event); }
};

struct RefApi {
    IOReturn writeI2C(UInt8* values, UInt16 length) { return hf_write(g_hf, values, length); }
    IOReturn readI2C(UInt8* values, UInt16) { return hf_read(g_hf, values == g_hf->buf[0] ? 0 : 1); }
};

#define I2C_HID_PWR_ON  0x00
#define I2C_HID_PWR_SLEEP 0x01


#undef I2C_HID_QUIRK_NO_IRQ_AFTER_RESET
#undef I2C_HID_QUIRK_RESET_ON_RESUME
#undef I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND
#undef I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME
#define I2C_HID_QUIRK_NO_IRQ_AFTER_RESET    BIT(1)
// DEVIATION from the original: I2C_HID_QUIRK_BAD_INPUT_SIZE, _NO_WAKEUP_AFTER_RESET and _RE_POWER_ON come from
// VoodooI2CHIDCore.h, with the same values as Linux i2c-hid quirks of that name
#define I2C_HID_QUIRK_RESET_ON_RESUME       BIT(5)
#define I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND  BIT(6)
#define I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME BIT(7)

#define HID_ANY_ID  0xFFFF

#define USB_VENDOR_ID_ALPS_JP   0x044E

#define I2C_VENDOR_ID_HANTICK       0x0911
#define I2C_PRODUCT_ID_HANTICK_5288 0x5288

#define I2C_VENDOR_ID_RAYDIUM       0x2386
#define I2C_PRODUCT_ID_RAYDIUM_3118 0x3118

#define I2C_VENDOR_ID_SYNAPTICS             0x06cb
#define I2C_PRODUCT_ID_SYNAPTICS_SYNA2393   0x7a13





static const struct i2c_hid_quirks {
    UInt16 idVendor;
    UInt16 idProduct;
    UInt32 quirks;
} i2c_hid_quirks[] = {
    { I2C_VENDOR_ID_HANTICK, I2C_PRODUCT_ID_HANTICK_5288,
        I2C_HID_QUIRK_NO_IRQ_AFTER_RESET | I2C_HID_QUIRK_BAD_INPUT_SIZE },
    { 0x103c, 0x184f, I2C_HID_QUIRK_NO_IRQ_AFTER_RESET },
    { 0x048d, 0x83db, I2C_HID_QUIRK_NO_IRQ_AFTER_RESET },
    { 0x048d, 0x837a, I2C_HID_QUIRK_BAD_INPUT_SIZE },
    { I2C_VENDOR_ID_RAYDIUM, I2C_PRODUCT_ID_RAYDIUM_3118,
        I2C_HID_QUIRK_NO_IRQ_AFTER_RESET },
    { USB_VENDOR_ID_ALPS_JP, HID_ANY_ID,
        I2C_HID_QUIRK_RESET_ON_RESUME },
    { I2C_VENDOR_ID_SYNAPTICS, I2C_PRODUCT_ID_SYNAPTICS_SYNA2393,
        I2C_HID_QUIRK_RESET_ON_RESUME },
    // Same VID/PID-specific power workarounds as Linux i2c-hid.
    { 0x0488, 0x1063, I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND }, // Cirque
    { 0x0488, 0xd0c1, I2C_HID_QUIRK_NO_IRQ_AFTER_RESET },
    { 0x6243, HID_ANY_ID, I2C_HID_QUIRK_RE_POWER_ON },
    { 0x04f3, HID_ANY_ID, I2C_HID_QUIRK_NO_WAKEUP_AFTER_RESET },
    { 0x36b6, 0xc001, I2C_HID_QUIRK_NO_IRQ_AFTER_RESET },
    { 0x27c6, 0x0d42, I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME }, // Goodix
    { 0, 0, 0 }
};



class RefHID {
 public:
    const char* name = "hid";
    const char* getName() { return "dev"; }
    bool awake = true;
    bool ready_for_input = false;
    bool reset_pending = false;
    bool reset_in_progress = false;
    bool is_interrupt_started = false;
    bool fallback_active = false;
    bool fallback_wanted = false;   // DEVIATION from the original, see setPowerStateGated()
    bool interrupt_seen = false;
    bool input_read_active = false;
    UInt32 quirks = 0;
    UInt16 input_capacity = 0;
    UInt16 previous_length = 0;
    AbsoluteTime polling_activity = 0;
    unsigned input_generation = 0;
    UInt16 wVendorID_ = 0, wProductID_ = 0;
    VoodooI2CHIDDeviceHIDDescriptor hid_descriptor;
    IOBufferMemoryDescriptor* input_storage = nullptr;
    IOBufferMemoryDescriptor* previous_input = nullptr;
    IOTimerEventSource* interrupt_simulator = nullptr;
    IOTimerEventSource* fallback_timer = nullptr;
    IOInterruptEventSource* interrupt_source = nullptr;
    RefGate gate_object;
    RefGate* command_gate = &gate_object;
    RefApi api_object;
    RefApi* api = &api_object;
    int delivered_ret = 0;

    IOReturn handleReport(IOBufferMemoryDescriptor* buffer, int) {
        return hf_deliver(g_hf, static_cast<uint8_t*>(buffer->data), static_cast<uint16_t>(buffer->length));
    }

    void getInputReport();
    void interruptOccured();
    IOReturn resetHIDDeviceGated();
    IOReturn setHIDPowerState(VoodooI2CState state);
    IOReturn setPowerStateGated(unsigned long whichState);
    void lookupQuirks();
    void simulateInterrupt(IOTimerEventSource* timer);
    void startPollingFallback();
    void stopPollingFallback();
    void startInterrupt();
    void stopInterrupt();
    void teardown() { ready_for_input = false; awake = false; stopInterrupt(); }   // the head of releaseResources()
};

void RefHID::getInputReport() {
    // Recheck inside the work-loop gate, including callbacks queued before sleep.
    if (!awake && !reset_pending)
        return;
    if (!input_storage || input_read_active)
        return;

    // A controller wait can open a shared work-loop gate. Keep the buffer
    // alive and discard the read if sleep or teardown intervened.
    auto* storage = input_storage;
    storage->retain();
    UInt8* report = static_cast<UInt8*>(storage->getBytesNoCopy());
    const unsigned generation = input_generation;
    input_read_active = true;
    IOReturn read_result = api->readI2C(report, input_capacity);
    input_read_active = false;
    storage->release();
    if (read_result != kIOReturnSuccess || generation != input_generation)
        return;

    UInt16 length = i2chid::le16(report);
    if (!length && reset_pending) {
        reset_pending = false;
        command_gate->commandWakeup(&reset_pending);
    }
    if (!ready_for_input)
        return;
    // DEVIATION from the original: Linux I2C_HID_QUIRK_BAD_INPUT_SIZE
    if ((quirks & I2C_HID_QUIRK_BAD_INPUT_SIZE) && length && (length > input_capacity || length < 2))
        length = input_capacity;
    if (!i2chid::validInputLength(length, input_capacity))
        return;

    if (previous_input && (length != previous_length || memcmp(previous_input->getBytesNoCopy(), report, length))) {
        clock_get_uptime(&polling_activity);
        previous_length = length;
        input_storage = previous_input;
        previous_input = storage;
    }

    // Clients can retain a delivered descriptor beyond handleReport(). Give
    // each valid report independent storage; empty polls need no allocation.
    auto* buffer = IOBufferMemoryDescriptor::withBytes(report + 2, length - 2, kIODirectionNone);
    if (!buffer)
        return;
    IOReturn ret = handleReport(buffer, kIOHIDReportTypeInput);
    if (ret != kIOReturnSuccess)
        IOLog("%s::%s Error handling input report: 0x%.8x\n", getName(), name, ret);
    buffer->release();
}

void RefHID::interruptOccured() {
    // The interrupt source and command gate are attached to the same work loop.
    interrupt_seen = true;
    if (fallback_active)
        stopPollingFallback();
    if (is_interrupt_started)
        getInputReport();
}

IOReturn RefHID::resetHIDDeviceGated() {
    if (reset_in_progress)
        return kIOReturnBusy;

    reset_in_progress = true;
    const bool was_ready = ready_for_input;
    ready_for_input = false;
    IOReturn ret = setHIDPowerState(kVoodooI2CStateOn);
    VoodooI2CHIDDeviceCommand command;
    if (ret != kIOReturnSuccess)
        goto done;

    command.c.reg = hid_descriptor.wCommandRegister;
    command.c.opcode = 0x01;
    command.c.report_type_id = 0;
    // Establish the predicate before RESET can produce an interrupt.
    reset_pending = true;
    ret = api->writeI2C(command.data, 4);
    if (ret != kIOReturnSuccess)
        goto done;

    if (quirks & I2C_HID_QUIRK_NO_IRQ_AFTER_RESET) {
        IOSleep(100);
        reset_pending = false;
    } else {
        // Preserve this driver's 12-second allowance for slow firmware.
        AbsoluteTime absolute_time, deadline;
        nanoseconds_to_absolutetime(12000000000ULL, &absolute_time);
        clock_absolutetime_interval_to_deadline(absolute_time, &deadline);
        while (reset_pending) {
            IOReturn result = command_gate->commandSleep(&reset_pending, deadline, THREAD_UNINT);
            if (result == THREAD_TIMED_OUT && reset_pending) {
                // Like Linux i2c-hid (and this driver before), a missing reset ACK is not fatal:
                // plenty of devices never send it but work fine afterwards.
                IOLog("%s::%s Timeout waiting for device to complete host initiated reset, continuing\n", getName(), name);
                // No interrupt has ever arrived on an APIC pin: it may not be routed, so poll as well
                if (!interrupt_seen)
                    startPollingFallback();
                break;
            }
            if (result != THREAD_AWAKENED && result != THREAD_TIMED_OUT) {
                ret = kIOReturnAborted;
                break;
            }
        }
    }

    // DEVIATION from the original: Linux i2c_hid_finish_hwreset() sends SET_POWER(ON) after the reset
    if (ret == kIOReturnSuccess && !(quirks & I2C_HID_QUIRK_NO_WAKEUP_AFTER_RESET))
        ret = setHIDPowerState(kVoodooI2CStateOn);

done:
    reset_pending = false;
    if (ret != kIOReturnSuccess) {
        IOLog("%s::%s HID reset failed: 0x%.8x\n", getName(), name, ret);
        // Best effort only; preserve the original failure for the caller.
        setHIDPowerState(kVoodooI2CStateOff);
        awake = false;
        stopInterrupt();
    }
    ready_for_input = was_ready && ret == kIOReturnSuccess;
    reset_in_progress = false;
    command_gate->commandWakeup(&reset_in_progress);
    return ret;
}

IOReturn RefHID::setHIDPowerState(VoodooI2CState state) {
    VoodooI2CHIDDeviceCommand command;
    IOReturn ret = kIOReturnSuccess;
    int attempts = 5;
    do {
        command.c.reg = hid_descriptor.wCommandRegister;
        command.c.opcode = 0x08;
        command.c.report_type_id = state ? I2C_HID_PWR_ON : I2C_HID_PWR_SLEEP;

        ret = api->writeI2C(command.data, 4);
        IOSleep(100);
    } while (ret != kIOReturnSuccess && --attempts > 0);
    return ret;
}

void RefHID::lookupQuirks() {
    quirks = 0;
    for (size_t n = 0; i2c_hid_quirks[n].idVendor; n++) {
        if (i2c_hid_quirks[n].idVendor == hid_descriptor.wVendorID &&
            (i2c_hid_quirks[n].idProduct == HID_ANY_ID ||
             i2c_hid_quirks[n].idProduct == hid_descriptor.wProductID)) {
            quirks = i2c_hid_quirks[n].quirks;
        }
    }
}

IOReturn RefHID::setPowerStateGated(unsigned long whichState) {
    // Let an existing RESET finish before changing its power state.
    while (reset_in_progress) {
        if (command_gate->commandSleep(&reset_in_progress, THREAD_UNINT) != THREAD_AWAKENED)
            return kIOReturnAborted;
    }
    if (!whichState) {
        if (!awake)
            return kIOReturnSuccess;
        ready_for_input = false;
        IOReturn ret = kIOReturnSuccess;
        if (!(quirks & I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND))
            ret = setHIDPowerState(kVoodooI2CStateOff);
        // The provider may power down even if SET_POWER failed.
        stopInterrupt();
        awake = false;
        return ret;
    }
    if (awake)
        return kIOReturnSuccess;

    ready_for_input = false;
    if (quirks & I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME)
        IOSleep(1500);
    startInterrupt(); // Arm input after the firmware delay, before RESET.
    // DEVIATION from the original: a device that depended on the polling fallback stayed silent after wake
    if (fallback_wanted)
        startPollingFallback();
    IOReturn ret = (quirks & I2C_HID_QUIRK_RESET_ON_RESUME) ?
        resetHIDDeviceGated() : setHIDPowerState(kVoodooI2CStateOn);
    if (ret != kIOReturnSuccess) {
        stopInterrupt();
        return ret;
    }
    awake = true;
    ready_for_input = true;
    return kIOReturnSuccess;
}

void RefHID::simulateInterrupt(IOTimerEventSource* timer) {
    if (!is_interrupt_started)
        return;
    if (timer == fallback_timer && !fallback_active)
        return;
    getInputReport();
    if (!is_interrupt_started)
        return;

    AbsoluteTime now;
    UInt64 idle_ns;
    clock_get_uptime(&now);
    absolutetime_to_nanoseconds(now - polling_activity, &idle_ns);
    timer->setTimeoutMS(i2chid::pollingIntervalMs(reset_pending, previous_length != 0, idle_ns));
}

void RefHID::startPollingFallback() {
    if (!fallback_timer || fallback_active || interrupt_simulator || !is_interrupt_started)
        return;
    // Polling compares each report with the previous one to back off while idle
    if (!previous_input) {
        previous_input = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, 0, input_capacity);
        if (!previous_input)
            return;
    }
    IOLog("%s::%s No interrupt arrived after the reset, polling as a fallback until one does\n", getName(), name);
    previous_length = 0;
    clock_get_uptime(&polling_activity);
    fallback_active = true;
    fallback_wanted = true;
    fallback_timer->enable();
    fallback_timer->setTimeoutMS(INTERRUPT_SIMULATOR_TIMEOUT);
}

void RefHID::stopPollingFallback() {
    if (!fallback_active)
        return;
    fallback_active = false;
    fallback_wanted = false;
    if (fallback_timer) {
        fallback_timer->cancelTimeout();
        fallback_timer->disable();
    }
    IOLog("%s::%s Interrupts work, polling fallback stopped\n", getName(), name);
}

void RefHID::startInterrupt() {
    if (is_interrupt_started) {
        return;
    }

    if (interrupt_simulator) {
        previous_length = 0;
        clock_get_uptime(&polling_activity);
        is_interrupt_started = true;
        interrupt_simulator->enable();
        interrupt_simulator->setTimeoutMS(INTERRUPT_SIMULATOR_TIMEOUT);
    } else if (interrupt_source) {
        is_interrupt_started = true;
        interrupt_source->enable();
    }
}

void RefHID::stopInterrupt() {
    if (!is_interrupt_started) {
        return;
    }

    ++input_generation;
    is_interrupt_started = false;
    if (fallback_active) {
        fallback_active = false;
        fallback_timer->cancelTimeout();
        fallback_timer->disable();
    }
    if (interrupt_simulator) {
        interrupt_simulator->cancelTimeout();
        interrupt_simulator->disable();
    } else if (interrupt_source) {
        interrupt_source->disable();
    }
}

#endif
