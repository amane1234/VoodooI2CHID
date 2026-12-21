//
//  VoodooI2CHIDCore.c
//  VoodooI2CHID
//
//  See VoodooI2CHIDCore.h. The logic moved from VoodooI2CHIDDevice.cpp statement for statement; the system
//  calls became ops.
//

#include <string.h>

#include "VoodooI2CHIDCore.h"

#define HID_ANY_ID 0xFFFF

static const struct {
    uint16_t vendor;
    uint16_t product;
    uint32_t quirks;
} i2c_hid_quirks[] = {
    { 0x0911, 0x5288, I2C_HID_QUIRK_NO_IRQ_AFTER_RESET | I2C_HID_QUIRK_BAD_INPUT_SIZE }, /* Hantick 5288 */
    { 0x103c, 0x184f, I2C_HID_QUIRK_NO_IRQ_AFTER_RESET },              /* ITE, Voyo WinPad A15 */
    { 0x048d, 0x83db, I2C_HID_QUIRK_NO_IRQ_AFTER_RESET },              /* ITE, Lenovo Yoga Slim 7x Gen 11 keyboard */
    { 0x048d, 0x837a, I2C_HID_QUIRK_BAD_INPUT_SIZE },                  /* ITE, Lenovo Legion Y720 */
    { 0x2386, 0x3118, I2C_HID_QUIRK_NO_IRQ_AFTER_RESET },              /* Raydium 3118 */
    { 0x044E, HID_ANY_ID, I2C_HID_QUIRK_RESET_ON_RESUME },             /* Alps JP */
    { 0x06cb, 0x7a13, I2C_HID_QUIRK_RESET_ON_RESUME },                 /* Synaptics SYNA2393 */
    /* Same VID/PID-specific power workarounds as Linux i2c-hid. */
    { 0x0488, 0x1063, I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND },             /* Cirque */
    { 0x0488, 0xd0c1, I2C_HID_QUIRK_NO_IRQ_AFTER_RESET },              /* Cirque */
    /* At least some QTEC devices send garbage without another power on after the start */
    { 0x6243, HID_ANY_ID, I2C_HID_QUIRK_RE_POWER_ON },                 /* QTEC */
    /* Sending the wakeup after reset breaks ELAN touchscreen controllers */
    { 0x04f3, HID_ANY_ID, I2C_HID_QUIRK_NO_WAKEUP_AFTER_RESET },       /* ELAN */
    { 0x36b6, 0xc001, I2C_HID_QUIRK_NO_IRQ_AFTER_RESET },              /* BLTP7853 */
    { 0x27c6, 0x0d42, I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME },      /* Goodix */
    { 0, 0, 0 }
};

uint32_t i2chid_lookup_quirks(uint16_t vendor, uint16_t product) {
    uint32_t quirks = 0;
    for (size_t n = 0; i2c_hid_quirks[n].vendor; n++) {
        if (i2c_hid_quirks[n].vendor == vendor &&
            (i2c_hid_quirks[n].product == HID_ANY_ID || i2c_hid_quirks[n].product == product)) {
            quirks = i2c_hid_quirks[n].quirks;
        }
    }
    return quirks;
}

#define OPS (core->ops)
#define CTX (core->ctx)

void i2chid_core_init(i2chid_core* core, const struct i2chid_ops* ops, void* ctx) {
    memset(core, 0, sizeof(*core));
    core->ops = ops;
    core->ctx = ctx;
    core->awake = true;
}

void i2chid_core_teardown(i2chid_core* core) {
    core->ready_for_input = false;
    core->awake = false;
    i2chid_stop_interrupt(core);
}

static void start_polling_fallback(i2chid_core* core) {
    if (!core->has_fallback_timer || core->fallback_active || core->has_interrupt_simulator || !core->is_interrupt_started)
        return;
    /* Polling compares each report with the previous one to back off while idle */
    if (!OPS->previous_bytes(CTX)) {
        if (!OPS->alloc_previous(CTX))
            return;
    }
    OPS->log(CTX, "No interrupt arrived after the reset, polling as a fallback until one does", 0);
    core->previous_length = 0;
    core->polling_activity = OPS->now_ns(CTX);
    core->fallback_active = true;
    core->fallback_wanted = true;
    OPS->timer_start(CTX, true, INTERRUPT_SIMULATOR_TIMEOUT);
}

static void stop_polling_fallback(i2chid_core* core) {
    if (!core->fallback_active)
        return;
    core->fallback_active = false;
    core->fallback_wanted = false;
    if (core->has_fallback_timer)
        OPS->timer_stop(CTX, true);
    OPS->log(CTX, "Interrupts work, polling fallback stopped", 0);
}

void i2chid_start_interrupt(i2chid_core* core) {
    if (core->is_interrupt_started) {
        return;
    }

    if (core->has_interrupt_simulator) {
        core->previous_length = 0;
        core->polling_activity = OPS->now_ns(CTX);
        core->is_interrupt_started = true;
        OPS->timer_start(CTX, false, INTERRUPT_SIMULATOR_TIMEOUT);
    } else if (core->has_interrupt_source) {
        core->is_interrupt_started = true;
        OPS->source_enable(CTX);
    }
}

void i2chid_stop_interrupt(i2chid_core* core) {
    if (!core->is_interrupt_started) {
        return;
    }

    ++core->input_generation;
    core->is_interrupt_started = false;
    if (core->fallback_active) {
        core->fallback_active = false;
        OPS->timer_stop(CTX, true);
    }
    if (core->has_interrupt_simulator) {
        OPS->timer_stop(CTX, false);
    } else if (core->has_interrupt_source) {
        OPS->source_disable(CTX);
    }
}

static void get_input_report(i2chid_core* core) {
    /* Recheck inside the work-loop gate, including callbacks queued before sleep. */
    if (!core->awake && !core->reset_pending)
        return;
    if (!core->has_input_storage || core->input_read_active)
        return;

    /* A controller wait can open a shared work-loop gate: discard the read if sleep or teardown intervened. */
    const unsigned generation = core->input_generation;
    core->input_read_active = true;
    int read_result = OPS->read_input(CTX);
    core->input_read_active = false;
    if (read_result != 0 || generation != core->input_generation)
        return;
    /* A teardown with no generation change (nothing was started) released the buffer during the read */
    if (!core->has_input_storage)
        return;

    const uint8_t* report = OPS->input_bytes(CTX);
    uint16_t length = i2chid_le16(report);
    if (!length && core->reset_pending) {
        core->reset_pending = false;
        OPS->gate_wakeup(CTX, &core->reset_pending);
    }
    if (!core->ready_for_input)
        return;
    /* Linux I2C_HID_QUIRK_BAD_INPUT_SIZE: the device's length field is wrong, take the whole read */
    if ((core->quirks & I2C_HID_QUIRK_BAD_INPUT_SIZE) && length && (length > core->input_capacity || length < 2))
        length = core->input_capacity;
    if (!i2chid_valid_input_length(length, core->input_capacity))
        return;

    const uint8_t* previous = OPS->previous_bytes(CTX);
    if (previous && (length != core->previous_length || memcmp(previous, report, length))) {
        core->polling_activity = OPS->now_ns(CTX);
        core->previous_length = length;
        OPS->swap_buffers(CTX);
    }

    /* Clients can retain a delivered descriptor beyond handleReport(): the shim gives each valid report
       independent storage. */
    int ret = OPS->deliver(CTX, report + 2, (uint16_t) (length - 2));
    if (ret != 0)
        OPS->log(CTX, "Error handling input report: 0x%.8x", (uint32_t) ret);
}

void i2chid_interrupt_occurred(i2chid_core* core) {
    /* The interrupt source and command gate are attached to the same work loop. */
    core->interrupt_seen = true;
    if (core->fallback_active)
        stop_polling_fallback(core);
    if (core->is_interrupt_started)
        get_input_report(core);
}

void i2chid_simulate_interrupt(i2chid_core* core, bool fallback) {
    if (!core->is_interrupt_started)
        return;
    if (fallback && !core->fallback_active)
        return;
    get_input_report(core);
    if (!core->is_interrupt_started)
        return;

    const uint64_t now = OPS->now_ns(CTX);
    const uint64_t idle_ns = now - core->polling_activity;
    OPS->timer_arm(CTX, fallback, i2chid_polling_interval_ms(core->reset_pending, core->previous_length != 0, idle_ns));
}

int i2chid_set_power(i2chid_core* core, bool on) {
    VoodooI2CHIDDeviceCommand command;
    int ret = I2CHID_OK;
    int attempts = 5;
    do {
        command.c.reg = core->command_register;
        command.c.opcode = I2CHID_OPCODE_SET_POWER;
        command.c.report_type_id = on ? I2C_HID_PWR_ON : I2C_HID_PWR_SLEEP;

        ret = OPS->write_i2c(CTX, command.data, 4);
        OPS->msleep(CTX, 100);
    } while (ret != I2CHID_OK && --attempts > 0);
    return ret;
}

int i2chid_reset(i2chid_core* core) {
    if (core->reset_in_progress)
        return I2CHID_BUSY;

    core->reset_in_progress = true;
    const bool was_ready = core->ready_for_input;
    core->ready_for_input = false;
    int ret = i2chid_set_power(core, true);
    VoodooI2CHIDDeviceCommand command;
    if (ret != I2CHID_OK)
        goto done;

    command.c.reg = core->command_register;
    command.c.opcode = I2CHID_OPCODE_RESET;
    command.c.report_type_id = 0;
    /* Establish the predicate before RESET can produce an interrupt. */
    core->reset_pending = true;
    ret = OPS->write_i2c(CTX, command.data, 4);
    if (ret != I2CHID_OK)
        goto done;

    if (core->quirks & I2C_HID_QUIRK_NO_IRQ_AFTER_RESET) {
        OPS->msleep(CTX, 100);
        core->reset_pending = false;
    } else {
        /* Preserve this driver's 12-second allowance for slow firmware. */
        const uint64_t deadline = OPS->now_ns(CTX) + 12000000000ULL;
        while (core->reset_pending) {
            const uint64_t now = OPS->now_ns(CTX);
            const uint64_t remaining = deadline > now ? deadline - now : 1;
            int result = OPS->gate_sleep(CTX, &core->reset_pending, remaining);
            if (result == I2CHID_SLEEP_TIMED_OUT && core->reset_pending) {
                /* Like Linux i2c-hid (and this driver before), a missing reset ACK is not fatal:
                   plenty of devices never send it but work fine afterwards. */
                OPS->log(CTX, "Timeout waiting for device to complete host initiated reset, continuing", 0);
                /* No interrupt has ever arrived on an APIC pin: it may not be routed, so poll as well */
                if (!core->interrupt_seen)
                    start_polling_fallback(core);
                break;
            }
            if (result != I2CHID_SLEEP_AWAKENED && result != I2CHID_SLEEP_TIMED_OUT) {
                ret = I2CHID_ABORTED;
                break;
            }
        }
    }

    /* Linux i2c_hid_finish_hwreset(): SET_POWER(ON) after the reset, except for devices it breaks */
    if (ret == I2CHID_OK && !(core->quirks & I2C_HID_QUIRK_NO_WAKEUP_AFTER_RESET))
        ret = i2chid_set_power(core, true);

done:
    core->reset_pending = false;
    if (ret != I2CHID_OK) {
        OPS->log(CTX, "HID reset failed: 0x%.8x", (uint32_t) ret);
        /* Best effort only; preserve the original failure for the caller. */
        (void) i2chid_set_power(core, false);
        core->awake = false;
        i2chid_stop_interrupt(core);
    }
    core->ready_for_input = was_ready && ret == I2CHID_OK;
    core->reset_in_progress = false;
    OPS->gate_wakeup(CTX, &core->reset_in_progress);
    return ret;
}

int i2chid_set_power_state(i2chid_core* core, unsigned long state) {
    /* Let an existing RESET finish before changing its power state. */
    while (core->reset_in_progress) {
        if (OPS->gate_sleep(CTX, &core->reset_in_progress, 0) != I2CHID_SLEEP_AWAKENED)
            return I2CHID_ABORTED;
    }
    if (!state) {
        if (!core->awake)
            return I2CHID_OK;
        core->ready_for_input = false;
        int ret = I2CHID_OK;
        if (!(core->quirks & I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND))
            ret = i2chid_set_power(core, false);
        /* The provider may power down even if SET_POWER failed. */
        i2chid_stop_interrupt(core);
        core->awake = false;
        return ret;
    }
    if (core->awake)
        return I2CHID_OK;

    core->ready_for_input = false;
    if (core->quirks & I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME)
        OPS->msleep(CTX, 1500);
    i2chid_start_interrupt(core); /* Arm input after the firmware delay, before RESET. */
    /* Sleep stopped the polling fallback, and only a RESET without an acknowledgement starts it. A device that
       depends on it would stay silent after wake (and could not deliver the acknowledgement either). */
    if (core->fallback_wanted)
        start_polling_fallback(core);
    int ret = (core->quirks & I2C_HID_QUIRK_RESET_ON_RESUME) ? i2chid_reset(core) : i2chid_set_power(core, true);
    if (ret != I2CHID_OK) {
        i2chid_stop_interrupt(core);
        return ret;
    }
    core->awake = true;
    core->ready_for_input = true;
    return I2CHID_OK;
}

bool i2chid_can_transfer_report(const i2chid_core* core) {
    return core->awake && !core->reset_in_progress;
}
