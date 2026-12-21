//
//  VoodooI2CHIDCore.h
//  VoodooI2CHID
//
//  The life cycle of an I2C-HID device in plain C: RESET with its acknowledgement wait, power state changes
//  and their order against the interrupt, the interrupt/polling switch and the polling fallback, and the
//  input report read with its generation check, change detection and delivery. It contains the logic that
//  used to be in VoodooI2CHIDDevice.cpp and nothing from IOKit: everything it needs from the system (the I2C
//  transport, the command gate, timers, time, the buffers, the HID stack) comes in through struct i2chid_ops.
//  The host tests under Tests/ drive it with a simulated device and compare it with the original C++.
//
//  All functions run on the device's work loop, like the C++ they replace.
//

#ifndef VoodooI2CHIDCore_h
#define VoodooI2CHIDCore_h

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "VoodooI2CHIDProtocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define I2C_HID_PWR_ON    0x00
#define I2C_HID_PWR_SLEEP 0x01

#define I2C_HID_QUIRK_NO_IRQ_AFTER_RESET        (1u << 1)
#define I2C_HID_QUIRK_BAD_INPUT_SIZE            (1u << 3)  /* the report length field is wrong: take the whole read */
#define I2C_HID_QUIRK_NO_WAKEUP_AFTER_RESET     (1u << 4)  /* no SET_POWER(ON) after RESET (Linux sends it) */
#define I2C_HID_QUIRK_RESET_ON_RESUME           (1u << 5)
#define I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND       (1u << 6)
#define I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME (1u << 7)
#define I2C_HID_QUIRK_RE_POWER_ON               (1u << 8)  /* SET_POWER(ON) once more after the device is started */

/* Quirks for a vendor and product ID, from the table of devices that need a workaround */
uint32_t i2chid_lookup_quirks(uint16_t vendor, uint16_t product);

/* Status of the core's operations: 0 is success. Anything else is either one of these or, for a failed
 * transfer, the value the transport returned. */
#define I2CHID_OK         0
#define I2CHID_BUSY       0x10001
#define I2CHID_ABORTED    0x10002

/* Result of ops->gate_sleep() */
#define I2CHID_SLEEP_AWAKENED  0
#define I2CHID_SLEEP_TIMED_OUT 1
#define I2CHID_SLEEP_OTHER     2

struct i2chid_ops {
    /* The I2C transport. Return 0 on success, anything else on failure. */
    int (*write_i2c)(void* ctx, const uint8_t* data, uint16_t length);
    /* Reads input_capacity bytes from the input register into the current input buffer. The implementation
     * keeps the buffer alive across the transfer, which may open the work loop gate. */
    int (*read_input)(void* ctx);
    const uint8_t* (*input_bytes)(void* ctx);
    /* The previous report, NULL if there is no second buffer */
    const uint8_t* (*previous_bytes)(void* ctx);
    bool (*alloc_previous)(void* ctx);
    void (*swap_buffers)(void* ctx);
    /* Hands a report payload to the HID stack; returns its status (0 success) */
    int (*deliver)(void* ctx, const uint8_t* payload, uint16_t length);

    /* commandSleep()/commandWakeup() on an event; timeout_ns 0 means no deadline */
    int (*gate_sleep)(void* ctx, const void* event, uint64_t timeout_ns);
    void (*gate_wakeup)(void* ctx, const void* event);

    void (*msleep)(void* ctx, uint32_t milliseconds);
    uint64_t (*now_ns)(void* ctx);

    /* The interrupt event source */
    void (*source_enable)(void* ctx);
    void (*source_disable)(void* ctx);
    /* The two polling timers: the interrupt simulator (fallback false) and the APIC fallback (true) */
    void (*timer_start)(void* ctx, bool fallback, uint32_t milliseconds);  /* enable and arm */
    void (*timer_arm)(void* ctx, bool fallback, uint32_t milliseconds);
    void (*timer_stop)(void* ctx, bool fallback);                          /* cancel and disable */

    /* The message is a literal with at most one %x conversion, taking arg */
    void (*log)(void* ctx, const char* message, uint32_t arg);
};

typedef struct i2chid_core {
    const struct i2chid_ops* ops;
    void* ctx;

    bool awake;
    bool ready_for_input;
    bool reset_pending;       /* also the gate event the RESET acknowledgement wait sleeps on */
    bool reset_in_progress;   /* also a gate event */
    bool is_interrupt_started;
    bool fallback_active;
    bool interrupt_seen;
    bool input_read_active;

    /* What the shim set up in handleStart() */
    bool has_interrupt_simulator;
    bool has_interrupt_source;
    bool has_fallback_timer;
    bool has_input_storage;
    uint16_t input_capacity;
    uint16_t command_register;
    uint32_t quirks;

    unsigned input_generation;
    uint16_t previous_length;
    bool fallback_wanted;     /* no interrupt has stopped the polling fallback yet: resume it after sleep */
    uint64_t polling_activity;
} i2chid_core;

void i2chid_core_init(i2chid_core* core, const struct i2chid_ops* ops, void* ctx);

/* releaseResources(): from here on nothing is read or delivered */
void i2chid_core_teardown(i2chid_core* core);

void i2chid_start_interrupt(i2chid_core* core);
void i2chid_stop_interrupt(i2chid_core* core);

/* The interrupt source fired */
void i2chid_interrupt_occurred(i2chid_core* core);
/* A polling timer fired; fallback tells which */
void i2chid_simulate_interrupt(i2chid_core* core, bool fallback);

/* SET_POWER, up to 5 attempts */
int i2chid_set_power(i2chid_core* core, bool on);
/* RESET and wait up to 12 s for the acknowledgement; BUSY if one is under way */
int i2chid_reset(i2chid_core* core);
/* The device's power state changed (0: off). Waits for a RESET in progress first. */
int i2chid_set_power_state(i2chid_core* core, unsigned long state);

/* Whether GET_REPORT/SET_REPORT may use the bus now: not asleep and no RESET under way */
bool i2chid_can_transfer_report(const i2chid_core* core);

#ifdef __cplusplus
}
#endif

#endif /* VoodooI2CHIDCore_h */
