//! The life cycle of an I2C-HID device (VoodooI2CHIDCore.c) in Rust, with the C ABI of VoodooI2CHIDCore.h:
//! RESET and its acknowledgement wait, power state changes and their order against the interrupt, the
//! interrupt/polling switch and the polling fallback, and the input report read.
//!
//! The C file stays in the repository as the reference the host tests compare against. The crate is
//! `no_std`, allocates nothing and has no globals; the object needs nothing from the kernel except
//! memcmp/memset. `panic=abort` with a trapping panic handler.
//!
//! **Re-entrancy.** The callbacks in `i2chid_ops` (the input read, the gate sleep) may open the device's
//! work loop gate, so other entry points can run on the same `i2chid_core` while one of them is waiting,
//! and the C++ shim changes its fields too. So no Rust reference to the core is ever created: every access is
//! a read or write through the raw pointer, as in C. The C `bool` fields are bytes here, read as `!= 0`.
#![cfg_attr(not(test), no_std)]
#![allow(non_camel_case_types, clippy::missing_safety_doc)]

pub mod mt;

use core::ffi::{c_char, c_int, c_ulong, c_void};
use core::ptr::addr_of;

pub const I2C_HID_PWR_ON: u8 = 0x00;
pub const I2C_HID_PWR_SLEEP: u8 = 0x01;

pub const I2C_HID_QUIRK_NO_IRQ_AFTER_RESET: u32 = 1 << 1;
pub const I2C_HID_QUIRK_BAD_INPUT_SIZE: u32 = 1 << 3;
pub const I2C_HID_QUIRK_NO_WAKEUP_AFTER_RESET: u32 = 1 << 4;
pub const I2C_HID_QUIRK_RESET_ON_RESUME: u32 = 1 << 5;
pub const I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND: u32 = 1 << 6;
pub const I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME: u32 = 1 << 7;
pub const I2C_HID_QUIRK_RE_POWER_ON: u32 = 1 << 8;

pub const I2CHID_OK: c_int = 0;
pub const I2CHID_BUSY: c_int = 0x10001;
pub const I2CHID_ABORTED: c_int = 0x10002;

pub const I2CHID_SLEEP_AWAKENED: c_int = 0;
pub const I2CHID_SLEEP_TIMED_OUT: c_int = 1;
pub const I2CHID_SLEEP_OTHER: c_int = 2;

// VoodooI2CHIDProtocol.h
const INTERRUPT_SIMULATOR_TIMEOUT: u32 = 5;
const INTERRUPT_SIMULATOR_TIMEOUT_BUSY: u32 = 2;
const INTERRUPT_SIMULATOR_TIMEOUT_IDLE: u32 = 50;
const I2CHID_OPCODE_RESET: u8 = 0x01;
const I2CHID_OPCODE_SET_POWER: u8 = 0x08;

const HID_ANY_ID: u16 = 0xFFFF;

/// `struct i2chid_ops`. A function pointer is an `Option` so that a NULL one is not undefined behavior to copy; calling
/// a missing one traps, as the NULL call of the C code would fault.
#[repr(C)]
pub struct i2chid_ops {
    pub write_i2c: Option<unsafe extern "C" fn(*mut c_void, *const u8, u16) -> c_int>,
    pub read_input: Option<unsafe extern "C" fn(*mut c_void) -> c_int>,
    pub input_bytes: Option<unsafe extern "C" fn(*mut c_void) -> *const u8>,
    pub previous_bytes: Option<unsafe extern "C" fn(*mut c_void) -> *const u8>,
    pub alloc_previous: Option<unsafe extern "C" fn(*mut c_void) -> bool>,
    pub swap_buffers: Option<unsafe extern "C" fn(*mut c_void)>,
    pub deliver: Option<unsafe extern "C" fn(*mut c_void, *const u8, u16) -> c_int>,
    pub gate_sleep: Option<unsafe extern "C" fn(*mut c_void, *const c_void, u64) -> c_int>,
    pub gate_wakeup: Option<unsafe extern "C" fn(*mut c_void, *const c_void)>,
    pub msleep: Option<unsafe extern "C" fn(*mut c_void, u32)>,
    pub now_ns: Option<unsafe extern "C" fn(*mut c_void) -> u64>,
    pub source_enable: Option<unsafe extern "C" fn(*mut c_void)>,
    pub source_disable: Option<unsafe extern "C" fn(*mut c_void)>,
    pub timer_start: Option<unsafe extern "C" fn(*mut c_void, bool, u32)>,
    pub timer_arm: Option<unsafe extern "C" fn(*mut c_void, bool, u32)>,
    pub timer_stop: Option<unsafe extern "C" fn(*mut c_void, bool)>,
    pub log: Option<unsafe extern "C" fn(*mut c_void, *const c_char, u32)>,
}

/// `i2chid_core`. The `u8` fields are C `bool`.
#[repr(C)]
pub struct i2chid_core {
    pub ops: *const i2chid_ops,
    pub ctx: *mut c_void,

    pub awake: u8,
    pub ready_for_input: u8,
    pub reset_pending: u8,
    pub reset_in_progress: u8,
    pub is_interrupt_started: u8,
    pub fallback_active: u8,
    pub interrupt_seen: u8,
    pub input_read_active: u8,

    pub has_interrupt_simulator: u8,
    pub has_interrupt_source: u8,
    pub has_fallback_timer: u8,
    pub has_input_storage: u8,
    pub input_capacity: u16,
    pub command_register: u16,
    pub quirks: u32,

    pub input_generation: u32,
    pub previous_length: u16,
    pub polling_activity: u64,
}

// The layout the C++ shim sees (x86_64 and arm64 LP64)
const _: () = {
    assert!(core::mem::size_of::<i2chid_ops>() == 17 * 8);
    assert!(core::mem::size_of::<i2chid_core>() == 56);
    assert!(core::mem::offset_of!(i2chid_core, ctx) == 8);
    assert!(core::mem::offset_of!(i2chid_core, awake) == 16);
    assert!(core::mem::offset_of!(i2chid_core, input_read_active) == 23);
    assert!(core::mem::offset_of!(i2chid_core, has_interrupt_simulator) == 24);
    assert!(core::mem::offset_of!(i2chid_core, has_input_storage) == 27);
    assert!(core::mem::offset_of!(i2chid_core, input_capacity) == 28);
    assert!(core::mem::offset_of!(i2chid_core, command_register) == 30);
    assert!(core::mem::offset_of!(i2chid_core, quirks) == 32);
    assert!(core::mem::offset_of!(i2chid_core, input_generation) == 36);
    assert!(core::mem::offset_of!(i2chid_core, previous_length) == 40);
    assert!(core::mem::offset_of!(i2chid_core, polling_activity) == 48);
};

#[cold]
fn missing_op() -> ! {
    trap()
}

fn trap() -> ! {
    #[cfg(target_arch = "x86_64")]
    unsafe {
        core::arch::asm!("ud2", options(noreturn))
    }
    #[cfg(not(target_arch = "x86_64"))]
    loop {}
}

#[cfg(not(test))]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    // Nothing above should panic. Should one slip in, trap (a kernel panic with a fault address) instead of hanging.
    trap()
}

/// Calls ops->name(ctx, args...) of the core. Only raw reads of the core.
macro_rules! op {
    ($core:expr, $name:ident $(, $arg:expr)*) => {{
        let ops = (*$core).ops;
        match (*ops).$name {
            Some(f) => f((*$core).ctx $(, $arg)*),
            None => missing_op(),
        }
    }};
}

macro_rules! flag {
    ($core:expr, $field:ident) => {
        (*$core).$field != 0
    };
}

macro_rules! set {
    ($core:expr, $field:ident, $value:expr) => {
        (*$core).$field = ($value) as u8
    };
}

/// A message is a literal with at most one %x conversion
macro_rules! log {
    ($core:expr, $message:literal, $arg:expr) => {
        op!($core, log, concat!($message, "\0").as_ptr() as *const c_char, $arg)
    };
}

struct Quirk {
    vendor: u16,
    product: u16,
    quirks: u32,
}

static I2C_HID_QUIRKS: [Quirk; 13] = [
    Quirk { vendor: 0x0911, product: 0x5288, quirks: I2C_HID_QUIRK_NO_IRQ_AFTER_RESET | I2C_HID_QUIRK_BAD_INPUT_SIZE }, // Hantick 5288
    Quirk { vendor: 0x103c, product: 0x184f, quirks: I2C_HID_QUIRK_NO_IRQ_AFTER_RESET }, // ITE, Voyo WinPad A15
    Quirk { vendor: 0x048d, product: 0x83db, quirks: I2C_HID_QUIRK_NO_IRQ_AFTER_RESET }, // ITE, Lenovo Yoga Slim 7x Gen 11 keyboard
    Quirk { vendor: 0x048d, product: 0x837a, quirks: I2C_HID_QUIRK_BAD_INPUT_SIZE }, // ITE, Lenovo Legion Y720
    Quirk { vendor: 0x2386, product: 0x3118, quirks: I2C_HID_QUIRK_NO_IRQ_AFTER_RESET }, // Raydium 3118
    Quirk { vendor: 0x044E, product: HID_ANY_ID, quirks: I2C_HID_QUIRK_RESET_ON_RESUME }, // Alps JP
    Quirk { vendor: 0x06cb, product: 0x7a13, quirks: I2C_HID_QUIRK_RESET_ON_RESUME }, // Synaptics SYNA2393
    // Same VID/PID-specific power workarounds as Linux i2c-hid.
    Quirk { vendor: 0x0488, product: 0x1063, quirks: I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND }, // Cirque
    Quirk { vendor: 0x0488, product: 0xd0c1, quirks: I2C_HID_QUIRK_NO_IRQ_AFTER_RESET }, // Cirque
    // At least some QTEC devices send garbage without another power on after the start
    Quirk { vendor: 0x6243, product: HID_ANY_ID, quirks: I2C_HID_QUIRK_RE_POWER_ON }, // QTEC
    // Sending the wakeup after reset breaks ELAN touchscreen controllers
    Quirk { vendor: 0x04f3, product: HID_ANY_ID, quirks: I2C_HID_QUIRK_NO_WAKEUP_AFTER_RESET }, // ELAN
    Quirk { vendor: 0x36b6, product: 0xc001, quirks: I2C_HID_QUIRK_NO_IRQ_AFTER_RESET }, // BLTP7853
    Quirk { vendor: 0x27c6, product: 0x0d42, quirks: I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME }, // Goodix
];

#[no_mangle]
pub extern "C" fn i2chid_lookup_quirks(vendor: u16, product: u16) -> u32 {
    let mut quirks = 0;
    for entry in I2C_HID_QUIRKS.iter() {
        if entry.vendor == vendor && (entry.product == HID_ANY_ID || entry.product == product) {
            quirks = entry.quirks;
        }
    }
    quirks
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_core_init(core: *mut i2chid_core, ops: *const i2chid_ops, ctx: *mut c_void) {
    core::ptr::write(
        core,
        i2chid_core {
            ops,
            ctx,
            awake: 1,
            ready_for_input: 0,
            reset_pending: 0,
            reset_in_progress: 0,
            is_interrupt_started: 0,
            fallback_active: 0,
            interrupt_seen: 0,
            input_read_active: 0,
            has_interrupt_simulator: 0,
            has_interrupt_source: 0,
            has_fallback_timer: 0,
            has_input_storage: 0,
            input_capacity: 0,
            command_register: 0,
            quirks: 0,
            input_generation: 0,
            previous_length: 0,
            polling_activity: 0,
        },
    );
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_core_teardown(core: *mut i2chid_core) {
    set!(core, ready_for_input, 0);
    set!(core, awake, 0);
    i2chid_stop_interrupt(core);
}

unsafe fn start_polling_fallback(core: *mut i2chid_core) {
    if !flag!(core, has_fallback_timer)
        || flag!(core, fallback_active)
        || flag!(core, has_interrupt_simulator)
        || !flag!(core, is_interrupt_started)
    {
        return;
    }
    // Polling compares each report with the previous one to back off while idle
    if op!(core, previous_bytes).is_null() && !op!(core, alloc_previous) {
        return;
    }
    log!(core, "No interrupt arrived after the reset, polling as a fallback until one does", 0);
    (*core).previous_length = 0;
    (*core).polling_activity = op!(core, now_ns);
    set!(core, fallback_active, 1);
    op!(core, timer_start, true, INTERRUPT_SIMULATOR_TIMEOUT);
}

unsafe fn stop_polling_fallback(core: *mut i2chid_core) {
    if !flag!(core, fallback_active) {
        return;
    }
    set!(core, fallback_active, 0);
    if flag!(core, has_fallback_timer) {
        op!(core, timer_stop, true);
    }
    log!(core, "Interrupts work, polling fallback stopped", 0);
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_start_interrupt(core: *mut i2chid_core) {
    if flag!(core, is_interrupt_started) {
        return;
    }

    if flag!(core, has_interrupt_simulator) {
        (*core).previous_length = 0;
        (*core).polling_activity = op!(core, now_ns);
        set!(core, is_interrupt_started, 1);
        op!(core, timer_start, false, INTERRUPT_SIMULATOR_TIMEOUT);
    } else if flag!(core, has_interrupt_source) {
        set!(core, is_interrupt_started, 1);
        op!(core, source_enable);
    }
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_stop_interrupt(core: *mut i2chid_core) {
    if !flag!(core, is_interrupt_started) {
        return;
    }

    (*core).input_generation = (*core).input_generation.wrapping_add(1);
    set!(core, is_interrupt_started, 0);
    if flag!(core, fallback_active) {
        set!(core, fallback_active, 0);
        op!(core, timer_stop, true);
    }
    if flag!(core, has_interrupt_simulator) {
        op!(core, timer_stop, false);
    } else if flag!(core, has_interrupt_source) {
        op!(core, source_disable);
    }
}

/// The input report length: its first two bytes, little endian
unsafe fn le16(p: *const u8) -> u16 {
    (*p as u16) | ((*p.add(1) as u16) << 8)
}

/// An input report starts with its total length (including the 2 length bytes). 0 is the reset
/// acknowledgement or "no report"; a usable report has payload and fits the buffer.
fn valid_input_length(length: u16, capacity: u16) -> bool {
    length > 2 && length <= capacity
}

/// Polling interval after a poll: fast while a reset is pending or the report changed in the last 250 ms,
/// back off to the idle interval after 1.5 s without a change
fn polling_interval_ms(reset_pending: bool, seen_change: bool, idle_ns: u64) -> u32 {
    if reset_pending || (seen_change && idle_ns < 250_000_000) {
        return INTERRUPT_SIMULATOR_TIMEOUT_BUSY;
    }
    if idle_ns >= 1_500_000_000 {
        return INTERRUPT_SIMULATOR_TIMEOUT_IDLE;
    }
    INTERRUPT_SIMULATOR_TIMEOUT
}

unsafe fn get_input_report(core: *mut i2chid_core) {
    // Recheck inside the work-loop gate, including callbacks queued before sleep.
    if !flag!(core, awake) && !flag!(core, reset_pending) {
        return;
    }
    if !flag!(core, has_input_storage) || flag!(core, input_read_active) {
        return;
    }

    // A controller wait can open a shared work-loop gate: discard the read if sleep or teardown intervened.
    let generation = (*core).input_generation;
    set!(core, input_read_active, 1);
    let read_result = op!(core, read_input);
    set!(core, input_read_active, 0);
    if read_result != 0 || generation != (*core).input_generation {
        return;
    }
    // A teardown with no generation change (nothing was started) released the buffer during the read
    if !flag!(core, has_input_storage) {
        return;
    }

    let report = op!(core, input_bytes);
    let mut length = le16(report);
    if length == 0 && flag!(core, reset_pending) {
        set!(core, reset_pending, 0);
        op!(core, gate_wakeup, addr_of!((*core).reset_pending) as *const c_void);
    }
    if !flag!(core, ready_for_input) {
        return;
    }
    // Linux I2C_HID_QUIRK_BAD_INPUT_SIZE: the device's length field is wrong, take the whole read
    if (*core).quirks & I2C_HID_QUIRK_BAD_INPUT_SIZE != 0 && length != 0 && (length > (*core).input_capacity || length < 2) {
        length = (*core).input_capacity;
    }
    if !valid_input_length(length, (*core).input_capacity) {
        return;
    }

    let previous = op!(core, previous_bytes);
    if !previous.is_null()
        && (length != (*core).previous_length
            || core::slice::from_raw_parts(previous, length as usize) != core::slice::from_raw_parts(report, length as usize))
    {
        (*core).polling_activity = op!(core, now_ns);
        (*core).previous_length = length;
        op!(core, swap_buffers);
    }

    // Clients can retain a delivered descriptor beyond handleReport(): the shim gives each valid report
    // independent storage.
    let ret = op!(core, deliver, report.add(2), length - 2);
    if ret != 0 {
        log!(core, "Error handling input report: 0x%.8x", ret as u32);
    }
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_interrupt_occurred(core: *mut i2chid_core) {
    // The interrupt source and command gate are attached to the same work loop.
    set!(core, interrupt_seen, 1);
    if flag!(core, fallback_active) {
        stop_polling_fallback(core);
    }
    if flag!(core, is_interrupt_started) {
        get_input_report(core);
    }
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_simulate_interrupt(core: *mut i2chid_core, fallback: bool) {
    if !flag!(core, is_interrupt_started) {
        return;
    }
    if fallback && !flag!(core, fallback_active) {
        return;
    }
    get_input_report(core);
    if !flag!(core, is_interrupt_started) {
        return;
    }

    let now = op!(core, now_ns);
    let idle_ns = now.wrapping_sub((*core).polling_activity);
    let interval = polling_interval_ms(flag!(core, reset_pending), (*core).previous_length != 0, idle_ns);
    op!(core, timer_arm, fallback, interval);
}

/// A 4-byte command: register, report type/ID, opcode (VoodooI2CHIDDeviceCommand)
unsafe fn write_command(core: *mut i2chid_core, report_type_id: u8, opcode: u8) -> c_int {
    let reg = (*core).command_register;
    let command = [reg as u8, (reg >> 8) as u8, report_type_id, opcode];
    op!(core, write_i2c, command.as_ptr(), 4)
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_set_power(core: *mut i2chid_core, on: bool) -> c_int {
    let mut attempts: c_int = 5;
    loop {
        let ret = write_command(core, if on { I2C_HID_PWR_ON } else { I2C_HID_PWR_SLEEP }, I2CHID_OPCODE_SET_POWER);
        op!(core, msleep, 100);
        if ret == I2CHID_OK {
            return ret;
        }
        attempts -= 1;
        if attempts <= 0 {
            return ret;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_reset(core: *mut i2chid_core) -> c_int {
    if flag!(core, reset_in_progress) {
        return I2CHID_BUSY;
    }

    set!(core, reset_in_progress, 1);
    let was_ready = flag!(core, ready_for_input);
    set!(core, ready_for_input, 0);
    let mut ret = i2chid_set_power(core, true);
    'done: {
        if ret != I2CHID_OK {
            break 'done;
        }

        // Establish the predicate before RESET can produce an interrupt.
        set!(core, reset_pending, 1);
        ret = write_command(core, 0, I2CHID_OPCODE_RESET);
        if ret != I2CHID_OK {
            break 'done;
        }

        if (*core).quirks & I2C_HID_QUIRK_NO_IRQ_AFTER_RESET != 0 {
            op!(core, msleep, 100);
            set!(core, reset_pending, 0);
        } else {
            // Preserve this driver's 12-second allowance for slow firmware.
            let deadline = op!(core, now_ns).wrapping_add(12_000_000_000);
            while flag!(core, reset_pending) {
                let now = op!(core, now_ns);
                let remaining = if deadline > now { deadline - now } else { 1 };
                let result = op!(core, gate_sleep, addr_of!((*core).reset_pending) as *const c_void, remaining);
                if result == I2CHID_SLEEP_TIMED_OUT && flag!(core, reset_pending) {
                    // Like Linux i2c-hid (and this driver before), a missing reset ACK is not fatal:
                    // plenty of devices never send it but work fine afterwards.
                    log!(core, "Timeout waiting for device to complete host initiated reset, continuing", 0);
                    // No interrupt has ever arrived on an APIC pin: it may not be routed, so poll as well
                    if !flag!(core, interrupt_seen) {
                        start_polling_fallback(core);
                    }
                    break;
                }
                if result != I2CHID_SLEEP_AWAKENED && result != I2CHID_SLEEP_TIMED_OUT {
                    ret = I2CHID_ABORTED;
                    break;
                }
            }
        }
    }

    // Linux i2c_hid_finish_hwreset(): SET_POWER(ON) after the reset, except for devices it breaks
    if ret == I2CHID_OK && (*core).quirks & I2C_HID_QUIRK_NO_WAKEUP_AFTER_RESET == 0 {
        ret = i2chid_set_power(core, true);
    }

    set!(core, reset_pending, 0);
    if ret != I2CHID_OK {
        log!(core, "HID reset failed: 0x%.8x", ret as u32);
        // Best effort only; preserve the original failure for the caller.
        let _ = i2chid_set_power(core, false);
        set!(core, awake, 0);
        i2chid_stop_interrupt(core);
    }
    set!(core, ready_for_input, was_ready && ret == I2CHID_OK);
    set!(core, reset_in_progress, 0);
    op!(core, gate_wakeup, addr_of!((*core).reset_in_progress) as *const c_void);
    ret
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_set_power_state(core: *mut i2chid_core, state: c_ulong) -> c_int {
    // Let an existing RESET finish before changing its power state.
    while flag!(core, reset_in_progress) {
        if op!(core, gate_sleep, addr_of!((*core).reset_in_progress) as *const c_void, 0) != I2CHID_SLEEP_AWAKENED {
            return I2CHID_ABORTED;
        }
    }
    if state == 0 {
        if !flag!(core, awake) {
            return I2CHID_OK;
        }
        set!(core, ready_for_input, 0);
        let mut ret = I2CHID_OK;
        if (*core).quirks & I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND == 0 {
            ret = i2chid_set_power(core, false);
        }
        // The provider may power down even if SET_POWER failed.
        i2chid_stop_interrupt(core);
        set!(core, awake, 0);
        return ret;
    }
    if flag!(core, awake) {
        return I2CHID_OK;
    }

    set!(core, ready_for_input, 0);
    if (*core).quirks & I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME != 0 {
        op!(core, msleep, 1500);
    }
    i2chid_start_interrupt(core); // Arm input after the firmware delay, before RESET.
    let ret = if (*core).quirks & I2C_HID_QUIRK_RESET_ON_RESUME != 0 { i2chid_reset(core) } else { i2chid_set_power(core, true) };
    if ret != I2CHID_OK {
        i2chid_stop_interrupt(core);
        return ret;
    }
    set!(core, awake, 1);
    set!(core, ready_for_input, 1);
    I2CHID_OK
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_can_transfer_report(core: *const i2chid_core) -> bool {
    (*core).awake != 0 && (*core).reset_in_progress == 0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quirks() {
        assert_eq!(i2chid_lookup_quirks(0x0911, 0x5288), I2C_HID_QUIRK_NO_IRQ_AFTER_RESET);
        assert_eq!(i2chid_lookup_quirks(0x044E, 0x1234), I2C_HID_QUIRK_RESET_ON_RESUME);
        assert_eq!(i2chid_lookup_quirks(0x0911, 0x0000), 0);
        assert_eq!(i2chid_lookup_quirks(0, 0), 0);
        assert_eq!(i2chid_lookup_quirks(0x27c6, 0x0d42), I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME);
    }

    #[test]
    fn polling_interval() {
        assert_eq!(polling_interval_ms(true, false, u64::MAX), 2);
        assert_eq!(polling_interval_ms(false, true, 249_999_999), 2);
        assert_eq!(polling_interval_ms(false, true, 250_000_000), 5);
        assert_eq!(polling_interval_ms(false, false, 1_499_999_999), 5);
        assert_eq!(polling_interval_ms(false, false, 1_500_000_000), 50);
    }

    #[test]
    fn input_length() {
        assert!(!valid_input_length(0, 64));
        assert!(!valid_input_length(2, 64));
        assert!(valid_input_length(3, 64));
        assert!(valid_input_length(64, 64));
        assert!(!valid_input_length(65, 64));
    }
}
