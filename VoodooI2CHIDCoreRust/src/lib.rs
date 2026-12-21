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
#![deny(unsafe_op_in_unsafe_fn)]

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
    pub fallback_wanted: u8,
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
    assert!(core::mem::offset_of!(i2chid_core, fallback_wanted) == 42);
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

// ---- the only place that touches the C memory ----

/// Access to the C side of the core: the `i2chid_core` fields, its ops and the input report buffers.
///
/// Everything unsafe in the life cycle code is in this module. Each field access is one read or write through the
/// raw pointer, as in C, and no Rust reference to the core is created, because the ops can re-enter other entry
/// points on the same core (see the crate documentation). The handles can only be made from pointers that come
/// from C, so their safe methods rely on the contract of `CoreRef::new`.
mod access {
    use super::*;
    use core::mem::offset_of;

    #[derive(Clone, Copy)]
    pub(super) struct CoreRef(*mut i2chid_core);

    /// An input report buffer handed out by the shim (`input_bytes`, `previous_bytes`)
    #[derive(Clone, Copy)]
    pub(super) struct Report(*const u8);

    /// The two fields whose addresses are the gate sleep events, as in C
    #[derive(Clone, Copy)]
    pub(super) enum Event {
        ResetPending,
        ResetInProgress,
    }

    /// ops->name(ctx, args...), trapping on a missing op as the NULL call of the C code would fault
    macro_rules! call {
        ($core:expr, $name:ident $(, $arg:expr)*) => {{
            let core = $core.0;
            // SAFETY: CoreRef::new; the arguments are plain values or pointers that are valid for the call
            unsafe {
                match (*(*core).ops).$name {
                    Some(f) => f((*core).ctx $(, $arg)*),
                    None => missing_op(),
                }
            }
        }};
    }

    impl CoreRef {
        /// # Safety
        /// `core` points to an `i2chid_core` whose `ops` points to a valid `i2chid_ops`, and stays valid for the
        /// call; the shim's buffers follow VoodooI2CHIDCore.h (`input_bytes` holds `input_capacity` bytes, at least
        /// 2, and `previous_bytes` is null or as large). Other entry points may run on the same core from inside an op.
        #[inline(always)]
        pub(super) unsafe fn new(core: *mut i2chid_core) -> Self {
            CoreRef(core)
        }

        pub(super) fn write_i2c(self, bytes: &[u8]) -> c_int {
            call!(self, write_i2c, bytes.as_ptr(), bytes.len() as u16)
        }
        pub(super) fn read_input(self) -> c_int {
            call!(self, read_input)
        }
        pub(super) fn input_bytes(self) -> Report {
            Report(call!(self, input_bytes))
        }
        /// None when the shim has no previous buffer
        pub(super) fn previous_bytes(self) -> Option<Report> {
            let p = call!(self, previous_bytes);
            if p.is_null() { None } else { Some(Report(p)) }
        }
        pub(super) fn has_previous_bytes(self) -> bool {
            !call!(self, previous_bytes).is_null()
        }
        pub(super) fn alloc_previous(self) -> bool {
            call!(self, alloc_previous)
        }
        pub(super) fn swap_buffers(self) {
            call!(self, swap_buffers)
        }
        /// Delivers the payload of `report`: the `length - 2` bytes after the length field (length > 2)
        pub(super) fn deliver(self, report: Report, length: u16) -> c_int {
            call!(self, deliver, report.0.wrapping_add(2), length - 2)
        }
        pub(super) fn gate_sleep(self, event: Event, timeout_ns: u64) -> c_int {
            call!(self, gate_sleep, self.event(event), timeout_ns)
        }
        pub(super) fn gate_wakeup(self, event: Event) {
            call!(self, gate_wakeup, self.event(event))
        }
        pub(super) fn msleep(self, ms: u32) {
            call!(self, msleep, ms)
        }
        pub(super) fn now_ns(self) -> u64 {
            call!(self, now_ns)
        }
        pub(super) fn source_enable(self) {
            call!(self, source_enable)
        }
        pub(super) fn source_disable(self) {
            call!(self, source_disable)
        }
        pub(super) fn timer_start(self, fallback: bool, ms: u32) {
            call!(self, timer_start, fallback, ms)
        }
        pub(super) fn timer_arm(self, fallback: bool, ms: u32) {
            call!(self, timer_arm, fallback, ms)
        }
        pub(super) fn timer_stop(self, fallback: bool) {
            call!(self, timer_stop, fallback)
        }
        /// The message has at most one %x conversion
        pub(super) fn log(self, message: &CStr, arg: u32) {
            call!(self, log, message.as_ptr(), arg)
        }

        /// The event's address: the address of its field, computed without touching the core
        fn event(self, event: Event) -> *const c_void {
            let offset = match event {
                Event::ResetPending => offset_of!(i2chid_core, reset_pending),
                Event::ResetInProgress => offset_of!(i2chid_core, reset_in_progress),
            };
            self.0.cast::<u8>().wrapping_add(offset) as *const c_void
        }
    }

    /// Getter and setter per field, each one read or write through the raw pointer
    macro_rules! fields {
        ($($field:ident, $set:ident: $t:ty;)*) => {
            impl CoreRef {
                $(
                    #[inline(always)]
                    #[allow(dead_code)]
                    pub(super) fn $field(self) -> $t {
                        // SAFETY: CoreRef::new
                        unsafe { addr_of!((*self.0).$field).read() }
                    }
                    #[inline(always)]
                    #[allow(dead_code)]
                    pub(super) fn $set(self, value: $t) {
                        // SAFETY: CoreRef::new
                        unsafe { addr_of_mut!((*self.0).$field).write(value) }
                    }
                )*
            }
        };
    }

    /// The C `bool` fields: read as `!= 0`, written as 0 or 1
    macro_rules! flags {
        ($($field:ident, $set:ident;)*) => {
            impl CoreRef {
                $(
                    #[inline(always)]
                    #[allow(dead_code)]
                    pub(super) fn $field(self) -> bool {
                        // SAFETY: CoreRef::new
                        unsafe { addr_of!((*self.0).$field).read() != 0 }
                    }
                    #[inline(always)]
                    #[allow(dead_code)]
                    pub(super) fn $set(self, value: bool) {
                        // SAFETY: CoreRef::new
                        unsafe { addr_of_mut!((*self.0).$field).write(value as u8) }
                    }
                )*
            }
        };
    }

    flags! {
        awake, set_awake;
        ready_for_input, set_ready_for_input;
        reset_pending, set_reset_pending;
        reset_in_progress, set_reset_in_progress;
        is_interrupt_started, set_is_interrupt_started;
        fallback_active, set_fallback_active;
        fallback_wanted, set_fallback_wanted;
        interrupt_seen, set_interrupt_seen;
        input_read_active, set_input_read_active;
        has_interrupt_simulator, set_has_interrupt_simulator;
        has_interrupt_source, set_has_interrupt_source;
        has_fallback_timer, set_has_fallback_timer;
        has_input_storage, set_has_input_storage;
    }

    fields! {
        input_capacity, set_input_capacity: u16;
        command_register, set_command_register: u16;
        quirks, set_quirks: u32;
        input_generation, set_input_generation: u32;
        previous_length, set_previous_length: u16;
        polling_activity, set_polling_activity: u64;
    }

    impl Report {
        /// The report's first two bytes, little endian: its total length
        pub(super) fn length(self) -> u16 {
            // SAFETY: CoreRef::new (a report buffer holds at least 2 bytes)
            let bytes = unsafe { self.0.cast::<[u8; 2]>().read() };
            u16::from_le_bytes(bytes)
        }

        /// The first `length` bytes are equal (length <= input_capacity)
        pub(super) fn same_start(self, other: Report, length: u16) -> bool {
            // SAFETY: CoreRef::new (both buffers hold input_capacity bytes); the slices do not outlive the call
            unsafe {
                core::slice::from_raw_parts(self.0, length as usize) == core::slice::from_raw_parts(other.0, length as usize)
            }
        }
    }
}

use access::{CoreRef, Event};
use core::ffi::CStr;
use core::ptr::addr_of_mut;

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


// ---- the C entry points: the pointer becomes a handle, the rest is safe code ----

#[no_mangle]
pub unsafe extern "C" fn i2chid_core_init(core: *mut i2chid_core, ops: *const i2chid_ops, ctx: *mut c_void) {
    let value = i2chid_core {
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
        fallback_wanted: 0,
        polling_activity: 0,
    };
    // SAFETY: the caller passes writable storage for the core
    unsafe { core.write(value) }
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_core_teardown(core: *mut i2chid_core) {
    // SAFETY: the caller passes an initialised core
    teardown(unsafe { CoreRef::new(core) })
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_start_interrupt(core: *mut i2chid_core) {
    // SAFETY: as above
    start_interrupt(unsafe { CoreRef::new(core) })
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_stop_interrupt(core: *mut i2chid_core) {
    // SAFETY: as above
    stop_interrupt(unsafe { CoreRef::new(core) })
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_interrupt_occurred(core: *mut i2chid_core) {
    // SAFETY: as above
    interrupt_occurred(unsafe { CoreRef::new(core) })
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_simulate_interrupt(core: *mut i2chid_core, fallback: bool) {
    // SAFETY: as above
    simulate_interrupt(unsafe { CoreRef::new(core) }, fallback)
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_set_power(core: *mut i2chid_core, on: bool) -> c_int {
    // SAFETY: as above
    set_power(unsafe { CoreRef::new(core) }, on)
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_reset(core: *mut i2chid_core) -> c_int {
    // SAFETY: as above
    reset(unsafe { CoreRef::new(core) })
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_set_power_state(core: *mut i2chid_core, state: c_ulong) -> c_int {
    // SAFETY: as above
    set_power_state(unsafe { CoreRef::new(core) }, state)
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_can_transfer_report(core: *const i2chid_core) -> bool {
    // SAFETY: as above; only read
    let core = unsafe { CoreRef::new(core as *mut i2chid_core) };
    core.awake() && !core.reset_in_progress()
}

// ---- the life cycle (safe) ----

fn teardown(core: CoreRef) {
    core.set_ready_for_input(false);
    core.set_awake(false);
    stop_interrupt(core);
}

fn start_polling_fallback(core: CoreRef) {
    if !core.has_fallback_timer() || core.fallback_active() || core.has_interrupt_simulator() || !core.is_interrupt_started() {
        return;
    }
    // Polling compares each report with the previous one to back off while idle
    if !core.has_previous_bytes() && !core.alloc_previous() {
        return;
    }
    core.log(c"No interrupt arrived after the reset, polling as a fallback until one does", 0);
    core.set_previous_length(0);
    core.set_polling_activity(core.now_ns());
    core.set_fallback_active(true);
    core.set_fallback_wanted(true);
    core.timer_start(true, INTERRUPT_SIMULATOR_TIMEOUT);
}

fn stop_polling_fallback(core: CoreRef) {
    if !core.fallback_active() {
        return;
    }
    core.set_fallback_active(false);
    core.set_fallback_wanted(false);
    if core.has_fallback_timer() {
        core.timer_stop(true);
    }
    core.log(c"Interrupts work, polling fallback stopped", 0);
}

fn start_interrupt(core: CoreRef) {
    if core.is_interrupt_started() {
        return;
    }

    if core.has_interrupt_simulator() {
        core.set_previous_length(0);
        core.set_polling_activity(core.now_ns());
        core.set_is_interrupt_started(true);
        core.timer_start(false, INTERRUPT_SIMULATOR_TIMEOUT);
    } else if core.has_interrupt_source() {
        core.set_is_interrupt_started(true);
        core.source_enable();
    }
}

fn stop_interrupt(core: CoreRef) {
    if !core.is_interrupt_started() {
        return;
    }

    core.set_input_generation(core.input_generation().wrapping_add(1));
    core.set_is_interrupt_started(false);
    if core.fallback_active() {
        core.set_fallback_active(false);
        core.timer_stop(true);
    }
    if core.has_interrupt_simulator() {
        core.timer_stop(false);
    } else if core.has_interrupt_source() {
        core.source_disable();
    }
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

fn get_input_report(core: CoreRef) {
    // Recheck inside the work-loop gate, including callbacks queued before sleep.
    if !core.awake() && !core.reset_pending() {
        return;
    }
    if !core.has_input_storage() || core.input_read_active() {
        return;
    }

    // A controller wait can open a shared work-loop gate: discard the read if sleep or teardown intervened.
    let generation = core.input_generation();
    core.set_input_read_active(true);
    let read_result = core.read_input();
    core.set_input_read_active(false);
    if read_result != 0 || generation != core.input_generation() {
        return;
    }
    // A teardown with no generation change (nothing was started) released the buffer during the read
    if !core.has_input_storage() {
        return;
    }

    let report = core.input_bytes();
    let mut length = report.length();
    if length == 0 && core.reset_pending() {
        core.set_reset_pending(false);
        core.gate_wakeup(Event::ResetPending);
    }
    if !core.ready_for_input() {
        return;
    }
    let capacity = core.input_capacity();
    // Linux I2C_HID_QUIRK_BAD_INPUT_SIZE: the device's length field is wrong, take the whole read
    if core.quirks() & I2C_HID_QUIRK_BAD_INPUT_SIZE != 0 && length != 0 && (length > capacity || length < 2) {
        length = capacity;
    }
    if !valid_input_length(length, core.input_capacity()) {
        return;
    }

    if let Some(previous) = core.previous_bytes() {
        if length != core.previous_length() || !previous.same_start(report, length) {
            core.set_polling_activity(core.now_ns());
            core.set_previous_length(length);
            core.swap_buffers();
        }
    }

    // Clients can retain a delivered descriptor beyond handleReport(): the shim gives each valid report
    // independent storage.
    let ret = core.deliver(report, length);
    if ret != 0 {
        core.log(c"Error handling input report: 0x%.8x", ret as u32);
    }
}

fn interrupt_occurred(core: CoreRef) {
    // The interrupt source and command gate are attached to the same work loop.
    core.set_interrupt_seen(true);
    if core.fallback_active() {
        stop_polling_fallback(core);
    }
    if core.is_interrupt_started() {
        get_input_report(core);
    }
}

fn simulate_interrupt(core: CoreRef, fallback: bool) {
    if !core.is_interrupt_started() {
        return;
    }
    if fallback && !core.fallback_active() {
        return;
    }
    get_input_report(core);
    if !core.is_interrupt_started() {
        return;
    }

    let now = core.now_ns();
    let idle_ns = now.wrapping_sub(core.polling_activity());
    let interval = polling_interval_ms(core.reset_pending(), core.previous_length() != 0, idle_ns);
    core.timer_arm(fallback, interval);
}

/// A 4-byte command: register, report type/ID, opcode (VoodooI2CHIDDeviceCommand)
fn write_command(core: CoreRef, report_type_id: u8, opcode: u8) -> c_int {
    let reg = core.command_register();
    core.write_i2c(&[reg as u8, (reg >> 8) as u8, report_type_id, opcode])
}

fn set_power(core: CoreRef, on: bool) -> c_int {
    let mut attempts: c_int = 5;
    loop {
        let ret = write_command(core, if on { I2C_HID_PWR_ON } else { I2C_HID_PWR_SLEEP }, I2CHID_OPCODE_SET_POWER);
        core.msleep(100);
        if ret == I2CHID_OK {
            return ret;
        }
        attempts -= 1;
        if attempts <= 0 {
            return ret;
        }
    }
}

fn reset(core: CoreRef) -> c_int {
    if core.reset_in_progress() {
        return I2CHID_BUSY;
    }

    core.set_reset_in_progress(true);
    let was_ready = core.ready_for_input();
    core.set_ready_for_input(false);
    let mut ret = set_power(core, true);
    'done: {
        if ret != I2CHID_OK {
            break 'done;
        }

        // Establish the predicate before RESET can produce an interrupt.
        core.set_reset_pending(true);
        ret = write_command(core, 0, I2CHID_OPCODE_RESET);
        if ret != I2CHID_OK {
            break 'done;
        }

        if core.quirks() & I2C_HID_QUIRK_NO_IRQ_AFTER_RESET != 0 {
            core.msleep(100);
            core.set_reset_pending(false);
        } else {
            // Preserve this driver's 12-second allowance for slow firmware.
            let deadline = core.now_ns().wrapping_add(12_000_000_000);
            while core.reset_pending() {
                let now = core.now_ns();
                let remaining = if deadline > now { deadline - now } else { 1 };
                let result = core.gate_sleep(Event::ResetPending, remaining);
                if result == I2CHID_SLEEP_TIMED_OUT && core.reset_pending() {
                    // Like Linux i2c-hid (and this driver before), a missing reset ACK is not fatal:
                    // plenty of devices never send it but work fine afterwards.
                    core.log(c"Timeout waiting for device to complete host initiated reset, continuing", 0);
                    // No interrupt has ever arrived on an APIC pin: it may not be routed, so poll as well
                    if !core.interrupt_seen() {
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
    if ret == I2CHID_OK && core.quirks() & I2C_HID_QUIRK_NO_WAKEUP_AFTER_RESET == 0 {
        ret = set_power(core, true);
    }

    core.set_reset_pending(false);
    if ret != I2CHID_OK {
        core.log(c"HID reset failed: 0x%.8x", ret as u32);
        // Best effort only; preserve the original failure for the caller.
        let _ = set_power(core, false);
        core.set_awake(false);
        stop_interrupt(core);
    }
    core.set_ready_for_input(was_ready && ret == I2CHID_OK);
    core.set_reset_in_progress(false);
    core.gate_wakeup(Event::ResetInProgress);
    ret
}

fn set_power_state(core: CoreRef, state: c_ulong) -> c_int {
    // Let an existing RESET finish before changing its power state.
    while core.reset_in_progress() {
        if core.gate_sleep(Event::ResetInProgress, 0) != I2CHID_SLEEP_AWAKENED {
            return I2CHID_ABORTED;
        }
    }
    if state == 0 {
        if !core.awake() {
            return I2CHID_OK;
        }
        core.set_ready_for_input(false);
        let mut ret = I2CHID_OK;
        if core.quirks() & I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND == 0 {
            ret = set_power(core, false);
        }
        // The provider may power down even if SET_POWER failed.
        stop_interrupt(core);
        core.set_awake(false);
        return ret;
    }
    if core.awake() {
        return I2CHID_OK;
    }

    core.set_ready_for_input(false);
    if core.quirks() & I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME != 0 {
        core.msleep(1500);
    }
    start_interrupt(core); // Arm input after the firmware delay, before RESET.
    // Sleep stopped the polling fallback, and only a RESET without an acknowledgement starts it. A device that
    // depends on it would stay silent after wake (and could not deliver the acknowledgement either).
    if core.fallback_wanted() {
        start_polling_fallback(core);
    }
    let ret = if core.quirks() & I2C_HID_QUIRK_RESET_ON_RESUME != 0 { reset(core) } else { set_power(core, true) };
    if ret != I2CHID_OK {
        stop_interrupt(core);
        return ret;
    }
    core.set_awake(true);
    core.set_ready_for_input(true);
    I2CHID_OK
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quirks() {
        assert_eq!(i2chid_lookup_quirks(0x0911, 0x5288), I2C_HID_QUIRK_NO_IRQ_AFTER_RESET | I2C_HID_QUIRK_BAD_INPUT_SIZE);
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
