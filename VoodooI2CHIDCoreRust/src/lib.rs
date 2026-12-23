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
//! and the C++ shim changes its fields too. So every field that can change is an atomic (relaxed: a plain load
//! or store on x86_64) and the core is only ever borrowed shared. The C `bool` fields are bytes here, read as
//! `!= 0`.
#![cfg_attr(not(test), no_std)]
#![allow(non_camel_case_types, clippy::missing_safety_doc)]
#![deny(unsafe_op_in_unsafe_fn)]

pub mod mt;
pub mod proto;
pub mod sensor;
pub mod touch;

use core::ffi::{c_char, c_int, c_ulong, c_void};
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicU16, AtomicU32, AtomicU64, AtomicU8};
use proto::{polling_interval_ms, valid_input_length, INTERRUPT_SIMULATOR_TIMEOUT};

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
const I2CHID_OPCODE_RESET: u8 = 0x01;
const I2CHID_OPCODE_SET_POWER: u8 = 0x08;

const HID_ANY_ID: u16 = 0xFFFF;

/// `struct i2chid_ops`. A function pointer is an `Option` so that a NULL one is not undefined behavior to copy; calling
/// a missing one traps, as the NULL call of the C code would fault. By the contract of VoodooI2CHIDCore.h they may be
/// called with the `ctx` given to i2chid_core_init(), which is why they are safe to call here: the fields are private,
/// so a table only comes from C.
#[repr(C)]
pub struct i2chid_ops {
    write_i2c: Option<extern "C" fn(*mut c_void, *const u8, u16) -> c_int>,
    read_input: Option<extern "C" fn(*mut c_void) -> c_int>,
    input_bytes: Option<extern "C" fn(*mut c_void) -> *const u8>,
    previous_bytes: Option<extern "C" fn(*mut c_void) -> *const u8>,
    alloc_previous: Option<extern "C" fn(*mut c_void) -> bool>,
    swap_buffers: Option<extern "C" fn(*mut c_void)>,
    deliver: Option<extern "C" fn(*mut c_void, *const u8, u16) -> c_int>,
    gate_sleep: Option<extern "C" fn(*mut c_void, *const c_void, u64) -> c_int>,
    gate_wakeup: Option<extern "C" fn(*mut c_void, *const c_void)>,
    msleep: Option<extern "C" fn(*mut c_void, u32)>,
    now_ns: Option<extern "C" fn(*mut c_void) -> u64>,
    source_enable: Option<extern "C" fn(*mut c_void)>,
    source_disable: Option<extern "C" fn(*mut c_void)>,
    timer_start: Option<extern "C" fn(*mut c_void, bool, u32)>,
    timer_arm: Option<extern "C" fn(*mut c_void, bool, u32)>,
    timer_stop: Option<extern "C" fn(*mut c_void, bool)>,
    log: Option<extern "C" fn(*mut c_void, *const c_char, u32)>,
}

/// `i2chid_core`. The `u8` fields are C `bool`.
#[repr(C)]
pub struct i2chid_core {
    // set by i2chid_core_init() and never changed; the table is a static of the shim
    ops: &'static i2chid_ops,
    ctx: *mut c_void,

    awake: AtomicU8,
    ready_for_input: AtomicU8,
    reset_pending: AtomicU8,
    reset_in_progress: AtomicU8,
    is_interrupt_started: AtomicU8,
    fallback_active: AtomicU8,
    interrupt_seen: AtomicU8,
    input_read_active: AtomicU8,

    has_interrupt_simulator: AtomicU8,
    has_interrupt_source: AtomicU8,
    has_fallback_timer: AtomicU8,
    has_input_storage: AtomicU8,
    input_capacity: AtomicU16,
    command_register: AtomicU16,
    quirks: AtomicU32,

    input_generation: AtomicU32,
    previous_length: AtomicU16,
    fallback_wanted: AtomicU8,
    polling_activity: AtomicU64,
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
/// The unsafe code of the life cycle is in this module: reading the report buffers. The entry points rely on the
/// contract of VoodooI2CHIDCore.h: the core was set up by i2chid_core_init() and stays valid for the call, the shim's
/// `input_bytes` holds `input_capacity` bytes (at least 2) and `previous_bytes` is null or as large. Other entry
/// points may run on the same core from inside an op.
mod access {
    use super::*;
    use core::sync::atomic::Ordering::Relaxed;

    pub(super) type CoreRef<'a> = &'a i2chid_core;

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
        ($core:expr, $name:ident $(, $arg:expr)*) => {
            match $core.ops.$name {
                Some(f) => f($core.ctx $(, $arg)*),
                None => missing_op(),
            }
        };
    }

    impl i2chid_core {
        pub(super) fn write_i2c(&self, bytes: &[u8]) -> c_int {
            call!(self, write_i2c, bytes.as_ptr(), bytes.len() as u16)
        }
        pub(super) fn read_input(&self) -> c_int {
            call!(self, read_input)
        }
        pub(super) fn input_bytes(&self) -> Report {
            Report(call!(self, input_bytes))
        }
        /// None when the shim has no previous buffer
        pub(super) fn previous_bytes(&self) -> Option<Report> {
            let p = call!(self, previous_bytes);
            if p.is_null() { None } else { Some(Report(p)) }
        }
        pub(super) fn has_previous_bytes(&self) -> bool {
            !call!(self, previous_bytes).is_null()
        }
        pub(super) fn alloc_previous(&self) -> bool {
            call!(self, alloc_previous)
        }
        pub(super) fn swap_buffers(&self) {
            call!(self, swap_buffers)
        }
        /// Delivers the payload of `report`: the `length - 2` bytes after the length field (length > 2)
        pub(super) fn deliver(&self, report: Report, length: u16) -> c_int {
            call!(self, deliver, report.0.wrapping_add(2), length - 2)
        }
        pub(super) fn gate_sleep(&self, event: Event, timeout_ns: u64) -> c_int {
            call!(self, gate_sleep, self.event(event), timeout_ns)
        }
        pub(super) fn gate_wakeup(&self, event: Event) {
            call!(self, gate_wakeup, self.event(event))
        }
        pub(super) fn msleep(&self, ms: u32) {
            call!(self, msleep, ms)
        }
        pub(super) fn now_ns(&self) -> u64 {
            call!(self, now_ns)
        }
        pub(super) fn source_enable(&self) {
            call!(self, source_enable)
        }
        pub(super) fn source_disable(&self) {
            call!(self, source_disable)
        }
        pub(super) fn timer_start(&self, fallback: bool, ms: u32) {
            call!(self, timer_start, fallback, ms)
        }
        pub(super) fn timer_arm(&self, fallback: bool, ms: u32) {
            call!(self, timer_arm, fallback, ms)
        }
        pub(super) fn timer_stop(&self, fallback: bool) {
            call!(self, timer_stop, fallback)
        }
        /// The message has at most one %x conversion
        pub(super) fn log(&self, message: &CStr, arg: u32) {
            call!(self, log, message.as_ptr(), arg)
        }

        /// The event's address: the address of its field, as in C
        fn event(&self, event: Event) -> *const c_void {
            let field = match event {
                Event::ResetPending => &self.reset_pending,
                Event::ResetInProgress => &self.reset_in_progress,
            };
            core::ptr::from_ref(field).cast()
        }
    }

    /// Getter and setter per field, each one load or store
    macro_rules! fields {
        ($($field:ident, $set:ident: $t:ty;)*) => {
            impl i2chid_core {
                $(
                    #[inline(always)]
                    #[allow(dead_code)]
                    pub(super) fn $field(&self) -> $t {
                        self.$field.load(Relaxed)
                    }
                    #[inline(always)]
                    #[allow(dead_code)]
                    pub(super) fn $set(&self, value: $t) {
                        self.$field.store(value, Relaxed)
                    }
                )*
            }
        };
    }

    /// The C `bool` fields: read as `!= 0`, written as 0 or 1
    macro_rules! flags {
        ($($field:ident, $set:ident;)*) => {
            impl i2chid_core {
                $(
                    #[inline(always)]
                    #[allow(dead_code)]
                    pub(super) fn $field(&self) -> bool {
                        self.$field.load(Relaxed) != 0
                    }
                    #[inline(always)]
                    #[allow(dead_code)]
                    pub(super) fn $set(&self, value: bool) {
                        self.$field.store(value as u8, Relaxed)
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
            // SAFETY: the module contract (a report buffer holds at least 2 bytes)
            let bytes = unsafe { self.0.cast::<[u8; 2]>().read() };
            u16::from_le_bytes(bytes)
        }

        /// The first `length` bytes are equal (length <= input_capacity)
        pub(super) fn same_start(self, other: Report, length: u16) -> bool {
            // SAFETY: the module contract (both buffers hold input_capacity bytes); the slices do not outlive the call
            unsafe {
                core::slice::from_raw_parts(self.0, length as usize) == core::slice::from_raw_parts(other.0, length as usize)
            }
        }
    }
}

use access::{CoreRef, Event};
use core::ffi::CStr;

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
pub extern "C" fn i2chid_core_init(core: &mut MaybeUninit<i2chid_core>, ops: &'static i2chid_ops, ctx: *mut c_void) {
    core.write(i2chid_core {
        ops,
        ctx,
        awake: AtomicU8::new(1),
        ready_for_input: AtomicU8::new(0),
        reset_pending: AtomicU8::new(0),
        reset_in_progress: AtomicU8::new(0),
        is_interrupt_started: AtomicU8::new(0),
        fallback_active: AtomicU8::new(0),
        interrupt_seen: AtomicU8::new(0),
        input_read_active: AtomicU8::new(0),
        has_interrupt_simulator: AtomicU8::new(0),
        has_interrupt_source: AtomicU8::new(0),
        has_fallback_timer: AtomicU8::new(0),
        has_input_storage: AtomicU8::new(0),
        input_capacity: AtomicU16::new(0),
        command_register: AtomicU16::new(0),
        quirks: AtomicU32::new(0),
        input_generation: AtomicU32::new(0),
        previous_length: AtomicU16::new(0),
        fallback_wanted: AtomicU8::new(0),
        polling_activity: AtomicU64::new(0),
    });
}

#[no_mangle]
pub extern "C" fn i2chid_core_teardown(core: &i2chid_core) {
    teardown(core)
}

#[no_mangle]
pub extern "C" fn i2chid_start_interrupt(core: &i2chid_core) {
    start_interrupt(core)
}

#[no_mangle]
pub extern "C" fn i2chid_stop_interrupt(core: &i2chid_core) {
    stop_interrupt(core)
}

#[no_mangle]
pub extern "C" fn i2chid_interrupt_occurred(core: &i2chid_core) {
    interrupt_occurred(core)
}

#[no_mangle]
pub extern "C" fn i2chid_simulate_interrupt(core: &i2chid_core, fallback: bool) {
    simulate_interrupt(core, fallback)
}

#[no_mangle]
pub extern "C" fn i2chid_set_power(core: &i2chid_core, on: bool) -> c_int {
    set_power(core, on)
}

#[no_mangle]
pub extern "C" fn i2chid_reset(core: &i2chid_core) -> c_int {
    reset(core)
}

#[no_mangle]
pub extern "C" fn i2chid_set_power_state(core: &i2chid_core, state: c_ulong) -> c_int {
    set_power_state(core, state)
}

#[no_mangle]
pub extern "C" fn i2chid_can_transfer_report(core: &i2chid_core) -> bool {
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
}
