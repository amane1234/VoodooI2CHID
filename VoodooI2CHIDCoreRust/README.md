# VoodooI2CHIDCoreRust

`VoodooI2CHID/VoodooI2CHIDCore.c` (the device life cycle: RESET and its acknowledgement wait, power state changes, the interrupt/polling switch and the APIC polling fallback, the input report read) ported to Rust with its original C ABI, so `VoodooI2CHIDDevice.cpp` and `VoodooI2CHIDCore.h` are unchanged. The kext links this crate's single object; the C file stays in the repository as the reference the tests compare with. `VoodooI2CHIDProtocol.h` keeps the structures and declarations; its functions are in `src/proto.rs`, used by both the core and the C++ shim.

`no_std`, no allocation, no globals; the object needs only the memory functions of libkern (`build-object.sh` fails if anything else appears). `panic=abort` with a trapping panic handler. `struct i2chid_core` and `struct i2chid_ops` are mirrored with `#[repr(C)]` and their size and offsets are checked at compile time; the C++ shim reads and writes core fields directly. C `bool` fields are bytes.

**Re-entrancy.** The ops `read_input` and `gate_sleep` may open the device's work loop gate, so other entry points run on the same core while one is waiting. Every field of the core that can change is therefore an atomic (relaxed, a plain load or store on x86_64), and the core is only borrowed shared. The event a gate sleep waits on is the address of the `reset_pending` / `reset_in_progress` field, as in C.

**Where the unsafe code is.** The crate denies `unsafe_op_in_unsafe_fn`. The entry points take references, so what the headers require of a pointer is in their signatures. That C passes valid pointers is still a matter of the contract in those headers, not something Rust can check. The ops are declared safe to call: by the header they may be called with the `ctx` given to `i2chid_core_init()`, and a table can only come from C. What is left is where a pointer and a length become a slice (`i2chid_frame_set_report()`, `i2chid_touch_multi_finger()`), reading the two input report buffers (`access` module of `src/lib.rs`) and the trap of the panic handler.

## Multitouch core (`src/mt.rs`)

The numbers of `VoodooI2CMultitouchHIDEventDriver` that come from the device's HID descriptor and reports, as pure functions with the C ABI of `VoodooI2CHID/VoodooI2CHIDMultitouchCore.h`: the physical size of an axis with its unit exponent, the calibration range, the 8-bit report plan (how many reports one frame is spread over) and its step, the wrapper index and the button bit arithmetic. The driver keeps the IOKit side (`IOHIDElement`, `OSArray`). `Tests/MtReference.hpp` holds the original code and `Tests/MtDiff.cpp` compares the two.

Behavior kept as it was, including its oddities: a contact count that does not fit 8 bits (256 or more) is truncated, so 256 contacts plan 0 reports; `setButtonState` stores the new value as the last value too. One change: a Button page usage 0 used to shift by `usage - 2` (undefined behavior); it is ignored now.

## Other modules

| Module | Interface in `VoodooI2CHID/` | What it does | Compared with |
|---|---|---|---|
| `src/proto.rs` | `VoodooI2CHIDProtocol.h` | Wire protocol: descriptor check, GET_REPORT/SET_REPORT encoding and framing, length checks, polling interval | `Tests/ProtocolReference.h` (`ProtoDiff.cpp`) |
| `src/touch.rs` | `VoodooI2CHIDTouchCore.h` | Touchscreen and stylus gestures. Returns a list of actions; the driver posts the events and runs the timers | `Tests/TouchReference.hpp` (`TouchDiff.cpp`) |
| `src/sensor.rs` | `Sensors/VoodooI2CHIDSensorCore.h` | Feature report field length, accelerometer orientation | `SensorDiff.cpp` |

## Build

```bash
./build-object.sh                              # host
TARGET=x86_64-apple-darwin ./build-object.sh   # kext (rustup target add x86_64-apple-darwin)
```

The result is `target/obj/voodoo_i2c_hid_core.o`. The Xcode project runs the script as the first build phase of the VoodooI2CHID target and links the object through `OTHER_LDFLAGS`; `VoodooI2CHIDCore.c` is no longer in the target's Sources.

## Test

```bash
cargo test --lib                 # Rust unit tests
make -C ../Tests test-rust       # the C host tests against the Rust object
```

`test-rust` runs, under ASan and UBSan: the core's unit tests, the differential test against the original C++ (20,000 random event scenarios, the same system calls in the same order and the same state after every step), the replay of the `fuzz_core` target with 100,000 random inputs plus the corpus, and the differential tests of the other modules (`proto_diff`, `mt_diff`, `touch_diff`, `sensor_diff`).
