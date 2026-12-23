# Tests

Two parts of `VoodooI2CHIDDevice` are plain C, so the kext and these host tests compile the same code:

- `VoodooI2CHID/VoodooI2CHIDProtocol.h`: the wire protocol (below). The kext uses its Rust implementation; `make test` compiles the original C++ of `ProtocolReference.h`.
- `VoodooI2CHID/VoodooI2CHIDCore.h/.c`: the device life cycle: RESET and its 12 s acknowledgement wait, power transitions with the quirks, the interrupt/polling switch and the APIC polling fallback, the input report read (generation check, change detection, delivery). It reaches the system only through `struct i2chid_ops`; `VoodooI2CHIDDevice.cpp` is the IOKit side that supplies those callbacks.

Tests of the core:

| Test | What it does |
|---|---|
| `HIDCoreTests.c` | Explicit expectations (reset, timeouts, failures, input filtering, polling, power, quirks, teardown) |
| `HIDDiff.cpp` + `HIDReference.hpp` | Runs random event sequences through the C core and through the original C++ (`HIDReference.hpp`, the methods of `VoodooI2CHIDDevice` as of c3f4f99 copied over a fake IOKit), and requires the same system calls in the same order, the same return values and the same state after every step |
| `fuzz_core.c` | libFuzzer target with invariants; `make test` replays random inputs and the corpus through it with ASan/UBSan, since Apple's clang has no libFuzzer |

`FakeHID.h` is the simulated device and environment (scripted failures, an acknowledgement that arrives after a delay or never, fake time, trace).

## Wire protocol

`VoodooI2CHID/VoodooI2CHIDProtocol.h` holds the I2C-HID wire handling of `VoodooI2CHIDDevice`: the HID descriptor layout and check, GET_REPORT/SET_REPORT command encoding, SET_REPORT framing, the length checks on input reports and GET_REPORT replies, and the polling interval policy. The C++ names the tests use come from `I2CHIDCompat.hpp`.

## Unit tests

```bash
make -C Tests test
```

Runs under AddressSanitizer and UBSan. SET_REPORT and GET_REPORT framing were rewritten in 851fcb3; `Reference.hpp` keeps the implementation from before (d8e8bf6), and the tests require the same bytes on the wire for every report ID, report type and length, including the largest allowed report. Length checks are tested exhaustively for small sizes, and the polling interval against the 059886d policy.

## Fuzzing

```bash
make -C Tests run-fuzz FUZZ_SECONDS=300
```

| Target | Covers |
|---|---|
| `fuzz_input_read` | `getInputReport()` (length field, comparison with the previous report, payload copy), the GET_REPORT reply copy and the descriptor check |
| `fuzz_core` | The device life cycle core with an arbitrary stream of interrupts, resets, power changes, faults and reports |
| `fuzz_set_report` | SET_REPORT framing in an exact-size buffer, compared byte for byte with the d8e8bf6 reference and parsed back |

Device data goes into exact-size heap buffers, so a read or copy past what the length checks allowed is reported by ASan. Seeds are in `corpus/<target>`; new findings go to `build/corpus/<target>`. A crash writes `crash-*` in `Tests/`; reproduce it with `./build/<target> crash-...`.

libFuzzer needs clang with its runtime: on Linux `clang` and `libclang-rt-dev` (or the versioned package), on macOS Homebrew `llvm` (Apple's clang has no libFuzzer). The unit tests build with any C++17 compiler.

## Rust core

`MtDiff.cpp` compares the multitouch core (`VoodooI2CHIDMultitouchCore.h`, Rust only) with `MtReference.hpp`, the numeric code of `VoodooI2CMultitouchHIDEventDriver.cpp` as it was before: small domains exhaustively (every exponent byte, every finger count with every contact count up to 600, every pair of report counters, every finger count with every first identifier), the others sampled with boundary values.

`VoodooI2CHIDCoreRust/` is `VoodooI2CHIDCore.c` ported to Rust with the same C ABI; the kext links it. `make -C Tests test-rust` runs `HIDCoreTests.c`, `HIDDiff.cpp` and the `fuzz_core` replay against the Rust object instead of the C file, so the C file remains the reference. It needs a Rust toolchain.

The GitHub Actions workflow `.github/workflows/tests.yml` runs both on every push.

`test-rust` also runs `proto_diff` (the wire protocol), `touch_diff` (random touchscreen and stylus frames through the old and the new gesture code, requiring the same events and timer calls in the same order) and `sensor_diff`. See [VoodooI2CHIDCoreRust](../VoodooI2CHIDCoreRust/README.md#other-modules).

## Where the C and Rust cores deliberately differ from the original C++

`HIDReference.hpp` is the original driver code. The differential test (`hid_diff`) requires identical behaviour except for these changes, which the reference carries too (marked `DEVIATION`):

- **Quirks of Linux i2c-hid.** `BAD_INPUT_SIZE` (a length field below 2 or above the buffer makes the core take the whole read, as Linux does), `NO_WAKEUP_AFTER_RESET` and `RE_POWER_ON` (the latter is applied by `VoodooI2CHIDDevice.cpp`, not by the core), and the table entries that go with them.
- **SET_POWER(ON) after the RESET** (Linux `i2c_hid_finish_hwreset()`), unless the device has `NO_WAKEUP_AFTER_RESET`.
- **The polling fallback resumes after sleep** (`fallback_wanted`), until an interrupt shows that the pin works. The original stopped it on sleep and never started it again.
