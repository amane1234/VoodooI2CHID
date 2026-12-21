# VoodooI2CHID (fork)

`VoodooI2CHID.kext` is the I2C-HID satellite of [VoodooI2C](https://github.com/VoodooI2C/VoodooI2C). It drives HID-over-I2C devices such as precision touchpads, touchscreens, styluses and sensors.

This fork is used as the `VoodooI2C Satellites/VoodooI2CHID` submodule of [amane1234/VoodooI2C_APIC](https://github.com/amane1234/VoodooI2C_APIC), which lets VoodooI2C use APIC interrupt pins above `0x2f`. See that repository's README for the full background, tested hardware and setup.

## Changes compared to upstream

### Polling idle back-off for other event drivers

In polling mode, `simulateInterrupt()` reads the device on a timer:

| State | Interval |
|---|---|
| Reset pending or changed report in the last 250 ms | 2 ms |
| Starting up or less than 1.5 s idle | 5 ms |
| At least 1.5 s idle | 50 ms |

Each polling device compares its complete report with its own previous report. Unchanged valid reports are still delivered. The first input after a long idle can wait up to one polling interval. Hardware-interrupt devices skip the history allocation and comparison. Input transfers reuse device-owned storage. Each delivered descriptor has separate storage so clients can retain it.

### Fixes

- `VoodooI2CHIDDevice::open()` recorded the client before `super::open()` and without checking for duplicates, so a failed or repeated open left an entry that `close()` never removed. `stop()` waited for the list to empty with no timeout, which hung termination, sleep and shutdown. Only successful opens are tracked now, once each, and the wait in `stop()` is bounded to 5 s.
- The Precision Touchpad, sensor and accelerometer `setPowerState()` returned `kIOReturnInvalid` for a foreign device. The callback returns an acknowledgement delay, so they return `kIOPMAckImplied` now.
- Sensor `withElement()` released a sensor whose `start()` failed while it was still attached, leaving it in the registry. It is detached first now, and the allocations are checked.
- `getInputReport()` checks the I2C read result, skips reports of 2 bytes or less, and checks the buffer allocation.
- The polling fallback for an APIC pin that never fires resumes after sleep. It used to end with the first sleep, and the device was dead after wake.
- The multitouch interface is registered only when the event driver has started. An engine could start before the logical and physical dimensions were known.
- Mice that are already connected, or that are plugged in later, are recognised for `ProcessUSBMouseStopsTrackpad`; Bluetooth pointer devices that are already connected are recognised for `ProcessBluetoothMouseStopsTrackpad`.
- Digitisers without a (non-zero) Contact Count Maximum work, and frames whose contacts do not fill the last report keep all their fingers.
- Stylus: works after a two finger gesture, follows the display rotation without a touchscreen, releases its button when it leaves the range while pressed, and reports pressure in the right scale.
- Touchscreen: a drag that turns into a multi-finger touch releases the button, and lost finger-up reports are released there too.
- Sensor hubs whose property selectors start at 1 get the right power and reporting state.

## Building

This kext is not built on its own. It includes headers from the VoodooI2C tree (`../../../VoodooI2C/...`, `../../../Dependencies/...`), so build it as part of VoodooI2C_APIC:

```bash
git clone --recursive https://github.com/amane1234/VoodooI2C_APIC.git
```

Then follow the "Building" steps in the VoodooI2C_APIC README. `VoodooI2CHID.kext` is written to `build/Release/` next to `VoodooI2C.kext`.

## License

GPL, the same as upstream VoodooI2C. See the VoodooI2C `LICENSE.txt`.
