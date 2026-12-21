//
//  VoodooI2CHIDDevice.cpp
//  VoodooI2CHID
//
//  Created by Alexandre on 25/08/2017.
//  Copyright © 2017 Alexandre Daoud. All rights reserved.
//

#include <IOKit/hid/IOHIDDevice.h>
#include <kern/locks.h>
#include <pexpert/pexpert.h>
#include "VoodooI2CHIDDevice.hpp"
#include "VoodooI2CHIDCore.h"
#include "../../../VoodooI2C/VoodooI2C/VoodooI2CDevice/VoodooI2CDeviceNub.hpp"

#define super IOHIDDevice
OSDefineMetaClassAndStructors(VoodooI2CHIDDevice, IOHIDDevice);

// The device life cycle (RESET and its acknowledgement wait, power transitions, the interrupt/polling switch,
// the input report read) is plain C in VoodooI2CHIDCore.c. This class is the IOKit side: the I2C transport,
// the command gate, timers, buffers and the HID stack, which the core reaches through these callbacks. They are
// lambdas in the initialiser of a static member, so they can use the private members and the table is a
// constant (a function-local static would need a guard variable, which kernel code cannot have).
const struct i2chid_ops VoodooI2CHIDDevice::core_ops = {
    [](void* c, const uint8_t* data, uint16_t length) -> int {
        return static_cast<VoodooI2CHIDDevice*>(c)->api->writeI2C(const_cast<UInt8*>(data), length);
    },
    [](void* c) -> int {
        auto* self = static_cast<VoodooI2CHIDDevice*>(c);
        // Keep the buffer alive across the transfer: a controller wait can open a shared work-loop gate
        auto* storage = self->input_storage;
        storage->retain();
        UInt8* report = static_cast<UInt8*>(storage->getBytesNoCopy());
        self->last_report = report;
        IOReturn result = self->api->readI2C(report, self->input_capacity);
        storage->release();
        return result;
    },
    [](void* c) -> const uint8_t* { return static_cast<VoodooI2CHIDDevice*>(c)->last_report; },
    [](void* c) -> const uint8_t* {
        auto* self = static_cast<VoodooI2CHIDDevice*>(c);
        return self->previous_input ? static_cast<const uint8_t*>(self->previous_input->getBytesNoCopy()) : nullptr;
    },
    [](void* c) -> bool {
        auto* self = static_cast<VoodooI2CHIDDevice*>(c);
        self->previous_input = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, 0, self->input_capacity);
        return self->previous_input != nullptr;
    },
    [](void* c) {
        auto* self = static_cast<VoodooI2CHIDDevice*>(c);
        auto* storage = self->input_storage;
        self->input_storage = self->previous_input;
        self->previous_input = storage;
    },
    [](void* c, const uint8_t* payload, uint16_t length) -> int {
        auto* self = static_cast<VoodooI2CHIDDevice*>(c);
        // Clients can retain a delivered descriptor beyond handleReport(): give each valid report
        // independent storage
        auto* buffer = IOBufferMemoryDescriptor::withBytes(payload, length, kIODirectionNone);
        if (!buffer)
            return 0;
        IOReturn ret = self->handleReport(buffer, kIOHIDReportTypeInput);
        buffer->release();
        return ret;
    },
    [](void* c, const void* event, uint64_t timeout_ns) -> int {
        auto* self = static_cast<VoodooI2CHIDDevice*>(c);
        IOReturn result;
        if (timeout_ns) {
            AbsoluteTime interval, deadline;
            nanoseconds_to_absolutetime(timeout_ns, &interval);
            clock_absolutetime_interval_to_deadline(interval, &deadline);
            result = self->command_gate->commandSleep(const_cast<void*>(event), deadline, THREAD_UNINT);
        } else {
            result = self->command_gate->commandSleep(const_cast<void*>(event), THREAD_UNINT);
        }
        if (result == THREAD_AWAKENED)
            return I2CHID_SLEEP_AWAKENED;
        if (result == THREAD_TIMED_OUT)
            return I2CHID_SLEEP_TIMED_OUT;
        return I2CHID_SLEEP_OTHER;
    },
    [](void* c, const void* event) {
        static_cast<VoodooI2CHIDDevice*>(c)->command_gate->commandWakeup(const_cast<void*>(event));
    },
    [](void*, uint32_t ms) { IOSleep(ms); },
    [](void*) -> uint64_t {
        AbsoluteTime now;
        uint64_t ns;
        clock_get_uptime(&now);
        absolutetime_to_nanoseconds(now, &ns);
        return ns;
    },
    [](void* c) { static_cast<VoodooI2CHIDDevice*>(c)->interrupt_source->enable(); },
    [](void* c) { static_cast<VoodooI2CHIDDevice*>(c)->interrupt_source->disable(); },
    [](void* c, bool fallback, uint32_t ms) {
        auto* self = static_cast<VoodooI2CHIDDevice*>(c);
        IOTimerEventSource* timer = fallback ? self->fallback_timer : self->interrupt_simulator;
        timer->enable();
        timer->setTimeoutMS(ms);
    },
    [](void* c, bool fallback, uint32_t ms) {
        auto* self = static_cast<VoodooI2CHIDDevice*>(c);
        (fallback ? self->fallback_timer : self->interrupt_simulator)->setTimeoutMS(ms);
    },
    [](void* c, bool fallback) {
        auto* self = static_cast<VoodooI2CHIDDevice*>(c);
        IOTimerEventSource* timer = fallback ? self->fallback_timer : self->interrupt_simulator;
        timer->cancelTimeout();
        timer->disable();
    },
    [](void* c, const char* message, uint32_t arg) {
        auto* self = static_cast<VoodooI2CHIDDevice*>(c);
        char text[128];
        snprintf(text, sizeof(text), message, arg);
        IOLog("%s::%s %s\n", self->getName(), self->name, text);
    },
};

// The core's status is 0, one of its own codes, or what the transport returned (an IOReturn already)
static IOReturn toIOReturn(int status) {
    switch (status) {
        case I2CHID_BUSY:    return kIOReturnBusy;
        case I2CHID_ABORTED: return kIOReturnAborted;
        default:             return static_cast<IOReturn>(status);
    }
}

// Mirrors which of the event sources and buffers exist into the core. Called after they are created or released.
void VoodooI2CHIDDevice::syncCore() {
    core.has_interrupt_simulator = interrupt_simulator != nullptr;
    core.has_interrupt_source = interrupt_source != nullptr;
    core.has_fallback_timer = fallback_timer != nullptr;
    core.has_input_storage = input_storage != nullptr;
    core.input_capacity = input_capacity;
    core.command_register = hid_descriptor.wCommandRegister;
}


bool VoodooI2CHIDDevice::init(OSDictionary* properties) {
    if (!super::init(properties))
        return false;
    i2chid_core_init(&core, &core_ops, this);
    memset(&hid_descriptor, 0, sizeof(VoodooI2CHIDDeviceHIDDescriptor));
    acpi_device = NULL;
    api = NULL;
    command_gate = NULL;
    interrupt_simulator = NULL;
    interrupt_source = NULL;

    client_lock = IOLockAlloc();

    clients = OSArray::withCapacity(1);

    if (!client_lock || !clients) {
        OSSafeReleaseNULL(clients);
        return false;
    }

    return true;
}

void VoodooI2CHIDDevice::free() {
    OSSafeReleaseNULL(clients);
    if (client_lock)
        IOLockFree(client_lock);

    super::free();
}

IOReturn VoodooI2CHIDDevice::getHIDDescriptor() {
    VoodooI2CHIDDeviceCommand command;
    command.c.reg = hid_descriptor_register;

    if (api->writeReadI2C(command.data, 2, (UInt8*)&hid_descriptor, (UInt16)sizeof(VoodooI2CHIDDeviceHIDDescriptor)) != kIOReturnSuccess) {
        IOLog("%s::%s Request for HID descriptor failed\n", getName(), name);
        return kIOReturnIOError;
    }

    return parseHIDDescriptor();
}

IOReturn VoodooI2CHIDDevice::parseHIDDescriptor() {
    if (!i2chid_descriptor_valid(&hid_descriptor)) {
        IOLog("%s::%s Invalid HID descriptor (BCD version 0x%x, length %d)\n", getName(), name,
              hid_descriptor.bcdVersion, hid_descriptor.wHIDDescLength);
        return kIOReturnInvalid;
    }

    OSDictionary* property_array = OSDictionary::withCapacity(1);
    if (!property_array)
        return kIOReturnNoMemory;

    setOSDictionaryNumber(property_array, "HIDDescLength",      hid_descriptor.wHIDDescLength);
    setOSDictionaryNumber(property_array, "BCDVersion",         hid_descriptor.bcdVersion);
    setOSDictionaryNumber(property_array, "ReportDescLength",   hid_descriptor.wReportDescLength);
    setOSDictionaryNumber(property_array, "ReportDescRegister", hid_descriptor.wReportDescRegister);
    setOSDictionaryNumber(property_array, "MaxInputLength",     hid_descriptor.wMaxInputLength);
    setOSDictionaryNumber(property_array, "InputRegister",      hid_descriptor.wInputRegister);
    setOSDictionaryNumber(property_array, "MaxOutputLength",    hid_descriptor.wMaxOutputLength);
    setOSDictionaryNumber(property_array, "OutputRegister",     hid_descriptor.wOutputRegister);
    setOSDictionaryNumber(property_array, "CommandRegister",    hid_descriptor.wCommandRegister);
    setOSDictionaryNumber(property_array, "DataRegister",       hid_descriptor.wDataRegister);
    setOSDictionaryNumber(property_array, "VendorID",           hid_descriptor.wVendorID);
    setOSDictionaryNumber(property_array, "ProductID",          hid_descriptor.wProductID);
    setOSDictionaryNumber(property_array, "VersionID",          hid_descriptor.wVersionID);

    setProperty("HIDDescriptor", property_array);

    OSSafeReleaseNULL(property_array);

    return kIOReturnSuccess;
}

IOReturn VoodooI2CHIDDevice::getHIDDescriptorAddress() {
    IOReturn ret;
    OSObject *obj = nullptr;

    ret = api->evaluateDSM(I2C_DSM_HIDG, HIDG_DESC_INDEX, &obj);
    if (ret == kIOReturnSuccess) {
        OSNumber *number = OSDynamicCast(OSNumber, obj);
        if (number != nullptr) {
            hid_descriptor_register = number->unsigned16BitValue();
            setProperty("HIDDescriptorAddress", hid_descriptor_register, 16);
        } else {
            IOLog("%s::%s HID descriptor address invalid\n", getName(), name);
            ret = kIOReturnInvalid;
        }
    } else {
        IOLog("%s::%s unable to parse HID descriptor address\n", getName(), name);
        ret = kIOReturnNotFound;
    }
    if (obj) obj->release();
    return ret;
}

IOReturn VoodooI2CHIDDevice::getReport(IOMemoryDescriptor* report, IOHIDReportType reportType, IOOptionBits options) {
    // Deliberately not run through command_gate: IOHIDDevice calls getReport()/setReport() with its
    // element lock held, while getInputReport() holds the gate and then takes that same lock in
    // handleReport(). Gating here deadlocks as soon as an input report arrives during a feature
    // transfer. The I2C transfers themselves are serialised by the controller.
    if (!command_gate)
        return kIOReturnNotReady;
    return getReportGated(report, reportType, options);
}

IOReturn VoodooI2CHIDDevice::getReportGated(IOMemoryDescriptor* report, IOHIDReportType reportType, IOOptionBits options) {
    // A feature transaction during RESET could consume the device's reset ACK, so refuse it.
    if (!i2chid_can_transfer_report(&core))
        return kIOReturnNotReady;
    if (reportType != kIOHIDReportTypeFeature && reportType != kIOHIDReportTypeInput)
        return kIOReturnBadArgument;

    const IOByteCount report_length = report ? report->getLength() : 0;
    if (!report_length || report_length > I2CHID_MAX_GET_REPORT_LENGTH)
        return kIOReturnBadArgument;

    const UInt16 read_length = static_cast<UInt16>(report_length + 2);
    UInt8* buffer = static_cast<UInt8*>(IOMalloc(read_length));
    if (!buffer)
        return kIOReturnNoMemory;

    UInt8 command[I2CHID_MAX_REPORT_COMMAND_LENGTH];
    const UInt8 raw_type = reportType == kIOHIDReportTypeFeature ? I2CHID_REPORT_TYPE_FEATURE : I2CHID_REPORT_TYPE_INPUT;
    const UInt16 command_length = i2chid_encode_report_command(command, &hid_descriptor, I2CHID_OPCODE_GET_REPORT, raw_type, options & 0xFF);
    IOReturn ret = api->writeReadI2C(command, command_length, buffer, read_length);
    if (ret == kIOReturnSuccess) {
        UInt16 response_length = i2chid_le16(buffer);
        if (!i2chid_valid_response_length(response_length, read_length))
            ret = kIOReturnIOError;
        else if (report->writeBytes(0, buffer + 2, response_length - 2) != static_cast<IOByteCount>(response_length - 2))
            ret = kIOReturnIOError;
    }

    IOFree(buffer, read_length);
    return ret;
}

void VoodooI2CHIDDevice::interruptOccured(OSObject* owner, IOInterruptEventSource* src, int intCount) {
    i2chid_interrupt_occurred(&core);
}

VoodooI2CHIDDevice* VoodooI2CHIDDevice::probe(IOService* provider, SInt32* score) {
    if (!super::probe(provider, score))
        return NULL;

    name = getMatchedName(provider);

    acpi_device = OSDynamicCast(IOACPIPlatformDevice, provider->getProperty("acpi-device"));
    //acpi_device->retain();

    if (!acpi_device) {
        IOLog("%s::%s Could not get ACPI device\n", getName(), name);
        return NULL;
    }

    // Sometimes an I2C HID will have power state methods, lets turn it on in case

    acpi_device->evaluateObject("_PS0");
    restoreInterruptRoute();

    api = OSDynamicCast(VoodooI2CDeviceNub, provider);
    //api->retain();

    if (!api) {
        IOLog("%s::%s Could not get VoodooI2C API access\n", getName(), name);
        return NULL;
    }

    if (getHIDDescriptorAddress() != kIOReturnSuccess) {
        IOLog("%s::%s Could not get HID descriptor\n", getName(), name);
        return NULL;
    }

    if (getHIDDescriptor() != kIOReturnSuccess) {
        IOLog("%s::%s Could not get HID descriptor\n", getName(), name);
        return NULL;
    }

    return this;
}

IOReturn VoodooI2CHIDDevice::teardownGated() {
    i2chid_core_teardown(&core);

    // An input read may be waiting in the controller with the gate open. It uses api and the buffers, which are
    // released next, so let it finish; the controller's own timeout bounds it.
    for (int i = 0; core.input_read_active && i < 200; i++) {
        AbsoluteTime deadline;
        clock_interval_to_deadline(10, kMillisecondScale, &deadline);
        command_gate->commandSleep(&core.input_read_active, deadline, THREAD_UNINT);
    }
    return kIOReturnSuccess;
}

void VoodooI2CHIDDevice::releaseResources() {
    // On the gate, so that no interrupt or timer handler is in the middle of the core; runAction() fails without
    // running anything if the gate never made it onto the work loop
    if (!command_gate || command_gate->runAction(OSMemberFunctionCast(IOCommandGate::Action, this, &VoodooI2CHIDDevice::teardownGated)) != kIOReturnSuccess)
        i2chid_core_teardown(&core);

    if (interrupt_simulator) {
        if (interrupt_simulator->getWorkLoop())
            interrupt_simulator->getWorkLoop()->removeEventSource(interrupt_simulator);
        OSSafeReleaseNULL(interrupt_simulator);
    }
    if (fallback_timer) {
        fallback_timer->cancelTimeout();
        if (fallback_timer->getWorkLoop())
            fallback_timer->getWorkLoop()->removeEventSource(fallback_timer);
        OSSafeReleaseNULL(fallback_timer);
    }
    if (interrupt_source) {
        if (interrupt_source->getWorkLoop())
            interrupt_source->getWorkLoop()->removeEventSource(interrupt_source);
        OSSafeReleaseNULL(interrupt_source);
    }
    if (command_gate) {
        command_gate->disable();
        if (command_gate->getWorkLoop())
            command_gate->getWorkLoop()->removeEventSource(command_gate);
        OSSafeReleaseNULL(command_gate);
    }
    OSSafeReleaseNULL(input_storage);
    OSSafeReleaseNULL(previous_input);
    syncCore();
    OSSafeReleaseNULL(work_loop);
    OSSafeReleaseNULL(acpi_device);
    if (api) {
        if (api->isOpen(this))
            api->close(this);
        OSSafeReleaseNULL(api);
    }
}

IOReturn VoodooI2CHIDDevice::resetHIDDevice() {
    if (!command_gate)
        return kIOReturnNotReady;
    return command_gate->runAction(OSMemberFunctionCast(IOCommandGate::Action, this, &VoodooI2CHIDDevice::resetHIDDeviceGated));
}

IOReturn VoodooI2CHIDDevice::resetHIDDeviceGated() {
    return toIOReturn(i2chid_reset(&core));
}

IOReturn VoodooI2CHIDDevice::setReport(IOMemoryDescriptor* report, IOHIDReportType reportType, IOOptionBits options) {
    // Not gated, for the same lock-order reason as getReport()
    if (!command_gate)
        return kIOReturnNotReady;
    return setReportGated(report, reportType, options);
}

IOReturn VoodooI2CHIDDevice::setReportGated(IOMemoryDescriptor* report, IOHIDReportType reportType, IOOptionBits options) {
    // A feature transaction during RESET could consume the device's reset ACK, so refuse it.
    if (!i2chid_can_transfer_report(&core))
        return kIOReturnNotReady;
    if (reportType != kIOHIDReportTypeFeature && reportType != kIOHIDReportTypeOutput)
        return kIOReturnBadArgument;

    const IOByteCount report_length = report ? report->getLength() : 0;
    // Reserve room for command, extended ID, data register and length.
    if (!report_length || report_length > I2CHID_MAX_SET_REPORT_LENGTH)
        return kIOReturnBadArgument;

    const UInt8 report_id = options & 0xFF;
    const UInt8 raw_type = reportType == kIOHIDReportTypeFeature ? I2CHID_REPORT_TYPE_FEATURE : I2CHID_REPORT_TYPE_OUTPUT;
    UInt8 header[I2CHID_MAX_REPORT_COMMAND_LENGTH];
    const UInt16 header_length = i2chid_encode_report_command(header, &hid_descriptor, I2CHID_OPCODE_SET_REPORT, raw_type, report_id);
    const UInt32 capacity = i2chid_set_report_capacity(header_length, report_id, static_cast<UInt32>(report_length));
    UInt8* storage = static_cast<UInt8*>(IOMalloc(capacity));
    if (!storage)
        return kIOReturnNoMemory;

    // Read the descriptor once into the end of the buffer; frameSetReport() puts the report ID (if the
    // caller omitted it), the size and the command in front of it.
    if (report->readBytes(0, storage + (capacity - report_length), report_length) != report_length) {
        IOFree(storage, capacity);
        return kIOReturnIOError;
    }
    i2chid_wire_span wire;
    if (!i2chid_frame_set_report(storage, capacity, header, header_length, static_cast<UInt32>(report_length), report_id, &wire)) {
        IOFree(storage, capacity);
        return kIOReturnBadArgument;
    }
    IOReturn ret = api->writeI2C(storage + wire.offset, static_cast<UInt16>(wire.length));
    IOSleep(10);
    IOFree(storage, capacity);
    return ret;
}

void VoodooI2CHIDDevice::lookupQuirks() {
    core.quirks = i2chid_lookup_quirks(hid_descriptor.wVendorID, hid_descriptor.wProductID);
}

IOReturn VoodooI2CHIDDevice::setPowerState(unsigned long whichState, IOService* whatDevice) {
    // The return value is an acknowledgement delay in microseconds, not an IOReturn
    if (whatDevice != this)
        return kIOPMAckImplied;
    if (!command_gate)
        return kIOPMAckImplied;

    IOReturn ret = command_gate->runAction(
        [](OSObject* owner, void* state, void*, void*, void*) -> IOReturn {
            return static_cast<VoodooI2CHIDDevice*>(owner)->setPowerStateGated(
                static_cast<unsigned long>(reinterpret_cast<uintptr_t>(state)));
        }, reinterpret_cast<void*>(whichState));
    setProperty("LastHIDPowerError", static_cast<UInt32>(ret), 32);
    if (ret != kIOReturnSuccess)
        IOLog("%s::%s HID power transition failed: 0x%.8x\n", getName(), name, ret);
    // IOKit interprets positive return values as acknowledgement delays,
    // not transport errors. The transition is synchronous even on failure.
    return kIOPMAckImplied;
}

void VoodooI2CHIDDevice::restoreInterruptRoute() {
    int arg[16];
    if (!acpi_device || !PE_parse_boot_argn("-vi2c-restore-irq-route", &arg, sizeof(arg)))
        return;

    // Never fail the probe or the wake because of this workaround
    OSObject* pad = nullptr;
    OSNumber* pad_number = nullptr;
    if (acpi_device->evaluateObject("\\GPLI", &pad) != kIOReturnSuccess || !(pad_number = OSDynamicCast(OSNumber, pad))) {
        OSSafeReleaseNULL(pad);
        return;
    }

    OSNumber* args[2] = {OSNumber::withNumber(pad_number->unsigned64BitValue(), 64), OSNumber::withNumber(1ULL, 64)};
    if (args[0] && args[1]) {
        if (acpi_device->evaluateObject("\\_SB.SGRA", nullptr, reinterpret_cast<OSObject**>(args), 2) != kIOReturnSuccess)
            IOLog("%s::%s Failed to restore the interrupt routing\n", getName(), name);
        else
            IOLog("%s::%s Restored the interrupt routing of pad 0x%llx\n", getName(), name, pad_number->unsigned64BitValue());
    }
    OSSafeReleaseNULL(args[0]);
    OSSafeReleaseNULL(args[1]);
    OSSafeReleaseNULL(pad);
}

IOReturn VoodooI2CHIDDevice::setPowerStateGated(unsigned long whichState) {
    // Power the device on through ACPI before the HID SET_POWER on wake (upstream VoodooI2CHID
    // wake-ps0 branch). Harmless if the device has no _PS0, as in probe().
    if (whichState != 0 && !core.awake && acpi_device) {
        acpi_device->evaluateObject("_PS0");
        restoreInterruptRoute();
    }
    return toIOReturn(i2chid_set_power_state(&core, whichState));
}

bool VoodooI2CHIDDevice::handleStart(IOService* provider) {
    if (!IOHIDDevice::handleStart(provider)) {
        return false;
    }

    work_loop = getWorkLoop();

    if (!work_loop) {
        IOLog("%s::%s Could not get work loop\n", getName(), name);
        goto exit;
    }

    work_loop->retain();

    command_gate = IOCommandGate::commandGate(this);
    if (!command_gate || (work_loop->addEventSource(command_gate) != kIOReturnSuccess)) {
        IOLog("%s::%s Could not open command gate\n", getName(), name);
        goto exit;
    }

    if (!api->open(this)) {
        IOLog("%s::%s Could not open API\n", getName(), name);
        goto exit;
    }

    interrupt_source = IOInterruptEventSource::interruptEventSource(this, OSMemberFunctionCast(IOInterruptEventAction, this, &VoodooI2CHIDDevice::interruptOccured), api, 0);
    if (interrupt_source && work_loop->addEventSource(interrupt_source) != kIOReturnSuccess)
        OSSafeReleaseNULL(interrupt_source);
    if (!interrupt_source) {
        IOLog("%s::%s Warning: Could not get interrupt event source, using polling instead\n", getName(), name);
        interrupt_simulator = IOTimerEventSource::timerEventSource(this, OSMemberFunctionCast(IOTimerEventSource::Action, this, &VoodooI2CHIDDevice::simulateInterrupt));

        if (!interrupt_simulator) {
            IOLog("%s::%s Could not get timer event source\n", getName(), name);
            goto exit;
        }

        if (work_loop->addEventSource(interrupt_simulator) != kIOReturnSuccess) {
            IOLog("%s::%s Could not attach polling timer\n", getName(), name);
            goto exit;
        }
    }
    if (interrupt_source) {
        // Only APIC mode needs the safety net; GPIO mode is checked by VoodooGPIO
        auto* mode = OSDynamicCast(OSString, api->getProperty("Interrupt Mode"));
        if (mode && mode->isEqualTo("APIC")) {
            fallback_timer = IOTimerEventSource::timerEventSource(this, OSMemberFunctionCast(IOTimerEventSource::Action, this, &VoodooI2CHIDDevice::simulateInterrupt));
            if (fallback_timer && work_loop->addEventSource(fallback_timer) != kIOReturnSuccess)
                OSSafeReleaseNULL(fallback_timer);
        }
    }
    input_capacity = hid_descriptor.wMaxInputLength;
    if (input_capacity < 2)
        goto exit;
    input_storage = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, 0, input_capacity);
    if (!input_storage)
        goto exit;
    if (interrupt_simulator) {
        previous_input = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, 0, input_capacity);
        if (!previous_input)
            goto exit;
    }
    syncCore();
    i2chid_start_interrupt(&core);

    lookupQuirks();
    if (resetHIDDevice() != kIOReturnSuccess)
        goto exit;


    PMinit();
    api->joinPMtree(this);
    registerPowerDriver(this, VoodooI2CIOPMPowerStates, kVoodooI2CIOPMNumberPowerStates);

    // Linux I2C_HID_QUIRK_RE_POWER_ON: at least some QTEC devices send garbage without another power on
    // after the initialisation
    if (core.quirks & I2C_HID_QUIRK_RE_POWER_ON)
        (void) i2chid_set_power(&core, true);

    // Give the reset a bit of time so that IOHIDDevice doesnt happen to start requesting the report
    // descriptor before the driver is ready

    IOSleep(100);

    return true;
exit:
    releaseResources();
    return false;
}

bool VoodooI2CHIDDevice::start(IOService* provider) {
    // probe() only borrowed these. IOHIDDevice::start() calls stop() for every failure, also those before
    // handleStart(), and stop() releases them.
    acpi_device->retain();
    api->retain();

    if (!super::start(provider))
        return false;

    core.ready_for_input = true;

    setProperty("VoodooI2CServices Supported", kOSBooleanTrue);

    return true;
}

void VoodooI2CHIDDevice::stop(IOService* provider) {
    // Give the clients time to close, but never wait forever: a client that does not close would
    // otherwise hang termination, and with it sleep or shutdown.
    AbsoluteTime deadline;
    clock_interval_to_deadline(5000, kMillisecondScale, &deadline);
    IOLockLock(client_lock);
    while (clients && clients->getCount()) {
        if (IOLockSleepDeadline(client_lock, &client_lock, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) {
            IOLog("%s::%s %u client(s) still open, stopping anyway\n", getName(), name, clients->getCount());
            break;
        }
    }
    IOLockUnlock(client_lock);

    PMstop();
    releaseResources();
    IOLockLock(client_lock);
    OSSafeReleaseNULL(clients);
    IOLockUnlock(client_lock);
    super::stop(provider);
}

IOReturn VoodooI2CHIDDevice::newReportDescriptor(IOMemoryDescriptor** descriptor) const {
    if (!hid_descriptor.wReportDescLength) {
        IOLog("%s::%s Invalid report descriptor size\n", getName(), name);
        return kIOReturnDeviceError;
    }

    VoodooI2CHIDDeviceCommand command;
    command.c.reg = hid_descriptor.wReportDescRegister;

    UInt8* buffer = reinterpret_cast<UInt8*>(IOMalloc(hid_descriptor.wReportDescLength));
    if (!buffer)
        return kIOReturnNoMemory;
    memset(buffer, 0, hid_descriptor.wReportDescLength);

    if (api->writeReadI2C(command.data, 2, buffer, hid_descriptor.wReportDescLength) != kIOReturnSuccess) {
        IOLog("%s::%s Could not get report descriptor\n", getName(), name);
        IOFree(buffer, hid_descriptor.wReportDescLength);
        return kIOReturnIOError;
    }

    IOBufferMemoryDescriptor* report_descriptor = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, 0, hid_descriptor.wReportDescLength);

    if (!report_descriptor) {
        IOLog("%s::%s Could not allocated buffer for report descriptor\n", getName(), name);
        IOFree(buffer, hid_descriptor.wReportDescLength);
        return kIOReturnNoResources;
    }

    report_descriptor->writeBytes(0, buffer, hid_descriptor.wReportDescLength);
    *descriptor = report_descriptor;

    IOFree(buffer, hid_descriptor.wReportDescLength);

    return kIOReturnSuccess;
}

OSNumber* VoodooI2CHIDDevice::newVendorIDNumber() const {
    return OSNumber::withNumber(hid_descriptor.wVendorID, 16);
}

OSNumber* VoodooI2CHIDDevice::newProductIDNumber() const {
    return OSNumber::withNumber(hid_descriptor.wProductID, 16);
}

OSNumber* VoodooI2CHIDDevice::newVersionNumber() const {
    return OSNumber::withNumber(hid_descriptor.wVersionID, 16);
}

OSString* VoodooI2CHIDDevice::newTransportString() const {
    return OSString::withCString("I2C");
}

OSString* VoodooI2CHIDDevice::newManufacturerString() const {
    return OSString::withCString("Apple");
}

void VoodooI2CHIDDevice::simulateInterrupt(OSObject* owner, IOTimerEventSource* timer) {
    i2chid_simulate_interrupt(&core, timer == fallback_timer);
}

bool VoodooI2CHIDDevice::open(IOService *forClient, IOOptionBits options, void *arg) {
    // Only track clients whose open succeeded, and each one once: stop() waits until every tracked
    // client has closed, so a failed or repeated open used to leave an entry behind and hang termination.
    if (!super::open(forClient, options, arg))
        return false;

    IOLockLock(client_lock);
    if (clients && clients->getNextIndexOfObject(forClient, 0) == (unsigned int)-1)
        clients->setObject(forClient);
    IOLockUnlock(client_lock);

    return true;
}

void VoodooI2CHIDDevice::close(IOService *forClient, IOOptionBits options) {
    IOLockLock(client_lock);

    // stop() stops waiting after a timeout and releases the array, so a client may still close later
    if (clients) {
        for (unsigned int i = 0; i < clients->getCount(); i++) {
            OSObject* service = clients->getObject(i);

            if (service == forClient) {
                clients->removeObject(i);
                break;
            }
        }
    }

    IOLockUnlock(client_lock);

    IOLockWakeup(client_lock, &client_lock, true);

    super::close(forClient, options);
}

