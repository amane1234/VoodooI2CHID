//
//  VoodooI2CSensor.cpp
//  VoodooI2CHID
//
//  Created by Alexandre on 26/01/2018.
//  Copyright © 2018 Alexandre Daoud. All rights reserved.
//

#include "VoodooI2CSensorHubEventDriver.hpp"
#include "VoodooI2CSensor.hpp"

#define super IOService
OSDefineMetaClassAndStructors(VoodooI2CSensor, IOService);

IOReturn VoodooI2CSensor::changeState(IOHIDElement* state_element, UInt16 state_usage) {
    SInt32 value = findPropertyValue(state_element, state_usage);
    
    if (value < 0)
        return kIOReturnError;

    OSArray* children = state_element->getChildElements();
    if (children->getCount() == 0)
        return kIOReturnError;

    IOHIDElement* actual_element = OSDynamicCast(IOHIDElement, children->getObject(0));
    if (!actual_element)
        return kIOReturnError;

    actual_element->setValue(value);
    
    return kIOReturnSuccess;
}

SInt32 VoodooI2CSensor::findPropertyValue(IOHIDElement* element, UInt16 usage) {
    if (!element)
        return -1;
    OSArray* children = element->getChildElements();
    if (!children)
        return -1;
    IOHIDElement* child;

    // The first child is the array the selectors after it belong to. The value of a selector starts at the logical
    // minimum of the array, which is 1 on some sensor hubs (Linux hid-sensor-trigger does the same).
    IOHIDElement* array = OSDynamicCast(IOHIDElement, children->getObject(0));
    const SInt32 first_value = array ? static_cast<SInt32>(array->getLogicalMin()) : 0;

    for (unsigned int i = 1; i < children->getCount(); i++) {
        child = OSDynamicCast(IOHIDElement, children->getObject(i));

        if (!child)
            continue;
        
        if (child->conformsTo(kHIDPage_Sensor, usage))
            return first_value + static_cast<SInt32>(i) - 1;
    }

    return -1;
}

UInt32 VoodooI2CSensor::getElementValue(IOHIDElement* element) {
    IOHIDElementCookie cookie = element->getCookie();
    
    if (!cookie)
        return 0;
    
    event_driver->hid_device->updateElementValues(&cookie);
    
    return element->getValue();
}

void VoodooI2CSensor::handleInterruptReport(AbsoluteTime timestamp, IOMemoryDescriptor* report, IOHIDReportType report_type, UInt32 report_id) {
    return;
}

void VoodooI2CSensor::setElementValue(IOHIDElement* updated_element, UInt32 value) {
    if (!element || !updated_element || !event_driver || !element->getChildElements())
        return;

    OSData* buffer = OSData::withCapacity(1);
    if (!buffer)
        return;
    bool manufacturer_already_done = false;
    bool model_already_done = false;
    
    // Reports of a device without report IDs do not start with one
    if (updated_element->getReportID() && !buffer->appendByte(updated_element->getReportID(), 1)) {
        buffer->release();
        return;
    }
    
    OSArray* children = element->getChildElements();

    for (int i = 0; i < children->getCount(); i++) {
        IOHIDElement* child = OSDynamicCast(IOHIDElement, children->getObject(i));

        if (!child)
            continue;
        
        IOHIDElement* element_to_use = child;
        
        if (child->getChildElements() && child->getChildElements()->getCount()) {
            IOHIDElement* sub_child = OSDynamicCast(IOHIDElement, child->getChildElements()->getObject(0));
            if (sub_child)
                element_to_use = sub_child;
        }

        if (child->conformsTo(kHIDPage_Sensor, kHIDUsage_Snsr_Property_Manufacturer)) {
            if (manufacturer_already_done)
                continue;
            else
                manufacturer_already_done = true;
        }

        if (child->conformsTo(kHIDPage_Sensor, kHIDUsage_Snsr_Property_Model)) {
            if (model_already_done)
                continue;
            else
                model_already_done = true;
        }
        
        if (element_to_use->getType() != kIOHIDElementTypeFeature || element_to_use->getReportID() != updated_element->getReportID())
            continue;
        
        SInt32 current_value = 0;
        if (child->conformsTo(kHIDPage_Sensor, kHIDUsage_Snsr_Property_ReportingState))
            current_value = findPropertyValue(child, current_reporting_state);

        if (child->conformsTo(kHIDPage_Sensor, kHIDUsage_Snsr_Property_PowerState))
            current_value = findPropertyValue(child, current_power_state);

        if (current_value < 0 && updated_element != element_to_use) {
            buffer->release();
            return;
        }
        UInt32 value_to_write = (updated_element == element_to_use ? value : current_value);
        
        // This workaround serializes scalar, byte-aligned fields only.
        // Reject unsupported layouts instead of reading beyond value_to_write.
        UInt32 bits = element_to_use->getReportSize();
        UInt32 count = element_to_use->getReportCount();
        if (!bits || bits > 32 || bits % 8 || !count || count > 32 / bits ||
            !buffer->appendBytes(&value_to_write, (bits / 8) * count)) {
            IOLog("%s: Cannot serialize sensor feature field safely\n", getName());
            buffer->release();
            return;
        }
    }

    IOBufferMemoryDescriptor* report = IOBufferMemoryDescriptor::withBytes(buffer->getBytesNoCopy(), buffer->getLength(), kIODirectionInOut);

    buffer->release();

    if (!report)
        return;

    event_driver->setReport(report, kIOHIDReportTypeFeature, updated_element->getReportID());

    report->release();
}

bool VoodooI2CSensor::start(IOService* provider) {
    if (!super::start(provider))
        return false;
    
    event_driver = OSDynamicCast(VoodooI2CSensorHubEventDriver, provider);
    
    if (!event_driver)
        return false;
    
    OSArray* children = element ? element->getChildElements() : NULL;
    
    if (!children)
        return false;
    
    for (int i = 0; i < children->getCount(); i++) {
        IOHIDElement* child_element = OSDynamicCast(IOHIDElement, children->getObject(i));
        
        if (!child_element)
            continue;
        
        if (child_element->conformsTo(kHIDPage_Sensor, kHIDUsage_Snsr_Property_PowerState)) {
            power_state = child_element;
            continue;
        }
        if (child_element->conformsTo(kHIDPage_Sensor, kHIDUsage_Snsr_Property_ReportingState)) {
            reporting_state = child_element;
            continue;
        }
    }
    
    if (!power_state || !reporting_state)
        return false;

    if (changeState(power_state, kHIDUsage_Snsr_Property_PowerState_D0_FullPower) != kIOReturnSuccess) {
        IOLog("%s Could not change power state to D0\n", getName());
        return false;
    }
    
    current_power_state = kHIDUsage_Snsr_Property_PowerState_D0_FullPower;

    if (changeState(reporting_state, kHIDUsage_Snsr_Property_ReportingState_ThresholdEvents) != kIOReturnSuccess) {
        IOLog("%s Could not change reporting state to all reports\n", getName());
        return false;
    }
    
    current_reporting_state = kHIDUsage_Snsr_Property_ReportingState_ThresholdEvents;

    // Otherwise the first sleep is taken for one that already happened
    awake = true;

    PMinit();
    provider->joinPMtree(this);
    registerPowerDriver(this, VoodooI2CIOPMPowerStates, kVoodooI2CIOPMNumberPowerStates);

    return true;
}

void VoodooI2CSensor::stop(IOService* provider) {
    PMstop();
    super::stop(provider);
}

IOReturn VoodooI2CSensor::setPowerState(unsigned long whichState, IOService* whatDevice) {
    // The return value is an acknowledgement delay in microseconds, not an IOReturn
    if (whatDevice != this)
        return kIOPMAckImplied;
    if (whichState == 0) {
        if (awake) {
            awake = false;
            
            if (changeState(power_state, kHIDUsage_Snsr_Property_PowerState_D4_PowerOff) != kIOReturnSuccess) {
                IOLog("%s Could not change power state to D0\n", getName());
                return false;
            }
            
            current_power_state = kHIDUsage_Snsr_Property_PowerState_D4_PowerOff;
            
            if (changeState(reporting_state, kHIDUsage_Snsr_Property_ReportingState_NoEvents) != kIOReturnSuccess) {
                IOLog("%s Could not change reporting state to all reports\n", getName());
                return false;
            }
            
            current_reporting_state = kHIDUsage_Snsr_Property_ReportingState_NoEvents;
        }
    } else {
        if (!awake) {
            if (changeState(power_state, kHIDUsage_Snsr_Property_PowerState_D0_FullPower) != kIOReturnSuccess) {
                IOLog("%s Could not change power state to D0\n", getName());
                return false;
            }
            
            current_power_state = kHIDUsage_Snsr_Property_PowerState_D0_FullPower;
            
            if (changeState(reporting_state, kHIDUsage_Snsr_Property_ReportingState_ThresholdEvents) != kIOReturnSuccess) {
                IOLog("%s Could not change reporting state to all reports\n", getName());
                return false;
            }
            
            current_reporting_state = kHIDUsage_Snsr_Property_ReportingState_ThresholdEvents;
            
            awake = true;
        }
    }
    return kIOPMAckImplied;
}

VoodooI2CSensor* VoodooI2CSensor::withElement(IOHIDElement* sensor_element, IOService* event_driver) {
    VoodooI2CSensor* sensor = OSTypeAlloc(VoodooI2CSensor);
    OSDictionary* dictionary = OSDictionary::withCapacity(1);

    if (!sensor || !dictionary) {
        OSSafeReleaseNULL(sensor);
        OSSafeReleaseNULL(dictionary);
        return NULL;
    }

    dictionary->setObject("HID Element", sensor_element);

    sensor->element = sensor_element;

    bool attached = false;
    if (!sensor->init(dictionary) ||
        !(attached = sensor->attach(event_driver)) ||
        !sensor->start(event_driver)) {
        // An attached sensor stays in the registry (which holds its own reference) unless detached
        if (attached) {
            // start() can fail after it joined the power tree
            sensor->stop(event_driver);
            sensor->detach(event_driver);
        }
        OSSafeReleaseNULL(sensor);
    }

    dictionary->release();

    return sensor;
}
