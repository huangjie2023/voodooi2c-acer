//
//  VoodooI2CNativeEngine.cpp
//  VoodooI2C
//
//  Created by Alexandre on 10/02/2018.
//  Copyright © 2018 Alexandre Daoud and Kishor Prins. All rights reserved.
//

#include "VoodooI2CNativeEngine.hpp"

#define super VoodooI2CMultitouchEngine
OSDefineMetaClassAndStructors(VoodooI2CNativeEngine, VoodooI2CMultitouchEngine);

// Center-anchored coordinate mapping with motion gain, clamped to the shared
// MT2 logical plane. Both current and previous coordinates use the same map,
// so inter-frame deltas are amplified without producing invalid absolute hits.
static inline UInt32 acerMapTouchCoord(UInt32 value, UInt32 srcMax, UInt32 dstMax,
                                       UInt32 gainNum, UInt32 gainDen) {
    if (srcMax == 0 || dstMax == 0 || gainDen == 0)
        return 0;
    SInt64 base = (SInt64)value * dstMax / srcMax;
    SInt64 center = (SInt64)dstMax / 2;
    SInt64 scaled = (base - center) * gainNum / gainDen + center;
    if (scaled < 0)
        return 0;
    if (scaled > (SInt64)dstMax)
        return dstMax;
    return (UInt32)scaled;
}

MultitouchReturn VoodooI2CNativeEngine::handleInterruptReport(VoodooI2CMultitouchEvent event, AbsoluteTime timestamp) {
    IOService* aggregator = findRmiBus();
    if (!aggregator) {
        return MultitouchReturnContinue;
    }

    message.timestamp = timestamp;
    message.contact_count = event.contact_count;
    memset(message.transducers, 0, VOODOO_INPUT_MAX_TRANSDUCERS * sizeof(VoodooInputTransducer));
    
    VoodooI2CDigitiserTransducer* firstTransducer = (VoodooI2CDigitiserTransducer*) event.transducers->getObject(0);

    if (!firstTransducer)
        return MultitouchReturnBreak;
    
    if (firstTransducer->type == kDigitiserTransducerStylus)
        stylus_check = 1;

    int valid_touch_count = 0;

    for (int i = 0; i < event.contact_count; i++) {
        VoodooI2CDigitiserTransducer* transducer = (VoodooI2CDigitiserTransducer*) event.transducers->getObject(i+stylus_check);
        VoodooInputTransducer* inputTransducer = &message.transducers[i];
        
        if (!transducer) {
            continue;
        }
        
        inputTransducer->fingerType = (MT2FingerType) (kMT2FingerTypeIndexFinger + (i % 4));
        inputTransducer->secondaryId = transducer->secondary_id;
        
        inputTransducer->type = (transducer->type == DigitiserTransducerType::kDigitiserTransducerFinger) ? VoodooInputTransducerType::FINGER : VoodooInputTransducerType::STYLUS;
        
        inputTransducer->isValid = transducer->is_valid;
        if (inputTransducer->isValid) {
            valid_touch_count++;
        }
        
        // Acer 2.9.1 experiment: drop upstream confidence->palm reclassification only.
        // Keep VoodooI2CDigitiserTransducer::confidence field so CHID 1.8 ABI (offset 0x218) stays intact.
        inputTransducer->isTransducerActive = transducer->tip_switch.value();
        inputTransducer->isPhysicalButtonDown = !transducer->has_secondary_button && transducer->physical_button.value(); // if it has secondary button, then it will be passed as buttons on the "trackpoint" device
        
        inputTransducer->currentCoordinates.x = transducer->coordinates.x.value();
        inputTransducer->previousCoordinates.x = transducer->coordinates.x.last.value;
        
        inputTransducer->currentCoordinates.y = transducer->coordinates.y.value();
        inputTransducer->previousCoordinates.y = transducer->coordinates.y.last.value;
        inputTransducer->supportsPressure = false;
        inputTransducer->timestamp = timestamp;

        // TODO: does VoodooI2C know width(s)? how does it measure pressure?
        inputTransducer->currentCoordinates.width = transducer->tip_pressure.value() / 2;
        inputTransducer->previousCoordinates.width = transducer->tip_pressure.last.value / 2;

        inputTransducer->currentCoordinates.pressure = transducer->tip_pressure.value();
        inputTransducer->previousCoordinates.pressure = transducer->tip_pressure.last.value;

        // Force Touch emulation
        // The button state is saved in the first transducer
        // Disable Force Touch emulation for two-button trackpads
        if (!firstTransducer->has_secondary_button && firstTransducer->physical_button.value() && isForceClickEnabled()) {
            inputTransducer->supportsPressure = true;
            inputTransducer->isPhysicalButtonDown = false;
            inputTransducer->currentCoordinates.pressure = 0xff;
            inputTransducer->currentCoordinates.width = 10;
        }
    }
    
    // set the thumb to improve 4F pinch and spread gesture and cross-screen dragging
    if (valid_touch_count >= 4 || firstTransducer->physical_button.value()) {
        // simple thumb detection: to find the lowest finger touch in the vertical direction.
        UInt32 y_max = 0;
        int thumb_index = 0;
        for (int i = 0; i < event.contact_count; i++) {
            VoodooInputTransducer* inputTransducer = &message.transducers[i];
            if (inputTransducer->isValid && inputTransducer->currentCoordinates.y >= y_max) {
                y_max = inputTransducer->currentCoordinates.y;
                thumb_index = i;
            }
        }
        message.transducers[thumb_index].fingerType = kMT2FingerTypeThumb;
    }
        
    // Normalize touchscreen coordinates into the RMIBus (trackpad) logical space.
    // VoodooInputSimulatorDevice has one logical_max/transform for the whole
    // instance, so both devices must agree on a single coordinate system.
    // The USB panel is ~3x larger physically than the trackpad (309x174mm vs
    // 102x62mm), so a raw full-screen mapping produces ~1/3 the MT2 motion per
    // millimetre. MT2 finger coordinates are SInt16:13 (a single fixed-size
    // plane), so gain and travel trade off directly: a full 3x gain leaves only
    // 1/3 travel and clips pinch deltas. Use a moderate center-anchored gain
    // that improves scroll speed while preserving ~55% travel for pinch.
    if (message.contact_count > 5)
        message.contact_count = 5;
    if (parentProvider && parentProvider->logical_max_x && parentProvider->logical_max_y) {
        OSNumber* tpMaxX = OSDynamicCast(OSNumber, aggregator->getProperty(VOODOO_INPUT_LOGICAL_MAX_X_KEY, gIOServicePlane, kIORegistryIterateRecursively));
        OSNumber* tpMaxY = OSDynamicCast(OSNumber, aggregator->getProperty(VOODOO_INPUT_LOGICAL_MAX_Y_KEY, gIOServicePlane, kIORegistryIterateRecursively));
        if (tpMaxX && tpMaxY) {
            UInt32 dstX = tpMaxX->unsigned32BitValue();
            UInt32 dstY = tpMaxY->unsigned32BitValue();
            for (UInt32 i = 0; i < message.contact_count; i++) {
                VoodooInputTransducer* t = &message.transducers[i];
                t->currentCoordinates.x = acerMapTouchCoord(t->currentCoordinates.x, parentProvider->logical_max_x, dstX, 185, 100);
                t->currentCoordinates.y = acerMapTouchCoord(t->currentCoordinates.y, parentProvider->logical_max_y, dstY, 175, 100);
                t->previousCoordinates.x = acerMapTouchCoord(t->previousCoordinates.x, parentProvider->logical_max_x, dstX, 185, 100);
                t->previousCoordinates.y = acerMapTouchCoord(t->previousCoordinates.y, parentProvider->logical_max_y, dstY, 175, 100);
            }
        }
    }
    // Trackpad owns secondaryId 0..9 and the sole physical button; touchscreen
    // uses 10..14 so MT2 4-bit touch IDs never collide.
    for (UInt32 i = 0; i < message.contact_count; i++) {
        VoodooInputTransducer* t = &message.transducers[i];
        t->secondaryId = 10 + i;
        t->isPhysicalButtonDown = false;
        t->supportsPressure = false;
    }

    aggregator->message(kIOMessageAcerTouchscreenInput, this, &message);
    
    if (firstTransducer->has_secondary_button && voodooInputInstance) {
        RelativePointerEvent event;
        event.dx = 0;
        event.dy = 0;
        event.buttons = firstTransducer->physical_button.value();
        event.timestamp = timestamp;
        super::messageClient(kIOMessageVoodooTrackpointRelativePointer, voodooInputInstance, &event, sizeof(event));
    }
    return MultitouchReturnBreak;
}

bool VoodooI2CNativeEngine::start(IOService* provider) {
    if (!super::start(provider))
        return false;

    parentProvider = OSDynamicCast(VoodooI2CMultitouchInterface, provider);
    
    if (!parentProvider) {
        return false;
    }
    
    voodooInputInstance = nullptr;
    
    setProperty(VOODOO_INPUT_LOGICAL_MAX_X_KEY, parentProvider->logical_max_x, 32);
    setProperty(VOODOO_INPUT_LOGICAL_MAX_Y_KEY, parentProvider->logical_max_y, 32);
    
    setProperty(VOODOO_INPUT_PHYSICAL_MAX_X_KEY, parentProvider->physical_max_x, 32);
    setProperty(VOODOO_INPUT_PHYSICAL_MAX_Y_KEY, parentProvider->physical_max_y, 32);

    stylus_check = 0;

    return true;
}

bool VoodooI2CNativeEngine::isForceClickEnabled() {
    AbsoluteTime now_abs;
    uint64_t diff_ns;
    clock_get_uptime(&now_abs);
    absolutetime_to_nanoseconds(now_abs - lastForceClickPropertyUpdateTime, &diff_ns);

    if (diff_ns < 1e9) {
        lastForceClickPropertyUpdateTime = now_abs;
        return lastIsForceClickEnabled;
    }
    
    // Blocking reading here takes about 10 microseconds
    OSDictionary* dict = OSDynamicCast(OSDictionary, this->getProperty("MultitouchPreferences", gIOServicePlane, kIORegistryIterateRecursively));
    if (!dict) {
        return lastIsForceClickEnabled;
    }
    if (OSCollectionIterator* i = OSCollectionIterator::withCollection(dict)) {
        while (OSSymbol* key = OSDynamicCast(OSSymbol, i->getNextObject())) {
            // If tap to click (property "Clicking") is disabled,
            // then we should forbid force clicking,
            // because it makes impossible to perform a non-force click
            if (key->isEqualTo("Clicking")) {
                OSBoolean *boolValue;
                OSNumber *numValue;
                if ((boolValue = OSDynamicCast(OSBoolean, dict->getObject(key))) != nullptr) {
                    if (!boolValue->getValue()) {
                        lastIsForceClickEnabled = false;
                        break;
                    }
                }
                // is it needed? in default properties it's number, not boolean
                else if ((numValue = OSDynamicCast(OSNumber, dict->getObject(key))) != nullptr && !numValue->unsigned64BitValue()) {
                    lastIsForceClickEnabled = false;
                    break;
                }
            }
            // System -> Preferences -> Trackpad -> Force Click and haptic feedback
            // ForceSuppressed
            if (key->isEqualTo("ForceSuppressed")) {
                OSBoolean* value = OSDynamicCast(OSBoolean, dict->getObject(key));

                if (value != nullptr) {
                    lastIsForceClickEnabled = !value->getValue();
                }
            }
        }

        i->release();
    }

    lastForceClickPropertyUpdateTime = now_abs;
    return lastIsForceClickEnabled;
}

void VoodooI2CNativeEngine::onPropertyChange() {
    if (voodooInputInstance) {
        super::messageClient(kIOMessageVoodooInputUpdatePropertiesNotification, voodooInputInstance);
    }
}

void VoodooI2CNativeEngine::stop(IOService* provider) {
    OSSafeReleaseNULL(rmiBus);
    super::stop(provider);
}

IOService* VoodooI2CNativeEngine::findRmiBus() {
    if (rmiBus) {
        return rmiBus;
    }
    OSDictionary* match = serviceMatching("RMIBus");
    if (!match) {
        return nullptr;
    }
    OSIterator* iter = getMatchingServices(match);
    if (iter) {
        rmiBus = OSDynamicCast(IOService, iter->getNextObject());
        if (rmiBus) {
            rmiBus->retain();
        }
        iter->release();
    }
    match->release();
    return rmiBus;
}

bool VoodooI2CNativeEngine::handleOpen(IOService *forClient, IOOptionBits options, void *arg) {
    if (forClient && forClient->getProperty(VOODOO_INPUT_IDENTIFIER)) {
        voodooInputInstance = forClient;
        voodooInputInstance->retain();
        
        return true;
    }
    return false;
}

bool VoodooI2CNativeEngine::handleIsOpen(const IOService *forClient) const {
    return voodooInputInstance != nullptr && forClient == voodooInputInstance;
}

void VoodooI2CNativeEngine::handleClose(IOService *forClient, IOOptionBits options) {
    if (voodooInputInstance && forClient == voodooInputInstance) {
        OSSafeReleaseNULL(voodooInputInstance);
    }
}

bool VoodooI2CNativeEngine::willTerminate(IOService *provider, IOOptionBits options) {
    return super::willTerminate(provider, options);
}
