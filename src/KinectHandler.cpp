#include "KinectHandler.h"
#include "OkLog.h"

#include <iostream>
#if ONLYKINECT_HAS_V2
#include <libfreenect2/libfreenect2.hpp>
#endif
#if ONLYKINECT_HAS_V1
#include <libfreenect.h>
#endif
#include <vector>

KinectHandler::KinectHandler() {
}

KinectHandler::~KinectHandler() {
}

int KinectHandler::DetectKinect(int priority) {
    (void)priority;
    detectedKinect = 0;
    for (KinectDevice& device : kinectDevices) {
        device.SetConnected(false);
    }

#if ONLYKINECT_HAS_V2
    if (freenect2V2 == nullptr) freenect2V2 = std::make_shared<libfreenect2::Freenect2>();
    int deviceCount2 = freenect2V2->enumerateDevices();

    if (deviceCount2 > 0) {
        OK_LOG << "Kinect V2 detected." << std::endl;

        for (int i = 0; i < deviceCount2; i++) {
            std::string serial = freenect2V2->getDeviceSerialNumber(i);

            KinectDevice* existing = nullptr;
            for (KinectDevice& device : kinectDevices) {
                if (device.GetKinectType() == KinectDevice::KinectType::V2 &&
                    device.GetSerial() == serial) {
                    existing = &device;
                    break;
                }
            }

            if (existing != nullptr) {
                existing->SetConnected(true);
            } else {
                kinectDevices.emplace_back(i, KinectDevice::KinectType::V2, serial, freenect2V2);
            }
        }

        if (priority == 2 || priority == 0) {
            detectedKinect = 2;
        }
    }

#endif

#if ONLYKINECT_HAS_V1
    freenect_context* context = nullptr;
    int initState = freenect_init(&context, nullptr);
    int deviceCount = 0;

    if (initState == 0) {
        deviceCount = freenect_num_devices(context);
        freenect_shutdown(context);
    } else deviceCount = 0;

    if (deviceCount > 0) {
        OK_LOG << "Kinect V1 detected." << std::endl;

        for (int i = 0; i < deviceCount; i++) {
            KinectDevice* existing = nullptr;
            for (KinectDevice& device : kinectDevices) {
                if (device.GetKinectType() == KinectDevice::KinectType::V1 &&
                    device.GetID() == i) {
                    existing = &device;
                    break;
                }
            }

            if (existing != nullptr) {
                existing->SetConnected(true);
            } else {
                kinectDevices.emplace_back(i, KinectDevice::KinectType::V1, "Unknown");
            }
        }

        if (priority == 1 || detectedKinect != 2) {
            detectedKinect = 1;
        }
    }

#endif

    return detectedKinect;
}

std::vector<std::reference_wrapper<KinectDevice>> KinectHandler::GetKinect(int priority) {
    std::vector<std::reference_wrapper<KinectDevice>> result;

    if (priority == 0) {
        for (KinectDevice& device : kinectDevices) {
            result.push_back(device);
        }
        return result;
    }

    KinectDevice::KinectType wantedType = (priority == 2)
        ? KinectDevice::KinectType::V2
        : KinectDevice::KinectType::V1;

    for (KinectDevice& device : kinectDevices) {
        if (device.GetKinectType() == wantedType) {
            result.push_back(device);
        }
    }

    return result;
}

int KinectHandler::GetKinectType() {
    return detectedKinect;
}
