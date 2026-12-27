#ifndef KINECTHANDLER_H
#define KINECTHANDLER_H

#include <vector>
#include <functional>
#include <memory>
#include "KinectDevice.h"

class KinectHandler {
    public:
        KinectHandler();
        int DetectKinect(int priority=0);

        std::vector<std::reference_wrapper<KinectDevice>> GetKinect(int priority=0);

        int GetKinectType();
        virtual ~KinectHandler();

    protected:

    private:
        int detectedKinect=0;
#if ONLYKINECT_HAS_V2
        // Shared with the devices so detection and openDevice(serial) reuse the
        // same enumeration instead of scanning USB twice.
        std::shared_ptr<libfreenect2::Freenect2> freenect2V2;
#endif
        std::vector<KinectDevice> kinectDevices;
};

#endif
