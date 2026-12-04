#ifndef KINECTHANDLER_H
#define KINECTHANDLER_H

#include <vector>
#include <functional>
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
        std::vector<KinectDevice> kinectDevices;
};

#endif