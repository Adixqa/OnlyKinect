#include "OnlyKinect.h"

#include <stdio.h>

static void on_log(int level, const char* message, void* user) {
    (void)user;
    printf("[%s] %s\n", level ? "warning" : "info", message);
}

int main(void) {
    okLibrary_SetLogCallback(on_log, NULL);
    printf("OnlyKinect %s (Kinect V1: %s, Kinect V2: %s)\n", okLibrary_GetVersion(),
           (okLibrary_GetCapabilities() & OK_CAP_KINECT_V1) ? "yes" : "no",
           (okLibrary_GetCapabilities() & OK_CAP_KINECT_V2) ? "yes" : "no");

    OkDeviceList* devices = NULL;
    okDeviceList_Create(&devices);
    int count = okDeviceList_Detect(devices);
    printf("%d Kinect(s) found\n", count);
    OkDevice* device = okDeviceList_GetDevice(devices, 0);
    if (!device) {
        okDeviceList_Destroy(devices);
        return 1;
    }

    OkStream* stream = NULL;
    OkTracker* tracker = NULL;
    if (okStream_CreateForDevice(device, &stream) != OK_SUCCESS || okTracker_Create(stream, NULL, &tracker) != OK_SUCCESS ||
        okTracker_Start(tracker) != OK_SUCCESS) {
        printf("could not start: %s\n", okLibrary_GetLastError());
        okTracker_Destroy(tracker);
        okStream_Destroy(stream);
        okDeviceList_Destroy(devices);
        return 1;
    }

    uint64_t last = 0;
    for (int shown = 0; shown < 300;) {
        if (!okTracker_WaitForFrame(tracker, last, 200)) continue;

        OkFrame* frame = NULL;
        if (okTracker_AcquireFrame(tracker, &frame) != OK_SUCCESS) continue;
        last = okFrame_GetNumber(frame);

        OkSkeleton skeletons[6];
        int n = okFrame_GetSkeletons(frame, skeletons, 6);
        if (n > 6) n = 6;
        for (int i = 0; i < n; ++i) {
            const OkSkeleton* s = &skeletons[i];
            const OkJoint* head = &s->joints[OK_JOINT_HEAD];
            const OkJoint* hand = &s->joints[OK_JOINT_HAND_RIGHT];
            printf("person %d  head (%.2f, %.2f, %.2f) m  right hand %.2f m/s  hands: left %s %.0f%%, right %s %.0f%%\n",
                   s->personId, head->x, head->y, head->z, hand->speed,
                   okHand_GetStateName(s->leftHand.state), s->leftHand.confidence * 100.0f,
                   okHand_GetStateName(s->rightHand.state), s->rightHand.confidence * 100.0f);
        }
        okFrame_Release(frame);
        ++shown;
    }

    okTracker_Destroy(tracker);
    okStream_Destroy(stream);
    okDeviceList_Destroy(devices);
    return 0;
}
