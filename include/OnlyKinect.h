#ifndef ONLYKINECT_H
#define ONLYKINECT_H

#include <stdint.h>

#if defined(ONLYKINECT_STATIC)
#define OK_API
#elif defined(_WIN32) || defined(__CYGWIN__)
#if defined(ONLYKINECT_BUILDING)
#define OK_API __declspec(dllexport)
#else
#define OK_API __declspec(dllimport)
#endif
#else
#define OK_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define OK_API_VERSION 5
#define OK_JOINT_COUNT 25

#define OK_DISTANCE_GOOD 0
#define OK_DISTANCE_TOO_CLOSE 1
#define OK_DISTANCE_TOO_FAR 2

#define OK_TRACKING_PERFORMANCE 0
#define OK_TRACKING_QUALITY 1
#define OK_BONE_COUNT 22
#define OK_MAX_PERSON_ID 63

typedef struct OkDeviceList OkDeviceList;
typedef struct OkDevice OkDevice;
typedef struct OkStream OkStream;
typedef struct OkTracker OkTracker;
typedef struct OkFrame OkFrame;
typedef struct OkSegmentation OkSegmentation;
typedef struct OkSkeletonFilter OkSkeletonFilter;

typedef enum OkResult {
    OK_SUCCESS = 0,
    OK_ERR_INVALID_ARGUMENT = -1,
    OK_ERR_NOT_RUNNING = -2,
    OK_ERR_NO_DEVICE = -3,
    OK_ERR_ALREADY_RUNNING = -4,
    OK_ERR_NOT_SUPPORTED = -5,
    OK_ERR_BUFFER_TOO_SMALL = -6,
    OK_ERR_NOT_FOUND = -7,
    OK_ERR_NO_DATA = -8,
    OK_ERR_NO_COLOR = -9,
    OK_ERR_INTERNAL = -10
} OkResult;

typedef enum OkSensor {
    OK_SENSOR_NONE = 0,
    OK_SENSOR_KINECT_V1 = 1,
    OK_SENSOR_KINECT_V2 = 2,
    OK_SENSOR_EXTERNAL = 3
} OkSensor;

enum { OK_CAP_KINECT_V1 = 1, OK_CAP_KINECT_V2 = 2 };

typedef enum OkDepthPipeline {
    OK_PIPELINE_AUTO = 0,
    OK_PIPELINE_CPU = 1,
    OK_PIPELINE_OPENGL = 2,
    OK_PIPELINE_OPENCL = 3,
    OK_PIPELINE_CUDA = 4,
    OK_PIPELINE_METAL = 5
} OkDepthPipeline;

typedef enum OkTrackingState {
    OK_TRACKING_NOT_TRACKED = 0,
    OK_TRACKING_INFERRED = 1,
    OK_TRACKING_TRACKED = 2
} OkTrackingState;

typedef enum OkHandState {
    OK_HAND_UNKNOWN = 0,
    OK_HAND_OPEN = 1,
    OK_HAND_CLOSED = 2
} OkHandState;

typedef enum OkFacing {
    OK_FACING_TOWARD = 0,
    OK_FACING_AWAY = 1,
    OK_FACING_SIDEWAYS = 2
} OkFacing;

typedef enum OkFollowMotion {
    OK_FOLLOW_OFF = 0,
    OK_FOLLOW_FLOOR_FIRST = 1,
    OK_FOLLOW_HEAD_FIRST = 2
} OkFollowMotion;

typedef enum OkJointType {
    OK_JOINT_SPINE_BASE = 0, OK_JOINT_SPINE_MID = 1, OK_JOINT_NECK = 2, OK_JOINT_HEAD = 3,
    OK_JOINT_SHOULDER_LEFT = 4, OK_JOINT_ELBOW_LEFT = 5, OK_JOINT_WRIST_LEFT = 6, OK_JOINT_HAND_LEFT = 7,
    OK_JOINT_SHOULDER_RIGHT = 8, OK_JOINT_ELBOW_RIGHT = 9, OK_JOINT_WRIST_RIGHT = 10, OK_JOINT_HAND_RIGHT = 11,
    OK_JOINT_HIP_LEFT = 12, OK_JOINT_KNEE_LEFT = 13, OK_JOINT_ANKLE_LEFT = 14, OK_JOINT_FOOT_LEFT = 15,
    OK_JOINT_HIP_RIGHT = 16, OK_JOINT_KNEE_RIGHT = 17, OK_JOINT_ANKLE_RIGHT = 18, OK_JOINT_FOOT_RIGHT = 19,
    OK_JOINT_SPINE_SHOULDER = 20, OK_JOINT_HAND_TIP_LEFT = 21, OK_JOINT_THUMB_LEFT = 22,
    OK_JOINT_HAND_TIP_RIGHT = 23, OK_JOINT_THUMB_RIGHT = 24
} OkJointType;

enum { OK_SIDE_LEFT = 0, OK_SIDE_RIGHT = 1 };

typedef enum OkImageFormat {
    OK_FORMAT_PNG = 0,
    OK_FORMAT_BMP = 1,
    OK_FORMAT_RAW_RGB = 2,
    OK_FORMAT_RAW_RGBA = 3
} OkImageFormat;

typedef struct OkVec3 { float x, y, z; } OkVec3;

typedef struct OkIntrinsics {
    float fx, fy;
    float cx, cy;
    int32_t width, height;
} OkIntrinsics;

typedef struct OkDeviceInfo {
    int32_t sensor;
    int32_t id;
    int32_t connected;
    int32_t inUse;
    char serial[64];
} OkDeviceInfo;

typedef struct OkHand {
    int32_t state;
    float confidence;
} OkHand;

typedef struct OkJoint {
    float x, y, z;
    float pixelX, pixelY;
    float confidence;
    int32_t state;
    int32_t frozen;
    OkVec3 velocity;                //m/s, same axes as x, y, z. 0 for a joint that is not tracked
    OkVec3 acceleration;            //m/s^2, same axes
    float speed;                    //length of velocity, m/s
} OkJoint;

typedef struct OkSkeleton {
    int32_t personId;
    int32_t trackedJoints;
    int32_t inferredJoints;
    int32_t facing;
    float heightMeters;
    float meanConfidence;
    float yawDegrees;
    float speedMetersPerSecond;
    int32_t walking;
    int32_t anchored;
    OkVec3 velocity;
    OkHand leftHand;
    OkHand rightHand;
    OkJoint joints[OK_JOINT_COUNT];
} OkSkeleton;

typedef struct OkPerson {
    int32_t id;
    int32_t minX, minY, maxX, maxY; 
    float distanceMeters;           
    float heightMeters;             
    int32_t hiddenFrames;           
    int32_t hasSkeleton;
    int32_t distanceStatus;
} OkPerson;

typedef struct OkFrameInfo {
    int32_t width, height;          
    int32_t offsetX, offsetY;       
    int32_t fullWidth, fullHeight;  
    int32_t channels;               
    int32_t sensor;                 
    uint64_t frameNumber;
} OkFrameInfo;

typedef struct OkTrackerConfig {
    uint32_t structSize;            
    int32_t estimateSkeletons;      
    int32_t handStates;             
    int32_t followMotion;           
    int32_t frameRate;              
    int32_t useColor;               
    int32_t maxSkeletons;
    int32_t lightIndicator;
} OkTrackerConfig;

enum {
    OK_LIGHT_UNKNOWN = 0,
    OK_LIGHT_TOO_DARK = 1,
    OK_LIGHT_GOOD = 2,
    OK_LIGHT_TOO_BRIGHT = 3
};

typedef struct OkLight {
    uint32_t structSize;
    int32_t state;
    float level;
    float darkFraction;
    float brightFraction;
    float depthInvalidFraction;
} OkLight;

enum {
    OK_IMG_CROP = 1,                
    OK_IMG_KEEP_ALPHA = 2           
};

enum {
    OK_PART_HEAD = 1 << 0,          
    OK_PART_TORSO = 1 << 1,         
    OK_PART_ARM_LEFT = 1 << 2,      
    OK_PART_ARM_RIGHT = 1 << 3,
    OK_PART_HAND_LEFT = 1 << 4,     
    OK_PART_HAND_RIGHT = 1 << 5,
    OK_PART_LEG_LEFT = 1 << 6,      
    OK_PART_LEG_RIGHT = 1 << 7,
    OK_PART_FOOT_LEFT = 1 << 8,
    OK_PART_FOOT_RIGHT = 1 << 9,
    OK_PART_ARMS = OK_PART_ARM_LEFT | OK_PART_ARM_RIGHT,
    OK_PART_HANDS = OK_PART_HAND_LEFT | OK_PART_HAND_RIGHT,
    OK_PART_LEGS = OK_PART_LEG_LEFT | OK_PART_LEG_RIGHT | OK_PART_FOOT_LEFT | OK_PART_FOOT_RIGHT,
    OK_PART_ALL = 0x3FF
};

enum {
    OK_ANCHOR_X = 1,                
    OK_ANCHOR_Y = 2,                
    OK_ANCHOR_Z = 4,                
    OK_ANCHOR_YAW = 8,              
    OK_ANCHOR_HORIZONTAL = OK_ANCHOR_X | OK_ANCHOR_Z
};

enum {
    OK_FREEZE_FOLLOW_TORSO = 1      
};

OK_API int okLibrary_GetApiVersion(void);                   
OK_API const char* okLibrary_GetVersion(void);              
OK_API int okLibrary_GetCapabilities(void);                 
OK_API unsigned okLibrary_GetPipelines(void);               
OK_API const char* okLibrary_GetPipelineName(int pipeline);
OK_API const char* okResult_ToString(int result);

OK_API const char* okLibrary_GetLastError(void);

typedef void (*OkLogCallback)(int level, const char* message, void* user);   

OK_API void okLibrary_SetLogCallback(OkLogCallback callback, void* user);

OK_API int okDeviceList_Create(OkDeviceList** list);
OK_API void okDeviceList_Destroy(OkDeviceList* list);

OK_API int okDeviceList_Detect(OkDeviceList* list);
OK_API int okDeviceList_GetCount(OkDeviceList* list);
OK_API OkDevice* okDeviceList_GetDevice(OkDeviceList* list, int index);     

OK_API int okDevice_GetInfo(OkDevice* device, OkDeviceInfo* info);
OK_API int okDevice_IsConnected(OkDevice* device);

OK_API int okDevice_SetNearMode(OkDevice* device, int enabled);
OK_API int okDevice_GetNearMode(OkDevice* device);

OK_API int okDevice_SetTilt(OkDevice* device, float degrees);
OK_API int okDevice_GetTilt(OkDevice* device, float* degrees);

OK_API int okDevice_SetDepthPipeline(OkDevice* device, int pipeline);       
OK_API int okDevice_GetDepthPipeline(OkDevice* device);                     
OK_API int okDevice_GetActiveDepthPipeline(OkDevice* device);               

OK_API int okStream_CreateForDevice(OkDevice* device, OkStream** stream);

OK_API int okStream_CreateExternal(OkStream** stream);

OK_API void okStream_Destroy(OkStream* stream);

OK_API int okStream_SetUseColor(OkStream* stream, int enabled);             
OK_API int okStream_Start(OkStream* stream);
OK_API int okStream_Stop(OkStream* stream);
OK_API int okStream_IsStreaming(OkStream* stream);                          
OK_API int okStream_GetSensor(OkStream* stream);                            
OK_API OkDevice* okStream_GetDevice(OkStream* stream);                      

OK_API uint64_t okStream_GetFrameCount(OkStream* stream);                   
OK_API int okStream_WaitForFrame(OkStream* stream, uint64_t afterCount, int timeoutMs);   
OK_API int okStream_GetIntrinsics(OkStream* stream, OkIntrinsics* intrinsics);
OK_API int okStream_HasColor(OkStream* stream);

OK_API int okStream_GetDepthFrame(OkStream* stream, uint16_t* out, int capacityPixels, OkFrameInfo* info);      
OK_API int okStream_GetColorFrame(OkStream* stream, int channels, uint8_t* out, int capacityBytes, OkFrameInfo* info);   

OK_API int okStream_GetPhoto(OkStream* stream, int format, uint8_t* out, int capacityBytes, int* bytesWritten, OkFrameInfo* info);

OK_API int okStream_PushDepthFrame(OkStream* stream, const uint16_t* depthMm, int width, int height,
                                   const OkIntrinsics* intrinsics, const uint8_t* rgb, int sensorHint);

OK_API void okTracker_GetDefaultConfig(OkTrackerConfig* config);            

OK_API int okTracker_Create(OkStream* stream, const OkTrackerConfig* config, OkTracker** tracker);
OK_API void okTracker_Destroy(OkTracker* tracker);                          

OK_API int okTracker_Start(OkTracker* tracker);
OK_API int okTracker_Stop(OkTracker* tracker);
OK_API int okTracker_IsRunning(OkTracker* tracker);
OK_API OkStream* okTracker_GetStream(OkTracker* tracker);                   

OK_API int okTracker_SetEstimateSkeletons(OkTracker* tracker, int enabled);
OK_API int okTracker_SetHandStates(OkTracker* tracker, int enabled);
OK_API int okTracker_SetTrackingMode(OkTracker* tracker, int mode);        
OK_API int okTracker_GetTrackingMode(OkTracker* tracker);                   
OK_API int okTracker_SetFollowMotion(OkTracker* tracker, int mode);         
OK_API int okTracker_SetDetectionRange(OkTracker* tracker, float minMeters, float maxMeters);   

OK_API int okTracker_SetMaxSkeletons(OkTracker* tracker, int maximum);      
OK_API int okTracker_GetMaxSkeletons(OkTracker* tracker);

OK_API int okTracker_SetLightIndicator(OkTracker* tracker, int enabled);    
OK_API int okTracker_GetLightIndicator(OkTracker* tracker);

OK_API int okTracker_GetLight(OkTracker* tracker, OkLight* light);          

OK_API int okTracker_SetFrameRate(OkTracker* tracker, int framesPerSecond);
OK_API int okTracker_GetFrameRate(OkTracker* tracker);

OK_API int okTracker_SetSkeletonFilter(OkTracker* tracker, OkSkeletonFilter* filter);

typedef void (*OkPersonCallback)(int personId, int detected, void* user);
OK_API int okTracker_SetPersonCallback(OkTracker* tracker, OkPersonCallback callback, void* user);

OK_API uint64_t okTracker_GetFrameCount(OkTracker* tracker);                
OK_API int okTracker_WaitForFrame(OkTracker* tracker, uint64_t afterCount, int timeoutMs);   

OK_API int okTracker_AcquireFrame(OkTracker* tracker, OkFrame** frame);

OK_API void okFrame_Release(OkFrame* frame);
OK_API uint64_t okFrame_GetNumber(OkFrame* frame);
OK_API int okFrame_GetIntrinsics(OkFrame* frame, OkIntrinsics* intrinsics);

OK_API int okFrame_GetPeople(OkFrame* frame, OkPerson* people, int capacity);

OK_API int okFrame_GetSkeletons(OkFrame* frame, OkSkeleton* skeletons, int capacity);
OK_API int okFrame_GetSkeleton(OkFrame* frame, int personId, OkSkeleton* skeleton);   
OK_API int okFrame_GetJoint(OkFrame* frame, int personId, int joint, OkJoint* out);
OK_API int okFrame_GetHand(OkFrame* frame, int personId, int side, OkHand* out);
OK_API int okFrame_GetClosestPerson(OkFrame* frame);                                   

OK_API OkSegmentation* okFrame_GetSegmentation(OkFrame* frame);

OK_API int okSegmentation_GetSize(OkSegmentation* segmentation, int* width, int* height);
OK_API int okSegmentation_HasColor(OkSegmentation* segmentation);
OK_API int okSegmentation_CountPixels(OkSegmentation* segmentation, int personId);

OK_API int okSegmentation_GetBodyIndex(OkSegmentation* segmentation, uint8_t* out, int capacityPixels, OkFrameInfo* info);

OK_API int okSegmentation_GetDepth(OkSegmentation* segmentation, const int32_t* personIds, int idCount, int flags,
                                   uint16_t* out, int capacityPixels, OkFrameInfo* info);

OK_API int okSegmentation_GetColor(OkSegmentation* segmentation, const int32_t* personIds, int idCount, int flags, int channels,
                                   uint8_t* out, int capacityBytes, OkFrameInfo* info);

OK_API int okSegmentation_GetPhoto(OkSegmentation* segmentation, int format, const int32_t* personIds, int idCount, int flags,
                                   uint8_t* out, int capacityBytes, int* bytesWritten, OkFrameInfo* info);

OK_API int okSkeletonFilter_Create(OkSkeletonFilter** filter);
OK_API void okSkeletonFilter_Destroy(OkSkeletonFilter* filter);

OK_API int okSkeletonFilter_SetAnchor(OkSkeletonFilter* filter, int personId, int flags, const OkVec3* position);

OK_API int okSkeletonFilter_Freeze(OkSkeletonFilter* filter, int personId, uint32_t parts, int flags);
OK_API int okSkeletonFilter_Unfreeze(OkSkeletonFilter* filter, int personId, uint32_t parts);
OK_API int okSkeletonFilter_FreezeJoint(OkSkeletonFilter* filter, int personId, int joint, int frozen, int flags);
OK_API uint32_t okSkeletonFilter_GetFrozenParts(OkSkeletonFilter* filter, int personId);    
OK_API uint32_t okSkeletonFilter_GetFrozenJoints(OkSkeletonFilter* filter, int personId);   
OK_API int okSkeletonFilter_Clear(OkSkeletonFilter* filter);                                

OK_API int okSkeletonFilter_Apply(OkSkeletonFilter* filter, OkSkeleton* skeleton, uint64_t frameNumber);

OK_API const char* okSkeleton_GetJointName(int joint);                      
OK_API int okSkeleton_GetBone(int index, int* parentJoint, int* childJoint);   

OK_API float okSkeleton_GetJointAngle(const OkJoint* a, const OkJoint* b, const OkJoint* c);
OK_API float okJoint_GetDistance(const OkJoint* a, const OkJoint* b);       
OK_API float okVec3_GetDistance(const OkVec3* a, const OkVec3* b);          
OK_API const char* okHand_GetStateName(int state);                          

OK_API int okIntrinsics_PixelToSpace(const OkIntrinsics* intrinsics, float pixelX, float pixelY, float depthMm, OkVec3* meters);
OK_API int okIntrinsics_SpaceToPixel(const OkIntrinsics* intrinsics, const OkVec3* meters, float* pixelX, float* pixelY);

#ifdef __cplusplus
}
#endif

#endif 