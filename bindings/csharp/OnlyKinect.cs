using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.InteropServices;

namespace OnlyKinect {
    public enum OkResult {
        Success = 0,
        InvalidArgument = -1,
        NotRunning = -2,
        NoDevice = -3,
        AlreadyRunning = -4,
        NotSupported = -5,
        BufferTooSmall = -6,
        NotFound = -7,
        NoData = -8,
        NoColor = -9,
        Internal = -10
    }

    public enum OkSensor { None = 0, KinectV1 = 1, KinectV2 = 2, External = 3 }
    public enum OkTrackingState { NotTracked = 0, Inferred = 1, Tracked = 2 }
    public enum OkHandState { Unknown = 0, Open = 1, Closed = 2 }
    public enum OkFacing { Toward = 0, Away = 1, Sideways = 2 }
    public enum OkSide { Left = 0, Right = 1 }
    public enum OkImageFormat { Png = 0, Bmp = 1, RawRgb = 2, RawRgba = 3 }
    public enum DepthPipeline { Auto = 0, Cpu = 1, OpenGL = 2, OpenCL = 3, Cuda = 4, Metal = 5 }

    public enum DistanceStatus {
        Good = 0,
        TooClose = 1,
        TooFar = 2
    }

    public enum TrackingMode {
        Performance = 0,
        Quality = 1
    }

    public enum FollowMotion {
        Off = 0,
        FloorFirst = 1,
        HeadFirst = 2
    }

    public enum OkJointType {
        SpineBase = 0, SpineMid = 1, Neck = 2, Head = 3,
        ShoulderLeft = 4, ElbowLeft = 5, WristLeft = 6, HandLeft = 7,
        ShoulderRight = 8, ElbowRight = 9, WristRight = 10, HandRight = 11,
        HipLeft = 12, KneeLeft = 13, AnkleLeft = 14, FootLeft = 15,
        HipRight = 16, KneeRight = 17, AnkleRight = 18, FootRight = 19,
        SpineShoulder = 20, HandTipLeft = 21, ThumbLeft = 22, HandTipRight = 23, ThumbRight = 24
    }

    [Flags]
    public enum OkPart {
        None = 0,
        Head = 1 << 0,
        Torso = 1 << 1,
        ArmLeft = 1 << 2,
        ArmRight = 1 << 3,
        HandLeft = 1 << 4,
        HandRight = 1 << 5,
        LegLeft = 1 << 6,
        LegRight = 1 << 7,
        FootLeft = 1 << 8,
        FootRight = 1 << 9,
        Arms = ArmLeft | ArmRight,
        Hands = HandLeft | HandRight,
        Legs = LegLeft | LegRight | FootLeft | FootRight,
        All = 0x3FF
    }

    [Flags]
    public enum OkAnchor {
        None = 0,
        X = 1,
        Y = 2,
        Z = 4,
        Yaw = 8,
        Horizontal = X | Z
    }

    [Flags]
    public enum OkFreezeFlags { None = 0, FollowTorso = 1 }

    [StructLayout(LayoutKind.Sequential)]
    public struct OkVec3 {
        public float x, y, z;
        public OkVec3(float x, float y, float z) { this.x = x; this.y = y; this.z = z; }
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct OkIntrinsics {
        public float fx, fy, cx, cy;
        public int width, height;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct OkDeviceInfo {
        public int sensor;
        public int id;
        public int connected;
        public int inUse;
        [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 64)] public string serial;
        public OkSensor Sensor { get { return (OkSensor)sensor; } }
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct OkHand {
        public int state;
        public float confidence;
        public OkHandState State { get { return (OkHandState)state; } }
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct OkJoint {
        public float x, y, z;
        public float pixelX, pixelY;
        public float confidence;
        public int state;
        public int frozen;
        public OkVec3 velocity;
        public OkVec3 acceleration;
        public float speed;
        public OkTrackingState State { get { return (OkTrackingState)state; } }
        public bool IsFrozen { get { return frozen != 0; } }
        public OkVec3 Position { get { return new OkVec3(x, y, z); } }

        public OkVec3 Velocity { get { return velocity; } }

        public OkVec3 Acceleration { get { return acceleration; } }

        public float Speed { get { return speed; } }
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct OkSkeleton {
        public int personId;
        public int trackedJoints;
        public int inferredJoints;
        public int facing;
        public float heightMeters;
        public float meanConfidence;
        public float yawDegrees;
        public float speedMetersPerSecond;
        public int walking;
        public int anchored;
        public OkVec3 velocity;
        public OkHand leftHand;
        public OkHand rightHand;
        [MarshalAs(UnmanagedType.ByValArray, SizeConst = Native.JointCount)] public OkJoint[] joints;

        public OkFacing Facing { get { return (OkFacing)facing; } }
        public bool IsWalking { get { return walking != 0; } }
        public bool IsAnchored { get { return anchored != 0; } }
        public OkJoint GetJoint(OkJointType joint) { return joints[(int)joint]; }
        public OkHand GetHand(OkSide side) { return side == OkSide.Left ? leftHand : rightHand; }
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct OkPerson {
        public int id;
        public int minX, minY, maxX, maxY;
        public float distanceMeters;
        public float heightMeters;
        public int hiddenFrames;
        public int hasSkeleton;
        public int distanceStatus;

        public DistanceStatus DistanceStatus { get { return (DistanceStatus)distanceStatus; } }
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct OkFrameInfo {
        public int width, height;
        public int offsetX, offsetY;
        public int fullWidth, fullHeight;
        public int channels;
        public int sensor;
        public ulong frameNumber;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct OkTrackerConfig {
        public uint structSize;
        public int estimateSkeletons;
        public int handStates;
        public int followMotion;
        public int frameRate;
        public int useColor;
        public int maxSkeletons;
        public int lightIndicator;
    }

    public enum LightState {
        Unknown = 0,
        TooDark = 1,
        Good = 2,
        TooBright = 3
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct OkLight {
        public uint structSize;
        public int state;
        public float level;
        public float darkFraction;
        public float brightFraction;
        public float depthInvalidFraction;
    }

    public class OnlyKinectException : Exception {
        public OkResult Result { get; private set; }
        public OnlyKinectException(OkResult result, string message) : base(message) {
            Result = result;
        }
    }

    public struct PersonSelection {
        internal int[] ids;

        public static PersonSelection Whole { get { return new PersonSelection { ids = null }; } }
        public static PersonSelection Everybody { get { return new PersonSelection { ids = new int[0] }; } }
        public static PersonSelection Of(params int[] personIds) { return new PersonSelection { ids = personIds ?? new int[0] }; }

        internal int Count { get { return ids == null ? -1 : ids.Length; } }
    }

    public static class Native {
        public const string Library = "onlykinect";
        public const int JointCount = 25;
        public const int BoneCount = 22;
        public const int MaxPersonId = 63;
        public const int ExpectedApiVersion = 5;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void OkLogCallback(int level, IntPtr message, IntPtr user);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void OkPersonCallback(int personId, int detected, IntPtr user);

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okLibrary_GetApiVersion();
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern IntPtr okLibrary_GetVersion();
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okLibrary_GetCapabilities();
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern uint okLibrary_GetPipelines();
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern IntPtr okLibrary_GetPipelineName(int pipeline);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern IntPtr okResult_ToString(int result);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern IntPtr okLibrary_GetLastError();
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern void okLibrary_SetLogCallback(OkLogCallback callback, IntPtr user);

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okDeviceList_Create(out IntPtr list);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern void okDeviceList_Destroy(IntPtr list);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okDeviceList_Detect(IntPtr list);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okDeviceList_GetCount(IntPtr list);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern IntPtr okDeviceList_GetDevice(IntPtr list, int index);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okDevice_GetInfo(IntPtr device, out OkDeviceInfo info);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okDevice_IsConnected(IntPtr device);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okDevice_SetNearMode(IntPtr device, int enabled);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okDevice_GetNearMode(IntPtr device);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okDevice_SetTilt(IntPtr device, float degrees);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okDevice_GetTilt(IntPtr device, out float degrees);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okDevice_SetDepthPipeline(IntPtr device, int pipeline);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okDevice_GetDepthPipeline(IntPtr device);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okDevice_GetActiveDepthPipeline(IntPtr device);

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_CreateForDevice(IntPtr device, out IntPtr stream);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_CreateExternal(out IntPtr stream);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern void okStream_Destroy(IntPtr stream);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_SetUseColor(IntPtr stream, int enabled);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_Start(IntPtr stream);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_Stop(IntPtr stream);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_IsStreaming(IntPtr stream);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_GetSensor(IntPtr stream);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern IntPtr okStream_GetDevice(IntPtr stream);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern ulong okStream_GetFrameCount(IntPtr stream);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_WaitForFrame(IntPtr stream, ulong afterCount, int timeoutMs);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_GetIntrinsics(IntPtr stream, out OkIntrinsics intrinsics);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_HasColor(IntPtr stream);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_GetDepthFrame(IntPtr stream, ushort[] output, int capacityPixels, out OkFrameInfo info);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_GetColorFrame(IntPtr stream, int channels, byte[] output, int capacityBytes, out OkFrameInfo info);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_GetPhoto(IntPtr stream, int format, byte[] output, int capacityBytes, out int bytesWritten, out OkFrameInfo info);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_PushDepthFrame(IntPtr stream, ushort[] depthMm, int width, int height, ref OkIntrinsics intrinsics, byte[] rgb, int sensorHint);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okStream_PushDepthFrame(IntPtr stream, ushort[] depthMm, int width, int height, IntPtr intrinsics, byte[] rgb, int sensorHint);

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern void okTracker_GetDefaultConfig(ref OkTrackerConfig config);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_Create(IntPtr stream, ref OkTrackerConfig config, out IntPtr tracker);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern void okTracker_Destroy(IntPtr tracker);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_Start(IntPtr tracker);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_Stop(IntPtr tracker);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_IsRunning(IntPtr tracker);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_SetEstimateSkeletons(IntPtr tracker, int enabled);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_SetHandStates(IntPtr tracker, int enabled);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_SetTrackingMode(IntPtr tracker, int mode);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_GetTrackingMode(IntPtr tracker);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_SetFollowMotion(IntPtr tracker, int mode);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_SetDetectionRange(IntPtr tracker, float minMeters, float maxMeters);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_SetFrameRate(IntPtr tracker, int framesPerSecond);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_GetFrameRate(IntPtr tracker);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_SetMaxSkeletons(IntPtr tracker, int maximum);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_GetMaxSkeletons(IntPtr tracker);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_SetLightIndicator(IntPtr tracker, int enabled);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_GetLightIndicator(IntPtr tracker);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_GetLight(IntPtr tracker, ref OkLight light);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_SetSkeletonFilter(IntPtr tracker, IntPtr filter);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_SetPersonCallback(IntPtr tracker, OkPersonCallback callback, IntPtr user);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern ulong okTracker_GetFrameCount(IntPtr tracker);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_WaitForFrame(IntPtr tracker, ulong afterCount, int timeoutMs);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okTracker_AcquireFrame(IntPtr tracker, out IntPtr frame);

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern void okFrame_Release(IntPtr frame);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern ulong okFrame_GetNumber(IntPtr frame);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okFrame_GetIntrinsics(IntPtr frame, out OkIntrinsics intrinsics);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okFrame_GetPeople(IntPtr frame, [Out] OkPerson[] people, int capacity);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okFrame_GetSkeletons(IntPtr frame, [Out] OkSkeleton[] skeletons, int capacity);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okFrame_GetSkeleton(IntPtr frame, int personId, out OkSkeleton skeleton);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okFrame_GetJoint(IntPtr frame, int personId, int joint, out OkJoint result);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okFrame_GetHand(IntPtr frame, int personId, int side, out OkHand hand);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okFrame_GetClosestPerson(IntPtr frame);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern IntPtr okFrame_GetSegmentation(IntPtr frame);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSegmentation_GetSize(IntPtr segmentation, out int width, out int height);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSegmentation_HasColor(IntPtr segmentation);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSegmentation_CountPixels(IntPtr segmentation, int personId);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSegmentation_GetBodyIndex(IntPtr segmentation, byte[] output, int capacityPixels, out OkFrameInfo info);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSegmentation_GetDepth(IntPtr segmentation, int[] personIds, int idCount, int flags, ushort[] output, int capacityPixels, out OkFrameInfo info);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSegmentation_GetColor(IntPtr segmentation, int[] personIds, int idCount, int flags, int channels, byte[] output, int capacityBytes, out OkFrameInfo info);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSegmentation_GetPhoto(IntPtr segmentation, int format, int[] personIds, int idCount, int flags, byte[] output, int capacityBytes, out int bytesWritten, out OkFrameInfo info);

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSkeletonFilter_Create(out IntPtr filter);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern void okSkeletonFilter_Destroy(IntPtr filter);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSkeletonFilter_SetAnchor(IntPtr filter, int personId, int flags, ref OkVec3 position);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSkeletonFilter_SetAnchor(IntPtr filter, int personId, int flags, IntPtr position);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSkeletonFilter_Freeze(IntPtr filter, int personId, uint parts, int flags);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSkeletonFilter_Unfreeze(IntPtr filter, int personId, uint parts);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSkeletonFilter_FreezeJoint(IntPtr filter, int personId, int joint, int frozen, int flags);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern uint okSkeletonFilter_GetFrozenParts(IntPtr filter, int personId);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern uint okSkeletonFilter_GetFrozenJoints(IntPtr filter, int personId);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSkeletonFilter_Clear(IntPtr filter);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSkeletonFilter_Apply(IntPtr filter, ref OkSkeleton skeleton, ulong frameNumber);

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern IntPtr okSkeleton_GetJointName(int joint);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okSkeleton_GetBone(int index, out int parentJoint, out int childJoint);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern float okSkeleton_GetJointAngle(ref OkJoint a, ref OkJoint b, ref OkJoint c);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern float okJoint_GetDistance(ref OkJoint a, ref OkJoint b);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern float okVec3_GetDistance(ref OkVec3 a, ref OkVec3 b);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern IntPtr okHand_GetStateName(int state);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okIntrinsics_PixelToSpace(ref OkIntrinsics intrinsics, float pixelX, float pixelY, float depthMm, out OkVec3 meters);
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)] public static extern int okIntrinsics_SpaceToPixel(ref OkIntrinsics intrinsics, ref OkVec3 meters, out float pixelX, out float pixelY);

        internal static string Text(IntPtr text) {
            return text == IntPtr.Zero ? string.Empty : Marshal.PtrToStringAnsi(text);
        }

        internal static int Check(int result) {
            if (result < 0) {
                string why = Text(okLibrary_GetLastError());
                throw new OnlyKinectException((OkResult)result, (why.Length > 0 ? why : Text(okResult_ToString(result))) + " (" + (OkResult)result + ")");
            }
            return result;
        }
    }

    public static class OnlyKinectLibrary {
        public static string Version { get { return Native.Text(Native.okLibrary_GetVersion()); } }
        public static bool HasKinectV1 { get { return (Native.okLibrary_GetCapabilities() & 1) != 0; } }
        public static bool HasKinectV2 { get { return (Native.okLibrary_GetCapabilities() & 2) != 0; } }

        public static IList<DepthPipeline> AvailablePipelines {
            get {
                uint mask = Native.okLibrary_GetPipelines();
                List<DepthPipeline> result = new List<DepthPipeline>();
                foreach (DepthPipeline pipeline in Enum.GetValues(typeof(DepthPipeline)))
                {
                    if (pipeline != DepthPipeline.Auto && (mask & (1u << (int)pipeline)) != 0) result.Add(pipeline);
                }
                return result;
            }
        }

        static Native.OkLogCallback logThunk;
        static Action<int, string> logHandler;

        static void LogThunk(int level, IntPtr message, IntPtr user) {
            Action<int, string> handler = logHandler;
            if (handler != null) handler(level, Native.Text(message));
        }

        public static void SetLogHandler(Action<int, string> handler) {
            logHandler = handler;
            logThunk = handler == null ? null : new Native.OkLogCallback(LogThunk);
            Native.okLibrary_SetLogCallback(logThunk, IntPtr.Zero);
        }

        public static string GetJointName(OkJointType joint) {
            return Native.Text(Native.okSkeleton_GetJointName((int)joint));
        }

        public static IList<KeyValuePair<OkJointType, OkJointType>> GetBones() {
            List<KeyValuePair<OkJointType, OkJointType>> bones = new List<KeyValuePair<OkJointType, OkJointType>>();
            for (int i = 0; i < Native.BoneCount; i++) {
                int parent, child;
                if (Native.okSkeleton_GetBone(i, out parent, out child) != 0) break;
                bones.Add(new KeyValuePair<OkJointType, OkJointType>((OkJointType)parent, (OkJointType)child));
            }
            return bones;
        }

        public static float GetDistance(OkJoint a, OkJoint b) {
            return Native.okJoint_GetDistance(ref a, ref b);
        }

        public static float GetAngle(OkJoint a, OkJoint b, OkJoint c) {
            return Native.okSkeleton_GetJointAngle(ref a, ref b, ref c);
        }

        public static bool IsUsable(OkJoint joint, float minConfidence = 0.3f) {
            return joint.State != OkTrackingState.NotTracked && joint.confidence >= minConfidence;
        }

        public static OkVec3 PixelToSpace(OkIntrinsics intrinsics, float pixelX, float pixelY, float depthMm) {
            OkVec3 meters;
            Native.Check(Native.okIntrinsics_PixelToSpace(ref intrinsics, pixelX, pixelY, depthMm, out meters));
            return meters;
        }

        public static void SpaceToPixel(OkIntrinsics intrinsics, OkVec3 meters, out float pixelX, out float pixelY) {
            Native.Check(Native.okIntrinsics_SpaceToPixel(ref intrinsics, ref meters, out pixelX, out pixelY));
        }
    }

    public abstract class NativeObject : IDisposable {
        protected IntPtr handle;

        public bool IsDisposed { get { return handle == IntPtr.Zero; } }

        protected IntPtr Handle {
            get {
                if (handle == IntPtr.Zero) throw new ObjectDisposedException(GetType().Name);
                return handle;
            }
        }

        protected abstract void DestroyHandle(IntPtr toDestroy);

        ~NativeObject() {
            Release();
        }

        public void Dispose() {
            Release();
            GC.SuppressFinalize(this);
        }

        private void Release() {
            IntPtr toDestroy = handle;
            handle = IntPtr.Zero;
            if (toDestroy != IntPtr.Zero) DestroyHandle(toDestroy);
        }
    }

    public sealed class KinectDeviceList : NativeObject {
        readonly Dictionary<IntPtr, KinectDevice> devices = new Dictionary<IntPtr, KinectDevice>();

        public KinectDeviceList() {
            int version = Native.okLibrary_GetApiVersion();
            if (version != Native.ExpectedApiVersion)
                throw new InvalidOperationException("onlykinect native library has API version " + version + ", this binding needs " + Native.ExpectedApiVersion + ". Rebuild or replace the library.");
            IntPtr list;
            Native.Check(Native.okDeviceList_Create(out list));
            handle = list;
        }

        protected override void DestroyHandle(IntPtr toDestroy) {
            Native.okDeviceList_Destroy(toDestroy);
        }


        public int Detect() {
            return Native.Check(Native.okDeviceList_Detect(Handle));
        }

        public int Count { get { return Native.okDeviceList_GetCount(Handle); } }

        public KinectDevice this[int index] {
            get {
                IntPtr device = Native.okDeviceList_GetDevice(Handle, index);
                if (device == IntPtr.Zero) throw new ArgumentOutOfRangeException("index");
                KinectDevice known;
                if (!devices.TryGetValue(device, out known)) {
                    known = new KinectDevice(this, device);
                    devices[device] = known;
                }
                return known;
            }
        }

        public IList<KinectDevice> GetDevices() {
            List<KinectDevice> result = new List<KinectDevice>();
            for (int i = 0; i < Count; i++) result.Add(this[i]);
            return result;
        }
    }

    public sealed class KinectDevice {
        readonly KinectDeviceList owner;
        internal readonly IntPtr handle;

        internal KinectDevice(KinectDeviceList owner, IntPtr handle) {
            this.owner = owner;
            this.handle = handle;
        }

        public OkDeviceInfo Info {
            get {
                OkDeviceInfo info;
                Native.Check(Native.okDevice_GetInfo(handle, out info));
                return info;
            }
        }

        public OkSensor Sensor { get { return Info.Sensor; } }
        public string Serial { get { return Info.serial; } }
        public bool IsConnected { get { return Native.okDevice_IsConnected(handle) != 0; } }
        public bool InUse { get { return Info.inUse != 0; } }

        public bool NearMode { get { return Native.okDevice_GetNearMode(handle) != 0; } }

        public bool TrySetNearMode(bool enabled) {
            return Native.okDevice_SetNearMode(handle, enabled ? 1 : 0) == (int)OkResult.Success;
        }

        public float Tilt {
            get {
                float degrees;
                Native.Check(Native.okDevice_GetTilt(handle, out degrees));
                return degrees;
            }
            set { Native.Check(Native.okDevice_SetTilt(handle, value)); }
        }

        public DepthPipeline DepthPipeline {
            get { return (DepthPipeline)Native.okDevice_GetDepthPipeline(handle); }
            set { Native.Check(Native.okDevice_SetDepthPipeline(handle, (int)value)); }
        }

        public DepthPipeline ActiveDepthPipeline { get { return (DepthPipeline)Native.okDevice_GetActiveDepthPipeline(handle); } }

        public KinectStream CreateStream() {
            IntPtr stream;
            Native.Check(Native.okStream_CreateForDevice(handle, out stream));
            return new KinectStream(stream, this, owner);
        }
    }

    public abstract class FrameStream : NativeObject {
        protected override void DestroyHandle(IntPtr toDestroy) {
            Native.okStream_Destroy(toDestroy);
        }

        internal IntPtr StreamHandle { get { return Handle; } }

        public bool UseColor { set { Native.Check(Native.okStream_SetUseColor(Handle, value ? 1 : 0)); } }

        public void Start() {
            Native.Check(Native.okStream_Start(Handle));
        }

        public void Stop() {
            Native.Check(Native.okStream_Stop(Handle));
        }

        public bool IsStreaming { get { return Native.okStream_IsStreaming(Handle) != 0; } }
        public OkSensor Sensor { get { return (OkSensor)Native.okStream_GetSensor(Handle); } }
        public ulong FrameCount { get { return Native.okStream_GetFrameCount(Handle); } }
        public bool HasColor { get { return Native.okStream_HasColor(Handle) != 0; } }

        public bool WaitForFrame(ulong afterCount, int timeoutMs = 100) {
            return Native.okStream_WaitForFrame(Handle, afterCount, timeoutMs) != 0;
        }

        public OkIntrinsics GetIntrinsics() {
            OkIntrinsics intrinsics;
            Native.Check(Native.okStream_GetIntrinsics(Handle, out intrinsics));
            return intrinsics;
        }

        public ushort[] GetDepth(out OkFrameInfo info) {
            int first = Native.okStream_GetDepthFrame(Handle, null, 0, out info);
            if (first != (int)OkResult.BufferTooSmall) { Native.Check(first); return new ushort[0]; }
            ushort[] pixels = new ushort[info.width * info.height];
            Native.Check(Native.okStream_GetDepthFrame(Handle, pixels, pixels.Length, out info));
            return pixels;
        }

        public bool GetDepth(ref ushort[] buffer, out OkFrameInfo info) {
            int result = Native.okStream_GetDepthFrame(Handle, buffer, buffer == null ? 0 : buffer.Length, out info);

            if (result == (int)OkResult.BufferTooSmall || (result == (int)OkResult.Success && buffer != null && buffer.Length != info.width * info.height && info.width > 0)) {
                buffer = new ushort[info.width * info.height];
                result = Native.okStream_GetDepthFrame(Handle, buffer, buffer.Length, out info);
            }

            Native.Check(result);
            return info.width > 0 && info.height > 0 && buffer != null && buffer.Length == info.width * info.height;
        }

        public byte[] GetColor(int channels, out OkFrameInfo info) {
            int first = Native.okStream_GetColorFrame(Handle, channels, null, 0, out info);
            if (first != (int)OkResult.BufferTooSmall) { Native.Check(first); return new byte[0]; }
            byte[] pixels = new byte[info.width * info.height * channels];
            Native.Check(Native.okStream_GetColorFrame(Handle, channels, pixels, pixels.Length, out info));
            return pixels;
        }

        public byte[] TakePhoto(OkImageFormat format = OkImageFormat.Png) {
            OkFrameInfo info;
            int size;
            int first = Native.okStream_GetPhoto(Handle, (int)format, null, 0, out size, out info);
            if (first != (int)OkResult.BufferTooSmall) { Native.Check(first); return new byte[0]; }
            byte[] bytes = new byte[size];
            Native.Check(Native.okStream_GetPhoto(Handle, (int)format, bytes, bytes.Length, out size, out info));
            return bytes;
        }

        public void SavePhoto(string path, OkImageFormat format = OkImageFormat.Png) {
            File.WriteAllBytes(path, TakePhoto(format));
        }
    }

    public sealed class KinectStream : FrameStream {
        readonly KinectDevice device;
        readonly KinectDeviceList list;

        internal KinectStream(IntPtr stream, KinectDevice device, KinectDeviceList list) {
            handle = stream;
            this.device = device;
            this.list = list;
        }

        public KinectDevice Device { get { return device; } }
        public KinectDeviceList DeviceList { get { return list; } }
    }

    public sealed class ExternalStream : FrameStream {
        public ExternalStream() {
            IntPtr stream;
            Native.Check(Native.okStream_CreateExternal(out stream));
            handle = stream;
        }

        public void PushDepthFrame(ushort[] depthMm, int width, int height, byte[] rgb = null, int sensorHint = 2) {
            Native.Check(Native.okStream_PushDepthFrame(Handle, depthMm, width, height, IntPtr.Zero, rgb, sensorHint));
        }

        public void PushDepthFrame(ushort[] depthMm, int width, int height, OkIntrinsics intrinsics, byte[] rgb = null, int sensorHint = 2) {
            Native.Check(Native.okStream_PushDepthFrame(Handle, depthMm, width, height, ref intrinsics, rgb, sensorHint));
        }
    }

    public sealed class HumanoidTracker : NativeObject {
        readonly FrameStream stream;
        GCHandle selfHandle;
        Native.OkPersonCallback personThunk;
        SkeletonFilter filter;

        public event Action<int, bool> PersonChanged;

        public HumanoidTracker(FrameStream stream) {
            this.stream = stream;
            OkTrackerConfig config = new OkTrackerConfig();
            Native.okTracker_GetDefaultConfig(ref config);
            Create(stream, config);
        }

        public HumanoidTracker(FrameStream stream, OkTrackerConfig config) {
            this.stream = stream;
            Create(stream, config);
        }

        public static OkTrackerConfig DefaultConfig() {
            OkTrackerConfig config = new OkTrackerConfig();
            Native.okTracker_GetDefaultConfig(ref config);
            return config;
        }

        private void Create(FrameStream stream, OkTrackerConfig config) {
            IntPtr tracker;
            Native.Check(Native.okTracker_Create(stream.StreamHandle, ref config, out tracker));
            handle = tracker;
            selfHandle = GCHandle.Alloc(this);
            personThunk = PersonThunk;
            Native.okTracker_SetPersonCallback(handle, personThunk, GCHandle.ToIntPtr(selfHandle));
        }

        private static void PersonThunk(int personId, int detected, IntPtr user) {
            try {
                HumanoidTracker self = GCHandle.FromIntPtr(user).Target as HumanoidTracker;
                if (self != null && self.PersonChanged != null) self.PersonChanged(personId, detected != 0);
            } catch (Exception) {}
        }

        protected override void DestroyHandle(IntPtr toDestroy) {
            Native.okTracker_SetPersonCallback(toDestroy, null, IntPtr.Zero);
            Native.okTracker_Destroy(toDestroy);
            if (selfHandle.IsAllocated) selfHandle.Free();
        }

        public FrameStream Stream { get { return stream; } }

        public void Start() {
            Native.Check(Native.okTracker_Start(Handle));
        }

        public void Stop() {
            Native.Check(Native.okTracker_Stop(Handle));
        }

        public bool IsRunning { get { return Native.okTracker_IsRunning(Handle) != 0; } }
        public bool EstimateSkeletons { set { Native.Check(Native.okTracker_SetEstimateSkeletons(Handle, value ? 1 : 0)); } }
        public bool HandStates { set { Native.Check(Native.okTracker_SetHandStates(Handle, value ? 1 : 0)); } }

        public TrackingMode TrackingMode {
            get { return (TrackingMode)Native.okTracker_GetTrackingMode(Handle); }
            set { Native.Check(Native.okTracker_SetTrackingMode(Handle, (int)value)); }
        }

        public FollowMotion FollowMotion { set { Native.Check(Native.okTracker_SetFollowMotion(Handle, (int)value)); } }

        public void SetDetectionRange(float minMeters, float maxMeters) {
            Native.Check(Native.okTracker_SetDetectionRange(Handle, minMeters, maxMeters));
        }

        public int FrameRate {
            get { return Native.okTracker_GetFrameRate(Handle); }
            set { Native.Check(Native.okTracker_SetFrameRate(Handle, value)); }
        }

        public int MaxSkeletons {
            get { return Native.okTracker_GetMaxSkeletons(Handle); }
            set { Native.Check(Native.okTracker_SetMaxSkeletons(Handle, value)); }
        }

        public bool LightIndicator {
            get { return Native.okTracker_GetLightIndicator(Handle) != 0; }
            set { Native.Check(Native.okTracker_SetLightIndicator(Handle, value ? 1 : 0)); }
        }

        public void GetLight(out LightState state, out float level) {
            OkLight light = new OkLight();
            light.structSize = (uint)Marshal.SizeOf(typeof(OkLight));
            Native.Check(Native.okTracker_GetLight(Handle, ref light));
            state = (LightState)light.state;
            level = light.level;
        }

        public LightState Light {
            get { LightState state; float level; GetLight(out state, out level); return state; }
        }

        public SkeletonFilter SkeletonFilter {
            get { return filter; }
            set {
                Native.Check(Native.okTracker_SetSkeletonFilter(Handle, value == null ? IntPtr.Zero : value.FilterHandle));
                filter = value;
            }
        }

        public ulong FrameCount { get { return Native.okTracker_GetFrameCount(Handle); } }

        public bool WaitForFrame(ulong afterCount, int timeoutMs = 100) {
            return Native.okTracker_WaitForFrame(Handle, afterCount, timeoutMs) != 0;
        }

        public TrackerFrame AcquireFrame() {
            IntPtr frame;
            Native.Check(Native.okTracker_AcquireFrame(Handle, out frame));
            return new TrackerFrame(frame, this);
        }

        public bool TryAcquireFrame(out TrackerFrame frame) {
            IntPtr raw;
            if (Native.okTracker_AcquireFrame(Handle, out raw) != (int)OkResult.Success) {
                frame = null;
                return false;
            }
            frame = new TrackerFrame(raw, this);
            return true;
        }
    }

    public sealed class TrackerFrame : NativeObject {
        readonly HumanoidTracker tracker;
        BodySegmentation segmentation;
        OkPerson[] personBuffer = new OkPerson[8];
        OkSkeleton[] skeletonBuffer = new OkSkeleton[8];

        private const long NativeBytesPerFrame = 2L * 1024 * 1024;

        internal TrackerFrame(IntPtr handle, HumanoidTracker tracker) {
            this.handle = handle;
            this.tracker = tracker;
            GC.AddMemoryPressure(NativeBytesPerFrame);
        }

        protected override void DestroyHandle(IntPtr toDestroy) {
            Native.okFrame_Release(toDestroy);
            GC.RemoveMemoryPressure(NativeBytesPerFrame);
        }

        public HumanoidTracker Tracker { get { return tracker; } }

        public ulong Number { get { return Native.okFrame_GetNumber(Handle); } }

        public OkIntrinsics GetIntrinsics() {
            OkIntrinsics intrinsics;
            Native.Check(Native.okFrame_GetIntrinsics(Handle, out intrinsics));
            return intrinsics;
        }

        public OkPerson[] GetPeople() {
            int count = Native.Check(Native.okFrame_GetPeople(Handle, personBuffer, personBuffer.Length));
            if (count > personBuffer.Length) {
                personBuffer = new OkPerson[count];
                count = Native.Check(Native.okFrame_GetPeople(Handle, personBuffer, personBuffer.Length));
            }
            OkPerson[] result = new OkPerson[Math.Min(count, personBuffer.Length)];
            Array.Copy(personBuffer, result, result.Length);
            return result;
        }

        public DistanceStatus GetDistanceStatus(int personId) {
            int count = Native.Check(Native.okFrame_GetPeople(Handle, personBuffer, personBuffer.Length));
            if (count > personBuffer.Length) {
                personBuffer = new OkPerson[count];
                count = Native.Check(Native.okFrame_GetPeople(Handle, personBuffer, personBuffer.Length));
            }

            for (int i = 0; i < Math.Min(count, personBuffer.Length); i++) {
                if (personBuffer[i].id == personId) {
                    return personBuffer[i].DistanceStatus;
                }
            }

            return DistanceStatus.Good;
        }

        public OkSkeleton[] GetSkeletons() {
            int count = Native.Check(Native.okFrame_GetSkeletons(Handle, skeletonBuffer, skeletonBuffer.Length));
            if (count > skeletonBuffer.Length) {
                skeletonBuffer = new OkSkeleton[count];
                count = Native.Check(Native.okFrame_GetSkeletons(Handle, skeletonBuffer, skeletonBuffer.Length));
            }
            OkSkeleton[] result = new OkSkeleton[Math.Min(count, skeletonBuffer.Length)];
            Array.Copy(skeletonBuffer, result, result.Length);
            return result;
        }

        public bool TryGetSkeleton(int personId, out OkSkeleton skeleton) {
            return Native.okFrame_GetSkeleton(Handle, personId, out skeleton) == (int)OkResult.Success;
        }

        public bool TryGetJoint(int personId, OkJointType joint, out OkJoint result) {
            return Native.okFrame_GetJoint(Handle, personId, (int)joint, out result) == (int)OkResult.Success;
        }

        public bool TryGetHand(int personId, OkSide side, out OkHand hand) {
            return Native.okFrame_GetHand(Handle, personId, (int)side, out hand) == (int)OkResult.Success;
        }

        public int ClosestPersonId { get { return Native.okFrame_GetClosestPerson(Handle); } }

        public BodySegmentation Segmentation {
            get {
                if (segmentation == null) segmentation = new BodySegmentation(Native.okFrame_GetSegmentation(Handle), this);
                return segmentation;
            }
        }
    }

    public sealed class BodySegmentation {
        readonly IntPtr handle;
        readonly TrackerFrame frame;

        internal BodySegmentation(IntPtr handle, TrackerFrame frame) {
            this.handle = handle;
            this.frame = frame;
        }

        IntPtr Handle {
            get {
                if (frame.IsDisposed) throw new ObjectDisposedException("TrackerFrame");
                return handle;
            }
        }

        public int Width { get { int w, h; Native.Check(Native.okSegmentation_GetSize(Handle, out w, out h)); return w; } }
        public int Height { get { int w, h; Native.Check(Native.okSegmentation_GetSize(Handle, out w, out h)); return h; } }
        public bool HasColor { get { return Native.okSegmentation_HasColor(Handle) != 0; } }

        public int CountPixels(int personId) {
            return Native.okSegmentation_CountPixels(Handle, personId);
        }

        public byte[] GetBodyIndex(out OkFrameInfo info) {
            int first = Native.okSegmentation_GetBodyIndex(Handle, null, 0, out info);
            if (first != (int)OkResult.BufferTooSmall) { Native.Check(first); return new byte[0]; }
            byte[] pixels = new byte[info.width * info.height];
            Native.Check(Native.okSegmentation_GetBodyIndex(Handle, pixels, pixels.Length, out info));
            return pixels;
        }

        public ushort[] GetDepth(PersonSelection selection, bool crop, out OkFrameInfo info) {
            int flags = crop ? 1 : 0;
            int first = Native.okSegmentation_GetDepth(Handle, selection.ids, selection.Count, flags, null, 0, out info);
            if (first != (int)OkResult.BufferTooSmall) { Native.Check(first); return new ushort[0]; }
            ushort[] pixels = new ushort[info.width * info.height];
            Native.Check(Native.okSegmentation_GetDepth(Handle, selection.ids, selection.Count, flags, pixels, pixels.Length, out info));
            return pixels;
        }

        public bool GetDepth(PersonSelection selection, bool crop, ref ushort[] buffer, out OkFrameInfo info) {
            int flags = crop ? 1 : 0;
            int result = Native.okSegmentation_GetDepth(Handle, selection.ids, selection.Count, flags, buffer, buffer == null ? 0 : buffer.Length, out info);

            if (result == (int)OkResult.BufferTooSmall || (result == (int)OkResult.Success && buffer != null && buffer.Length != info.width * info.height && info.width > 0)) {
                buffer = new ushort[info.width * info.height];
                result = Native.okSegmentation_GetDepth(Handle, selection.ids, selection.Count, flags, buffer, buffer.Length, out info);
            }

            Native.Check(result);
            return info.width > 0 && info.height > 0 && buffer != null && buffer.Length == info.width * info.height;
        }

        public byte[] GetColor(PersonSelection selection, bool crop, int channels, out OkFrameInfo info) {
            int flags = crop ? 1 : 0;
            int first = Native.okSegmentation_GetColor(Handle, selection.ids, selection.Count, flags, channels, null, 0, out info);
            if (first != (int)OkResult.BufferTooSmall) { Native.Check(first); return new byte[0]; }
            byte[] pixels = new byte[info.width * info.height * channels];
            Native.Check(Native.okSegmentation_GetColor(Handle, selection.ids, selection.Count, flags, channels, pixels, pixels.Length, out info));
            return pixels;
        }

        public byte[] GetPhoto(OkImageFormat format, PersonSelection selection, bool crop, out OkFrameInfo info) {
            int flags = crop ? 1 : 0;
            int size;
            int first = Native.okSegmentation_GetPhoto(Handle, (int)format, selection.ids, selection.Count, flags, null, 0, out size, out info);
            if (first != (int)OkResult.BufferTooSmall) { Native.Check(first); return new byte[0]; }
            byte[] bytes = new byte[size];
            Native.Check(Native.okSegmentation_GetPhoto(Handle, (int)format, selection.ids, selection.Count, flags, bytes, bytes.Length, out size, out info));
            return bytes;
        }

        public void SavePhoto(string path, PersonSelection selection, bool crop = false, OkImageFormat format = OkImageFormat.Png) {
            OkFrameInfo info;
            File.WriteAllBytes(path, GetPhoto(format, selection, crop, out info));
        }
    }

    public sealed class SkeletonFilter : NativeObject {
        public SkeletonFilter() {
            IntPtr filter;
            Native.Check(Native.okSkeletonFilter_Create(out filter));
            handle = filter;
        }

        protected override void DestroyHandle(IntPtr toDestroy) {
            Native.okSkeletonFilter_Destroy(toDestroy);
        }

        internal IntPtr FilterHandle { get { return Handle; } }

        public void SetAnchor(int personId, OkAnchor flags, OkVec3? position = null) {
            if (position.HasValue) {
                OkVec3 p = position.Value;
                Native.Check(Native.okSkeletonFilter_SetAnchor(Handle, personId, (int)flags, ref p));
            } else {
                Native.Check(Native.okSkeletonFilter_SetAnchor(Handle, personId, (int)flags, IntPtr.Zero));
            }
        }

        public void ClearAnchor(int personId = -1) {
            SetAnchor(personId, OkAnchor.None);
        }

        public void Freeze(int personId, OkPart parts, OkFreezeFlags flags = OkFreezeFlags.None) {
            Native.Check(Native.okSkeletonFilter_Freeze(Handle, personId, (uint)parts, (int)flags));
        }

        public void Unfreeze(int personId, OkPart parts) {
            Native.Check(Native.okSkeletonFilter_Unfreeze(Handle, personId, (uint)parts));
        }

        public void FreezeJoint(int personId, OkJointType joint, bool frozen, OkFreezeFlags flags = OkFreezeFlags.None) {
            Native.Check(Native.okSkeletonFilter_FreezeJoint(Handle, personId, (int)joint, frozen ? 1 : 0, (int)flags));
        }

        public OkPart GetFrozenParts(int personId) {
            return (OkPart)Native.okSkeletonFilter_GetFrozenParts(Handle, personId);
        }

        public uint GetFrozenJoints(int personId) {
            return Native.okSkeletonFilter_GetFrozenJoints(Handle, personId);
        }

        public void Clear() {
            Native.Check(Native.okSkeletonFilter_Clear(Handle));
        }

        public void Apply(ref OkSkeleton skeleton, ulong frameNumber) {
            Native.Check(Native.okSkeletonFilter_Apply(Handle, ref skeleton, frameNumber));
        }
    }
}