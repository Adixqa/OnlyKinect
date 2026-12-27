# OnlyKinect

Cross platform person detection and skelatal tracking for the **Kinect V1** (Xbox 360 / Kinect for Windows) and **Kinect V2** (Xbox One).

- up to 6 people, 23 joints in 3D space, confidence and tracking state per joint
- **hand state** per hand: open / closed / unknown

## What is new in 2.2.7

- **Tracking improvements** Better body part segmentation and proper handling when a head is out of view.

- **Distance status.** Every person has a `DistanceStatus` of `Good`, `TooClose` or `TooFar`: `Humanoid::GetDistanceStatus()` in C++,
  `OkPerson.distanceStatus` in C, `OkPerson.DistanceStatus` and `TrackerFrame.GetDistanceStatus(personId)` in C#. A person is too close
  when nearer than the good range of the sensor (V1 1.0 m to 3.8 m, V2 0.7 m to 4.2 m, set in `HumanoidDetector::v1` and `v2`) or when the head
  is out of view, and too far beyond that range. The answer changes only after a 12 cm margin so it does not flicker.

- **Tracking modes.** `TrackingMode.Performance` (default) lowers the skeleton effort when frames run slow, `TrackingMode.Quality` never does.

- **Preview app.** D cycles the depth view: full depth, people only, no depth (skeletons only).

## Pipeline

The interface follows the classes behind it. Each thing has its own object and its own functions:

| object (C) | class (C#) | C++ class behind it | what lives there |
| --- | --- | --- | --- |
| `OkDeviceList` | `KinectDeviceList` | `KinectHandler` | get connected kinects |
| `OkDevice` | `KinectDevice` | `KinectDevice` | **near mode**, motor, V2 depth pipeline, serial |
| `OkStream` | `KinectStream`, `ExternalStream` | `FrameStream` (`KinectStream`, `ExternalStream`) | raw depth / color, **photos**, camera model |
| `OkTracker` | `HumanoidTracker` | `HumanoidTracker` | people, skeletons, hand states, frame rate, motor following |
| `OkFrame` | `TrackerFrame` | `HumanoidTracker::FrameResult` | everything made of ONE frame, kept together |
| `OkSegmentation` | `BodySegmentation` | `BodyCutout` | which pixel is whom, **cutouts** and photos of people |
| `OkSkeletonFilter` | `SkeletonFilter` | `SkeletonPost` | anchor and freeze |

Functions are named `okObject_Method` (`okDevice_SetNearMode`, `okStream_GetPhoto`, `okSegmentation_GetDepth`, ...). Every
object you create has a `Destroy` / `Release`; a tracker keeps its stream alive and a stream keeps the device list alive, so the
order in which you destroy things does not matter.

## Build

Per platform (Linux, Windows, macOS), with and without CUDA (macOS: Metal), check **`BUILDING.md`**.
Quickest way: run `install_linux.sh`, `install_windows.bat` or `install_macos.sh`. It pulls every library that is needed and leaves ready binaries in `dist/`.

## Usage (C)

```c
#include "OnlyKinect.h"

OkDeviceList* devices;  okDeviceList_Create(&devices);
okDeviceList_Detect(devices);
OkDevice* device = okDeviceList_GetDevice(devices, 0);

okDevice_SetNearMode(device, 1);                      //optional

OkStream* stream;       okStream_CreateForDevice(device, &stream);
OkTracker* tracker;     okTracker_Create(stream, NULL, &tracker);
okTracker_Start(tracker);

uint64_t last = 0;
while (running) {
    if (!okTracker_WaitForFrame(tracker, last, 100)) continue;
    OkFrame* frame;
    if (okTracker_AcquireFrame(tracker, &frame) != OK_SUCCESS) continue;
    last = okFrame_GetNumber(frame);

    OkSkeleton skeletons[6];
    int n = okFrame_GetSkeletons(frame, skeletons, 6);
    //... skeletons[i].joints[OK_JOINT_HEAD].x / .y / .z in meters, skeletons[i].leftHand.state ...
    okFrame_Release(frame);
}
okTracker_Destroy(tracker);  okStream_Destroy(stream);  okDeviceList_Destroy(devices);
```

## Usage (C#)

Copy `bindings/csharp/OnlyKinect.cs` into your project and put the native library next to your program.

```csharp
using (var devices = new KinectDeviceList()) {
    devices.Detect();
    using (KinectStream stream = devices[0].CreateStream())
    using (var tracker = new HumanoidTracker(stream)) {
        tracker.Start();
        ulong last = 0;
        while (tracker.WaitForFrame(last, 100)) {
            using (TrackerFrame frame = tracker.AcquireFrame()) {
                last = frame.Number;
                foreach (OkSkeleton skeleton in frame.GetSkeletons())
                    Console.WriteLine(skeleton.personId + ": " + skeleton.leftHand.State);
            }
        }
    }
}
```

## Classes

**KinectDevice** - `NearMode` (Kinect V1, default off; only the Kinect for Windows has it, an Xbox 360 Kinect refuses it and the
call returns "not supported"; the device remembers the setting and applies it when a stream opens it), `Tilt` (V1 motor),
`DepthPipeline` / `ActiveDepthPipeline` (V2), serial, connection state.

**Stream** (`KinectStream`, or `ExternalStream` for frames you push) - the pictures of the running stream: `GetDepth` (raw, mm),
`GetColor` (RGB / RGBA, lined up with the depth), `TakePhoto` (PNG, BMP or raw bytes), `GetIntrinsics`, `FrameCount`,
`WaitForFrame`. The color picture has the depth resolution (640x480 on a V1, 512x424 on a V2), not the V2's 1920x1080. PNG is
stored without compression (no dependency): about 0.9 MB at 640x480.

**Tracker** - `Start` / `Stop`, `EstimateSkeletons`, `HandStates`, `SetDetectionRange`, `SkeletonFilter`, person events, and:
- `FrameRate`: (default **30**, 0 = every frame). The sensors deliver 30 at max; frames that come too early are dropped before any work is done, which also saves CPU.
- `TrackingMode`: `Performance` (default) lowers the skeleton effort while frames run slow and raises it again when they recover.
  `Quality` always keeps the full effort, even when frames drop.
- `FollowMotion` (Kinect V1 motor): `FloorFirst` (default) keeps the floor and the feet in view and cuts off a head that does
  not fit; `HeadFirst` keeps the head in view first, tilts up, and can lose the floor

**Frame** (`TrackerFrame`) - the people, skeletons, intrinsics and segmentation of ONE processed frame, so they always belong
together. Skeletons come with the tracker's skeleton filter applied. Every frame holds about 2 MB of native memory until it is
released: wrap `AcquireFrame()` in `using` (or call `Dispose()`) every time, or memory grows by gigabytes within minutes.

**Segmentation** (`BodySegmentation`) - `GetBodyIndex` (person id per pixel, 255 = nobody), `CountPixels`, and cutouts of depth,
color and photos. Which people a cutout keeps: `PersonSelection.Whole` (no cutout), `PersonSelection.Everybody` (every tracked
person, background cleared) or `PersonSelection.Of(1, 2)`. In C: `idCount < 0`, `0` or `> 0`. `crop` cuts the picture to the
people (the info says where it starts in the full picture). A PNG of selected people is RGBA with a transparent background.

**SkeletonFilter** - the order is **track -> anchor -> freeze**.
- *Anchor*: the spine base is held at one place (only the axes you choose) and every other joint keeps its offset, so arms, legs and
  bending are still seen. `OkAnchor.Horizontal` is x and z (leave y free to keep jumping and crouching); `Yaw` also turns the body
  to face the sensor. No position = "where the person is when it takes effect". Person -1 = everybody, also people who appear later.
- *Freeze*: freezes parts (head, torso, each arm, each hand incl. its open/closed state, each leg, each foot) or single joints
  completely, after everything else is done: they keep the pose they had when frozen, the rest keeps moving. `FollowTorso` lets
  the frozen pose move and turn with the torso.
- A joint's pixel position always describes where the real joint is in the depth image, anchored or frozen.
- A filter can be attached to a tracker, or applied to any skeleton (`Apply`).

**Joint motion** - every `OkJoint` carries `velocity` (m/s), `acceleration` (m/s^2) and `speed` (m/s), in the same axes as `x, y, z`
(C#: `Velocity`, `Acceleration`, `Speed`; C++ `Humanoid::Joint` has the same three). They are 0 for a joint that is not tracked, so check `state`.
The skeleton filter keeps them consistent with the positions: with an anchor a joint's motion is relative to the spine base (plus what the
base still does on the axes that are not anchored), a frozen joint has 0 (or the spine base's motion with `FollowTorso`). `OkSkeleton.velocity`
and `speedMetersPerSecond` describe the whole body. Thumbs are not estimated, so their motion is always 0.

**Hand state** - Open / Closed / Unknown with a confidence for the first two (0 for Unknown). It comes from the depth picture
around the hand, with the color picture as a helper (skin color learned from the face, sleeves recognised). A hand that cannot
be judged (too far, merged with the body, cut off) is reported as Unknown.

## Skeleton limit, light level, LED

**Skeleton limit.** `okTracker_SetMaxSkeletons(tracker, n)` (C#: `tracker.MaxSkeletons`, C++: `SetMaxSkeletons`, or `maxSkeletons` in `OkTrackerConfig`).
Default 6, 0 = no limit. Anybody over the limit is still detected and listed as a person, but gets no body segmentation and no skeleton, so it
costs no processing time. The oldest tracks keep their slot, so skeletons do not swap places when somebody walks in.

**Light level** (Kinect V1 and V2). `okTracker_GetLight(tracker, &light)` (C#: `tracker.Light`, `tracker.GetLight(out state, out level)`,
C++: `GetLightExposure()`). It is measured from the colour image, so it needs colour on; with colour off the state is `OK_LIGHT_UNKNOWN`.
`state` is `OK_LIGHT_TOO_DARK`, `OK_LIGHT_GOOD` or `OK_LIGHT_TOO_BRIGHT`, `level` is the smoothed mean brightness 0..1, `darkFraction` and
`brightFraction` tell how much of the picture is black / burnt out. The state has hysteresis, so it does not flicker at the limits.

`depthInvalidFraction` is the smoothed share of depth pixels without a reading. It is information only (a hand over the lens, a big empty space and bright
light all raise it) and does not change `state`.
**LED** (Kinect V1 only, the V2 has none). `lightIndicator` (default on; `okTracker_SetLightIndicator`, C# `tracker.LightIndicator`,
`OkTrackerConfig.lightIndicator`). The LED can only show green, red, amber (called yellow in libfreenect, it is what people call orange),
blinking green and an alternating red/yellow blink. Blinking is done by switching on and off in software. Only the first line that applies is shown:

| # | What | LED |
|---|------|-----|
| 1 | motor stuck | red |
| 2 | depth mostly invalid (sensor covered or blocked) | amber, slow blink |
| 3 | looking for the floor (the camera is tilting down) | amber, fast blink |
| 4 | floor not found | red / yellow alternating |
| 5 | skeleton quality lowered because the computer is too slow | red, slow blink |
| 6 | colour on and the light is too dark or too bright | amber |
| 7 | streaming / tracking and all right | green |
| 8 | connected, nothing is using the sensor | green, blinking |

Conditions have to hold for 1 to 3 seconds before they show, so the LED does not flicker. The logic is in `LedIndicator.h` (no hardware needed to test it).


# Legacy OnlyKinect

OnlyKinect has been force updated, therefore version 2.0.0 is no longer available. However this should not affect compatibility as no API calls were changed (only added).
