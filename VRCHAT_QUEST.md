# VRChat on Quest 3 via OSC Trackers

OnlyKinect can drive VRChat's full-body IK on a **standalone Quest 3** without PCVR, Link, SteamVR or an intermediate tracker server. A PC reads the Kinect, tracks one person, and runs `onlykinect_osc`. That program sends VRChat's OSC Trackers messages over the local network to the Quest.

```text
Kinect V1 / V2 ── USB ──► PC: OnlyKinect + onlykinect_osc ── Wi-Fi/LAN UDP 9000 ──► Quest 3: VRChat
```

The PC does not run VRChat and does not need to be VR-capable. VRChat on the Quest must be a version that supports standalone OSC Trackers and must have OSC enabled. VRChat's own documentation is the authority for the messages and in-game menus:

- [OSC Overview](https://docs.vrchat.com/docs/osc-overview)
- [OSC Trackers](https://docs.vrchat.com/docs/osc-trackers)
- [SlimeVR's standalone Quest OSC setup](https://docs.slimevr.dev/server/osc-information.html), which is a useful cross-check for the Quest-side steps.

> **Verification status:** the OSC encoder, tracker mapping and UDP loopback sender are covered by `osc_tests` (377 checks). During development on macOS with a Kinect V2 on Apple M5 and a Quest 3, a hardware build also tracked a real skeleton and sent 17 messages per frame at about 30 fps. Clean sessions reported over 148,000 UDP datagrams sent with zero send errors; USB link stability depends on the cable, adapter and power supply. Automated tests do not validate VRChat's in-game IK or calibration result, so treat the first avatar calibration as a live check.

## 1. Build

### macOS

The shortcut is `./install_macos.sh`. It builds Kinect V2's `libfreenect2` from source into `.deps/`; it no longer calls `brew install libfreenect2`, because that formula is not in Homebrew core.

If you already built the dependency as described in `BUILDING.md`, only the OSC command is needed:

```bash
cmake --build build --target onlykinect_osc -j
./build/onlykinect_osc --help
```

The V2 backend is built from a libfreenect2 checkout as described in `BUILDING.md`. The maintained Metal forks for Apple Silicon (including the `libfreenect2` fork behind FreenectTD) are noted there; OnlyKinect does not yet select a Metal depth pipeline itself.

### Linux and Windows

The installers build `onlykinect_osc` alongside the library when a Kinect backend is available. See `BUILDING.md` and `WINDOWS_SETUP.md`.

## 2. Prepare the Quest 3 and VRChat

1. Connect the Quest 3 to the **same Wi-Fi/local network as the PC**. The Internet connection is not used for trackers. Guest Wi-Fi or client isolation can block device-to-device UDP.
2. On the Quest, find the headset's Wi-Fi IP address under **Settings > Wi-Fi > (your connected network)**. It looks like `192.168.1.111`; do not use the Gateway address.
3. Launch VRChat on the Quest and open the round **Action Menu**. Go to **Options > OSC** and enable **Enabled**.
4. Open the square **Quick Menu**, then **Settings** (gear) **> Tracking & IK**. Enable full-body tracking (`Allow Full Body Tracking FBT`, wording can vary by VRChat release).
5. A **Calibrate FBT** button should become available in the Quick Menu. You can leave calibration until after the sender is running.

No ADB command, port forwarding or `adb reverse` is needed for this path. The PC sends UDP to `<quest-ip>:9000`.

## 3. Run the sender on the PC

Stand about 1.5–3 m in front of the Kinect, facing it, with your **whole body including feet and head** inside its view. The sender runs in **single-person mode by default**: it asks OnlyKinect to segment and estimate at most one body, picks the nearest valid skeleton if more than one is returned, and keeps that person until they are lost for several frames. This avoids wasting effort on, or being distracted by, background shapes that look like extra people. Only one person can drive your VRChat avatar in any case. Use `--max-people <1..6>` only if you need the estimator to track more candidates, for example when pinning a particular `--person` ID in a crowded room.

```bash
./build/onlykinect_osc --target 192.168.1.111
```

Replace the address with the Quest's IP. A normal first run looks like:

```text
OnlyKinect 2.1.4 OSC Trackers -> 192.168.1.111:9000
roles: hip,left_foot,right_foot,left_knee,right_knee,chest,left_elbow,right_elbow,head  yaw: 180 deg  scale: 1  rate: 30 Hz  max people: 1
sensor: Kinect V2  serial: ...
Tracking started. Press Ctrl+C to stop.
[tracker] selected person #1 (nearest to the Kinect)
[tracker] first tracked skeleton: person #1
```

Status is printed every two seconds to stderr with the frame count, OSC messages emitted, UDP datagrams sent and send errors. Press **Ctrl+C** to stop. When tracking is lost, the sender stops emitting that frame's messages.

To verify skeleton capture without sending anything over the network:

```bash
./build/onlykinect_osc --print --once
```

This prints the actual OSC addresses and three floats per message for the first tracked skeleton. If it prints nothing, fix Kinect visibility or `--min-confidence` before investigating VRChat.

### Recommended first run: fewer trackers

VRChat specifically warns that sending all eight trackers is not always better: its IK compensates better when approximate trackers are omitted. Kinect joints are estimated from depth, and the rotations are derived from joint geometry, not measured by IMUs. Start with **hip and feet**, then add chest and other points only if they improve your result:

```bash
./build/onlykinect_osc --target 192.168.1.111 --trackers hip,feet
./build/onlykinect_osc --target 192.168.1.111 --trackers hip,feet,chest
```

The default is all eight numeric trackers plus the head alignment reference.

## 4. Calibrate in VRChat

The typical standalone OSC/FBT flow on current VRChat builds is:

1. Start `onlykinect_osc` first and confirm it reports a tracked skeleton. VRChat normally shows a **Calibrate FBT** button once OSC tracker data is arriving.
2. Open the Quick Menu and press **Calibrate FBT**. You will be in a T-pose with tracker spheres visible.
3. Stand in a T-pose facing the Kinect, line yourself up with your avatar in a mirror, and **press both triggers together** to confirm.
4. If the trackers are offset or facing the wrong way, open **Settings > Tracking & IK** and use **Auto-Center OSC Trackers**. Pressing it again alternates the guessed front/back direction because feet alone cannot distinguish front from back.
5. **Avatar Measurement = Height Scale** and **Lock Behavior = Lock Head** are settings Amethyst's Kinect-to-Quest guide recommends for Kinect-style tracking. They are starting points, not requirements.
6. For debugging, set the tracker display model to **Tracker: System** in Tracking & IK so the virtual tracker models remain visible after calibration.

The exact menu labels and IK behavior belong to VRChat and may change. If there is no Calibrate FBT button, confirm OSC is enabled, full-body tracking is allowed, and packets are actually reaching the Quest.

## What is sent

All positions are float metres in a Unity-style sender space (`+Y` up, `+Z` forward). All rotations are float Euler degrees in VRChat's order (`Z`, then `X`, then `Y`). Each numeric tracker sends a position message and a rotation message. The head sends **position only**.

| OSC slot | Tracker | Position used | Rotation derived from |
| --- | --- | --- | --- |
| `1` | hip | `SpineBase` | spine direction up, hip line for roll/yaw |
| `2` | left foot | `FootLeft` | horizontal `AnkleLeft → FootLeft` direction; yaw only |
| `3` | right foot | `FootRight` | horizontal `AnkleRight → FootRight` direction; yaw only |
| `4` | left knee / upper leg | `KneeLeft` | thigh from knee toward hip; torso right vector supplies roll |
| `5` | right knee / upper leg | `KneeRight` | same, right side |
| `6` | chest | 65% from `SpineMid` toward `SpineShoulder` | upper-spine direction and shoulder line |
| `7` | left elbow / upper arm | `ElbowLeft` | elbow toward shoulder; forearm direction supplies twist when bent |
| `8` | right elbow / upper arm | `ElbowRight` | same, right side |
| `head` | alignment reference | `Head` | not sent |

Addresses are exactly:

```text
/tracking/trackers/{1..8}/position
/tracking/trackers/{1..8}/rotation
/tracking/trackers/head/position
```

The numeric slot assignment follows the widely used SlimeVR/ARKit-FBT mapping. Some older OSC plugins have used a different slot order; if you compare packet captures, use the table above and the official VRChat OSC Trackers documentation rather than assuming slots 6–8 are interchangeable.

Only the addresses above are emitted. This bridge does **not** send `/avatar/parameters/...`, `/input/...`, `/chatbox/...`, hand states, face data, finger data or audio. Driving an avatar parameter (for example, a tail or ear selected by hand state) would be a separate feature built on the same skeleton output.

## Options that matter in practice

| Option | Default | Use |
| --- | --- | --- |
| `--target <ip>` | required to send | Quest Wi-Fi IP. Omit only with `--print`. |
| `--port <n>` | `9000` | VRChat's OSC input port. |
| `--trackers <list>` | all | Pick roles or groups. Names: `hip`/`waist`, `left_foot`, `right_foot`, `left_knee`, `right_knee`, `chest`, `left_elbow`, `right_elbow`, `head`; groups: `all`, `lower`, `upper`, `feet`, `knees`, `elbows`, `arms`. |
| `--no-head` | off | Do not send the head alignment reference. Useful only for diagnosis; without it VRChat cannot align the OSC space using head position. |
| `--person <id\|nearest>` | `nearest` | Lock a Kinect person ID, or pick the nearest and hold them. |
| `--max-people <1..6>` | `1` | Maximum bodies segmented and estimated together. The default single-person mode ignores extra people entirely; raise it only when you need more candidates. |
| `--yaw <degrees>` | `180` | Constant rotation of the sensor frame around `+Y`. The default turns the camera frame around for a user facing the Kinect. It is not a per-frame body yaw. |
| `--scale <factor>` | `1.0` | Multiply positions around the sensor origin to fit avatar proportions. Rotations are unchanged. Try small changes such as `0.9` or `1.1`; very large values distort IK. |
| `--min-confidence <0..1>` | `0.05` | Suppress low-confidence joints. Raising it can drop occluded limbs instead of sending noise. |
| `--rate <hz>` | `30` | Skeleton rate; `0` means every camera frame, maximum `240`. |
| `--device <index>` | `0` | Choose one Kinect when several are plugged in. |
| `--print` | off | Print each OSC message. With no `--target`, nothing is sent. |
| `--once` | off | Exit after the first frame that produces messages. |
| `--quiet` | off | Suppress status and Kinect info output; errors still print. |

Why the default yaw is 180°: OnlyKinect's SDK coordinates already use `+X` camera-right, `+Y` up, `+Z` away from the camera. A person standing in front of the camera and facing it looks along `-Z` and their anatomical left is at `+X`. Turning the constant sender frame around `+Y` makes a forward-facing person look along `+Z` with their right along `+X`, as VRChat expects. If you deliberately mount the camera behind the user or use an unusual reference frame, adjust `--yaw`; if the avatar is mirrored in VRChat, use Auto-Center and check this setting.

## Troubleshooting

**`no Kinect found`**

Check USB power and cabling. Kinect V2 needs USB 3; try a USB 3 port/controller that provides enough power, preferably with external power. On Windows follow `WINDOWS_SETUP.md` for the libusbK/UsbDk driver. On Linux install the udev rules. On macOS `install_macos.sh` now reports a source build failure if `libfreenect2` cannot be built.

**`This OnlyKinect library was built without a Kinect backend`**

CMake did not find libfreenect/libfreenect2 when configuring. Point `LIBFREENECT2_ROOT` at the source-built install (for example `.deps/libfreenect2`) and rebuild.

**CLI starts but says it is waiting for a person**

The Kinect is open but no complete skeleton is available. Stand fully in frame facing it, improve lighting for the colour-assisted parts of tracking, and try `--print --once` to see whether any messages appear. `--min-confidence` can be lowered from its default, though very low confidence positions may be poor.

**`--print` shows OSC messages but VRChat does not react**

Confirm the sender is not running with `--print` only (give it `--target`), the Quest IP is current, both devices are on the same LAN, and OSC is enabled in VRChat. Some routers isolate wireless clients or separate 2.4 GHz and 5 GHz networks. Check that outbound UDP from the PC is allowed by its firewall. VRChat listens on UDP 9000; if its port was changed, pass `--port`.

**Calibrate FBT never appears**

Enable OSC first, then full-body tracking under Tracking & IK. Restart VRChat if it still does not react and make sure a current standalone build is installed. The official OSC docs are primarily PC-oriented; SlimeVR's standalone instructions confirm the Quest Actions menu path.

**Avatar is mirrored, rotated, stretched or unstable**

Use Auto-Center (pressing twice swaps front/back), recalibrate in a T-pose, and reduce the tracker set to `hip,feet` first. Check `--yaw` is 180 for a user facing the camera. Tune `--scale` only in small steps. Prefer calm, fully visible poses; a Kinect estimate is not an IMU.

**Some trackers are accurate, others jitter**

Kinect feet, knees and elbows are frequently occluded or merged with the torso. Their rotations here are geometric approximations. Send fewer tracker types and let VRChat's IK fill the rest. Hands, fingers, face and toes are not part of OSC Trackers.

**Another person or a background shape affects tracking**

The bridge controls only the local player's avatar. In single-person mode it estimates one body and keeps that person until lost. In a multi-person room, stand nearest to the Kinect or use `--max-people 6 --person <id>` to pin a Kinect tracking ID shown in the log.

## Privacy and security

OSC here is plain UDP on the local network with no authentication or encryption. Use a trusted LAN and do not expose port 9000 to the internet. Only skeleton-derived tracker poses are sent; images and depth frames stay on the PC. A multi-person household should know that by default the bridge estimates only one person at a time.
