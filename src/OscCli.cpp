// onlykinect_osc: headless OnlyKinect -> VRChat OSC Trackers bridge.
//
// Runs on the PC that has the Kinect attached and sends tracker messages over
// the local network to VRChat's OSC input (the Quest 3 running standalone
// VRChat listens on UDP 9000 by default).

#include "OnlyKinect.h"
#include "VrchatOsc.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

volatile std::sig_atomic_t gStopRequested = 0;
std::atomic<bool> gQuiet{false};

void OnSignal(int) { gStopRequested = 1; }

void OnKinectLog(int level, const char* message, void* user) {
    (void)user;
    if (!message) return;
    if (level == 0 && gQuiet.load()) return;
    std::cerr << "[kinect] " << message << '\n';
}

struct Options {
    std::string target;
    uint16_t port = 9000;
    int deviceIndex = 0;
    int person = -1; // -1: nearest, kept stable while present
    int maxPeople = 1; // VRChat OSC trackers only drive the local player
    std::string trackerText;
    int rate = 30;
    bool print = false;
    bool once = false;
    bool quiet = false;
    bool noHead = false;
    vrchat_osc::MapperOptions mapper;
};

void PrintUsage(std::ostream& out) {
    out <<
        "onlykinect_osc " << okLibrary_GetVersion() << " - send OnlyKinect skeleton data to VRChat as OSC Trackers\n"
        "\n"
        "Usage:\n"
        "  onlykinect_osc --target <quest-ip> [options]\n"
        "  onlykinect_osc --print [options]              (no network; print OSC messages)\n"
        "\n"
        "Network:\n"
        "  --target <ip|host>     IP address of the Quest 3 running VRChat. Required to send.\n"
        "  --port <n>             UDP port VRChat listens on (default 9000).\n"
        "\n"
        "Tracking:\n"
        "  --person <id|nearest>  Which tracked person to send (default nearest). Nearest is\n"
        "                         chosen once and then kept while that person remains visible.\n"
        "  --max-people <n>       How many skeletons the estimator may track at once, 1..6\n"
        "                         (default 1: single-person mode; extra people are ignored).\n"
        "  --trackers <list>      Comma-separated: hip, left_foot, right_foot, left_knee,\n"
        "                         right_knee, chest, left_elbow, right_elbow; groups: all,\n"
        "                         lower, upper, feet, knees, elbows. Default: all.\n"
        "  --no-head              Do not send /tracking/trackers/head/position.\n"
        "  --yaw <degrees>        Constant turn of the sender world around +Y (default 180,\n"
        "                         for a person standing in front of and facing the Kinect).\n"
        "  --scale <factor>       Scale tracker positions around the sensor (default 1.0).\n"
        "  --min-confidence <0..1>  Minimum joint confidence to emit a tracker (default 0.05).\n"
        "  --rate <hz>            Skeleton tracking rate, 0 = every frame, max 240 (default 30).\n"
        "  --device <index>       Which Kinect to use when several are attached (default 0).\n"
        "\n"
        "Output / testing:\n"
        "  --print                Print each emitted OSC address and its three floats.\n"
        "  --once                 Stop after the first frame that produces OSC messages.\n"
        "  --quiet                Do not print periodic status or Kinect info messages.\n"
        "  -h, --help             Show this help.\n"
        "  --version              Show the OnlyKinect version.\n"
        "\n"
        "VRChat setup on Quest 3:\n"
        "  1. Put the Quest and this PC on the same local network.\n"
        "  2. In VRChat on the Quest: Action Menu > Options > OSC > Enabled.\n"
        "  3. Enable Full-Body Tracking under Settings > Tracking & IK.\n"
        "  4. Run this program on the PC with --target and the Quest's Wi-Fi IP address.\n"
        "  5. In VRChat use Calibrate FBT, line up in a T-pose, then press both triggers.\n"
        "\n"
        "This sender writes only /tracking/trackers/... messages. It does not send avatar\n"
        "parameters or input commands. Positions are metres; rotations are Euler degrees.\n"
        "Head position is sent for VRChat's tracking-space alignment; head rotation is not.\n"
        "\n"
        "Example:\n"
        "  onlykinect_osc --target 192.168.1.111 --trackers hip,feet,chest\n";
}

bool ParseLong(const std::string& text, long minimum, long maximum, long& out) {
    if (text.empty()) return false;
    errno = 0;
    char* end = nullptr;
    const long value = std::strtol(text.c_str(), &end, 10);
    if (errno != 0 || end != text.c_str() + text.size() || value < minimum || value > maximum) return false;
    out = value;
    return true;
}

bool ParseFloat(const std::string& text, float& out) {
    if (text.empty()) return false;
    errno = 0;
    char* end = nullptr;
    const double value = std::strtod(text.c_str(), &end);
    if (errno != 0 || end != text.c_str() + text.size() || !std::isfinite(value)) return false;
    out = static_cast<float>(value);
    return std::isfinite(out);
}

bool ParseOptions(int argc, char** argv, Options& options, std::string& error) {
    auto needValue = [&](int& i, const std::string& name, std::string& value) {
        if (i + 1 >= argc) {
            error = name + " needs a value";
            return false;
        }
        value = argv[++i];
        return true;
    };
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        std::string value;
        if (arg == "-h" || arg == "--help") {
            PrintUsage(std::cout);
            std::exit(0);
        } else if (arg == "--version") {
            std::cout << "onlykinect_osc " << okLibrary_GetVersion() << '\n';
            std::exit(0);
        } else if (arg == "--target") {
            if (!needValue(i, arg, options.target)) return false;
            if (options.target.empty()) {
                error = "--target must not be empty";
                return false;
            }
        } else if (arg == "--port") {
            if (!needValue(i, arg, value)) return false;
            long port = 0;
            if (!ParseLong(value, 1, 65535, port)) {
                error = "--port must be an integer from 1 to 65535";
                return false;
            }
            options.port = static_cast<uint16_t>(port);
        } else if (arg == "--device") {
            if (!needValue(i, arg, value)) return false;
            long device = 0;
            if (!ParseLong(value, 0, 64, device)) {
                error = "--device must be a non-negative integer";
                return false;
            }
            options.deviceIndex = static_cast<int>(device);
        } else if (arg == "--person") {
            if (!needValue(i, arg, value)) return false;
            if (value == "nearest") {
                options.person = -1;
            } else {
                long person = 0;
                if (!ParseLong(value, 0, 63, person)) {
                    error = "--person must be 'nearest' or a person ID from 0 to 63";
                    return false;
                }
                options.person = static_cast<int>(person);
            }
        } else if (arg == "--max-people") {
            if (!needValue(i, arg, value)) return false;
            long maximum = 0;
            if (!ParseLong(value, 1, 6, maximum)) {
                error = "--max-people must be an integer from 1 to 6";
                return false;
            }
            options.maxPeople = static_cast<int>(maximum);
        } else if (arg == "--trackers") {
            if (!needValue(i, arg, options.trackerText)) return false;
            uint32_t mask = vrchat_osc::kAllTrackersMask;
            std::string roleError;
            if (!vrchat_osc::ParseRoles(options.trackerText, mask, roleError)) {
                error = roleError;
                return false;
            }
            options.mapper.rolesMask = mask;
        } else if (arg == "--no-head") {
            options.noHead = true;
        } else if (arg == "--yaw") {
            if (!needValue(i, arg, value)) return false;
            float yaw = 0.0f;
            if (!ParseFloat(value, yaw)) {
                error = "--yaw must be a finite number of degrees";
                return false;
            }
            options.mapper.yawDegrees = yaw;
        } else if (arg == "--scale") {
            if (!needValue(i, arg, value)) return false;
            float scale = 0.0f;
            if (!ParseFloat(value, scale) || !(scale > 0.0f) || scale > 20.0f) {
                error = "--scale must be a number greater than 0 and at most 20";
                return false;
            }
            options.mapper.scale = scale;
        } else if (arg == "--min-confidence") {
            if (!needValue(i, arg, value)) return false;
            float confidence = 0.0f;
            if (!ParseFloat(value, confidence) || confidence < 0.0f || confidence > 1.0f) {
                error = "--min-confidence must be between 0 and 1";
                return false;
            }
            options.mapper.minConfidence = confidence;
        } else if (arg == "--rate") {
            if (!needValue(i, arg, value)) return false;
            long rate = 0;
            if (!ParseLong(value, 0, 240, rate)) {
                error = "--rate must be an integer from 0 to 240 (0 = every frame)";
                return false;
            }
            options.rate = static_cast<int>(rate);
        } else if (arg == "--print") {
            options.print = true;
        } else if (arg == "--once") {
            options.once = true;
        } else if (arg == "--quiet") {
            options.quiet = true;
        } else {
            error = "unknown option '" + arg + "' (try --help)";
            return false;
        }
    }
    if (options.quiet) gQuiet = true;
    // --no-head applies regardless of whether --trackers came before or after it.
    if (options.noHead) options.mapper.rolesMask &= ~(1u << static_cast<unsigned>(vrchat_osc::TrackerRole::Head));
    if (options.target.empty() && !options.print) {
        error = "--target <quest-ip> is required (or use --print for a no-network test)";
        return false;
    }
    if (options.mapper.rolesMask == 0) {
        error = "no trackers selected; enable at least one role or leave the default 'all'";
        return false;
    }
    return true;
}

const OkSkeleton* FindSkeleton(const OkSkeleton* skeletons, int count, int id) {
    for (int i = 0; i < count; ++i) {
        if (skeletons[i].personId == id) return &skeletons[i];
    }
    return nullptr;
}

float DistanceFromSensor(const OkSkeleton& skeleton) {
    const OkJoint& spine = skeleton.joints[OK_JOINT_SPINE_BASE];
    if (std::isfinite(spine.x) && std::isfinite(spine.z)) return std::sqrt(spine.x * spine.x + spine.z * spine.z);
    return std::numeric_limits<float>::infinity();
}

const OkSkeleton* NearestSkeleton(const OkSkeleton* skeletons, int count) {
    const OkSkeleton* best = nullptr;
    float bestDistance = std::numeric_limits<float>::infinity();
    for (int i = 0; i < count; ++i) {
        const float distance = DistanceFromSensor(skeletons[i]);
        if (distance < bestDistance) {
            bestDistance = distance;
            best = &skeletons[i];
        }
    }
    if (!best && count > 0) best = &skeletons[0];
    return best;
}

void PrintMessage(uint64_t frameNumber, const vrchat_osc::OscMessage& message) {
    std::cout << "frame " << frameNumber << "  " << message.address << ' '
              << std::fixed << std::setprecision(4) << message.args[0] << ' ' << message.args[1] << ' ' << message.args[2] << '\n';
}

} // namespace

int main(int argc, char** argv) {
    Options options;
    std::string error;
    if (!ParseOptions(argc, argv, options, error)) {
        std::cerr << "error: " << error << "\nTry --help.\n";
        return 2;
    }

    std::signal(SIGINT, OnSignal);
    std::signal(SIGTERM, OnSignal);
    okLibrary_SetLogCallback(OnKinectLog, nullptr);

    const int capabilities = okLibrary_GetCapabilities();
    if (capabilities == 0) {
        std::cerr << "This OnlyKinect library was built without a Kinect backend (V1 or V2).\n"
                     "Rebuild with libfreenect (Kinect V1) or libfreenect2 (Kinect V2) available.\n";
        return 1;
    }
    if (!options.quiet) {
        std::cout << "OnlyKinect " << okLibrary_GetVersion() << " OSC Trackers -> "
                  << (options.target.empty() ? std::string("print only") : options.target + ":" + std::to_string(options.port)) << '\n';
        std::cout << "roles: " << vrchat_osc::DescribeRoles(options.mapper.rolesMask)
                  << "  yaw: " << options.mapper.yawDegrees << " deg  scale: " << options.mapper.scale
                  << "  rate: " << options.rate << " Hz  max people: " << options.maxPeople << '\n';
    }

    vrchat_osc::UdpSender sender;
    if (!options.target.empty()) {
        if (!sender.Open(options.target, options.port, error)) {
            std::cerr << "error: " << error << '\n';
            return 1;
        }
    }

    OkDeviceList* devices = nullptr;
    OkStream* stream = nullptr;
    OkTracker* tracker = nullptr;
    auto cleanup = [&]() {
        if (tracker) {
            okTracker_Stop(tracker);
            okTracker_Destroy(tracker);
            tracker = nullptr;
        }
        if (stream) {
            okStream_Destroy(stream);
            stream = nullptr;
        }
        if (devices) {
            okDeviceList_Destroy(devices);
            devices = nullptr;
        }
    };
    auto fail = [&](const std::string& message, int code) {
        std::cerr << "error: " << message << '\n';
        cleanup();
        return code;
    };

    if (okDeviceList_Create(&devices) != OK_SUCCESS) return fail("could not create the Kinect device list", 1);
    const int detected = okDeviceList_Detect(devices);
    if (detected <= 0) {
        const std::string detail = okLibrary_GetLastError();
        return fail(detected == 0 ? "no Kinect found (check USB power/port and the driver)" : std::string("Kinect detection failed: ") + detail, 1);
    }
    if (options.deviceIndex >= detected) {
        return fail("--device " + std::to_string(options.deviceIndex) + " requested but only " + std::to_string(detected) + " Kinect(s) found", 1);
    }
    OkDevice* device = okDeviceList_GetDevice(devices, options.deviceIndex);
    if (!device) return fail("could not access the selected Kinect", 1);

    OkDeviceInfo deviceInfo{};
    okDevice_GetInfo(device, &deviceInfo);
    if (!options.quiet) {
        std::cout << "sensor: " << (deviceInfo.sensor == OK_SENSOR_KINECT_V2 ? "Kinect V2" : "Kinect V1")
                  << "  serial: " << deviceInfo.serial << '\n';
    }
    if (okStream_CreateForDevice(device, &stream) != OK_SUCCESS) return fail(std::string("could not create stream: ") + okLibrary_GetLastError(), 1);

    OkTrackerConfig config;
    okTracker_GetDefaultConfig(&config);
    config.frameRate = options.rate;
    config.estimateSkeletons = 1;
    config.handStates = 0; // tracker output needs joints, not finger state
    // One person is all VRChat's local-player trackers can use, and limiting
    // segmentation stops background shapes being estimated as extra bodies.
    // --max-people raises the limit when pinning a different --person ID.
    config.maxSkeletons = options.maxPeople;
    if (okTracker_Create(stream, &config, &tracker) != OK_SUCCESS) return fail(std::string("could not create tracker: ") + okLibrary_GetLastError(), 1);
    if (okTracker_Start(tracker) != OK_SUCCESS) return fail(std::string("could not start tracking: ") + okLibrary_GetLastError(), 1);
    if (!options.quiet) std::cout << "Tracking started. Press Ctrl+C to stop.\n";

    int currentPerson = -1;
    int missingFrames = 0;
    constexpr int kReleaseAfterMissingFrames = 6;
    bool printedWaiting = false;
    bool announcedRunning = false;
    bool emittedAny = false;
    uint64_t lastFrame = 0;
    uint64_t selectedFrames = 0;
    uint64_t messagesEmitted = 0;
    uint64_t messagesSent = 0;
    uint64_t sendErrors = 0;
    std::chrono::steady_clock::time_point lastErrorLog{};
    std::chrono::steady_clock::time_point lastStatus = std::chrono::steady_clock::now();
    const std::chrono::steady_clock::time_point started = lastStatus;
    // Keep the capacity fixed: an early frame often has zero skeletons, and
    // resizing this buffer down to that count would make every later
    // okFrame_GetSkeletons call copy nothing into a zero-capacity buffer.
    std::vector<OkSkeleton> skeletons(64);

    while (!gStopRequested) {
        if (!okTracker_WaitForFrame(tracker, lastFrame, 100)) {
            if (!okTracker_IsRunning(tracker)) {
                if (!gStopRequested) std::cerr << "Kinect stream stopped unexpectedly.\n";
                break;
            }
            continue;
        }
        OkFrame* frame = nullptr;
        if (okTracker_AcquireFrame(tracker, &frame) != OK_SUCCESS || !frame) continue;
        lastFrame = okFrame_GetNumber(frame);
        int count = okFrame_GetSkeletons(frame, skeletons.data(), static_cast<int>(skeletons.size()));
        if (count < 0) count = 0;
        if (count > static_cast<int>(skeletons.size())) count = static_cast<int>(skeletons.size());

        const OkSkeleton* chosen = nullptr;
        if (options.person >= 0) {
            chosen = FindSkeleton(skeletons.data(), count, options.person);
        } else if (currentPerson >= 0) {
            chosen = FindSkeleton(skeletons.data(), count, currentPerson);
            if (chosen) {
                missingFrames = 0;
            } else {
                ++missingFrames;
                if (missingFrames >= kReleaseAfterMissingFrames) {
                    if (!options.quiet) std::cout << "[tracker] person #" << currentPerson << " lost; looking for the nearest person\n";
                    currentPerson = -1;
                    missingFrames = 0;
                }
            }
        }
        if (!chosen && options.person < 0 && currentPerson == -1) {
            chosen = NearestSkeleton(skeletons.data(), count);
            if (chosen) {
                currentPerson = chosen->personId;
                missingFrames = 0;
                if (!options.quiet) std::cout << "[tracker] selected person #" << currentPerson << " (nearest to the Kinect)\n";
            }
        }

        if (!chosen) {
            if (!printedWaiting && !options.quiet) {
                if (options.person >= 0) std::cout << "[tracker] waiting for person #" << options.person << " to be tracked with a skeleton...\n";
                else std::cout << "[tracker] waiting for a person to be tracked with a skeleton in front of the Kinect...\n";
                printedWaiting = true;
            }
            okFrame_Release(frame);
            if (options.once && !okTracker_IsRunning(tracker)) break;
            continue;
        }
        printedWaiting = false;
        if (!announcedRunning) {
            announcedRunning = true;
            if (!options.quiet) std::cout << "[tracker] first tracked skeleton: person #" << chosen->personId << '\n';
        }

        const std::vector<vrchat_osc::OscMessage> messages = vrchat_osc::BuildMessages(*chosen, options.mapper);
        if (!messages.empty()) {
            selectedFrames++;
            emittedAny = true;
            for (const vrchat_osc::OscMessage& message : messages) {
                if (options.print) PrintMessage(lastFrame, message);
                messagesEmitted++;
                if (sender.IsOpen()) {
                    const std::vector<uint8_t> packet = vrchat_osc::EncodeOscMessage(message);
                    std::string sendError;
                    if (packet.empty() || !sender.Send(packet.data(), packet.size(), sendError)) {
                        ++sendErrors;
                        const auto now = std::chrono::steady_clock::now();
                        if (now - lastErrorLog >= std::chrono::seconds(1)) {
                            lastErrorLog = now;
                            std::cerr << "warning: " << (sendError.empty() ? "could not encode OSC message" : sendError)
                                      << " (is VRChat running with OSC enabled on " << options.target << ":" << options.port << "?)\n";
                        }
                    } else {
                        ++messagesSent;
                    }
                }
            }
        }
        okFrame_Release(frame);

        if (options.once && emittedAny) break;
        const auto now = std::chrono::steady_clock::now();
        if (!options.quiet && now - lastStatus >= std::chrono::seconds(2)) {
            lastStatus = now;
            const double seconds = std::chrono::duration<double>(now - started).count();
            std::cerr << "[status] person=#" << (currentPerson >= 0 ? currentPerson : (options.person >= 0 ? options.person : -1))
                      << " frames=" << selectedFrames << " emitted=" << messagesEmitted
                      << " sent=" << messagesSent << " errors=" << sendErrors
                      << " elapsed=" << std::fixed << std::setprecision(1) << seconds << "s\n";
        }
    }

    cleanup();
    if (!options.quiet) {
        std::cout << "Stopped. OSC messages emitted: " << messagesEmitted << ", UDP datagrams sent: " << messagesSent
                  << ", send errors: " << sendErrors << '\n';
    }
    if (options.once && !emittedAny && !gStopRequested) {
        std::cerr << "error: tracking stopped before any OSC message could be emitted\n";
        return 1;
    }
    return 0;
}
