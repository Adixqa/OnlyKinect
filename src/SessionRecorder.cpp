#include "SessionRecorder.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>

#ifdef ONLYKINECT_HAS_ZLIB
#include <zlib.h>
#endif

namespace {

constexpr size_t kMaxQueuedDepth = 90;
constexpr size_t kMaxQueuedColour = 20;
constexpr int kDepthCompressionLevel = 1;
constexpr int kColourCompressionLevel = 1;

void Appendf(std::string& out, const char* format, ...) {
    char buffer[512];
    va_list args;
    va_start(args, format);
    const int n = std::vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    if (n > 0) out.append(buffer, static_cast<size_t>(std::min<int>(n, sizeof(buffer) - 1)));
}

class Sink {
    public:
        bool Open(const std::string& path, int level = 1) {
#ifdef ONLYKINECT_HAS_ZLIB
            const std::string mode = "wb" + std::to_string(level);
            file = gzopen(path.c_str(), mode.c_str());
            return file != nullptr;
#else
            file = std::fopen(path.c_str(), "wb");
            return file != nullptr;
#endif
        }
        void Write(const void* data, size_t bytes) {
            if (!file || bytes == 0) return;
#ifdef ONLYKINECT_HAS_ZLIB
            gzwrite(file, data, static_cast<unsigned>(bytes));
#else
            std::fwrite(data, 1, bytes, file);
#endif
        }
        void Write(const std::string& text) { Write(text.data(), text.size()); }
        void Close() {
            if (!file) return;
#ifdef ONLYKINECT_HAS_ZLIB
            gzclose(file);
#else
            std::fclose(file);
#endif
            file = nullptr;
        }
        bool IsOpen() const { return file != nullptr; }
    private:
#ifdef ONLYKINECT_HAS_ZLIB
        gzFile file = nullptr;
#else
        FILE* file = nullptr;
#endif
};

void PackDeltas(const std::vector<uint32_t>& values, int width, std::vector<uint8_t>& out) {
    const size_t n = values.size();
    const size_t base = out.size();
    out.resize(base + n * 2);
    size_t lo = base, hi = base + n;
    for (size_t i = 0; i < n; ++i) {
        const size_t x = i % static_cast<size_t>(width);
        const int prediction = x > 0 ? static_cast<int>(values[i - 1]) : (i >= static_cast<size_t>(width) ? static_cast<int>(values[i - static_cast<size_t>(width)]) : 0);
        const int diff = static_cast<int>(values[i]) - prediction;
        const uint32_t zig = static_cast<uint32_t>((diff << 1) ^ (diff >> 31));
        out[lo++] = static_cast<uint8_t>(zig & 0xFF);
        out[hi++] = static_cast<uint8_t>((zig >> 8) & 0xFF);
    }
}

bool EncodeDepth(const std::vector<uint16_t>& depth, int width, std::vector<uint8_t>& out) {
    out.clear();
    std::vector<uint8_t> present(32768, 0);
    size_t distinct = 0;
    for (const uint16_t v : depth) if (!present[v & 32767]) { present[v & 32767] = 1; ++distinct; }
    std::vector<uint32_t> values(depth.size());
    if (distinct <= 4096) {
        std::vector<uint16_t> rank(32768, 0), table;
        for (size_t v = 0; v < present.size(); ++v) if (present[v]) { rank[v] = static_cast<uint16_t>(table.size()); table.push_back(static_cast<uint16_t>(v)); }
        const uint16_t count = static_cast<uint16_t>(table.size());
        out.resize(2 + table.size() * 2);
        std::memcpy(out.data(), &count, 2);
        std::memcpy(out.data() + 2, table.data(), table.size() * 2);
        for (size_t i = 0; i < depth.size(); ++i) values[i] = rank[depth[i] & 32767];
        PackDeltas(values, width, out);
        return true;
    }
    for (size_t i = 0; i < depth.size(); ++i) values[i] = depth[i];
    PackDeltas(values, width, out);
    return false;
}

void DecodeDepth(const std::vector<uint8_t>& in, int width, bool rankMode, std::vector<float>& out) {
    size_t offset = 0;
    std::vector<uint16_t> table;
    if (rankMode) {
        uint16_t count = 0;
        std::memcpy(&count, in.data(), 2);
        table.resize(count);
        std::memcpy(table.data(), in.data() + 2, static_cast<size_t>(count) * 2);
        offset = 2 + static_cast<size_t>(count) * 2;
    }
    const size_t n = (in.size() - offset) / 2;
    out.assign(n, 0.0f);
    std::vector<int> row(n, 0);
    for (size_t i = 0; i < n; ++i) {
        const uint32_t zig = static_cast<uint32_t>(in[offset + i]) | (static_cast<uint32_t>(in[offset + n + i]) << 8);
        const int diff = static_cast<int>((zig >> 1) ^ (~(zig & 1) + 1));
        const size_t x = i % static_cast<size_t>(width);
        const int prediction = x > 0 ? row[i - 1] : (i >= static_cast<size_t>(width) ? row[i - static_cast<size_t>(width)] : 0);
        row[i] = prediction + diff;
        const int r = row[i];
        out[i] = rankMode ? (r >= 0 && static_cast<size_t>(r) < table.size() ? static_cast<float>(table[static_cast<size_t>(r)]) : 0.0f) : static_cast<float>(r);
    }
}

void ScrambleBytes(std::vector<uint8_t>& data, double seconds) {
    uint64_t bits = 0;
    std::memcpy(&bits, &seconds, sizeof(bits));
    uint64_t state = 0x9E3779B97F4A7C15ull ^ (bits * 0xD6E8FEB86659FD93ull);
    if (state == 0) state = 1;
    for (size_t i = 0; i < data.size(); i += 8) {
        state ^= state << 13; state ^= state >> 7; state ^= state << 17;
        for (size_t j = 0; j < 8 && i + j < data.size(); ++j) data[i + j] ^= static_cast<uint8_t>((state >> (8 * j)) & 0xFF);
    }
}

void PackChannel(const std::vector<int>& v, int width, std::vector<uint8_t>& out) {
    const size_t n = v.size();
    const size_t base = out.size();
    out.resize(base + n * 2);
    size_t lo = base, hi = base + n;
    for (size_t i = 0; i < n; ++i) {
        const size_t x = i % static_cast<size_t>(width);
        const int prediction = x > 0 ? v[i - 1] : (i >= static_cast<size_t>(width) ? v[i - static_cast<size_t>(width)] : 0);
        const int diff = v[i] - prediction;
        const uint32_t zig = static_cast<uint32_t>((diff << 1) ^ (diff >> 31));
        out[lo++] = static_cast<uint8_t>(zig & 0xFF);
        out[hi++] = static_cast<uint8_t>((zig >> 8) & 0xFF);
    }
}

void UnpackChannel(const uint8_t* in, size_t n, int width, std::vector<int>& v) {
    v.assign(n, 0);
    for (size_t i = 0; i < n; ++i) {
        const uint32_t zig = static_cast<uint32_t>(in[i]) | (static_cast<uint32_t>(in[n + i]) << 8);
        const int diff = static_cast<int>((zig >> 1) ^ (~(zig & 1) + 1));
        const size_t x = i % static_cast<size_t>(width);
        const int prediction = x > 0 ? v[i - 1] : (i >= static_cast<size_t>(width) ? v[i - static_cast<size_t>(width)] : 0);
        v[i] = prediction + diff;
    }
}

void EncodeColour(const std::vector<uint8_t>& rgb, int width, double seconds, std::vector<uint8_t>& out) {
    const size_t n = rgb.size() / 3;
    std::vector<int> yy(n), co(n), cg(n);
    for (size_t i = 0; i < n; ++i) {
        const int r = rgb[i * 3], g = rgb[i * 3 + 1], b = rgb[i * 3 + 2];
        const int c0 = r - b;
        const int t = b + (c0 >> 1);
        const int c1 = g - t;
        yy[i] = t + (c1 >> 1);
        co[i] = c0;
        cg[i] = c1;
    }
    std::vector<uint8_t> raw;
    raw.reserve(n * 6);
    PackChannel(yy, width, raw);
    PackChannel(co, width, raw);
    PackChannel(cg, width, raw);
    const uint32_t rawSize = static_cast<uint32_t>(raw.size());
    out.clear();
#ifdef ONLYKINECT_HAS_ZLIB
    uLongf bound = compressBound(rawSize);
    out.resize(5 + bound);
    out[0] = 1;
    std::memcpy(out.data() + 1, &rawSize, 4);
    compress2(out.data() + 5, &bound, raw.data(), rawSize, kColourCompressionLevel);
    out.resize(5 + bound);
#else
    out.resize(5 + raw.size());
    out[0] = 0;
    std::memcpy(out.data() + 1, &rawSize, 4);
    std::memcpy(out.data() + 5, raw.data(), raw.size());
#endif
    ScrambleBytes(out, seconds);
}

bool DecodeColour(std::vector<uint8_t> blob, int width, int height, double seconds, std::vector<uint8_t>& rgb) {
    ScrambleBytes(blob, seconds);
    if (blob.size() < 5) return false;
    uint32_t rawSize = 0;
    std::memcpy(&rawSize, blob.data() + 1, 4);
    std::vector<uint8_t> raw(rawSize);
    if (blob[0] == 1) {
#ifdef ONLYKINECT_HAS_ZLIB
        uLongf size = rawSize;
        if (uncompress(raw.data(), &size, blob.data() + 5, static_cast<uLong>(blob.size() - 5)) != Z_OK || size != rawSize) return false;
#else
        return false;
#endif
    } else {
        if (blob.size() - 5 != rawSize) return false;
        std::memcpy(raw.data(), blob.data() + 5, rawSize);
    }
    const size_t n = static_cast<size_t>(width) * height;
    if (rawSize != n * 6) return false;
    std::vector<int> yy, co, cg;
    UnpackChannel(raw.data(), n, width, yy);
    UnpackChannel(raw.data() + n * 2, n, width, co);
    UnpackChannel(raw.data() + n * 4, n, width, cg);
    rgb.resize(n * 3);
    for (size_t i = 0; i < n; ++i) {
        const int t = yy[i] - (cg[i] >> 1);
        const int g = cg[i] + t;
        const int b = t - (co[i] >> 1);
        const int r = b + co[i];
        rgb[i * 3] = static_cast<uint8_t>(r); rgb[i * 3 + 1] = static_cast<uint8_t>(g); rgb[i * 3 + 2] = static_cast<uint8_t>(b);
    }
    return true;
}

double ResidentMegabytes() {
#ifdef __linux__
    std::FILE* file = std::fopen("/proc/self/statm", "r");
    if (!file) return 0.0;
    long size = 0, resident = 0;
    const int read = std::fscanf(file, "%ld %ld", &size, &resident);
    std::fclose(file);
    if (read != 2) return 0.0;
    return static_cast<double>(resident) * 4096.0 / (1024.0 * 1024.0);
#else
    return 0.0;
#endif
}

std::string TimeStamp(const char* format) {
    const std::time_t now = std::time(nullptr);
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &now);
#else
    localtime_r(&now, &tm);
#endif
    char buffer[64];
    std::strftime(buffer, sizeof(buffer), format, &tm);
    return buffer;
}

std::string ExpandHome(const std::string& path) {
    if (!path.empty() && path[0] == '~') {
        const char* home = std::getenv("HOME");
        return std::string(home ? home : ".") + path.substr(1);
    }
    return path;
}

}

SessionRecorder::SessionRecorder() = default;

SessionRecorder::~SessionRecorder() { Stop(); }

bool SessionRecorder::Start(const Settings& newSettings) {
    if (recording) return false;
    settings = newSettings;
    try {
        std::filesystem::path dir = std::filesystem::path(ExpandHome(settings.directory.empty() ? "~/okrec" : settings.directory)) / ("session_" + TimeStamp("%Y%m%d_%H%M%S"));
        std::filesystem::create_directories(dir);
        sessionDir = dir.string();
    } catch (...) {
        return false;
    }
    startedAt = TimeStamp("%Y-%m-%d %H:%M:%S");
    frameCount = 0;
    lastCameraMoves = 0;
    lastUnknownMoves = 0;
    lastTiltCentidegrees = 0;
    droppedDepth = 0;
    droppedColour = 0;
    depthBytes = 0;
    colourBytes = 0;
    lastColour.reset();
    capReached = false;
    lastRssTime = -1e18;
    sensorWidth = sensorHeight = 0;
    stopRequested = false;
    queue.clear();
    colourQueue.clear();
    queuedDepth = 0;
    recording = true;
    worker = std::thread(&SessionRecorder::Worker, this);
    if (settings.colour) colourWorker = std::thread(&SessionRecorder::ColourWorker, this);
    WriteMeta(false);
    return true;
}

void SessionRecorder::Stop() {
    if (!recording && !worker.joinable() && !colourWorker.joinable()) return;
    recording = false;
    {
        std::lock_guard<std::mutex> lock(mutex);
        stopRequested = true;
    }
    wake.notify_all();
    wakeColour.notify_all();
    if (worker.joinable()) worker.join();
    if (colourWorker.joinable()) colourWorker.join();
    WriteMeta(true);
}

void SessionRecorder::WriteMeta(bool finished) {
    std::ofstream out(std::filesystem::path(sessionDir) / "session.txt");
    if (!out) return;
    out << "format=okrec2\n";
    out << "started=" << startedAt << "\n";
    out << "sensor=" << (sensorWidth == 0 ? "unknown" : (sensorV2 ? "V2" : "V1")) << "\n";
    out << "width=" << sensorWidth << "\nheight=" << sensorHeight << "\n";
    out << "note=" << settings.note << "\n";
    out << "colour=" << (settings.colour ? "full" : "none") << "\n";
    out << "frames=" << frameCount << "\n";
    out << "seconds=" << (lastSeconds - firstSeconds) << "\n";
    out << "droppedDepthFrames=" << droppedDepth.load() << "\n";
    out << "droppedColourImages=" << droppedColour.load() << "\n";
    out << "totalMegabytes=" << MegabytesWritten() << "\n";
    out << "capReached=" << (capReached ? 1 : 0) << "\n";
    out << "zlib=" <<
#ifdef ONLYKINECT_HAS_ZLIB
        1
#else
        0
#endif
        << "\n";
    out << "finished=" << (finished ? 1 : 0) << "\n";
}

void SessionRecorder::OnFrame(const DepthFrame& frame,
                              double seconds,
                              double processingMs,
                              const HumanoidDetector& detector,
                              const std::vector<HumanoidDetector::TrackedPerson>& people,
                              const std::vector<SkeletonEstimator::Skeleton>& skeletons,
                              int estimatorQuality,
                              float estimatorMs,
                              const std::string* traceJson) {
    if (!recording) return;
    Job job;
    job.seconds = seconds;
    std::shared_ptr<const std::vector<uint8_t>> newColour;
    ColourJob colourJob;
    colourJob.seconds = seconds;
    if (frameCount == 0) {
        firstSeconds = seconds;
        sensorWidth = frame.width;
        sensorHeight = frame.height;
        sensorV2 = frame.isKinectV2;
        WriteMeta(false);
    }
    lastSeconds = seconds;
    {
        const unsigned long long moves = detector.CameraMovedCount();
        job.cameraMoved = moves != lastCameraMoves;
        lastCameraMoves = moves;
        const unsigned long long unknown = detector.CameraUnknownMoveCount();
        const long long tilt = detector.CameraTiltTotalCentidegrees();
        job.cameraTiltKnown = job.cameraMoved && unknown == lastUnknownMoves;
        job.cameraTiltCentidegrees = static_cast<int>(std::max<long long>(-32000, std::min<long long>(32000, tilt - lastTiltCentidegrees)));
        lastUnknownMoves = unknown;
        lastTiltCentidegrees = tilt;
    }

    if (!capReached) {
        job.width = frame.width; job.height = frame.height; job.isV2 = frame.isKinectV2;
        job.fx = frame.fx; job.fy = frame.fy; job.cx = frame.cx; job.cy = frame.cy;
        job.depthShift = frame.isKinectV2 ? 3 : 0;
        const float scale = static_cast<float>(1 << job.depthShift), limit = 65535.0f / scale;
        job.depth.resize(frame.data.size());
        for (size_t i = 0; i < frame.data.size(); ++i) {
            const float v = frame.data[i];
            job.depth[i] = v > 0.0f ? static_cast<uint16_t>(std::min(v, limit) * scale + 0.5f) : 0;
        }
        if (settings.colour && frame.color && frame.color != lastColour) {
            if (!lastColour || *frame.color != *lastColour) {
                newColour = frame.color;
                colourJob.width = frame.width; colourJob.height = frame.height;
            }
            lastColour = frame.color;
        }
    }

    if (traceJson && !traceJson->empty() && (*traceJson)[0] == '{') {
        job.traceLine = "{\"f\":" + std::to_string(frameCount) + "," + traceJson->substr(1) + "\n";
    }
    if (seconds - lastRssTime >= 1.0) { lastRssMb = ResidentMegabytes(); lastRssTime = seconds; }
    float nx = 0, ny = 0, nz = 0, distance = 0;
    const bool floorValid = detector.GetFloorPlane(nx, ny, nz, distance);
    int validSkeletons = 0;
    for (const auto& s : skeletons) if (s.valid) ++validSkeletons;
    const auto& rejected = detector.GetRejectedBlobs();
    const size_t searchers = detector.GetSearchers().size();
    Appendf(job.csvLine, "%llu,%.3f,%.2f,%.1f,%d,%.1f,%.4f,%.4f,%.4f,%zu,%zu,%d,%zu,%zu,%d,%d,%.2f",
            frameCount, seconds, processingMs, lastRssMb, floorValid ? 1 : 0, distance, nx, ny, nz,
            people.size(), skeletons.size(), validSkeletons, searchers, rejected.size(), job.cameraMoved ? 1 : 0, estimatorQuality, estimatorMs);

    Appendf(job.jsonLine, "{\"f\":%llu,\"t\":%.3f,\"floor\":[%d,%.1f,%.4f,%.4f,%.4f],\"people\":[", frameCount, seconds, floorValid ? 1 : 0, distance, nx, ny, nz);
    for (size_t i = 0; i < people.size(); ++i) {
        const auto& p = people[i];
        Appendf(job.jsonLine, "%s[%d,%d,%d,%d,%d,%.0f,%.0f,%.0f,%d]", i ? "," : "", p.id, p.minX, p.minY, p.maxX, p.maxY, p.depthMm, p.bottomAboveGroundMm, p.topAboveGroundMm, p.groundValid ? 1 : 0);
    }
    job.jsonLine += "],\"rej\":[";
    for (size_t i = 0; i < rejected.size(); ++i) {
        const auto& r = rejected[i];
        Appendf(job.jsonLine, "%s[%d,%d,%d,%d,%d]", i ? "," : "", static_cast<int>(r.reason), r.minX, r.minY, r.maxX, r.maxY);
    }
    Appendf(job.jsonLine, "],\"searchers\":%zu,\"sk\":[", searchers);
    for (size_t s = 0; s < skeletons.size(); ++s) {
        const auto& sk = skeletons[s];
        Appendf(job.jsonLine, "%s{\"id\":%d,\"valid\":%d,\"h\":%.0f,\"conf\":%.2f,\"tj\":%d,\"ij\":%d,\"j\":[", s ? "," : "", sk.id, sk.valid ? 1 : 0, sk.heightMm, sk.meanConfidence, sk.trackedJoints, sk.inferredJoints);
        bool firstJoint = true;
        for (int j = 0; j < SkeletonEstimator::JointCount; ++j) {
            if (!SkeletonEstimator::IsEstimated(static_cast<Humanoid::JointType>(j))) continue;
            const auto& d = sk.joints[static_cast<size_t>(j)];
            Appendf(job.jsonLine, "%s[%d,%.0f,%.0f,%.0f,%d,%.2f]", firstJoint ? "" : ",", j, d.position.x, d.position.y, d.position.z, static_cast<int>(d.state), d.confidence);
            firstJoint = false;
        }
        job.jsonLine += "]";
        const SkeletonEstimator::HandData* hands[2] = { &sk.leftHand, &sk.rightHand };
        const char* names[2] = { "lh", "rh" };
        for (int h = 0; h < 2; ++h) {
            const auto& m = hands[h]->last;
            Appendf(job.jsonLine, ",\"%s\":[%d,%.2f,%.2f,%d,%d,%.2f,%.2f,%.2f,%.2f,%.0f,%d]", names[h], static_cast<int>(hands[h]->state), hands[h]->confidence, hands[h]->score,
                    m.valid ? 1 : 0, m.merged ? 1 : 0, m.lengthRatio, m.solidity, m.areaRatio, m.fingerFraction, m.pixelsAcross, m.pixels);
        }
        job.jsonLine += "}";
    }
    job.jsonLine += "]}\n";
    ++frameCount;

    bool colourQueued = false;
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (queuedDepth >= kMaxQueuedDepth && !job.depth.empty()) {
            job.depth.clear();
            job.depth.shrink_to_fit();
            ++droppedDepth;
        }
        if (!job.depth.empty()) ++queuedDepth;
        if (newColour) {
            if (colourQueue.size() < kMaxQueuedColour && queuedDepth < kMaxQueuedDepth / 2) {
                colourJob.rgb = newColour;
                colourQueue.push_back(std::move(colourJob));
                colourQueued = true;
            } else {
                ++droppedColour;
                lastColour.reset();
            }
        }
        Appendf(job.csvLine, ",%llu,%llu\n", droppedDepth.load(), droppedColour.load());
        queue.push_back(std::move(job));
    }
    wake.notify_one();
    if (colourQueued) wakeColour.notify_one();
}

void SessionRecorder::Worker() {
    const std::filesystem::path dir(sessionDir);
    std::ofstream csv(dir / "frames.csv");
    csv << "frame,seconds,procMs,rssMb,floorValid,floorDist,floorNx,floorNy,floorNz,people,skeletons,validSkeletons,searchers,rejected,cameraMoved,quality,estMs,droppedDepth,droppedColour\n";
    Sink skeletons;
#ifdef ONLYKINECT_HAS_ZLIB
    skeletons.Open((dir / "skeletons.jsonl.gz").string());
#else
    skeletons.Open((dir / "skeletons.jsonl").string());
#endif
    Sink traceSink;
#ifdef ONLYKINECT_HAS_ZLIB
    traceSink.Open((dir / "trace.jsonl.gz").string());
#else
    traceSink.Open((dir / "trace.jsonl").string());
#endif
    Sink depthSink;
    const std::string depthPath = (dir / "depth_0001.okd").string();
    std::vector<uint8_t> encoded;
    unsigned long long written = 0;
    for (;;) {
        Job job;
        {
            std::unique_lock<std::mutex> lock(mutex);
            wake.wait(lock, [&] { return stopRequested || !queue.empty(); });
            if (queue.empty()) break;
            job = std::move(queue.front());
            queue.pop_front();
            if (!job.depth.empty() && queuedDepth > 0) --queuedDepth;
        }
        csv << job.csvLine;
        skeletons.Write(job.jsonLine);
        if (!job.traceLine.empty()) traceSink.Write(job.traceLine);
        if (job.depth.empty()) continue;
        if (!depthSink.IsOpen()) {
            if (!depthSink.Open(depthPath, kDepthCompressionLevel)) continue;
            depthSink.Write("OKD2", 4);
            const int32_t header[3] = { job.width, job.height, (job.isV2 ? 1 : 0) | (job.depthShift << 8) };
            depthSink.Write(header, sizeof(header));
            const float k[4] = { job.fx, job.fy, job.cx, job.cy };
            depthSink.Write(k, sizeof(k));
        }
        const bool rankMode = EncodeDepth(job.depth, job.width, encoded);
        const uint32_t bytes = static_cast<uint32_t>(encoded.size());
        const uint32_t flags = (job.cameraMoved ? 1u : 0u) | (rankMode ? 2u : 0u) | (job.cameraTiltKnown ? 4u : 0u) |
                               (static_cast<uint32_t>(static_cast<uint16_t>(static_cast<int16_t>(job.cameraTiltCentidegrees))) << 16);
        depthSink.Write(&job.seconds, sizeof(double));
        depthSink.Write(&flags, sizeof(flags));
        depthSink.Write(&bytes, sizeof(bytes));
        depthSink.Write(encoded.data(), encoded.size());
        if (++written % 15 == 0) {
            std::error_code error;
            const auto size = std::filesystem::file_size(depthPath, error);
            if (!error) {
                depthBytes = size;
                if (size + colourBytes.load() > static_cast<unsigned long long>(settings.maxMegabytes) * 1024ull * 1024ull) capReached = true;
            }
        }
    }
    depthSink.Close();
    skeletons.Close();
    traceSink.Close();
    std::error_code error;
    const auto size = std::filesystem::file_size(depthPath, error);
    if (!error) depthBytes = size;
}

void SessionRecorder::ColourWorker() {
    const std::string colourPath = (std::filesystem::path(sessionDir) / "colour_0001.okc").string();
    std::FILE* colourFile = nullptr;
    std::vector<uint8_t> colourBlob;
    for (;;) {
        ColourJob job;
        {
            std::unique_lock<std::mutex> lock(mutex);
            wakeColour.wait(lock, [&] { return stopRequested || !colourQueue.empty(); });
            if (colourQueue.empty()) break;
            job = std::move(colourQueue.front());
            colourQueue.pop_front();
        }
        if (!job.rgb || job.rgb->empty()) continue;
        if (!colourFile) {
            colourFile = std::fopen(colourPath.c_str(), "wb");
            if (!colourFile) continue;
            std::fwrite("OKQ1", 1, 4, colourFile);
            const int32_t dims[2] = { job.width, job.height };
            std::fwrite(dims, sizeof(dims), 1, colourFile);
        }
        EncodeColour(*job.rgb, job.width, job.seconds, colourBlob);
        const uint32_t blobBytes = static_cast<uint32_t>(colourBlob.size());
        std::fwrite(&job.seconds, sizeof(double), 1, colourFile);
        std::fwrite(&blobBytes, sizeof(blobBytes), 1, colourFile);
        std::fwrite(colourBlob.data(), 1, colourBlob.size(), colourFile);
        colourBytes += 12 + colourBlob.size();
    }
    if (colourFile) std::fclose(colourFile);
}

struct SessionRecorder::Reader::Impl {
#ifdef ONLYKINECT_HAS_ZLIB
    gzFile file = nullptr;
    ~Impl() { if (file) gzclose(file); if (colour) std::fclose(colour); }
    bool Read(void* data, size_t bytes) { return gzread(file, data, static_cast<unsigned>(bytes)) == static_cast<int>(bytes); }
#else
    std::FILE* file = nullptr;
    ~Impl() { if (file) std::fclose(file); if (colour) std::fclose(colour); }
    bool Read(void* data, size_t bytes) { return std::fread(data, 1, bytes, file) == bytes; }
#endif
    std::FILE* colour = nullptr;
    int colourWidth = 0, colourHeight = 0;
    bool pending = false;
    double pendingSeconds = 0.0;
    std::vector<uint8_t> pendingBlob;
    std::shared_ptr<const std::vector<uint8_t>> current;
    void FetchPending() {
        pending = false;
        if (!colour) return;
        uint32_t bytes = 0;
        if (std::fread(&pendingSeconds, sizeof(double), 1, colour) != 1 || std::fread(&bytes, sizeof(bytes), 1, colour) != 1) return;
        pendingBlob.resize(bytes);
        pending = std::fread(pendingBlob.data(), 1, bytes, colour) == bytes;
    }
};

SessionRecorder::Reader::Reader() : impl(new Impl) {}
SessionRecorder::Reader::~Reader() = default;

bool SessionRecorder::Reader::Open(const std::string& path, std::string& error) {
#ifdef ONLYKINECT_HAS_ZLIB
    impl->file = gzopen(path.c_str(), "rb");
#else
    impl->file = std::fopen(path.c_str(), "rb");
#endif
    if (!impl->file) { error = "cannot open " + path; return false; }
    char magic[4];
    int32_t header[3];
    float k[4];
    if (!impl->Read(magic, 4) || std::memcmp(magic, "OKD2", 4) != 0 || !impl->Read(header, sizeof(header)) || !impl->Read(k, sizeof(k))) {
        error = "not an okd file (or it was written with zlib and this build has none): " + path;
        return false;
    }
    width = header[0]; height = header[1]; v2 = (header[2] & 1) != 0; depthShift = (header[2] >> 8) & 15;
    fx = k[0]; fy = k[1]; cx = k[2]; cy = k[3];
    const std::string colourPath = (std::filesystem::path(path).parent_path() / "colour_0001.okc").string();
    impl->colour = std::fopen(colourPath.c_str(), "rb");
    if (impl->colour) {
        char colourMagic[4];
        int32_t dims[2];
        if (std::fread(colourMagic, 1, 4, impl->colour) == 4 && std::memcmp(colourMagic, "OKQ1", 4) == 0 && std::fread(dims, sizeof(dims), 1, impl->colour) == 1) {
            impl->colourWidth = dims[0]; impl->colourHeight = dims[1];
            impl->FetchPending();
        } else {
            std::fclose(impl->colour);
            impl->colour = nullptr;
        }
    }
    return true;
}

bool SessionRecorder::Reader::Next(Frame& out) {
    double seconds;
    uint32_t flags, bytes;
    if (!impl->Read(&seconds, 8) || !impl->Read(&flags, 4) || !impl->Read(&bytes, 4)) return false;
    std::vector<uint8_t> payload(bytes);
    if (!impl->Read(payload.data(), bytes)) return false;
    out = Frame();
    out.seconds = seconds;
    out.cameraMovedAfter = (flags & 1u) != 0;
    out.cameraTiltKnown = (flags & 4u) != 0;
    out.cameraTiltCentidegrees = static_cast<int>(static_cast<int16_t>(flags >> 16));
    out.frame.width = width; out.frame.height = height; out.frame.isKinectV2 = v2;
    out.frame.fx = fx; out.frame.fy = fy; out.frame.cx = cx; out.frame.cy = cy;
    DecodeDepth(payload, width, (flags & 2u) != 0, out.frame.data);
    if (depthShift > 0) { const float inv = 1.0f / static_cast<float>(1 << depthShift); for (float& v : out.frame.data) v *= inv; }
    while (impl->pending && impl->pendingSeconds <= seconds + 1e-6) {
        auto rgb = std::make_shared<std::vector<uint8_t>>();
        if (DecodeColour(impl->pendingBlob, impl->colourWidth, impl->colourHeight, impl->pendingSeconds, *rgb)) impl->current = rgb;
        impl->FetchPending();
    }
    out.frame.color = impl->current;
    return true;
}
