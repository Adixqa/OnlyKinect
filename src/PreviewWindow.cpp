#include "PreviewWindow.h"
#include "BodyCutout.h"

#include <string>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>

PreviewWindow::PreviewWindow() {
}

PreviewWindow::~PreviewWindow() {
    Shutdown();
}

bool PreviewWindow::Init(int windowWidth, int windowHeight) {
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        std::cout << "SDL_Init failed: " << SDL_GetError() << std::endl;
        return false;
    }

    window = SDL_CreateWindow(
        "OnlyKinect - Humanoid Detector (O: boxes, S: body segments, K: skeletons, Esc: quit)",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        windowWidth,
        windowHeight,
        SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE);

    if (window == nullptr) {
        std::cout << "SDL_CreateWindow failed: " << SDL_GetError() << std::endl;
        SDL_Quit();
        return false;
    }
    renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED);
    if (renderer == nullptr) {
        renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_SOFTWARE);
    }

    if (renderer == nullptr) {
        std::cout << "SDL_CreateRenderer failed: " << SDL_GetError() << std::endl;
        SDL_DestroyWindow(window);
        window = nullptr;
        SDL_Quit();
        return false;
    }

    SDL_SetRenderDrawBlendMode(renderer, SDL_BLENDMODE_BLEND);
    open = true;
    return true;
}

void PreviewWindow::Shutdown() {
    if (frameTexture != nullptr) {
        SDL_DestroyTexture(frameTexture);
        frameTexture = nullptr;
    }
    if (renderer != nullptr) {
        SDL_DestroyRenderer(renderer);
        renderer = nullptr;
    }
    if (window != nullptr) {
        SDL_DestroyWindow(window);
        window = nullptr;
    }
    if (open) {
        SDL_Quit();
    }
    open = false;
}

void PreviewWindow::PumpEvents() {
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
        if (event.type == SDL_QUIT) {
            open = false;
        } else if (event.type == SDL_KEYDOWN) {
            switch (event.key.keysym.sym) {
                case SDLK_ESCAPE:
                    open = false;
                    break;
                case SDLK_o:
                    boxesEnabled = !boxesEnabled;
                    redrawRequested = true;
                    break;
                case SDLK_k:
                    skeletonsEnabled = !skeletonsEnabled;
                    std::cout << "Skeletons " << (skeletonsEnabled ? "ON" : "OFF") << std::endl;
                    redrawRequested = true;
                    break;
                case SDLK_h:
                    handsEnabled = !handsEnabled;
                    std::cout << "Hand states " << (handsEnabled ? "ON" : "OFF") << std::endl;
                    redrawRequested = true;
                    break;
                case SDLK_r:
                    recordToggle = true;
                    break;
                case SDLK_d:
                    depthView = depthView == DepthView::Full ? DepthView::PeopleOnly
                              : depthView == DepthView::PeopleOnly ? DepthView::Hidden : DepthView::Full;
                    std::cout << "Depth view: " << (depthView == DepthView::Full ? "full depth"
                                                   : depthView == DepthView::PeopleOnly ? "people only" : "no depth (skeletons only)") << std::endl;
                    redrawRequested = true;
                    break;
                case SDLK_s:
                    segmentsEnabled = !segmentsEnabled;
                    std::cout << "Body segments " << (segmentsEnabled ? "ON" : "OFF") << std::endl;
                    redrawRequested = true;
                    break;
                default:
                    break;
            }
        }
    }
}

void PreviewWindow::SetRecordingStatus(bool recording, int megabytes) {
    if (window == nullptr) return;
    if (recording) {
        const std::string title = "OnlyKinect  -  REC " + std::to_string(megabytes) + " MB  (R = stop)";
        SDL_SetWindowTitle(window, title.c_str());
    } else {
        SDL_SetWindowTitle(window, "OnlyKinect");
    }
}

bool PreviewWindow::IsOpen() const {
    return open;
}

void PreviewWindow::PushDepthFrame(const DepthFrame& frame) {
    PushDepthFrame(std::make_shared<const DepthFrame>(frame));
}

void PreviewWindow::PushDepthFrame(std::shared_ptr<const DepthFrame> frame) {
    if (!frame) return;
    std::lock_guard<std::mutex> lock(depthMutex);
    depthFrame = std::move(frame);
    hasDepthFrame = true;
}

bool PreviewWindow::ConsumeRedrawRequest() {
    return redrawRequested.exchange(false);
}

void PreviewWindow::PushTrackedPeople(const std::vector<HumanoidDetector::TrackedPerson>& people) {
    std::lock_guard<std::mutex> lock(peopleMutex);
    trackedPeople = people;
}

void PreviewWindow::PushSkeletons(std::shared_ptr<const std::vector<SkeletonEstimator::Skeleton>> newSkeletons) {
    std::lock_guard<std::mutex> lock(skeletonMutex);
    skeletons = std::move(newSkeletons);
}

void PreviewWindow::PushBodySegmentation(std::shared_ptr<const HumanoidDetector::BodySegmentation> segmentation) {
    std::lock_guard<std::mutex> lock(segmentMutex);
    bodySegmentation = std::move(segmentation);
}

void PreviewWindow::SetDepthRange(float minDistanceMm, float maxDistanceMm) {
    depthRangeMinMm = minDistanceMm;
    depthRangeMaxMm = maxDistanceMm;
}

void PreviewWindow::EnsureTexture(int width, int height) {
    if (frameTexture != nullptr && textureWidth == width && textureHeight == height) return;

    if (frameTexture != nullptr) {
        SDL_DestroyTexture(frameTexture);
        frameTexture = nullptr;
    }

    if (width <= 0 || height <= 0) return;

    frameTexture = SDL_CreateTexture(renderer,
        SDL_PIXELFORMAT_RGBA32,
        SDL_TEXTUREACCESS_STREAMING,
        width,
        height);
    textureWidth = width;
    textureHeight = height;
}

void PreviewWindow::GetScale(float sourceWidth, float sourceHeight,
                             float& outScaleX, float& outScaleY) const {
    int winW = 0;
    int winH = 0;
    SDL_GetWindowSize(window, &winW, &winH);

    outScaleX = sourceWidth > 0.0f ? static_cast<float>(winW) / sourceWidth : 1.0f;
    outScaleY = sourceHeight > 0.0f ? static_cast<float>(winH) / sourceHeight : 1.0f;
}

namespace {
    void DepthGradientColor(float t, uint8_t& r, uint8_t& g, uint8_t& b) {
        t = std::clamp(t, 0.0f, 1.0f);

        if (t < 0.33f) {
            const float u = t / 0.33f;
            r = 255;
            g = static_cast<uint8_t>(40.0f + 140.0f * u);
            b = 40;
        } else if (t < 0.66f) {
            const float u = (t - 0.33f) / 0.33f;
            r = static_cast<uint8_t>(255.0f - 165.0f * u);
            g = static_cast<uint8_t>(180.0f + 20.0f * u);
            b = static_cast<uint8_t>(40.0f + 80.0f * u);
        } else {
            const float u = (t - 0.66f) / 0.34f;
            r = 90;
            g = static_cast<uint8_t>(200.0f - 90.0f * u);
            b = static_cast<uint8_t>(120.0f + 135.0f * u);
        }
    }
}

namespace {
    struct PartColor { uint8_t r, g, b; };
    const PartColor PART_COLORS[] = {
        {   0,   0,   0 },
        { 255, 225,  60 },
        {  60, 130, 255 },
        {  30, 170,  60 },
        { 140, 240, 110 },
        { 235, 110,  20 },
        { 255, 195, 100 },
        {   0, 175, 190 },
        { 130, 235, 240 },
        { 175,  50, 215 },
        { 235, 150, 250 },
    };
    constexpr size_t PART_COLOR_COUNT = sizeof(PART_COLORS) / sizeof(PART_COLORS[0]);
    constexpr float BACKGROUND_DIM = 0.55f;
    uint8_t ShadeChannel(uint8_t channel, uint8_t shade) {
        const float factor = 0.40f + 0.60f * (static_cast<float>(shade) / 255.0f);
        return static_cast<uint8_t>(std::lround(static_cast<float>(channel) * factor));
    }
}

void PreviewWindow::RenderDepthView() {
    std::shared_ptr<const DepthFrame> shownFrame;
    {
        std::lock_guard<std::mutex> lock(depthMutex);
        if (!hasDepthFrame) return;
        shownFrame = depthFrame;
    }
    const DepthFrame& frame = *shownFrame;

    if (frame.width <= 0 || frame.height <= 0 || frame.data.empty()) return;

    EnsureTexture(frame.width, frame.height);
    if (frameTexture == nullptr) return;

    const float nearMm = depthRangeMinMm;
    const float farMm = depthRangeMaxMm;

    pixelBuffer.resize(static_cast<size_t>(frame.width) * static_cast<size_t>(frame.height) * 4u);
    std::shared_ptr<const HumanoidDetector::BodySegmentation> segments;
    if (segmentsEnabled || depthView == DepthView::PeopleOnly) {
        std::lock_guard<std::mutex> lock(segmentMutex);
        segments = bodySegmentation;
    }
    const bool segmentsMatch = segments != nullptr &&
                               segments->width == frame.width && segments->height == frame.height &&
                               segments->part.size() == static_cast<size_t>(frame.width) * static_cast<size_t>(frame.height) &&
                               segments->owner.size() == segments->part.size();
    const bool drawSegments = segmentsEnabled && segmentsMatch && depthView != DepthView::Hidden;

    std::vector<uint16_t> peopleDepth;
    if (depthView == DepthView::PeopleOnly && segmentsMatch) {
        BodyCutout::Region region;
        peopleDepth = BodyCutout(shownFrame, segments).Depth(BodyCutout::Selection::Everybody(), 0, region);
        if (peopleDepth.size() != static_cast<size_t>(frame.width) * static_cast<size_t>(frame.height)) peopleDepth.clear();
    }

    if (depthView == DepthView::Hidden) {
        std::fill(pixelBuffer.begin(), pixelBuffer.end(), static_cast<uint8_t>(0));
        for (size_t i = 3; i < pixelBuffer.size(); i += 4) pixelBuffer[i] = 255;
        SDL_UpdateTexture(frameTexture, nullptr, pixelBuffer.data(), frame.width * 4);
        SDL_RenderCopy(renderer, frameTexture, nullptr, nullptr);
        DrawOverlay(static_cast<float>(frame.width), static_cast<float>(frame.height));
        DrawSkeletons(static_cast<float>(frame.width), static_cast<float>(frame.height));
        return;
    }

    for (size_t i = 0; i < static_cast<size_t>(frame.width) * static_cast<size_t>(frame.height); ++i) {
        const float d = frame.data[i];
        uint8_t r = 0;
        uint8_t g = 0;
        uint8_t b = 0;

        if (depthView == DepthView::PeopleOnly && (peopleDepth.empty() || peopleDepth[i] == 0)) {
            const size_t blank = i * 4u;
            pixelBuffer[blank + 0] = 0;
            pixelBuffer[blank + 1] = 0;
            pixelBuffer[blank + 2] = 0;
            pixelBuffer[blank + 3] = 255;
            continue;
        }

        if (d <= 0.0f || !std::isfinite(d)) {
            r = 12;
            g = 12;
            b = 24;
        } else if (d < nearMm) {
            r = 70;
            g = 20;
            b = 80;
        } else if (d > farMm) {
            r = 18;
            g = 8;
            b = 40;
        } else {
            const float t = farMm > nearMm ? (d - nearMm) / (farMm - nearMm) : 0.0f;
            DepthGradientColor(t, r, g, b);
        }

        if (drawSegments) {
            const uint8_t part = segments->part[i];
            if (part != 0 && part < PART_COLOR_COUNT) {
                const PartColor& color = PART_COLORS[part];
                const uint8_t shade = segments->shade[i];
                r = ShadeChannel(color.r, shade);
                g = ShadeChannel(color.g, shade);
                b = ShadeChannel(color.b, shade);
            } else {
                r = static_cast<uint8_t>(static_cast<float>(r) * BACKGROUND_DIM);
                g = static_cast<uint8_t>(static_cast<float>(g) * BACKGROUND_DIM);
                b = static_cast<uint8_t>(static_cast<float>(b) * BACKGROUND_DIM);
            }
        }

        const size_t idx = i * 4u;
        pixelBuffer[idx + 0] = r;
        pixelBuffer[idx + 1] = g;
        pixelBuffer[idx + 2] = b;
        pixelBuffer[idx + 3] = 255;
    }

    SDL_UpdateTexture(frameTexture, nullptr, pixelBuffer.data(), frame.width * 4);
    SDL_RenderCopy(renderer, frameTexture, nullptr, nullptr);

    DrawOverlay(static_cast<float>(frame.width), static_cast<float>(frame.height));
    DrawSkeletons(static_cast<float>(frame.width), static_cast<float>(frame.height));
}

void PreviewWindow::DrawBox(int minX, int minY, int maxX, int maxY,
                            float scaleX, float scaleY,
                            uint8_t r, uint8_t g, uint8_t b, int lineThickness) {
    SDL_Rect rect;
    rect.x = static_cast<int>(std::lround(minX * scaleX));
    rect.y = static_cast<int>(std::lround(minY * scaleY));
    rect.w = std::max(1, static_cast<int>(std::lround((maxX - minX + 1) * scaleX)));
    rect.h = std::max(1, static_cast<int>(std::lround((maxY - minY + 1) * scaleY)));

    const int thicknessX = std::min(lineThickness, std::max(1, rect.w / 2));
    const int thicknessY = std::min(lineThickness, std::max(1, rect.h / 2));

    SDL_SetRenderDrawColor(renderer, r, g, b, 255);

    SDL_Rect top = { rect.x, rect.y, rect.w, thicknessY };
    SDL_Rect bottom = { rect.x, rect.y + rect.h - thicknessY, rect.w, thicknessY };
    SDL_Rect left = { rect.x, rect.y, thicknessX, rect.h };
    SDL_Rect right = { rect.x + rect.w - thicknessX, rect.y, thicknessX, rect.h };

    SDL_RenderFillRect(renderer, &top);
    SDL_RenderFillRect(renderer, &bottom);
    SDL_RenderFillRect(renderer, &left);
    SDL_RenderFillRect(renderer, &right);
}

void PreviewWindow::DrawOverlay(float sourceWidth, float sourceHeight) {
    if (!boxesEnabled) return;

    std::vector<HumanoidDetector::TrackedPerson> people;
    {
        std::lock_guard<std::mutex> lock(peopleMutex);
        people = trackedPeople;
    }

    float scaleX = 1.0f;
    float scaleY = 1.0f;
    GetScale(sourceWidth, sourceHeight, scaleX, scaleY);

    for (const auto& person : people) {
        DrawBox(person.minX, person.minY, person.maxX, person.maxY,
                scaleX, scaleY, 255, 255, 255, 5);

        if (person.head.found) {
            DrawBox(person.head.minX, person.head.minY,
                    person.head.maxX, person.head.maxY,
                    scaleX, scaleY, 255, 220, 40, 3);
        }
    }
}

void PreviewWindow::DrawLine(float x1, float y1, float x2, float y2, uint8_t r, uint8_t g, uint8_t b, uint8_t a, int thickness) {
    SDL_SetRenderDrawBlendMode(renderer, a < 255 ? SDL_BLENDMODE_BLEND : SDL_BLENDMODE_NONE);
    SDL_SetRenderDrawColor(renderer, r, g, b, a);
    const int half = thickness / 2;
    for (int dy = -half; dy <= half; ++dy) {
        for (int dx = -half; dx <= half; ++dx) {
            SDL_RenderDrawLine(renderer, static_cast<int>(std::lround(x1)) + dx, static_cast<int>(std::lround(y1)) + dy,
                               static_cast<int>(std::lround(x2)) + dx, static_cast<int>(std::lround(y2)) + dy);
        }
    }
}
namespace {
    void HandColour(Humanoid::HandState state, float confidence, uint8_t& r, uint8_t& g, uint8_t& b) {
        const float value = 0.85f;
        float saturation = 0.0f;
        float hue = 0.0f;
        if (state == Humanoid::HandState::Open) { hue = 120.0f; saturation = std::clamp(confidence, 0.0f, 1.0f); }
        else if (state == Humanoid::HandState::Closed) { hue = 0.0f; saturation = std::clamp(confidence, 0.0f, 1.0f); }
        const float chroma = value * saturation;
        const float x = chroma * (1.0f - std::fabs(std::fmod(hue / 60.0f, 2.0f) - 1.0f));
        float rr = 0.0f, gg = 0.0f, bb = 0.0f;
        if (hue < 60.0f) { rr = chroma; gg = x; }
        else { rr = x; gg = chroma; }
        const float m = value - chroma;
        r = static_cast<uint8_t>(std::lround((rr + m) * 255.0f));
        g = static_cast<uint8_t>(std::lround((gg + m) * 255.0f));
        b = static_cast<uint8_t>(std::lround((bb + m) * 255.0f));
    }

    void FillDisc(SDL_Renderer* renderer, int centreX, int centreY, int radius) {
        for (int dy = -radius; dy <= radius; ++dy) {
            const int half = static_cast<int>(std::lround(std::sqrt(static_cast<float>(radius * radius - dy * dy))));
            SDL_RenderDrawLine(renderer, centreX - half, centreY + dy, centreX + half, centreY + dy);
        }
    }
}

void PreviewWindow::DrawSkeletons(float sourceWidth, float sourceHeight) {
    if (!skeletonsEnabled) return;

    std::shared_ptr<const std::vector<SkeletonEstimator::Skeleton>> list;
    {
        std::lock_guard<std::mutex> lock(skeletonMutex);
        list = skeletons;
    }
    if (!list) return;

    float scaleX = 1.0f;
    float scaleY = 1.0f;
    GetScale(sourceWidth, sourceHeight, scaleX, scaleY);

    using JT = Humanoid::JointType;
    using State = Humanoid::TrackingState;
    struct Rgb { uint8_t r, g, b; };
    const Rgb white = { 255, 255, 255 };
    const Rgb leftColor = { 90, 200, 255 };
    const Rgb rightColor = { 255, 150, 60 };

    auto sideOf = [&](JT joint) -> int {
        switch (joint) {
            case JT::ShoulderLeft: case JT::ElbowLeft: case JT::WristLeft: case JT::HandLeft: case JT::HandTipLeft:
            case JT::HipLeft: case JT::KneeLeft: case JT::AnkleLeft: case JT::FootLeft: return 1;
            case JT::ShoulderRight: case JT::ElbowRight: case JT::WristRight: case JT::HandRight: case JT::HandTipRight:
            case JT::HipRight: case JT::KneeRight: case JT::AnkleRight: case JT::FootRight: return 2;
            default: return 0;
        }
    };
    auto colorOf = [&](int side) { return side == 1 ? leftColor : (side == 2 ? rightColor : white); };

    for (const SkeletonEstimator::Skeleton& skeleton : *list) {
        if (!skeleton.valid) continue;

        const auto& bones = SkeletonEstimator::Bones();
        for (size_t b = 0; b < bones.size(); ++b) {
            const auto& from = skeleton.joints[static_cast<size_t>(bones[b].first)];
            const auto& to = skeleton.joints[static_cast<size_t>(bones[b].second)];
            if (from.state == State::NotTracked || to.state == State::NotTracked) continue;

            const bool solid = from.state == State::Tracked && to.state == State::Tracked;
            const int side = std::max(sideOf(bones[b].first), sideOf(bones[b].second));
            const Rgb c = colorOf(side);
            const float certainty = std::clamp(std::min(from.confidence, to.confidence), 0.0f, 1.0f);
            const int alpha = solid ? static_cast<int>(120.0f + 135.0f * certainty) : 90;
            DrawLine(from.pixelX * scaleX, from.pixelY * scaleY, to.pixelX * scaleX, to.pixelY * scaleY,
                     c.r, c.g, c.b, alpha, solid && certainty >= 0.55f ? 3 : (solid ? 2 : 1));
        }

        for (int j = 0; j < SkeletonEstimator::JointCount; ++j) {
            const auto type = static_cast<JT>(j);
            if (!SkeletonEstimator::IsEstimated(type)) continue;
            const auto& joint = skeleton.joints[static_cast<size_t>(j)];
            if (joint.state == State::NotTracked) continue;

            const Rgb c = colorOf(sideOf(type));
            const bool solid = joint.state == State::Tracked;
            const float certainty = std::clamp(joint.confidence, 0.0f, 1.0f);
            const int size = solid ? 5 + static_cast<int>(std::lround(6.0f * certainty)) : 7;
            SDL_SetRenderDrawBlendMode(renderer, solid ? SDL_BLENDMODE_NONE : SDL_BLENDMODE_BLEND);
            SDL_Rect dot = { static_cast<int>(std::lround(joint.pixelX * scaleX)) - size / 2,
                             static_cast<int>(std::lround(joint.pixelY * scaleY)) - size / 2, size, size };
            if (solid) {
                SDL_SetRenderDrawColor(renderer, c.r, c.g, c.b, 255);
                SDL_RenderFillRect(renderer, &dot);
                SDL_SetRenderDrawColor(renderer, 20, 20, 20, 255);
                SDL_Rect core = { dot.x + size / 2 - 1, dot.y + size / 2 - 1, 3, 3 };
                SDL_RenderFillRect(renderer, &core);
            } else if (joint.source == SkeletonEstimator::Source::Occluded) {
                SDL_SetRenderDrawColor(renderer, c.r, c.g, c.b, 230);
                SDL_RenderDrawRect(renderer, &dot);
            } else if (joint.source == SkeletonEstimator::Source::Contradicted) {
                SDL_SetRenderDrawColor(renderer, 255, 60, 60, 200);
                SDL_Rect small = { dot.x + 1, dot.y + 1, size - 2, size - 2 };
                SDL_RenderFillRect(renderer, &small);
            } else {
                SDL_SetRenderDrawColor(renderer, c.r, c.g, c.b, 110);
                SDL_RenderFillRect(renderer, &dot);
            }
        }
        if (handsEnabled) {
            const float averageScale = 0.5f * (scaleX + scaleY);
            const int radius = std::clamp(static_cast<int>(std::lround(8.0f * averageScale)), 7, 22);
            for (int side = 0; side < 2; ++side) {
                const auto& hand = side == 0 ? skeleton.leftHand : skeleton.rightHand;
                const auto& joint = skeleton.joints[static_cast<size_t>(side == 0 ? JT::HandLeft : JT::HandRight)];
                if (joint.state == State::NotTracked) continue;
                uint8_t r = 0, g = 0, b = 0;
                HandColour(hand.state, hand.confidence, r, g, b);
                const int cx = static_cast<int>(std::lround(joint.pixelX * scaleX));
                const int cy = static_cast<int>(std::lround(joint.pixelY * scaleY));
                SDL_SetRenderDrawBlendMode(renderer, SDL_BLENDMODE_NONE);
                SDL_SetRenderDrawColor(renderer, 15, 15, 15, 255);
                FillDisc(renderer, cx, cy, radius + 3);
                SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
                FillDisc(renderer, cx, cy, radius + 1);
                SDL_SetRenderDrawColor(renderer, r, g, b, 255);
                FillDisc(renderer, cx, cy, radius);
            }
        }
        const auto& head = skeleton.joints[static_cast<size_t>(JT::Head)];
        if (head.state != State::NotTracked) {
            Rgb c = { 255, 220, 40 };
            if (skeleton.motion.facing == SkeletonEstimator::Facing::Toward && !skeleton.motion.turning) c = { 60, 220, 90 };
            else if (skeleton.motion.facing == SkeletonEstimator::Facing::Away && !skeleton.motion.turning) c = { 80, 120, 255 };
            SDL_SetRenderDrawBlendMode(renderer, SDL_BLENDMODE_NONE);
            SDL_SetRenderDrawColor(renderer, c.r, c.g, c.b, 255);
            SDL_Rect marker = { static_cast<int>(std::lround(head.pixelX * scaleX)) - 7,
                                static_cast<int>(std::lround((head.pixelY - 38.0f) * scaleY)) - 7, 14, 14 };
            SDL_RenderFillRect(renderer, &marker);
        }
    }
}

void PreviewWindow::Render() {
    if (!open || renderer == nullptr) return;

    SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255);
    SDL_RenderClear(renderer);
    RenderDepthView();
    SDL_RenderPresent(renderer);
}
