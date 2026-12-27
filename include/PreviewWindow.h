#ifndef PREVIEWWINDOW_H
#define PREVIEWWINDOW_H

#include "KinectFrames.h"
#include "HumanoidDetector.h"
#include "SkeletonEstimator.h"

#ifndef SDL_MAIN_HANDLED
#define SDL_MAIN_HANDLED
#endif
#include <SDL.h>

#include <atomic>
#include <memory>
#include <mutex>
#include <vector>

class PreviewWindow {
public:
    PreviewWindow();
    ~PreviewWindow();

    bool Init(int windowWidth = 960, int windowHeight = 540);
    void Shutdown();
    
    void PumpEvents();

    bool IsOpen() const;

    void PushDepthFrame(const DepthFrame& frame);
    
    void PushDepthFrame(std::shared_ptr<const DepthFrame> frame);
    
    bool ConsumeRedrawRequest();
    bool ConsumeRecordToggle() { return recordToggle.exchange(false); }
    void SetRecordingStatus(bool recording, int megabytes = 0);
    void PushTrackedPeople(const std::vector<HumanoidDetector::TrackedPerson>& people);
    void PushBodySegmentation(std::shared_ptr<const HumanoidDetector::BodySegmentation> segmentation);
    void PushSkeletons(std::shared_ptr<const std::vector<SkeletonEstimator::Skeleton>> skeletons);
    void SetDepthRange(float minDistanceMm, float maxDistanceMm);

    void Render();

private:
    SDL_Window* window = nullptr;
    SDL_Renderer* renderer = nullptr;
    SDL_Texture* frameTexture = nullptr;

    int textureWidth = 0;
    int textureHeight = 0;

    std::atomic<bool> open{false};
    std::atomic<bool> recordToggle{false};
    bool boxesEnabled = true;
    bool segmentsEnabled = true;
    bool skeletonsEnabled = true;
    bool handsEnabled = true;       

    enum class DepthView { Full, PeopleOnly, Hidden };
    DepthView depthView = DepthView::Full;

    float depthRangeMinMm = 500.0f;
    float depthRangeMaxMm = 4500.0f;

    std::mutex depthMutex;
    std::shared_ptr<const DepthFrame> depthFrame;
    std::atomic<bool> redrawRequested{false};
    bool hasDepthFrame = false;

    std::mutex peopleMutex;
    std::vector<HumanoidDetector::TrackedPerson> trackedPeople;

    std::mutex skeletonMutex;
    std::shared_ptr<const std::vector<SkeletonEstimator::Skeleton>> skeletons;

    std::mutex segmentMutex;
    std::shared_ptr<const HumanoidDetector::BodySegmentation> bodySegmentation;

    std::vector<uint8_t> pixelBuffer;

    void EnsureTexture(int width, int height);
    void RenderDepthView();
    void DrawOverlay(float sourceWidth, float sourceHeight);
    void DrawSkeletons(float sourceWidth, float sourceHeight);
    void DrawLine(float x1, float y1, float x2, float y2, uint8_t r, uint8_t g, uint8_t b, uint8_t a, int thickness);
    void DrawBox(int minX, int minY, int maxX, int maxY, float scaleX, float scaleY,
                uint8_t r = 255, uint8_t g = 255, uint8_t b = 255,
                int lineThickness = 5);
    void GetScale(float sourceWidth, float sourceHeight, float& outScaleX, float& outScaleY) const;
};

#endif 