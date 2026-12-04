#ifdef ONLYKINECT_METAL
#include "CudaAccel.h"

#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>

namespace {
    const int kThreads = 256;
    const int kMaxIterations = 400;

    struct Params {
        int gridWidth;
        int gridHeight;
        int reach;
        int count;
        float joinBase;
        float joinGrowth;
        float joinScale;
    };

    const char* const kShaderHeader = R"MSL(
#include <metal_stdlib>
using namespace metal;
)MSL";

    const char* const kShaderContractOff = "#pragma METAL fp contract(off)\n";

    const char* const kShaderBody = R"MSL(
struct Params {
    int gridWidth;
    int gridHeight;
    int reach;
    int count;
    float joinBase;
    float joinGrowth;
    float joinScale;
};

int FindRoot(device atomic_int* parent, int cell) {
    int current = cell;
    int next = atomic_load_explicit(&parent[current], memory_order_relaxed);
    while (next != current) {
        current = next;
        next = atomic_load_explicit(&parent[current], memory_order_relaxed);
    }
    return current;
}

kernel void InitKernel(constant Params& p [[buffer(0)]],
                       device const int* cellPoint [[buffer(1)]],
                       device atomic_int* parent [[buffer(2)]],
                       uint id [[thread_position_in_grid]]) {
    const int i = int(id);
    if (i >= p.count) return;
    atomic_store_explicit(&parent[i], cellPoint[i] >= 0 ? i : -1, memory_order_relaxed);
}

kernel void HookKernel(constant Params& p [[buffer(0)]],
                       device const int* cellPoint [[buffer(1)]],
                       device const float* x [[buffer(2)]],
                       device const float* y [[buffer(3)]],
                       device const float* z [[buffer(4)]],
                       device atomic_int* parent [[buffer(5)]],
                       device atomic_int* changed [[buffer(6)]],
                       uint id [[thread_position_in_grid]]) {
    const int i = int(id);
    if (i >= p.count || cellPoint[i] < 0) return;
    const int gx = i % p.gridWidth;
    const int gy = i / p.gridWidth;
    for (int offsetY = 0; offsetY <= p.reach; ++offsetY) {
        for (int offsetX = -p.reach; offsetX <= p.reach; ++offsetX) {
            if (offsetY == 0 && offsetX <= 0) continue;
            const int nextX = gx + offsetX;
            const int nextY = gy + offsetY;
            if (nextX < 0 || nextY < 0 || nextX >= p.gridWidth || nextY >= p.gridHeight) continue;
            const int next = nextY * p.gridWidth + nextX;
            if (cellPoint[next] < 0) continue;

            const float averageDepthM = (z[i] + z[next]) * 0.0005f;
            const float joinLimit = p.joinScale * (p.joinBase + p.joinGrowth * (averageDepthM * averageDepthM));
            const float dx = x[i] - x[next];
            const float dy = y[i] - y[next];
            const float dz = z[i] - z[next];
            const float distance = precise::sqrt(dx * dx + dy * dy + dz * dz);
            if (distance > joinLimit) continue;

            const int rootA = FindRoot(parent, i);
            const int rootB = FindRoot(parent, next);
            if (rootA == rootB) continue;
            const int high = rootA > rootB ? rootA : rootB;
            const int low = rootA > rootB ? rootB : rootA;
            atomic_fetch_min_explicit(&parent[high], low, memory_order_relaxed);
            atomic_store_explicit(changed, 1, memory_order_relaxed);
        }
    }
}

kernel void CompressKernel(constant Params& p [[buffer(0)]],
                           device atomic_int* parent [[buffer(1)]],
                           uint id [[thread_position_in_grid]]) {
    const int i = int(id);
    if (i >= p.count) return;
    if (atomic_load_explicit(&parent[i], memory_order_relaxed) < 0) return;
    atomic_store_explicit(&parent[i], FindRoot(parent, i), memory_order_relaxed);
}
)MSL";

    struct Gpu {
        std::mutex lock;
        bool checked = false;
        bool usable = false;
        char name[256] = "";
        int capacity = 0;
        id<MTLDevice> device = nil;
        id<MTLCommandQueue> queue = nil;
        id<MTLComputePipelineState> initPipeline = nil;
        id<MTLComputePipelineState> hookPipeline = nil;
        id<MTLComputePipelineState> compressPipeline = nil;
        id<MTLBuffer> cellPoint = nil;
        id<MTLBuffer> x = nil;
        id<MTLBuffer> y = nil;
        id<MTLBuffer> z = nil;
        id<MTLBuffer> parent = nil;
        id<MTLBuffer> changed = nil;
        NSUInteger threads = kThreads;
    };

    Gpu& State() {
        static Gpu* gpu = new Gpu();
        return *gpu;
    }

    id<MTLLibrary> Compile(id<MTLDevice> device, bool contractOff) {
        NSString* source = [NSString stringWithFormat:@"%s%s%s", kShaderHeader, contractOff ? kShaderContractOff : "", kShaderBody];
        MTLCompileOptions* options = [[MTLCompileOptions alloc] init];
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
        options.fastMathEnabled = NO;
#pragma clang diagnostic pop
        NSError* error = nil;
        id<MTLLibrary> library = [device newLibraryWithSource:source options:options error:&error];
        if (library == nil && !contractOff && error != nil && std::getenv("ONLYKINECT_METAL_VERBOSE") != nullptr) {
            std::fprintf(stderr, "OnlyKinect: Metal shader compile failed: %s\n", [[error localizedDescription] UTF8String]);
        }
        return library;
    }

    id<MTLComputePipelineState> MakePipeline(id<MTLDevice> device, id<MTLLibrary> library, NSString* name) {
        id<MTLFunction> function = [library newFunctionWithName:name];
        if (function == nil) return nil;
        NSError* error = nil;
        return [device newComputePipelineStateWithFunction:function error:&error];
    }

    void Release(Gpu& gpu) {
        gpu.cellPoint = nil;
        gpu.x = nil;
        gpu.y = nil;
        gpu.z = nil;
        gpu.parent = nil;
        gpu.changed = nil;
        gpu.capacity = 0;
    }

    bool Reserve(Gpu& gpu, int count) {
        if (count <= gpu.capacity) return true;
        Release(gpu);
        const NSUInteger bytes = static_cast<NSUInteger>(count) * sizeof(float);
        gpu.cellPoint = [gpu.device newBufferWithLength:bytes options:MTLResourceStorageModeShared];
        gpu.x = [gpu.device newBufferWithLength:bytes options:MTLResourceStorageModeShared];
        gpu.y = [gpu.device newBufferWithLength:bytes options:MTLResourceStorageModeShared];
        gpu.z = [gpu.device newBufferWithLength:bytes options:MTLResourceStorageModeShared];
        gpu.parent = [gpu.device newBufferWithLength:bytes options:MTLResourceStorageModeShared];
        gpu.changed = [gpu.device newBufferWithLength:sizeof(int) options:MTLResourceStorageModeShared];
        if (gpu.cellPoint == nil || gpu.x == nil || gpu.y == nil || gpu.z == nil || gpu.parent == nil || gpu.changed == nil) {
            Release(gpu);
            return false;
        }
        gpu.capacity = count;
        return true;
    }

    void Check(Gpu& gpu) {
        if (gpu.checked) return;
        gpu.checked = true;
        if (std::getenv("ONLYKINECT_NO_CUDA") != nullptr || std::getenv("ONLYKINECT_NO_METAL") != nullptr) return;
        @autoreleasepool {
            id<MTLDevice> device = MTLCreateSystemDefaultDevice();
            if (device == nil) return;
            id<MTLLibrary> library = Compile(device, true);
            if (library == nil) library = Compile(device, false);
            if (library == nil) return;
            id<MTLComputePipelineState> initPipeline = MakePipeline(device, library, @"InitKernel");
            id<MTLComputePipelineState> hookPipeline = MakePipeline(device, library, @"HookKernel");
            id<MTLComputePipelineState> compressPipeline = MakePipeline(device, library, @"CompressKernel");
            if (initPipeline == nil || hookPipeline == nil || compressPipeline == nil) return;
            id<MTLCommandQueue> queue = [device newCommandQueue];
            if (queue == nil) return;
            NSUInteger threads = kThreads;
            threads = std::min(threads, initPipeline.maxTotalThreadsPerThreadgroup);
            threads = std::min(threads, hookPipeline.maxTotalThreadsPerThreadgroup);
            threads = std::min(threads, compressPipeline.maxTotalThreadsPerThreadgroup);
            if (threads == 0) return;
            gpu.device = device;
            gpu.queue = queue;
            gpu.initPipeline = initPipeline;
            gpu.hookPipeline = hookPipeline;
            gpu.compressPipeline = compressPipeline;
            gpu.threads = threads;
            std::snprintf(gpu.name, sizeof(gpu.name), "%s (Metal)", [[device name] UTF8String]);
            gpu.usable = true;
        }
    }

}

namespace OnlyKinectCuda {
    bool Available() {
        Gpu& gpu = State();
        std::lock_guard<std::mutex> guard(gpu.lock);
        Check(gpu);
        return gpu.usable;
    }

    const char* DeviceName() {
        Gpu& gpu = State();
        std::lock_guard<std::mutex> guard(gpu.lock);
        Check(gpu);
        return gpu.usable ? gpu.name : "";
    }

    bool ConnectedComponents(int gridWidth, int gridHeight, const int* cellPoint, const float* x, const float* y, const float* z,
                             float joinBaseMm, float joinGrowthMm, float joinScale, int reach, int* rootOut) {
        Gpu& gpu = State();
        std::lock_guard<std::mutex> guard(gpu.lock);
        Check(gpu);
        if (!gpu.usable || gridWidth <= 0 || gridHeight <= 0) return false;
        const int count = gridWidth * gridHeight;
        if (!Reserve(gpu, count)) { gpu.usable = false; return false; }

        @autoreleasepool {
            const size_t bytes = static_cast<size_t>(count) * sizeof(float);
            std::memcpy([gpu.cellPoint contents], cellPoint, bytes);
            std::memcpy([gpu.x contents], x, bytes);
            std::memcpy([gpu.y contents], y, bytes);
            std::memcpy([gpu.z contents], z, bytes);

            Params params;
            params.gridWidth = gridWidth;
            params.gridHeight = gridHeight;
            params.reach = reach;
            params.count = count;
            params.joinBase = joinBaseMm;
            params.joinGrowth = joinGrowthMm;
            params.joinScale = joinScale;

            const MTLSize groups = MTLSizeMake((static_cast<NSUInteger>(count) + gpu.threads - 1) / gpu.threads, 1, 1);
            const MTLSize group = MTLSizeMake(gpu.threads, 1, 1);

            bool converged = false;
            for (int iteration = 0; iteration < kMaxIterations && !converged; ++iteration) {
                *static_cast<int*>([gpu.changed contents]) = 0;
                id<MTLCommandBuffer> commands = [gpu.queue commandBuffer];
                if (commands == nil) { gpu.usable = false; return false; }
                id<MTLComputeCommandEncoder> encoder = [commands computeCommandEncoder];
                if (encoder == nil) { gpu.usable = false; return false; }

                if (iteration == 0) {
                    [encoder setComputePipelineState:gpu.initPipeline];
                    [encoder setBytes:&params length:sizeof(params) atIndex:0];
                    [encoder setBuffer:gpu.cellPoint offset:0 atIndex:1];
                    [encoder setBuffer:gpu.parent offset:0 atIndex:2];
                    [encoder dispatchThreadgroups:groups threadsPerThreadgroup:group];
                }

                [encoder setComputePipelineState:gpu.hookPipeline];
                [encoder setBytes:&params length:sizeof(params) atIndex:0];
                [encoder setBuffer:gpu.cellPoint offset:0 atIndex:1];
                [encoder setBuffer:gpu.x offset:0 atIndex:2];
                [encoder setBuffer:gpu.y offset:0 atIndex:3];
                [encoder setBuffer:gpu.z offset:0 atIndex:4];
                [encoder setBuffer:gpu.parent offset:0 atIndex:5];
                [encoder setBuffer:gpu.changed offset:0 atIndex:6];
                [encoder dispatchThreadgroups:groups threadsPerThreadgroup:group];

                [encoder setComputePipelineState:gpu.compressPipeline];
                [encoder setBytes:&params length:sizeof(params) atIndex:0];
                [encoder setBuffer:gpu.parent offset:0 atIndex:1];
                [encoder dispatchThreadgroups:groups threadsPerThreadgroup:group];

                [encoder endEncoding];
                [commands commit];
                [commands waitUntilCompleted];
                if (commands.status != MTLCommandBufferStatusCompleted) { gpu.usable = false; return false; }

                converged = *static_cast<int*>([gpu.changed contents]) == 0;
            }
            if (!converged) return false;
            std::memcpy(rootOut, [gpu.parent contents], bytes);
        }
        return true;
    }
}
#endif
