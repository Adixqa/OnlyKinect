#ifdef ONLYKINECT_CUDA
#include "CudaAccel.h"

#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <mutex>

#ifdef ONLYKINECT_CUDA_EMULATION
#include "cuda_runtime.h"
#define OK_LAUNCH(kernel, blocks, threads, ...) do { \
        const unsigned okBlocks = static_cast<unsigned>(blocks), okThreads = static_cast<unsigned>(threads); \
        blockDim.x = okThreads; gridDim.x = okBlocks; \
        for (unsigned okB = 0; okB < okBlocks; ++okB) for (unsigned okT = 0; okT < okThreads; ++okT) { blockIdx.x = okB; threadIdx.x = okT; kernel(__VA_ARGS__); } \
    } while (0)
#else
#include <cuda_runtime.h>
#define OK_LAUNCH(kernel, blocks, threads, ...) kernel<<<(blocks), (threads)>>>(__VA_ARGS__)
#endif

namespace {
    const int kThreads = 256;
    const int kMaxIterations = 400;

    __device__ int FindRoot(const int* parent, int cell) {
        int current = cell;
        int next = parent[current];
        while (next != current) {
            current = next;
            next = parent[current];
        }
        return current;
    }

    __global__ void InitKernel(int count, const int* cellPoint, int* parent) {
        const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
        if (i >= count) return;
        parent[i] = cellPoint[i] >= 0 ? i : -1;
    }

    __global__ void HookKernel(int gridWidth, int gridHeight, int reach, const int* cellPoint, const float* x, const float* y, const float* z,
                               float joinBase, float joinGrowth, float joinScale, int* parent, int* changed) {
        const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
        if (i >= gridWidth * gridHeight || cellPoint[i] < 0) return;
        const int gx = i % gridWidth, gy = i / gridWidth;
        for (int offsetY = 0; offsetY <= reach; ++offsetY) {
            for (int offsetX = -reach; offsetX <= reach; ++offsetX) {
                if (offsetY == 0 && offsetX <= 0) continue;
                const int nextX = gx + offsetX, nextY = gy + offsetY;
                if (nextX < 0 || nextY < 0 || nextX >= gridWidth || nextY >= gridHeight) continue;
                const int next = nextY * gridWidth + nextX;
                if (cellPoint[next] < 0) continue;

                const float averageDepthM = (z[i] + z[next]) * 0.0005f;
                const float joinLimit = joinScale * (joinBase + joinGrowth * (averageDepthM * averageDepthM));
                const float dx = x[i] - x[next], dy = y[i] - y[next], dz = z[i] - z[next];
                const float distance = sqrtf(dx * dx + dy * dy + dz * dz);
                if (distance > joinLimit) continue;

                const int rootA = FindRoot(parent, i);
                const int rootB = FindRoot(parent, next);
                if (rootA == rootB) continue;
                const int high = rootA > rootB ? rootA : rootB;
                const int low = rootA > rootB ? rootB : rootA;
                atomicMin(&parent[high], low);
                *changed = 1;
            }
        }
    }

    __global__ void CompressKernel(int count, int* parent) {
        const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
        if (i >= count || parent[i] < 0) return;
        parent[i] = FindRoot(parent, i);
    }

    struct Gpu {
        std::mutex lock;
        bool checked = false;
        bool usable = false;
        char name[256] = "";
        int capacity = 0;
        int* cellPoint = nullptr;
        float* x = nullptr;
        float* y = nullptr;
        float* z = nullptr;
        int* parent = nullptr;
        int* changed = nullptr;
    };
    Gpu& State() {
        static Gpu gpu;
        return gpu;
    }

    void Release(Gpu& gpu) {
        cudaFree(gpu.cellPoint); cudaFree(gpu.x); cudaFree(gpu.y); cudaFree(gpu.z); cudaFree(gpu.parent); cudaFree(gpu.changed);
        gpu.cellPoint = nullptr; gpu.x = gpu.y = gpu.z = nullptr; gpu.parent = nullptr; gpu.changed = nullptr;
        gpu.capacity = 0;
    }

    bool Reserve(Gpu& gpu, int count) {
        if (count <= gpu.capacity) return true;
        Release(gpu);
        const size_t bytes = static_cast<size_t>(count) * sizeof(float);
        if (cudaMalloc(reinterpret_cast<void**>(&gpu.cellPoint), bytes) != cudaSuccess ||
            cudaMalloc(reinterpret_cast<void**>(&gpu.x), bytes) != cudaSuccess ||
            cudaMalloc(reinterpret_cast<void**>(&gpu.y), bytes) != cudaSuccess ||
            cudaMalloc(reinterpret_cast<void**>(&gpu.z), bytes) != cudaSuccess ||
            cudaMalloc(reinterpret_cast<void**>(&gpu.parent), bytes) != cudaSuccess ||
            cudaMalloc(reinterpret_cast<void**>(&gpu.changed), sizeof(int)) != cudaSuccess) {
            Release(gpu);
            return false;
        }
        gpu.capacity = count;
        return true;
    }

    void Check(Gpu& gpu) {
        if (gpu.checked) return;
        gpu.checked = true;
        if (std::getenv("ONLYKINECT_NO_CUDA") != nullptr) return;
        int devices = 0;
        if (cudaGetDeviceCount(&devices) != cudaSuccess || devices <= 0) return;
        cudaDeviceProp properties;
        if (cudaGetDeviceProperties(&properties, 0) != cudaSuccess) return;
        if (cudaFree(nullptr) != cudaSuccess) return;
        std::snprintf(gpu.name, sizeof(gpu.name), "%s", properties.name);
        gpu.usable = true;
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

        const size_t bytes = static_cast<size_t>(count) * sizeof(float);
        if (cudaMemcpy(gpu.cellPoint, cellPoint, bytes, cudaMemcpyHostToDevice) != cudaSuccess ||
            cudaMemcpy(gpu.x, x, bytes, cudaMemcpyHostToDevice) != cudaSuccess ||
            cudaMemcpy(gpu.y, y, bytes, cudaMemcpyHostToDevice) != cudaSuccess ||
            cudaMemcpy(gpu.z, z, bytes, cudaMemcpyHostToDevice) != cudaSuccess) {
            gpu.usable = false;
            return false;
        }

        const int blocks = (count + kThreads - 1) / kThreads;
        OK_LAUNCH(InitKernel, blocks, kThreads, count, gpu.cellPoint, gpu.parent);
        bool converged = false;
        for (int iteration = 0; iteration < kMaxIterations && !converged; ++iteration) {
            int changed = 0;
            if (cudaMemcpy(gpu.changed, &changed, sizeof(int), cudaMemcpyHostToDevice) != cudaSuccess) { gpu.usable = false; return false; }
            OK_LAUNCH(HookKernel, blocks, kThreads, gridWidth, gridHeight, reach, gpu.cellPoint, gpu.x, gpu.y, gpu.z, joinBaseMm, joinGrowthMm, joinScale, gpu.parent, gpu.changed);
            OK_LAUNCH(CompressKernel, blocks, kThreads, count, gpu.parent);
            if (cudaMemcpy(&changed, gpu.changed, sizeof(int), cudaMemcpyDeviceToHost) != cudaSuccess) { gpu.usable = false; return false; }
            converged = changed == 0;
        }
        if (!converged) return false;
        if (cudaMemcpy(rootOut, gpu.parent, bytes, cudaMemcpyDeviceToHost) != cudaSuccess) { gpu.usable = false; return false; }
        return true;
    }
}
#endif
