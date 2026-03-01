# 03 – GPU-Accelerated Camera Pipeline

> **Week 3 | Estimated time: 12-15 hours**  
> **Goal:** Build a real-time camera capture → GPU processing → inference pipeline.

---

## The Complete Pipeline

```
┌────────────┐    DMA      ┌────────────┐   GPU Kernel   ┌────────────┐
│ Camera     │ ──────────→ │ Pinned     │ ─────────────→ │ GPU VRAM   │
│ /dev/video0│  (V4L2)     │ Host Buffer│   hipMemcpy    │            │
└────────────┘             └────────────┘   Async        │  Resize    │
                                                         │  Normalize │
                                                         │  Inference │
                                                         └─────┬──────┘
                                                               │
                                                               ▼
                                                         ┌────────────┐
                                                         │ Results    │
                                                         │ (detections│
                                                         │  poses...) │
                                                         └────────────┘
```

---

## V4L2 Camera Capture (Linux)

### `camera_capture.h`

```cpp
/*
 * camera_capture.h — V4L2 camera capture for GPU pipeline
 *
 * V4L2 = Video4Linux2, the Linux camera API
 * This captures frames and puts them in DMA-able buffers
 * that can be efficiently transferred to GPU.
 */

#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/videodev2.h>

struct CameraBuffer {
    void *start;
    size_t length;
};

class CameraCapture {
public:
    CameraCapture(const char *device = "/dev/video0",
                  int width = 640, int height = 480)
        : fd_(-1), width_(width), height_(height),
          num_buffers_(4), streaming_(false)
    {
        // Open camera device
        fd_ = open(device, O_RDWR);
        if (fd_ < 0) {
            perror("Cannot open camera");
            return;
        }

        // Set format
        struct v4l2_format fmt = {};
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix.width = width;
        fmt.fmt.pix.height = height;
        fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;  // Common USB cam format
        fmt.fmt.pix.field = V4L2_FIELD_NONE;

        if (ioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) {
            perror("Cannot set format");
            return;
        }

        // Actual format may differ from requested
        width_ = fmt.fmt.pix.width;
        height_ = fmt.fmt.pix.height;
        printf("Camera: %dx%d, format: %c%c%c%c\n",
               width_, height_,
               (fmt.fmt.pix.pixelformat) & 0xFF,
               (fmt.fmt.pix.pixelformat >> 8) & 0xFF,
               (fmt.fmt.pix.pixelformat >> 16) & 0xFF,
               (fmt.fmt.pix.pixelformat >> 24) & 0xFF);

        // Request buffers (mmap mode)
        struct v4l2_requestbuffers req = {};
        req.count = num_buffers_;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;

        if (ioctl(fd_, VIDIOC_REQBUFS, &req) < 0) {
            perror("Cannot request buffers");
            return;
        }

        // Memory-map the buffers
        buffers_ = new CameraBuffer[req.count];
        for (unsigned i = 0; i < req.count; i++) {
            struct v4l2_buffer buf = {};
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = i;

            ioctl(fd_, VIDIOC_QUERYBUF, &buf);

            buffers_[i].length = buf.length;
            buffers_[i].start = mmap(NULL, buf.length,
                                      PROT_READ | PROT_WRITE,
                                      MAP_SHARED, fd_, buf.m.offset);
        }
    }

    ~CameraCapture() {
        stop();
        if (buffers_) {
            for (int i = 0; i < num_buffers_; i++) {
                if (buffers_[i].start)
                    munmap(buffers_[i].start, buffers_[i].length);
            }
            delete[] buffers_;
        }
        if (fd_ >= 0) close(fd_);
    }

    bool start() {
        // Queue all buffers
        for (int i = 0; i < num_buffers_; i++) {
            struct v4l2_buffer buf = {};
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = i;
            ioctl(fd_, VIDIOC_QBUF, &buf);
        }

        // Start streaming
        enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (ioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
            perror("Cannot start streaming");
            return false;
        }
        streaming_ = true;
        return true;
    }

    void stop() {
        if (streaming_) {
            enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            ioctl(fd_, VIDIOC_STREAMOFF, &type);
            streaming_ = false;
        }
    }

    // Capture one frame (blocking)
    // Returns pointer to frame data and its size
    const void *capture_frame(size_t *out_size) {
        struct v4l2_buffer buf = {};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;

        // Dequeue (blocks until frame is ready)
        if (ioctl(fd_, VIDIOC_DQBUF, &buf) < 0) {
            perror("Cannot dequeue buffer");
            return nullptr;
        }

        *out_size = buf.bytesused;
        const void *data = buffers_[buf.index].start;

        // NOTE: Caller must copy/process data before calling capture_frame() again.
        // Re-queue the buffer so driver can refill it for next capture.
        ioctl(fd_, VIDIOC_QBUF, &buf);

        return data;
    }

    int width() const { return width_; }
    int height() const { return height_; }

private:
    int fd_;
    int width_, height_;
    int num_buffers_;
    bool streaming_;
    CameraBuffer *buffers_;
};
```

---

## GPU Camera Pipeline

### `gpu_camera_pipeline.hip`

```cpp
/*
 * gpu_camera_pipeline.hip — Complete GPU camera processing pipeline
 *
 * Pipeline stages (all on GPU):
 *   1. YUYV → RGB conversion (camera native format)
 *   2. Resize to 224×224 (neural network input)
 *   3. Normalize to float32 (ImageNet normalization)
 *
 * All stages use async streams for maximum throughput.
 */

#include <hip/hip_runtime.h>
#include <cstdio>
#include <cstdlib>
#include <chrono>

#define CHECK_HIP(call) do { hipError_t e = call; if (e != hipSuccess) { \
    fprintf(stderr, "HIP error: %s\n", hipGetErrorString(e)); exit(1); } } while(0)

// ── Stage 1: YUYV → RGB (camera format conversion) ──
__global__ void yuyv_to_rgb(
    const unsigned char *yuyv,   // Input: YUYV packed
    unsigned char *rgb,          // Output: RGB
    int width, int height)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;

    if (x < width && y < height) {
        // YUYV packs 2 pixels in 4 bytes: Y0 U Y1 V
        int pair_x = x / 2;
        int yuyv_idx = (y * width / 2 + pair_x) * 4;

        int Y, U, V;
        if (x % 2 == 0) {
            Y = yuyv[yuyv_idx];
            U = yuyv[yuyv_idx + 1];
            V = yuyv[yuyv_idx + 3];
        } else {
            Y = yuyv[yuyv_idx + 2];
            U = yuyv[yuyv_idx + 1];
            V = yuyv[yuyv_idx + 3];
        }

        // YUV → RGB conversion
        int C = Y - 16;
        int D = U - 128;
        int E = V - 128;

        int R = (298 * C + 409 * E + 128) >> 8;
        int G = (298 * C - 100 * D - 208 * E + 128) >> 8;
        int B = (298 * C + 516 * D + 128) >> 8;

        int rgb_idx = (y * width + x) * 3;
        rgb[rgb_idx]     = (unsigned char)max(0, min(255, R));
        rgb[rgb_idx + 1] = (unsigned char)max(0, min(255, G));
        rgb[rgb_idx + 2] = (unsigned char)max(0, min(255, B));
    }
}

// ── Stage 2: Resize (bilinear interpolation) ──
__global__ void resize_bilinear(
    const unsigned char *src, int src_w, int src_h,
    unsigned char *dst, int dst_w, int dst_h)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;

    if (x < dst_w && y < dst_h) {
        float sx = (float)x * src_w / dst_w;
        float sy = (float)y * src_h / dst_h;
        int x0 = (int)sx, y0 = (int)sy;
        int x1 = min(x0 + 1, src_w - 1);
        int y1 = min(y0 + 1, src_h - 1);
        float fx = sx - x0, fy = sy - y0;

        for (int c = 0; c < 3; c++) {
            float val =
                src[(y0 * src_w + x0) * 3 + c] * (1-fx) * (1-fy) +
                src[(y0 * src_w + x1) * 3 + c] * fx * (1-fy) +
                src[(y1 * src_w + x0) * 3 + c] * (1-fx) * fy +
                src[(y1 * src_w + x1) * 3 + c] * fx * fy;
            dst[(y * dst_w + x) * 3 + c] = (unsigned char)val;
        }
    }
}

// ── Stage 3: Normalize HWC uint8 → CHW float32 ──
__global__ void normalize_for_inference(
    const unsigned char *input,  // HWC uint8
    float *output,               // CHW float32
    int width, int height)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;

    // ImageNet normalization constants
    const float mean[] = {0.485f, 0.456f, 0.406f};
    const float std_dev[] = {0.229f, 0.224f, 0.225f};

    if (x < width && y < height) {
        for (int c = 0; c < 3; c++) {
            int in_idx = (y * width + x) * 3 + c;
            int out_idx = c * height * width + y * width + x;
            output[out_idx] = (input[in_idx] / 255.0f - mean[c]) / std_dev[c];
        }
    }
}

// ═══════════════════════════════════════════════════════════
// Pipeline Manager
// ═══════════════════════════════════════════════════════════
struct PipelineConfig {
    int src_width = 640;
    int src_height = 480;
    int dst_width = 224;     // Neural network input size
    int dst_height = 224;
};

class GPUCameraPipeline {
public:
    GPUCameraPipeline(const PipelineConfig &config) : config_(config)
    {
        size_t yuyv_size = config.src_width * config.src_height * 2;
        size_t rgb_size = config.src_width * config.src_height * 3;
        size_t resized_size = config.dst_width * config.dst_height * 3;
        size_t normalized_size = config.dst_width * config.dst_height * 3 * sizeof(float);

        // Allocate pinned host buffer (for fast CPU→GPU transfer)
        CHECK_HIP(hipHostMalloc(&h_yuyv_, yuyv_size));

        // Allocate GPU buffers
        CHECK_HIP(hipMalloc(&d_yuyv_, yuyv_size));
        CHECK_HIP(hipMalloc(&d_rgb_, rgb_size));
        CHECK_HIP(hipMalloc(&d_resized_, resized_size));
        CHECK_HIP(hipMalloc(&d_normalized_, normalized_size));

        // Create stream for async operations
        CHECK_HIP(hipStreamCreate(&stream_));

        // Create events for timing
        CHECK_HIP(hipEventCreate(&start_));
        CHECK_HIP(hipEventCreate(&stop_));

        printf("GPU Pipeline initialized:\n");
        printf("  Input:  %dx%d YUYV\n", config.src_width, config.src_height);
        printf("  Output: %dx%d CHW float32\n", config.dst_width, config.dst_height);
    }

    ~GPUCameraPipeline() {
        hipHostFree(h_yuyv_);
        hipFree(d_yuyv_);
        hipFree(d_rgb_);
        hipFree(d_resized_);
        hipFree(d_normalized_);
        hipStreamDestroy(stream_);
        hipEventDestroy(start_);
        hipEventDestroy(stop_);
    }

    // Process one frame: returns pointer to GPU float tensor (CHW)
    float *process(const void *camera_data, size_t data_size)
    {
        hipEventRecord(start_, stream_);

        // 1. Copy camera data to pinned host buffer, then to GPU
        memcpy(h_yuyv_, camera_data, data_size);
        hipMemcpyAsync(d_yuyv_, h_yuyv_, data_size,
                       hipMemcpyHostToDevice, stream_);

        // 2. YUYV → RGB on GPU
        dim3 block(16, 16);
        dim3 grid_src((config_.src_width + 15) / 16,
                      (config_.src_height + 15) / 16);
        yuyv_to_rgb<<<grid_src, block, 0, stream_>>>(
            d_yuyv_, d_rgb_, config_.src_width, config_.src_height);

        // 3. Resize to network input size
        dim3 grid_dst((config_.dst_width + 15) / 16,
                      (config_.dst_height + 15) / 16);
        resize_bilinear<<<grid_dst, block, 0, stream_>>>(
            d_rgb_, config_.src_width, config_.src_height,
            d_resized_, config_.dst_width, config_.dst_height);

        // 4. Normalize to float32
        normalize_for_inference<<<grid_dst, block, 0, stream_>>>(
            d_resized_, d_normalized_,
            config_.dst_width, config_.dst_height);

        hipEventRecord(stop_, stream_);
        hipEventSynchronize(stop_);

        float ms;
        hipEventElapsedTime(&ms, start_, stop_);
        last_latency_ms_ = ms;

        return d_normalized_;
    }

    float last_latency_ms() const { return last_latency_ms_; }

private:
    PipelineConfig config_;
    unsigned char *h_yuyv_;
    unsigned char *d_yuyv_, *d_rgb_, *d_resized_;
    float *d_normalized_;
    hipStream_t stream_;
    hipEvent_t start_, stop_;
    float last_latency_ms_ = 0;
};


int main()
{
    printf("=== GPU Camera Pipeline Demo ===\n\n");

    PipelineConfig config;
    config.src_width = 640;
    config.src_height = 480;
    config.dst_width = 224;
    config.dst_height = 224;

    GPUCameraPipeline pipeline(config);

    // Simulate camera frames
    size_t yuyv_size = config.src_width * config.src_height * 2;
    unsigned char *fake_frame = (unsigned char *)malloc(yuyv_size);
    memset(fake_frame, 128, yuyv_size);

    // Warmup
    for (int i = 0; i < 10; i++) {
        pipeline.process(fake_frame, yuyv_size);
    }

    // Benchmark
    float total_ms = 0;
    const int FRAMES = 100;
    for (int i = 0; i < FRAMES; i++) {
        pipeline.process(fake_frame, yuyv_size);
        total_ms += pipeline.last_latency_ms();
    }

    printf("\nBenchmark: %d frames\n", FRAMES);
    printf("Average pipeline latency: %.2f ms\n", total_ms / FRAMES);
    printf("Throughput: %.0f fps\n", 1000.0f / (total_ms / FRAMES));
    printf("\nPipeline: YUYV→RGB→Resize(224×224)→Normalize(CHW float)\n");
    printf("Output is ready for neural network inference!\n");

    free(fake_frame);
    return 0;
}
```

---

## Exercises

### Exercise 1: Double Buffering
Implement double buffering so the GPU processes frame N while the camera captures frame N+1.

### Exercise 2: Multi-Camera
Support 2 cameras simultaneously. Use 2 GPU streams, one per camera.

### Exercise 3: ROS 2 Integration
Wrap `GPUCameraPipeline` in a ROS 2 component node. Subscribe to `sensor_msgs/Image`, process on GPU, publish the normalized tensor as a custom message.

---

## What's Next

Run neural network inference on the processed frames:

👉 **[04 – ONNX Inference](../04-onnx-inference/)**
