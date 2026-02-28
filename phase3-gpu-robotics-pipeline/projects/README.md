# Phase 3 Projects — GPU Perception System

> **Build a complete GPU-accelerated perception pipeline for a robot.**

---

## Project: Real-Time Object Detection Pipeline

```
USB Camera → V4L2 Capture → GPU Preprocessing → ONNX Inference → Detections
   30 fps       YUYV→RGB     Resize+Normalize    YOLOv8-nano    Bounding Boxes
                                0.2 ms              3 ms           + NMS
```

### `detection_pipeline.hip`

```cpp
/*
 * detection_pipeline.hip — Complete GPU Object Detection Pipeline
 *
 * This project ties everything from Phase 3 together:
 * - Camera capture (section 03)
 * - GPU preprocessing (section 02)
 * - ONNX inference (section 04)
 * - Optimization techniques (section 05)
 *
 * Compile:
 *   hipcc detection_pipeline.hip -o detection_pipeline \
 *       -I/opt/rocm/include -L/opt/rocm/lib \
 *       `pkg-config --cflags --libs opencv4`
 *
 * Run:
 *   ./detection_pipeline yolov8n.onnx /dev/video0
 */

#include <hip/hip_runtime.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <chrono>
#include <vector>
#include <algorithm>

#define CHECK_HIP(cmd) do { \
    hipError_t e = cmd; \
    if (e != hipSuccess) { \
        fprintf(stderr, "HIP Error: %s at %s:%d\n", \
                hipGetErrorString(e), __FILE__, __LINE__); \
        exit(1); \
    } \
} while(0)

/* ──────────────── GPU Preprocessing Kernels ──────────────── */

// Convert YUYV (packed) to RGB planar
__global__ void yuyv_to_rgb(const uint8_t *yuyv, float *rgb,
                             int width, int height)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= width || y >= height) return;

    int pair_idx = (y * width + x) / 2;
    int yuyv_offset = pair_idx * 4;
    int is_odd = x & 1;

    float Y = (float)yuyv[yuyv_offset + (is_odd ? 2 : 0)];
    float U = (float)yuyv[yuyv_offset + 1] - 128.0f;
    float V = (float)yuyv[yuyv_offset + 3] - 128.0f;

    float R = Y + 1.402f * V;
    float G = Y - 0.344136f * U - 0.714136f * V;
    float B = Y + 1.772f * U;

    int pixel = y * width + x;
    int total = width * height;
    rgb[pixel]             = fminf(fmaxf(R, 0.0f), 255.0f);
    rgb[total + pixel]     = fminf(fmaxf(G, 0.0f), 255.0f);
    rgb[2 * total + pixel] = fminf(fmaxf(B, 0.0f), 255.0f);
}

// Resize using bilinear interpolation (CHW format)
__global__ void resize_bilinear_chw(const float *src, float *dst,
                                     int src_w, int src_h,
                                     int dst_w, int dst_h)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= dst_w || y >= dst_h) return;

    float scale_x = (float)src_w / dst_w;
    float scale_y = (float)src_h / dst_h;

    float src_x = (x + 0.5f) * scale_x - 0.5f;
    float src_y = (y + 0.5f) * scale_y - 0.5f;

    int x0 = (int)floorf(src_x);
    int y0 = (int)floorf(src_y);
    int x1 = min(x0 + 1, src_w - 1);
    int y1 = min(y0 + 1, src_h - 1);
    x0 = max(x0, 0);
    y0 = max(y0, 0);

    float fx = src_x - x0;
    float fy = src_y - y0;

    int src_total = src_w * src_h;
    int dst_total = dst_w * dst_h;

    for (int c = 0; c < 3; c++) {
        float v00 = src[c * src_total + y0 * src_w + x0];
        float v01 = src[c * src_total + y0 * src_w + x1];
        float v10 = src[c * src_total + y1 * src_w + x0];
        float v11 = src[c * src_total + y1 * src_w + x1];

        float val = v00 * (1-fx) * (1-fy) +
                    v01 * fx * (1-fy) +
                    v10 * (1-fx) * fy +
                    v11 * fx * fy;

        dst[c * dst_total + y * dst_w + x] = val;
    }
}

// Normalize: [0,255] → ImageNet-standardized CHW
__global__ void normalize_imagenet(float *data, int width, int height)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= width || y >= height) return;

    const float mean[3] = {0.485f * 255.0f, 0.456f * 255.0f, 0.406f * 255.0f};
    const float inv_std[3] = {1.0f / (0.229f * 255.0f),
                               1.0f / (0.224f * 255.0f),
                               1.0f / (0.225f * 255.0f)};

    int pixel = y * width + x;
    int total = width * height;

    for (int c = 0; c < 3; c++) {
        int idx = c * total + pixel;
        data[idx] = (data[idx] - mean[c]) * inv_std[c];
    }
}

/* ──────────────── Detection Structures ──────────────── */

struct Detection {
    float x1, y1, x2, y2;  // Bounding box
    float confidence;
    int class_id;
};

/* ──────────────── Non-Maximum Suppression (CPU) ──────────────── */

float iou(const Detection &a, const Detection &b)
{
    float ix1 = fmaxf(a.x1, b.x1);
    float iy1 = fmaxf(a.y1, b.y1);
    float ix2 = fminf(a.x2, b.x2);
    float iy2 = fminf(a.y2, b.y2);

    float inter_w = fmaxf(0.0f, ix2 - ix1);
    float inter_h = fmaxf(0.0f, iy2 - iy1);
    float inter = inter_w * inter_h;

    float area_a = (a.x2 - a.x1) * (a.y2 - a.y1);
    float area_b = (b.x2 - b.x1) * (b.y2 - b.y1);

    return inter / (area_a + area_b - inter + 1e-6f);
}

std::vector<Detection> nms(std::vector<Detection> &dets, float iou_thresh)
{
    std::sort(dets.begin(), dets.end(),
              [](const Detection &a, const Detection &b) {
                  return a.confidence > b.confidence;
              });

    std::vector<Detection> result;
    std::vector<bool> suppressed(dets.size(), false);

    for (size_t i = 0; i < dets.size(); i++) {
        if (suppressed[i]) continue;
        result.push_back(dets[i]);

        for (size_t j = i + 1; j < dets.size(); j++) {
            if (suppressed[j]) continue;
            if (dets[i].class_id == dets[j].class_id &&
                iou(dets[i], dets[j]) > iou_thresh) {
                suppressed[j] = true;
            }
        }
    }

    return result;
}

/* ──────────────── Pipeline Class ──────────────── */

class DetectionPipeline {
public:
    int cam_w, cam_h;       // Camera resolution
    int model_w, model_h;   // Model input resolution
    hipStream_t stream;

    // GPU buffers
    uint8_t *d_yuyv;        // Raw camera frame
    float   *d_rgb;         // RGB planar
    float   *d_resized;     // Resized for model
    float   *d_input;       // Normalized model input

    // Timing
    hipEvent_t ev_start, ev_preprocess, ev_end;

    DetectionPipeline(int cw, int ch, int mw, int mh)
        : cam_w(cw), cam_h(ch), model_w(mw), model_h(mh)
    {
        CHECK_HIP(hipStreamCreate(&stream));
        CHECK_HIP(hipEventCreate(&ev_start));
        CHECK_HIP(hipEventCreate(&ev_preprocess));
        CHECK_HIP(hipEventCreate(&ev_end));

        // Allocate GPU buffers
        CHECK_HIP(hipMalloc(&d_yuyv, cam_w * cam_h * 2));
        CHECK_HIP(hipMalloc(&d_rgb, cam_w * cam_h * 3 * sizeof(float)));
        CHECK_HIP(hipMalloc(&d_resized, model_w * model_h * 3 * sizeof(float)));
        CHECK_HIP(hipMalloc(&d_input, model_w * model_h * 3 * sizeof(float)));

        printf("Pipeline initialized:\n");
        printf("  Camera: %d×%d YUYV\n", cam_w, cam_h);
        printf("  Model:  %d×%d CHW float32\n", model_w, model_h);
    }

    ~DetectionPipeline()
    {
        hipFree(d_yuyv); hipFree(d_rgb);
        hipFree(d_resized); hipFree(d_input);
        hipEventDestroy(ev_start);
        hipEventDestroy(ev_preprocess);
        hipEventDestroy(ev_end);
        hipStreamDestroy(stream);
    }

    // Run GPU preprocessing (returns pointer to d_input)
    float* preprocess(const uint8_t *h_frame)
    {
        hipEventRecord(ev_start, stream);

        // Upload raw frame to GPU
        hipMemcpyAsync(d_yuyv, h_frame, cam_w * cam_h * 2,
                       hipMemcpyHostToDevice, stream);

        // YUYV → RGB planar
        dim3 block1(16, 16);
        dim3 grid1((cam_w + 15) / 16, (cam_h + 15) / 16);
        yuyv_to_rgb<<<grid1, block1, 0, stream>>>(
            d_yuyv, d_rgb, cam_w, cam_h);

        // Resize
        dim3 block2(16, 16);
        dim3 grid2((model_w + 15) / 16, (model_h + 15) / 16);
        resize_bilinear_chw<<<grid2, block2, 0, stream>>>(
            d_rgb, d_resized, cam_w, cam_h, model_w, model_h);

        // Copy to input buffer + normalize
        hipMemcpyAsync(d_input, d_resized,
                       model_w * model_h * 3 * sizeof(float),
                       hipMemcpyDeviceToDevice, stream);
        normalize_imagenet<<<grid2, block2, 0, stream>>>(
            d_input, model_w, model_h);

        hipEventRecord(ev_preprocess, stream);
        return d_input;
    }

    // Get preprocessing time
    float get_preprocess_ms()
    {
        float ms;
        hipEventSynchronize(ev_preprocess);
        hipEventElapsedTime(&ms, ev_start, ev_preprocess);
        return ms;
    }
};

/* ──────────────── Main ──────────────── */

int main(int argc, char *argv[])
{
    printf("═══════════════════════════════════════════════\n");
    printf("  GPU Object Detection Pipeline\n");
    printf("═══════════════════════════════════════════════\n\n");

    // Print GPU info
    hipDeviceProp_t prop;
    hipGetDeviceProperties(&prop, 0);
    printf("GPU: %s (%d CUs, %zu MB VRAM)\n\n",
           prop.name, prop.multiProcessorCount,
           prop.totalGlobalMem / (1024 * 1024));

    // Create pipeline
    const int CAM_W = 640, CAM_H = 480;
    const int MODEL_W = 640, MODEL_H = 640;  // YOLOv8 input
    DetectionPipeline pipeline(CAM_W, CAM_H, MODEL_W, MODEL_H);

    // Simulate camera frames and benchmark
    printf("\nBenchmarking preprocessing (100 frames)...\n");

    std::vector<uint8_t> fake_frame(CAM_W * CAM_H * 2);
    for (size_t i = 0; i < fake_frame.size(); i++) {
        fake_frame[i] = rand() % 256;
    }

    float total_preprocess_ms = 0;
    const int FRAMES = 100;

    for (int f = 0; f < FRAMES; f++) {
        pipeline.preprocess(fake_frame.data());
        float ms = pipeline.get_preprocess_ms();
        total_preprocess_ms += ms;

        if ((f + 1) % 25 == 0) {
            printf("  Frame %3d: preprocess = %.2f ms\n", f + 1, ms);
        }
    }

    float avg_ms = total_preprocess_ms / FRAMES;
    printf("\nPreprocessing Performance:\n");
    printf("  Average: %.2f ms/frame\n", avg_ms);
    printf("  Max FPS: %.0f (preprocessing only)\n", 1000.0f / avg_ms);

    // Simulated detection output
    printf("\n--- Simulated Detection Results ---\n");
    std::vector<Detection> detections = {
        {100, 50, 200, 300, 0.92f, 0},   // person
        {300, 100, 450, 350, 0.87f, 0},  // person
        {320, 120, 440, 340, 0.45f, 0},  // person (overlapping)
        {500, 200, 600, 400, 0.78f, 2},  // car
    };

    // Apply NMS
    auto final_dets = nms(detections, 0.5f);
    printf("Before NMS: %zu detections\n", detections.size());
    printf("After NMS:  %zu detections\n", final_dets.size());

    for (const auto &d : final_dets) {
        printf("  [%.0f,%.0f,%.0f,%.0f] class=%d conf=%.2f\n",
               d.x1, d.y1, d.x2, d.y2, d.class_id, d.confidence);
    }

    printf("\n✓ Pipeline complete!\n");
    return 0;
}
```

---

## Project Extensions

### Extension 1: Add Object Tracking
After detection, track objects across frames using a simple IoU-based tracker:
- Assign IDs to detections
- Match detections across frames using IoU
- Track how long each object has been visible

### Extension 2: GPU-Accelerated NMS
Move NMS to the GPU using parallel reduction:
- Sort by confidence (use `hipSort` or custom bitonic sort)
- Compute IoU matrix in parallel
- Parallel suppression scan

### Extension 3: Multi-Camera Pipeline
Run 4 cameras simultaneously:
- Use 4 HIP streams (one per camera)
- Batch preprocessing
- Single batched inference (batch=4)

### Extension 4: ROS 2 Integration
Wrap this pipeline as a ROS 2 component:
- Subscribe to `sensor_msgs/Image`
- Publish `vision_msgs/Detection2DArray`
- Use intra-process communication for zero-copy

---

## Phase 3 Checklist

```
✅ Understand GPU architecture (CUs, wavefronts, LDS)
✅ Write and launch HIP kernels
✅ Manage GPU memory (global, shared, pinned)
✅ Build a camera capture → GPU preprocessing pipeline
✅ Run ONNX models with MIGraphX and ONNX Runtime
✅ Profile with rocprof
✅ Optimize memory coalescing and tiling
✅ Build a complete detection pipeline
```

---

## What's Next

Learn the algorithms that make robots intelligent:

👉 **[Phase 4 — Robotics Algorithms](../../phase4-robotics-algorithms/)**
