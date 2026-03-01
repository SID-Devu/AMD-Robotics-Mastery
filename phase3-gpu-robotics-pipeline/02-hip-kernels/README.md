# 02 – HIP Kernel Programming

> **Week 2 | Estimated time: 15-20 hours**  
> **Goal:** Write practical GPU kernels for image processing and robotics.

---

## Image Processing on GPU

Images are the perfect GPU workload: millions of pixels, each processed independently.

```
Image in memory (row-major):

Row 0: [R G B] [R G B] [R G B] [R G B] ...  (width pixels)
Row 1: [R G B] [R G B] [R G B] [R G B] ...
Row 2: [R G B] [R G B] [R G B] [R G B] ...
...
(height rows)

Total memory = width × height × channels × sizeof(type)
640×480 RGB uint8  =   921,600 bytes  (< 1 MB)
1920×1080 RGB uint8 = 6,220,800 bytes  (~6 MB)
```

---

## `image_processing.hip`

```cpp
/*
 * image_processing.hip — GPU image processing kernels
 *
 * Compile: hipcc image_processing.hip -o image_processing
 *
 * Kernels:
 *   1. RGB to Grayscale
 *   2. Image resize (bilinear)
 *   3. Gaussian blur
 *   4. Sobel edge detection
 *   5. Normalize (uint8 → float32, scale to [0,1])
 */

#include <hip/hip_runtime.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <chrono>

#define CHECK_HIP(call) do { hipError_t e = call; if (e != hipSuccess) { \
    fprintf(stderr, "HIP error: %s at %s:%d\n", hipGetErrorString(e), \
    __FILE__, __LINE__); exit(1); } } while(0)

// ═══════════════════════════════════════════════════════════
// Kernel 1: RGB to Grayscale
// ═══════════════════════════════════════════════════════════
__global__ void rgb_to_gray(
    const unsigned char *rgb,    // Input:  W×H×3
    unsigned char *gray,         // Output: W×H
    int width, int height)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;

    if (x < width && y < height) {
        int rgb_idx = (y * width + x) * 3;
        int gray_idx = y * width + x;

        // ITU-R BT.601 standard weights
        float r = rgb[rgb_idx];
        float g = rgb[rgb_idx + 1];
        float b = rgb[rgb_idx + 2];

        gray[gray_idx] = (unsigned char)(0.299f * r + 0.587f * g + 0.114f * b);
    }
}

// ═══════════════════════════════════════════════════════════
// Kernel 2: Bilinear Resize
// ═══════════════════════════════════════════════════════════
__global__ void resize_bilinear(
    const unsigned char *src, int src_w, int src_h,
    unsigned char *dst, int dst_w, int dst_h,
    int channels)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;

    if (x < dst_w && y < dst_h) {
        // Map destination pixel to source coordinates
        float src_x = (float)x * src_w / dst_w;
        float src_y = (float)y * src_h / dst_h;

        // Get four surrounding source pixels
        int x0 = (int)src_x;
        int y0 = (int)src_y;
        int x1 = min(x0 + 1, src_w - 1);
        int y1 = min(y0 + 1, src_h - 1);

        float fx = src_x - x0;  // Fractional part
        float fy = src_y - y0;

        for (int c = 0; c < channels; c++) {
            // Bilinear interpolation
            float p00 = src[(y0 * src_w + x0) * channels + c];
            float p10 = src[(y0 * src_w + x1) * channels + c];
            float p01 = src[(y1 * src_w + x0) * channels + c];
            float p11 = src[(y1 * src_w + x1) * channels + c];

            float val = p00 * (1-fx) * (1-fy) +
                        p10 * fx * (1-fy) +
                        p01 * (1-fx) * fy +
                        p11 * fx * fy;

            dst[(y * dst_w + x) * channels + c] = (unsigned char)val;
        }
    }
}

// ═══════════════════════════════════════════════════════════
// Kernel 3: Gaussian Blur (3×3)
// Uses shared memory (LDS) for performance
// ═══════════════════════════════════════════════════════════
__global__ void gaussian_blur_3x3(
    const unsigned char *input,
    unsigned char *output,
    int width, int height)
{
    // Gaussian 3×3 kernel (sigma ≈ 0.85):
    // [1 2 1]
    // [2 4 2]  / 16
    // [1 2 1]

    // Shared memory tile (including 1-pixel border = "halo")
    const int TILE_W = 16;
    const int TILE_H = 16;
    __shared__ unsigned char tile[TILE_H + 2][TILE_W + 2];

    int x = blockIdx.x * TILE_W + threadIdx.x;
    int y = blockIdx.y * TILE_H + threadIdx.y;

    // Load center pixel into shared memory
    int sx = threadIdx.x + 1;
    int sy = threadIdx.y + 1;
    if (x < width && y < height) {
        tile[sy][sx] = input[y * width + x];
    } else {
        tile[sy][sx] = 0;
    }

    // Load halo pixels (border threads load neighbors)
    if (threadIdx.x == 0 && x > 0)
        tile[sy][0] = input[y * width + (x - 1)];
    if (threadIdx.x == TILE_W - 1 && x + 1 < width)
        tile[sy][TILE_W + 1] = input[y * width + (x + 1)];
    if (threadIdx.y == 0 && y > 0)
        tile[0][sx] = input[(y - 1) * width + x];
    if (threadIdx.y == TILE_H - 1 && y + 1 < height)
        tile[TILE_H + 1][sx] = input[(y + 1) * width + x];

    // Corners
    if (threadIdx.x == 0 && threadIdx.y == 0 && x > 0 && y > 0)
        tile[0][0] = input[(y-1) * width + (x-1)];
    if (threadIdx.x == TILE_W-1 && threadIdx.y == 0 && x+1 < width && y > 0)
        tile[0][TILE_W+1] = input[(y-1) * width + (x+1)];
    if (threadIdx.x == 0 && threadIdx.y == TILE_H-1 && x > 0 && y+1 < height)
        tile[TILE_H+1][0] = input[(y+1) * width + (x-1)];
    if (threadIdx.x == TILE_W-1 && threadIdx.y == TILE_H-1 && x+1 < width && y+1 < height)
        tile[TILE_H+1][TILE_W+1] = input[(y+1) * width + (x+1)];

    __syncthreads();  // ALL threads must finish loading before computing

    // Apply Gaussian kernel
    if (x < width && y < height && x > 0 && y > 0 &&
        x < width - 1 && y < height - 1) {
        int sum = tile[sy-1][sx-1] * 1 + tile[sy-1][sx] * 2 + tile[sy-1][sx+1] * 1 +
                  tile[sy][sx-1]   * 2 + tile[sy][sx]   * 4 + tile[sy][sx+1]   * 2 +
                  tile[sy+1][sx-1] * 1 + tile[sy+1][sx] * 2 + tile[sy+1][sx+1] * 1;
        output[y * width + x] = (unsigned char)(sum / 16);
    }
}

// ═══════════════════════════════════════════════════════════
// Kernel 4: Sobel Edge Detection
// ═══════════════════════════════════════════════════════════
__global__ void sobel_edge(
    const unsigned char *input,
    unsigned char *output,
    int width, int height)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;

    if (x > 0 && x < width - 1 && y > 0 && y < height - 1) {
        // Sobel X kernel:  [-1 0 1]  Sobel Y kernel: [-1 -2 -1]
        //                  [-2 0 2]                   [ 0  0  0]
        //                  [-1 0 1]                   [ 1  2  1]

        int gx = -input[(y-1)*width + (x-1)] + input[(y-1)*width + (x+1)]
               - 2*input[y*width + (x-1)]    + 2*input[y*width + (x+1)]
               - input[(y+1)*width + (x-1)]  + input[(y+1)*width + (x+1)];

        int gy = -input[(y-1)*width + (x-1)] - 2*input[(y-1)*width + x] - input[(y-1)*width + (x+1)]
               + input[(y+1)*width + (x-1)]  + 2*input[(y+1)*width + x]  + input[(y+1)*width + (x+1)];

        int mag = (int)sqrtf((float)(gx * gx + gy * gy));
        output[y * width + x] = (unsigned char)min(mag, 255);
    }
}

// ═══════════════════════════════════════════════════════════
// Kernel 5: Normalize (uint8 → float, [0,1])
// This is what neural networks need as input
// ═══════════════════════════════════════════════════════════
__global__ void normalize_chw(
    const unsigned char *input,  // HWC uint8 [0,255]
    float *output,               // CHW float [0,1]
    int width, int height, int channels,
    const float *mean,           // Per-channel mean
    const float *std)            // Per-channel std
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;

    if (x < width && y < height) {
        for (int c = 0; c < channels; c++) {
            // Input is HWC (height, width, channels)
            int in_idx = (y * width + x) * channels + c;
            // Output is CHW (channels, height, width) — for neural networks
            int out_idx = c * height * width + y * width + x;

            output[out_idx] = (input[in_idx] / 255.0f - mean[c]) / std[c];
        }
    }
}


// ═══════════════════════════════════════════════════════════
// Main: Benchmark all kernels
// ═══════════════════════════════════════════════════════════
int main()
{
    const int WIDTH = 640;
    const int HEIGHT = 480;
    const int CHANNELS = 3;
    const size_t rgb_bytes = WIDTH * HEIGHT * CHANNELS;
    const size_t gray_bytes = WIDTH * HEIGHT;

    printf("GPU Image Processing Kernels\n");
    printf("Image: %dx%d (%zu bytes)\n\n", WIDTH, HEIGHT, rgb_bytes);

    // Create test image on host
    unsigned char *h_rgb = (unsigned char *)malloc(rgb_bytes);
    for (int y = 0; y < HEIGHT; y++) {
        for (int x = 0; x < WIDTH; x++) {
            int idx = (y * WIDTH + x) * 3;
            h_rgb[idx]     = (unsigned char)(x % 256);     // R = horizontal gradient
            h_rgb[idx + 1] = (unsigned char)(y % 256);     // G = vertical gradient
            h_rgb[idx + 2] = (unsigned char)((x + y) % 256); // B = diagonal
        }
    }

    // Allocate GPU memory
    unsigned char *d_rgb, *d_gray, *d_output;
    CHECK_HIP(hipMalloc(&d_rgb, rgb_bytes));
    CHECK_HIP(hipMalloc(&d_gray, gray_bytes));
    CHECK_HIP(hipMalloc(&d_output, gray_bytes));

    CHECK_HIP(hipMemcpy(d_rgb, h_rgb, rgb_bytes, hipMemcpyHostToDevice));

    dim3 block(16, 16);
    dim3 grid((WIDTH + 15) / 16, (HEIGHT + 15) / 16);

    // Events for timing
    hipEvent_t start, stop;
    CHECK_HIP(hipEventCreate(&start));
    CHECK_HIP(hipEventCreate(&stop));
    float ms;

    // ── Kernel 1: RGB to Grayscale ──
    CHECK_HIP(hipEventRecord(start));
    rgb_to_gray<<<grid, block>>>(d_rgb, d_gray, WIDTH, HEIGHT);
    CHECK_HIP(hipEventRecord(stop));
    CHECK_HIP(hipEventSynchronize(stop));
    CHECK_HIP(hipEventElapsedTime(&ms, start, stop));
    printf("RGB → Grayscale: %.3f ms (%.1f Mpixels/s)\n",
           ms, (WIDTH * HEIGHT / 1e6) / (ms / 1e3));

    // ── Kernel 3: Gaussian Blur ──
    CHECK_HIP(hipEventRecord(start));
    gaussian_blur_3x3<<<grid, block>>>(d_gray, d_output, WIDTH, HEIGHT);
    CHECK_HIP(hipEventRecord(stop));
    CHECK_HIP(hipEventSynchronize(stop));
    CHECK_HIP(hipEventElapsedTime(&ms, start, stop));
    printf("Gaussian Blur:   %.3f ms (%.1f Mpixels/s)\n",
           ms, (WIDTH * HEIGHT / 1e6) / (ms / 1e3));

    // ── Kernel 4: Sobel Edge ──
    CHECK_HIP(hipEventRecord(start));
    sobel_edge<<<grid, block>>>(d_gray, d_output, WIDTH, HEIGHT);
    CHECK_HIP(hipEventRecord(stop));
    CHECK_HIP(hipEventSynchronize(stop));
    CHECK_HIP(hipEventElapsedTime(&ms, start, stop));
    printf("Sobel Edge:      %.3f ms (%.1f Mpixels/s)\n",
           ms, (WIDTH * HEIGHT / 1e6) / (ms / 1e3));

    // ── Kernel 2: Resize 640×480 → 224×224 ──
    const int DST_W = 224, DST_H = 224;
    unsigned char *d_resized;
    CHECK_HIP(hipMalloc(&d_resized, DST_W * DST_H * CHANNELS));

    dim3 grid_resize((DST_W + 15) / 16, (DST_H + 15) / 16);
    CHECK_HIP(hipEventRecord(start));
    resize_bilinear<<<grid_resize, block>>>(
        d_rgb, WIDTH, HEIGHT, d_resized, DST_W, DST_H, CHANNELS);
    CHECK_HIP(hipEventRecord(stop));
    CHECK_HIP(hipEventSynchronize(stop));
    CHECK_HIP(hipEventElapsedTime(&ms, start, stop));
    printf("Resize 640→224:  %.3f ms\n", ms);

    // ── Kernel 5: Normalize ──
    float *d_normalized;
    CHECK_HIP(hipMalloc(&d_normalized, DST_W * DST_H * CHANNELS * sizeof(float)));

    float h_mean[] = {0.485f, 0.456f, 0.406f};  // ImageNet mean
    float h_std[]  = {0.229f, 0.224f, 0.225f};   // ImageNet std
    float *d_mean, *d_std;
    CHECK_HIP(hipMalloc(&d_mean, 3 * sizeof(float)));
    CHECK_HIP(hipMalloc(&d_std, 3 * sizeof(float)));
    CHECK_HIP(hipMemcpy(d_mean, h_mean, 3 * sizeof(float), hipMemcpyHostToDevice));
    CHECK_HIP(hipMemcpy(d_std, h_std, 3 * sizeof(float), hipMemcpyHostToDevice));

    CHECK_HIP(hipEventRecord(start));
    normalize_chw<<<grid_resize, block>>>(
        d_resized, d_normalized, DST_W, DST_H, CHANNELS, d_mean, d_std);
    CHECK_HIP(hipEventRecord(stop));
    CHECK_HIP(hipEventSynchronize(stop));
    CHECK_HIP(hipEventElapsedTime(&ms, start, stop));
    printf("Normalize CHW:   %.3f ms\n", ms);

    printf("\nComplete preprocessing pipeline: Resize + Normalize\n");
    printf("Ready for neural network inference!\n");

    // Cleanup
    CHECK_HIP(hipFree(d_rgb));
    CHECK_HIP(hipFree(d_gray));
    CHECK_HIP(hipFree(d_output));
    CHECK_HIP(hipFree(d_resized));
    CHECK_HIP(hipFree(d_normalized));
    CHECK_HIP(hipFree(d_mean));
    CHECK_HIP(hipFree(d_std));
    CHECK_HIP(hipEventDestroy(start));
    CHECK_HIP(hipEventDestroy(stop));
    free(h_rgb);

    return 0;
}
```

---

## Exercises

### Exercise 1: Color Space Conversions
Write kernels for:
- RGB → HSV
- RGB → YUV (used in video compression)
- Grayscale → Binary (thresholding)

### Exercise 2: Histogram Computation
Compute a 256-bin histogram of a grayscale image on GPU.
Hint: Use `atomicAdd()` in shared memory, then reduce.

### Exercise 3: Median Filter
Implement a 3×3 median filter (better at removing salt-and-pepper noise than Gaussian).
Challenge: sorting 9 values per pixel is tricky on GPU.

### Exercise 4: Pipeline Everything
Chain all kernels: Capture → Resize → Grayscale → Blur → Sobel → Display.
Use streams to overlap each stage.

---

## What's Next

Build a complete GPU-accelerated camera pipeline:

👉 **[03 – Camera Pipeline](../03-camera-pipeline/)**
