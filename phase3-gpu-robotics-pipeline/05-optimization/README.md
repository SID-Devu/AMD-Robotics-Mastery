# 05 – GPU Optimization & Profiling

> **Week 4 | Estimated time: 12-15 hours**  
> **Goal:** Profile GPU kernels, identify bottlenecks, and optimize for maximum performance.

---

## The Optimization Mindset

```
     DON'T                          DO
─────────────                ─────────────────
"I think it's slow"   →     "rocprof shows 40% occupancy"
"Optimize everything" →     "Memory bound → fix coalescing"
"More threads = fast" →     "Occupancy 75% is optimal here"
```

**Rule #1:** Measure before optimizing. Always profile first.

---

## ROCm Profiling Tools

### rocprof — Command-line Profiler

```bash
# Basic kernel timing
rocprof --stats ./my_app
# Output: results.stats.csv with kernel durations

# Hardware counters
rocprof -i counters.txt ./my_app
# counters.txt:
#   pmc: SQ_WAVES, SQ_INSTS_VALU, SQ_INSTS_LDS
#   kernel: my_kernel

# Trace (timeline view)
rocprof --hip-trace --hsa-trace ./my_app
# Output: results.json (load in chrome://tracing)
```

### `profile_kernels.hip`

```cpp
/*
 * profile_kernels.hip — Demonstrate profiling techniques
 *
 * Compile: hipcc profile_kernels.hip -o profile_kernels
 * Profile: rocprof --stats ./profile_kernels
 *          rocprof --hip-trace ./profile_kernels
 */

#include <hip/hip_runtime.h>
#include <cstdio>
#include <cstdlib>
#include <chrono>

#define CHECK(cmd) do { \
    hipError_t e = cmd; \
    if (e != hipSuccess) { \
        printf("Error: %s at %s:%d\n", hipGetErrorString(e), \
               __FILE__, __LINE__); \
        exit(1); \
    } \
} while(0)

/*
 * KERNEL 1: Naive matrix multiply (unoptimized)
 *
 * Each thread computes one element of C.
 * Problem: Reads from global memory every iteration.
 */
__global__ void matmul_naive(const float *A, const float *B, float *C,
                              int N)
{
    int row = blockIdx.y * blockDim.y + threadIdx.y;
    int col = blockIdx.x * blockDim.x + threadIdx.x;

    if (row < N && col < N) {
        float sum = 0.0f;
        for (int k = 0; k < N; k++) {
            sum += A[row * N + k] * B[k * N + col];
            // ^ 2 global memory reads per iteration!
        }
        C[row * N + col] = sum;
    }
}

/*
 * KERNEL 2: Tiled matrix multiply (optimized)
 *
 * Uses shared memory (LDS) to cache tiles of A and B.
 * Reduces global memory reads by TILE_SIZE×.
 *
 * Memory access pattern:
 *   Without tiling: 2*N global reads per element
 *   With tiling:    2*N/TILE_SIZE global reads per element
 */
#define TILE_SIZE 16

__global__ void matmul_tiled(const float *A, const float *B, float *C,
                              int N)
{
    // Shared memory for tiles
    __shared__ float As[TILE_SIZE][TILE_SIZE];
    __shared__ float Bs[TILE_SIZE][TILE_SIZE];

    int row = blockIdx.y * TILE_SIZE + threadIdx.y;
    int col = blockIdx.x * TILE_SIZE + threadIdx.x;
    float sum = 0.0f;

    // Process tiles
    for (int t = 0; t < (N + TILE_SIZE - 1) / TILE_SIZE; t++) {
        // Load tile from global → shared memory
        int a_col = t * TILE_SIZE + threadIdx.x;
        int b_row = t * TILE_SIZE + threadIdx.y;

        As[threadIdx.y][threadIdx.x] = (row < N && a_col < N)
            ? A[row * N + a_col] : 0.0f;
        Bs[threadIdx.y][threadIdx.x] = (b_row < N && col < N)
            ? B[b_row * N + col] : 0.0f;

        __syncthreads();  // Wait for all threads to load

        // Compute partial sum from tile (reads from LDS, not global!)
        for (int k = 0; k < TILE_SIZE; k++) {
            sum += As[threadIdx.y][k] * Bs[k][threadIdx.x];
        }

        __syncthreads();  // Wait before loading next tile
    }

    if (row < N && col < N) {
        C[row * N + col] = sum;
    }
}

/*
 * KERNEL 3: Tiled + vectorized (more optimized)
 *
 * Each thread processes multiple elements using float4.
 * Better instruction-level parallelism + memory coalescing.
 */
__global__ void matmul_vectorized(const float *A, const float *B,
                                   float *C, int N)
{
    __shared__ float As[TILE_SIZE][TILE_SIZE];
    __shared__ float Bs[TILE_SIZE][TILE_SIZE];

    int row = blockIdx.y * TILE_SIZE + threadIdx.y;
    int col = blockIdx.x * TILE_SIZE + threadIdx.x;
    float sum = 0.0f;

    for (int t = 0; t < (N + TILE_SIZE - 1) / TILE_SIZE; t++) {
        int a_col = t * TILE_SIZE + threadIdx.x;
        int b_row = t * TILE_SIZE + threadIdx.y;

        As[threadIdx.y][threadIdx.x] = (row < N && a_col < N)
            ? A[row * N + a_col] : 0.0f;
        Bs[threadIdx.y][threadIdx.x] = (b_row < N && col < N)
            ? B[b_row * N + col] : 0.0f;

        __syncthreads();

        // Unrolled inner loop for ILP
        #pragma unroll
        for (int k = 0; k < TILE_SIZE; k++) {
            sum = __fmaf_rn(As[threadIdx.y][k], Bs[k][threadIdx.x], sum);
            // ^ Fused Multiply-Add: faster than separate * and +
        }

        __syncthreads();
    }

    if (row < N && col < N) {
        C[row * N + col] = sum;
    }
}


void benchmark(const char *name,
               void (*kernel)(const float*, const float*, float*, int),
               const float *dA, const float *dB, float *dC,
               int N, dim3 grid, dim3 block)
{
    hipEvent_t start, stop;
    hipEventCreate(&start);
    hipEventCreate(&stop);

    // Warmup
    kernel<<<grid, block>>>(dA, dB, dC, N);
    hipDeviceSynchronize();

    // Benchmark
    const int RUNS = 10;
    hipEventRecord(start);
    for (int i = 0; i < RUNS; i++) {
        kernel<<<grid, block>>>(dA, dB, dC, N);
    }
    hipEventRecord(stop);
    hipEventSynchronize(stop);

    float ms;
    hipEventElapsedTime(&ms, start, stop);
    ms /= RUNS;

    // GFLOPS = 2*N^3 / (ms * 1e6)
    double gflops = 2.0 * N * N * N / (ms * 1e6);

    printf("%-20s: %.2f ms, %.1f GFLOPS\n", name, ms, gflops);

    hipEventDestroy(start);
    hipEventDestroy(stop);
}


int main()
{
    const int N = 1024;
    size_t bytes = N * N * sizeof(float);

    printf("Matrix Multiply Optimization (%d×%d)\n\n", N, N);

    // Print GPU info
    hipDeviceProp_t prop;
    hipGetDeviceProperties(&prop, 0);
    printf("GPU: %s\n", prop.name);
    printf("Compute Units: %d\n", prop.multiProcessorCount);
    printf("Max threads/block: %d\n", prop.maxThreadsPerBlock);
    printf("Shared memory/block: %zu KB\n", prop.sharedMemPerBlock / 1024);
    printf("Memory bandwidth: %.0f GB/s\n\n",
           2.0 * prop.memoryClockRate * (prop.memoryBusWidth / 8) / 1e6);

    // Allocate
    float *hA = (float*)malloc(bytes);
    float *hB = (float*)malloc(bytes);
    float *hC = (float*)malloc(bytes);

    for (int i = 0; i < N * N; i++) {
        hA[i] = (float)(rand() % 100) / 100.0f;
        hB[i] = (float)(rand() % 100) / 100.0f;
    }

    float *dA, *dB, *dC;
    CHECK(hipMalloc(&dA, bytes));
    CHECK(hipMalloc(&dB, bytes));
    CHECK(hipMalloc(&dC, bytes));
    CHECK(hipMemcpy(dA, hA, bytes, hipMemcpyHostToDevice));
    CHECK(hipMemcpy(dB, hB, bytes, hipMemcpyHostToDevice));

    // Launch configurations
    dim3 block(TILE_SIZE, TILE_SIZE);
    dim3 grid((N + TILE_SIZE - 1) / TILE_SIZE,
              (N + TILE_SIZE - 1) / TILE_SIZE);

    benchmark("Naive", matmul_naive, dA, dB, dC, N, grid, block);
    benchmark("Tiled (LDS)", matmul_tiled, dA, dB, dC, N, grid, block);
    benchmark("Tiled + FMA", matmul_vectorized, dA, dB, dC, N, grid, block);

    // Calculate peak vs achieved
    printf("\n--- Optimization Impact ---\n");
    printf("Shared memory reduces global reads by %d×\n", TILE_SIZE);
    printf("FMA reduces instruction count by ~2×\n");

    hipFree(dA); hipFree(dB); hipFree(dC);
    free(hA); free(hB); free(hC);
    return 0;
}
```

---

## Memory Coalescing

```
COALESCED ACCESS (Fast):
  Thread 0 reads arr[0]    ──┐
  Thread 1 reads arr[1]    ──┤── One 128-byte transaction
  Thread 2 reads arr[2]    ──┤
  ...                       ──┤
  Thread 31 reads arr[31]  ──┘

STRIDED ACCESS (Slow):
  Thread 0 reads arr[0]     ── Transaction 1
  Thread 1 reads arr[1024]  ── Transaction 2
  Thread 2 reads arr[2048]  ── Transaction 3
  ...
  32 separate transactions! 32× slower!

RANDOM ACCESS (Worst):
  Thread 0 reads arr[7392]  ── Transaction 1
  Thread 1 reads arr[128]   ── Transaction 2
  Thread 2 reads arr[5001]  ── Transaction 3
  ...
  Up to 64 transactions per wavefront!
```

### `coalescing_demo.hip`

```cpp
/*
 * coalescing_demo.hip — Demonstrate memory coalescing impact
 *
 * Shows the performance difference between coalesced and
 * strided memory access patterns.
 */

#include <hip/hip_runtime.h>
#include <cstdio>

#define N (1024 * 1024 * 64)  // 64M elements = 256 MB

// Coalesced: consecutive threads read consecutive addresses
__global__ void coalesced_read(const float *data, float *out, int n)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    int stride = blockDim.x * gridDim.x;

    float sum = 0.0f;
    for (int i = idx; i < n; i += stride) {
        sum += data[i];  // Thread i reads data[i] → coalesced!
    }
    out[idx] = sum;
}

// Strided: consecutive threads read addresses far apart
__global__ void strided_read(const float *data, float *out, int n,
                              int stride_factor)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    int grid_stride = blockDim.x * gridDim.x;

    float sum = 0.0f;
    for (int i = idx; i < n / stride_factor; i += grid_stride) {
        // Thread i reads data[i * stride_factor] → NOT coalesced!
        int addr = (i * stride_factor) % n;
        sum += data[addr];
    }
    out[idx] = sum;
}


int main()
{
    float *d_data, *d_out;
    size_t bytes = N * sizeof(float);

    hipMalloc(&d_data, bytes);
    hipMalloc(&d_out, 1024 * 256 * sizeof(float));

    // Initialize
    float *h_data = new float[N];
    for (int i = 0; i < N; i++) h_data[i] = 1.0f;
    hipMemcpy(d_data, h_data, bytes, hipMemcpyHostToDevice);

    hipEvent_t start, stop;
    hipEventCreate(&start);
    hipEventCreate(&stop);
    float ms;

    dim3 block(256);
    dim3 grid(1024);

    printf("Memory Coalescing Demo (%d MB)\n\n", (int)(bytes / 1024 / 1024));

    // Coalesced
    coalesced_read<<<grid, block>>>(d_data, d_out, N);
    hipDeviceSynchronize();
    hipEventRecord(start);
    coalesced_read<<<grid, block>>>(d_data, d_out, N);
    hipEventRecord(stop);
    hipEventSynchronize(stop);
    hipEventElapsedTime(&ms, start, stop);
    printf("Coalesced:    %6.2f ms  (%.0f GB/s)\n",
           ms, bytes / ms / 1e6);

    // Strided by 2
    strided_read<<<grid, block>>>(d_data, d_out, N, 2);
    hipDeviceSynchronize();
    hipEventRecord(start);
    strided_read<<<grid, block>>>(d_data, d_out, N, 2);
    hipEventRecord(stop);
    hipEventSynchronize(stop);
    hipEventElapsedTime(&ms, start, stop);
    printf("Stride 2:     %6.2f ms  (%.0f GB/s)\n",
           ms, bytes / 2 / ms / 1e6);

    // Strided by 32
    strided_read<<<grid, block>>>(d_data, d_out, N, 32);
    hipDeviceSynchronize();
    hipEventRecord(start);
    strided_read<<<grid, block>>>(d_data, d_out, N, 32);
    hipEventRecord(stop);
    hipEventSynchronize(stop);
    hipEventElapsedTime(&ms, start, stop);
    printf("Stride 32:    %6.2f ms  (%.0f GB/s)\n",
           ms, bytes / 32 / ms / 1e6);

    printf("\nCoalesced access is typically 10-30× faster than strided!\n");

    hipFree(d_data); hipFree(d_out);
    delete[] h_data;
    return 0;
}
```

---

## Occupancy Analysis

```
Occupancy = Active Wavefronts / Maximum Wavefronts per CU

Factors limiting occupancy:
┌──────────────────────────────┬───────────────────────┐
│ Resource                     │ Impact                │
├──────────────────────────────┼───────────────────────┤
│ Registers per thread         │ More regs → fewer     │
│                              │ wavefronts fit in CU  │
│ Shared memory (LDS) per      │ More LDS → fewer      │
│ block                        │ blocks per CU         │
│ Threads per block            │ Too few → waste;      │
│                              │ too many → spill      │
└──────────────────────────────┴───────────────────────┘

Sweet spot: 50-75% occupancy is often optimal.
100% occupancy can hurt due to cache thrashing.
```

### Checking Occupancy

```bash
# Check register usage
rocprof --stats ./my_app

# Or compile with -Rpass-analysis=kernel-resource-usage
hipcc -Rpass-analysis=kernel-resource-usage my_kernel.hip -o my_kernel
```

---

## Roofline Model

```
Performance (GFLOPS)
     │
     │                    ╱────────── Compute Bound
     │                  ╱            (peak GFLOPS)
     │                ╱
     │              ╱
     │            ╱
     │          ╱
     │        ╱──── Memory Bound
     │      ╱       (limited by bandwidth)
     │    ╱
     │  ╱
     │╱
     └──────────────────────────────
       Arithmetic Intensity (FLOPS/byte)

Your kernel is either:
  1. Memory bound → optimize memory access patterns
  2. Compute bound → optimize arithmetic operations
  3. Latency bound → increase parallelism

To find out: measure FLOPS and bytes transferred,
plot on roofline, see which ceiling you hit.
```

---

## Optimization Checklist

```
□ Profile first (rocprof --stats)
□ Check memory coalescing
□ Use shared memory for reused data
□ Minimize host↔device transfers
□ Use async (streams) for overlap
□ Use FP16 where precision allows
□ Tune block size (try 64, 128, 256)
□ Check occupancy (50-75% sweet spot)
□ Fuse kernels when possible
□ Use pinned memory for transfers
```

---

## Exercises

### Exercise 1: Profile Your Pipeline
Run `rocprof --hip-trace` on the camera pipeline from section 03.
Create a timeline visualization. Identify the bottleneck kernel.

### Exercise 2: Optimize Matrix Multiply
Can you improve the tiled matmul? Try:
- Tile size 32 instead of 16
- Register tiling (each thread computes 4×4 elements)
- Double buffering (load next tile while computing current)

### Exercise 3: FP16 Inference
Convert the image processing kernels to use `half` (FP16).
Compare performance and quality vs FP32.

### Exercise 4: Roofline Analysis
Calculate arithmetic intensity for each kernel in your pipeline.
Determine if each is memory-bound or compute-bound.

---

## What's Next

Build a complete GPU-accelerated perception system:

👉 **[Phase 3 Projects](../projects/)**
