# 01 – GPU Fundamentals

> **Week 1 | Estimated time: 15-20 hours**  
> **Goal:** Understand GPU architecture, HIP programming model, and memory management.

---

## Your First HIP Program

### `hello_hip.cpp`

```cpp
/*
 * hello_hip.cpp — Your absolute first GPU program
 *
 * Compile: hipcc hello_hip.cpp -o hello_hip
 * Run:     ./hello_hip
 */

#include <hip/hip_runtime.h>
#include <cstdio>

// This function runs on the GPU
// __global__ = "callable from CPU, runs on GPU"
__global__ void hello_kernel()
{
    // Every thread gets a unique ID
    int thread_id = threadIdx.x;          // Thread ID within block
    int block_id = blockIdx.x;            // Block ID within grid
    int global_id = blockIdx.x * blockDim.x + threadIdx.x;

    printf("Hello from GPU! Block %d, Thread %d, Global ID %d\n",
           block_id, thread_id, global_id);
}

int main()
{
    // Query device
    hipDeviceProp_t prop;
    hipGetDeviceProperties(&prop, 0);
    printf("GPU: %s\n", prop.name);
    printf("Compute units: %d\n", prop.multiProcessorCount);
    printf("Max threads per block: %d\n", prop.maxThreadsPerBlock);
    printf("Wavefront size: %d\n", prop.warpSize);  // 64 for CDNA/GCN; RDNA supports wave32/wave64, HIP reports 64
    printf("Global memory: %.1f GB\n",
           prop.totalGlobalMem / (1024.0 * 1024.0 * 1024.0));
    printf("Shared memory per block: %zu KB\n", prop.sharedMemPerBlock / 1024);
    printf("\n");

    // Launch kernel: <<<num_blocks, threads_per_block>>>
    // 2 blocks × 4 threads = 8 total threads
    hello_kernel<<<2, 4>>>();

    // Wait for GPU to finish
    hipDeviceSynchronize();

    printf("\nDone!\n");
    return 0;
}
```

---

## GPU Memory Model

```
CPU Memory                    GPU Memory
┌────────────────┐           ┌─────────────────────────────────┐
│                │  hipMalloc │                                 │
│  Host Memory   │ ────────→ │  Global Memory (VRAM)           │
│  (RAM)         │           │  - Accessible by all threads    │
│                │  hipMemcpy│  - Persistent across kernels    │
│  malloc()      │ ←───────→ │  - High bandwidth, high latency│
│  free()        │           │                                 │
│                │           │  ┌──────────────────────────┐   │
│                │           │  │ LDS (Local Data Share)   │   │
│                │           │  │ - Per compute unit       │   │
│                │           │  │ - 64 KB                  │   │
│                │           │  │ - Very fast (10x global) │   │
│                │           │  │ - Shared within block    │   │
│                │           │  └──────────────────────────┘   │
│                │           │                                 │
│                │           │  ┌──────────────────────────┐   │
│                │           │  │ Registers                │   │
│                │           │  │ - Per thread             │   │
│                │           │  │ - Fastest (0 latency)    │   │
│                │           │  │ - Limited (~256 per thread)│  │
│                │           │  └──────────────────────────┘   │
└────────────────┘           └─────────────────────────────────┘

Special Memory Types:
┌──────────────────┐
│ Pinned Memory    │ hipHostMalloc() — Page-locked, faster transfers
│ Mapped Memory    │ hipHostMalloc(hipHostMallocMapped) — GPU can access
│ Managed Memory   │ hipMallocManaged() — Unified, auto-migrates
└──────────────────┘
```

---

## Memory Management

### `memory_types.cpp`

```cpp
/*
 * memory_types.cpp — Compare different GPU memory allocation strategies
 *
 * Compile: hipcc memory_types.cpp -o memory_types
 */

#include <hip/hip_runtime.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <chrono>

#define CHECK_HIP(call)                                                \
    do {                                                               \
        hipError_t err = call;                                         \
        if (err != hipSuccess) {                                       \
            fprintf(stderr, "HIP error at %s:%d: %s\n",              \
                    __FILE__, __LINE__, hipGetErrorString(err));       \
            exit(1);                                                   \
        }                                                              \
    } while(0)

// Simple kernel: multiply every element by 2
__global__ void scale_kernel(float *data, int n, float factor)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx < n) {
        data[idx] *= factor;
    }
}

// Measure transfer time
double measure_transfer(float *h_data, float *d_data, size_t bytes,
                        hipMemcpyKind kind, int iterations)
{
    void *dst = (kind == hipMemcpyHostToDevice) ? (void*)d_data : (void*)h_data;
    const void *src = (kind == hipMemcpyHostToDevice) ? (const void*)h_data : (const void*)d_data;

    // Warmup
    hipMemcpy(dst, src, bytes, kind);
    hipDeviceSynchronize();

    auto start = std::chrono::high_resolution_clock::now();
    for (int i = 0; i < iterations; i++) {
        hipMemcpy(dst, src, bytes, kind);
    }
    hipDeviceSynchronize();
    auto end = std::chrono::high_resolution_clock::now();

    double ms = std::chrono::duration<double, std::milli>(end - start).count();
    return ms / iterations;
}

int main()
{
    const int N = 1024 * 1024;  // 1M elements
    const size_t bytes = N * sizeof(float);
    const int iterations = 100;

    printf("GPU Memory Benchmark (%zu MB)\n", bytes / (1024 * 1024));
    printf("=================================\n\n");

    // ── 1. Standard malloc + hipMalloc ──
    {
        float *h_data = (float *)malloc(bytes);
        float *d_data;
        CHECK_HIP(hipMalloc(&d_data, bytes));

        // Initialize
        for (int i = 0; i < N; i++) h_data[i] = (float)i;

        double ms = measure_transfer(h_data, d_data, bytes,
                                      hipMemcpyHostToDevice, iterations);

        printf("1. Standard (malloc + hipMalloc)\n");
        printf("   H→D: %.2f ms (%.1f GB/s)\n",
               ms, (bytes / 1e9) / (ms / 1e3));

        // Run kernel
        int block_size = 256;
        int grid_size = (N + block_size - 1) / block_size;
        scale_kernel<<<grid_size, block_size>>>(d_data, N, 2.0f);

        ms = measure_transfer(h_data, d_data, bytes,
                              hipMemcpyDeviceToHost, iterations);
        printf("   D→H: %.2f ms (%.1f GB/s)\n\n", ms,
               (bytes / 1e9) / (ms / 1e3));

        free(h_data);
        CHECK_HIP(hipFree(d_data));
    }

    // ── 2. Pinned memory (hipHostMalloc) ──
    {
        float *h_data;
        float *d_data;
        CHECK_HIP(hipHostMalloc(&h_data, bytes));
        CHECK_HIP(hipMalloc(&d_data, bytes));

        for (int i = 0; i < N; i++) h_data[i] = (float)i;

        double ms = measure_transfer(h_data, d_data, bytes,
                                      hipMemcpyHostToDevice, iterations);

        printf("2. Pinned memory (hipHostMalloc)\n");
        printf("   H→D: %.2f ms (%.1f GB/s)  ← FASTER!\n",
               ms, (bytes / 1e9) / (ms / 1e3));

        ms = measure_transfer(h_data, d_data, bytes,
                              hipMemcpyDeviceToHost, iterations);
        printf("   D→H: %.2f ms (%.1f GB/s)\n\n", ms,
               (bytes / 1e9) / (ms / 1e3));

        CHECK_HIP(hipHostFree(h_data));
        CHECK_HIP(hipFree(d_data));
    }

    // ── 3. Mapped memory (GPU directly accesses host memory) ──
    {
        float *h_data;
        CHECK_HIP(hipHostMalloc(&h_data, bytes,
                                 hipHostMallocMapped));

        for (int i = 0; i < N; i++) h_data[i] = (float)i;

        // Get device pointer to same physical memory
        float *d_data;
        CHECK_HIP(hipHostGetDevicePointer(&d_data, h_data, 0));

        printf("3. Mapped memory (zero-copy host access)\n");
        printf("   No explicit transfer needed!\n");
        printf("   GPU reads/writes directly to host memory\n");
        printf("   Good for: small, infrequent accesses\n");
        printf("   Bad for: large, repeated accesses (PCIe bottleneck)\n\n");

        // Kernel operates directly on host memory
        int block_size = 256;
        int grid_size = (N + block_size - 1) / block_size;
        scale_kernel<<<grid_size, block_size>>>(d_data, N, 2.0f);
        hipDeviceSynchronize();

        // Verify (host can read immediately)
        printf("   Verification: h_data[0] = %.0f (expected 0)\n",
               h_data[0]);
        printf("   Verification: h_data[1] = %.0f (expected 2)\n\n",
               h_data[1]);

        CHECK_HIP(hipHostFree(h_data));
    }

    // ── 4. Managed (Unified) memory ──
    {
        float *data;
        CHECK_HIP(hipMallocManaged(&data, bytes));

        // CPU writes
        for (int i = 0; i < N; i++) data[i] = (float)i;

        printf("4. Managed memory (hipMallocManaged)\n");
        printf("   Single pointer for CPU and GPU!\n");
        printf("   Runtime migrates pages automatically\n");

        // GPU reads/writes (same pointer!)
        int block_size = 256;
        int grid_size = (N + block_size - 1) / block_size;
        scale_kernel<<<grid_size, block_size>>>(data, N, 2.0f);
        hipDeviceSynchronize();

        // CPU reads (same pointer, pages auto-migrated back)
        printf("   Verification: data[1] = %.0f (expected 2)\n",
               data[1]);
        printf("   Easy to use, but can have performance overhead\n");
        printf("   from page faults and automatic migration\n\n");

        CHECK_HIP(hipFree(data));
    }

    printf("Summary for Robotics:\n");
    printf("  Camera frames → Pinned + async copy (best throughput)\n");
    printf("  Small config  → Mapped (zero-copy for small data)\n");
    printf("  Prototyping   → Managed (simplest, OK performance)\n");
    printf("  Production    → Explicit management (best control)\n");

    return 0;
}
```

---

## HIP Streams: Async Operations

### `streams_demo.cpp`

```cpp
/*
 * streams_demo.cpp — Overlapping computation and data transfer
 *
 * Streams allow you to:
 * 1. Transfer data to GPU (stream 1)
 * 2. While previous data is being processed (stream 0)
 * 3. While results from before are being transferred back (stream 2)
 *
 * This is HOW you hide PCIe latency.
 */

#include <hip/hip_runtime.h>
#include <cstdio>
#include <chrono>

#define CHECK_HIP(call) do { hipError_t e = call; if (e != hipSuccess) { \
    fprintf(stderr, "HIP error: %s\n", hipGetErrorString(e)); exit(1); } } while(0)

__global__ void process_chunk(float *data, int n)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx < n) {
        // Simulate work (some computation)
        float val = data[idx];
        for (int i = 0; i < 100; i++) {
            val = val * 0.999f + 0.001f;
        }
        data[idx] = val;
    }
}

int main()
{
    const int TOTAL = 4 * 1024 * 1024;  // 4M elements
    const int CHUNKS = 4;
    const int CHUNK_SIZE = TOTAL / CHUNKS;
    const size_t chunk_bytes = CHUNK_SIZE * sizeof(float);

    printf("Stream pipelining benchmark\n");
    printf("Total: %d elements, %d chunks of %d\n\n", TOTAL, CHUNKS, CHUNK_SIZE);

    // Allocate pinned host memory (required for async transfers!)
    float *h_data;
    CHECK_HIP(hipHostMalloc(&h_data, TOTAL * sizeof(float)));
    for (int i = 0; i < TOTAL; i++) h_data[i] = (float)i;

    float *d_data;
    CHECK_HIP(hipMalloc(&d_data, TOTAL * sizeof(float)));

    int block_size = 256;
    int grid_size = (CHUNK_SIZE + block_size - 1) / block_size;

    // ── Method 1: Sequential (no streams) ──
    {
        auto start = std::chrono::high_resolution_clock::now();

        CHECK_HIP(hipMemcpy(d_data, h_data, TOTAL * sizeof(float),
                             hipMemcpyHostToDevice));
        process_chunk<<<(TOTAL + 255) / 256, 256>>>(d_data, TOTAL);
        CHECK_HIP(hipMemcpy(h_data, d_data, TOTAL * sizeof(float),
                             hipMemcpyDeviceToHost));
        CHECK_HIP(hipDeviceSynchronize());

        auto end = std::chrono::high_resolution_clock::now();
        double ms = std::chrono::duration<double, std::milli>(end - start).count();
        printf("Sequential: %.2f ms\n", ms);
    }

    // Reset data
    for (int i = 0; i < TOTAL; i++) h_data[i] = (float)i;

    // ── Method 2: Pipelined (multiple streams) ──
    {
        hipStream_t streams[CHUNKS];
        for (int i = 0; i < CHUNKS; i++) {
            CHECK_HIP(hipStreamCreate(&streams[i]));
        }

        auto start = std::chrono::high_resolution_clock::now();

        for (int i = 0; i < CHUNKS; i++) {
            int offset = i * CHUNK_SIZE;

            // Async copy H→D
            CHECK_HIP(hipMemcpyAsync(
                d_data + offset, h_data + offset,
                chunk_bytes, hipMemcpyHostToDevice, streams[i]));

            // Launch kernel on this chunk
            process_chunk<<<grid_size, block_size, 0, streams[i]>>>(
                d_data + offset, CHUNK_SIZE);

            // Async copy D→H
            CHECK_HIP(hipMemcpyAsync(
                h_data + offset, d_data + offset,
                chunk_bytes, hipMemcpyDeviceToHost, streams[i]));
        }

        // Wait for all streams
        for (int i = 0; i < CHUNKS; i++) {
            CHECK_HIP(hipStreamSynchronize(streams[i]));
        }

        auto end = std::chrono::high_resolution_clock::now();
        double ms = std::chrono::duration<double, std::milli>(end - start).count();
        printf("Pipelined:  %.2f ms  ← Should be faster!\n", ms);

        for (int i = 0; i < CHUNKS; i++) {
            CHECK_HIP(hipStreamDestroy(streams[i]));
        }
    }

    /*
    Timeline visualization:

    Sequential:
    Stream 0: [====H2D====][====Kernel====][====D2H====]

    Pipelined:
    Stream 0: [=H2D=][=Kern=][=D2H=]
    Stream 1:    [=H2D=][=Kern=][=D2H=]
    Stream 2:       [=H2D=][=Kern=][=D2H=]
    Stream 3:          [=H2D=][=Kern=][=D2H=]

    Overlap hides transfer latency!
    */

    CHECK_HIP(hipHostFree(h_data));
    CHECK_HIP(hipFree(d_data));

    return 0;
}
```

---

## Vector Add — The "Hello World" of GPU Computing

### `vector_add.cpp`

```cpp
/*
 * vector_add.cpp — Add two vectors on GPU
 *
 * Simple but teaches: kernel launch, memory management, error checking
 */

#include <hip/hip_runtime.h>
#include <cstdio>
#include <cstdlib>
#include <cmath>

#define CHECK_HIP(call) do { hipError_t e = call; if (e != hipSuccess) { \
    fprintf(stderr, "HIP error at %s:%d: %s\n", __FILE__, __LINE__, \
    hipGetErrorString(e)); exit(1); } } while(0)

__global__ void vector_add(const float *a, const float *b, float *c, int n)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx < n) {
        c[idx] = a[idx] + b[idx];
    }
}

int main()
{
    const int N = 1 << 20;  // 1M elements
    const size_t bytes = N * sizeof(float);

    // Host allocations
    float *h_a = (float *)malloc(bytes);
    float *h_b = (float *)malloc(bytes);
    float *h_c = (float *)malloc(bytes);

    // Initialize
    for (int i = 0; i < N; i++) {
        h_a[i] = sinf(i * 0.01f);
        h_b[i] = cosf(i * 0.01f);
    }

    // Device allocations
    float *d_a, *d_b, *d_c;
    CHECK_HIP(hipMalloc(&d_a, bytes));
    CHECK_HIP(hipMalloc(&d_b, bytes));
    CHECK_HIP(hipMalloc(&d_c, bytes));

    // Copy to GPU
    CHECK_HIP(hipMemcpy(d_a, h_a, bytes, hipMemcpyHostToDevice));
    CHECK_HIP(hipMemcpy(d_b, h_b, bytes, hipMemcpyHostToDevice));

    // Launch kernel
    int block_size = 256;
    int grid_size = (N + block_size - 1) / block_size;
    printf("Launching: grid=%d, block=%d, total_threads=%d\n",
           grid_size, block_size, grid_size * block_size);

    vector_add<<<grid_size, block_size>>>(d_a, d_b, d_c, N);

    // Copy result back
    CHECK_HIP(hipMemcpy(h_c, d_c, bytes, hipMemcpyDeviceToHost));

    // Verify
    int errors = 0;
    for (int i = 0; i < N; i++) {
        float expected = h_a[i] + h_b[i];
        if (fabsf(h_c[i] - expected) > 1e-5f) {
            errors++;
            if (errors < 5) {
                printf("ERROR at %d: got %.6f expected %.6f\n",
                       i, h_c[i], expected);
            }
        }
    }
    printf("Result: %s (%d errors out of %d)\n",
           errors == 0 ? "PASS" : "FAIL", errors, N);

    // Cleanup
    CHECK_HIP(hipFree(d_a));
    CHECK_HIP(hipFree(d_b));
    CHECK_HIP(hipFree(d_c));
    free(h_a);
    free(h_b);
    free(h_c);

    return 0;
}
```

---

## Exercises

### Exercise 1: Device Query
Write a program that queries all available GPUs and prints:
- Name, compute capability
- Memory (total, free)
- Max threads per block, max blocks per grid
- Clock speed, number of CUs
- PCIe width/generation

### Exercise 2: Memory Benchmark
Extend `memory_types.cpp` to:
- Test different data sizes (1 KB to 1 GB)
- Plot bandwidth vs size for each memory type
- Find the crossover point where pinned memory becomes worth it

### Exercise 3: 2D Grid Launch
Launch a 2D grid of threads to fill a 1024×1024 matrix:
```cpp
__global__ void fill_matrix(float *matrix, int width, int height)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x < width && y < height) {
        matrix[y * width + x] = x + y;
    }
}

// Launch with 2D grid
dim3 block(16, 16);  // 256 threads per block
dim3 grid((width + 15) / 16, (height + 15) / 16);
fill_matrix<<<grid, block>>>(d_matrix, width, height);
```

### Exercise 4: Stream Events and Timing
Use `hipEvent` to precisely time GPU operations:
```cpp
hipEvent_t start, stop;
hipEventCreate(&start);
hipEventCreate(&stop);
hipEventRecord(start);
// ... kernel launch ...
hipEventRecord(stop);
hipEventSynchronize(stop);
float ms;
hipEventElapsedTime(&ms, start, stop);
printf("Kernel time: %.3f ms\n", ms);
```

---

## What's Next

Now let's write real image processing kernels:

👉 **[02 – HIP Kernel Programming](../02-hip-kernels/)**
