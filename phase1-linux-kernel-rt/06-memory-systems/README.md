# 06 – Memory Systems (DMA, NUMA, Cache, GPU Memory)

> **Week 5-6 | Estimated time: 15-20 hours**  
> **Goal:** Understand how data moves in a computer — from RAM to CPU to GPU. This is why some robot pipelines are fast and others are slow.

---

## Why Memory Matters for Robotics

The #1 bottleneck in robotics is **not compute — it's data movement**.

Consider a camera pipeline:
```
Camera sensor → DMA → RAM → CPU cache → CPU process → 
    RAM → DMA → GPU VRAM → GPU process → 
    GPU VRAM → DMA → RAM → ROS publish

Data travels: ~60MB/frame × 3 copies = 180MB per frame
At 30fps: 5.4 GB/s just moving data around!
```

Understanding memory systems lets you eliminate unnecessary copies and make your pipeline 2-10× faster.

---

## The Memory Hierarchy

```
                      Speed              Size          Latency
                ┌─────────────┐
                │  Registers  │     ~300 GB/s        64 × 64-bit      ~0.3 ns
                ├─────────────┤
                │  L1 Cache   │     ~200 GB/s        32-64 KB         ~1 ns
                ├─────────────┤
                │  L2 Cache   │     ~100 GB/s        256 KB-1 MB      ~4 ns
                ├─────────────┤
                │  L3 Cache   │      ~50 GB/s        8-64 MB         ~10 ns
                ├─────────────┤
                │    RAM      │      ~40 GB/s        16-128 GB       ~80 ns
                ├─────────────┤
                │  GPU VRAM   │     ~500 GB/s        4-24 GB         ~300 ns ←┐
                ├─────────────┤                                         (over PCIe)
                │    SSD      │       ~5 GB/s        256 GB-4 TB    ~100 μs
                ├─────────────┤
                │    HDD      │     ~0.2 GB/s        1-16 TB         ~5 ms
                └─────────────┘

Note: GPU VRAM is fast for the GPU, but accessing it from CPU goes over PCIe (~32 GB/s)
```

**Key insight**: L1 cache access is 80× faster than RAM, and 100,000× faster than SSD. A cache miss can cost your real-time loop its deadline.

---

## Virtual Memory and Page Tables

Every process sees a **virtual** address space. The CPU's MMU translates virtual → physical addresses using page tables.

```
Process A                          Physical RAM
┌────────────────┐                ┌────────────────┐
│ 0x0000: Code   │ ──────────→   │ 0x1000: A code │
│ 0x4000: Data   │ ──────────→   │ 0x5000: A data │
│ 0x8000: Stack  │ ──────────→   │ 0x9000: A stack│
└────────────────┘                │ 0x2000: B code │
                                  │ 0x6000: B data │
Process B                        │ 0x3000: Shared │ ← shared library
┌────────────────┐                └────────────────┘
│ 0x0000: Code   │ ──────────→
│ 0x4000: Data   │ ──────────→
│ 0xC000: Shared │ ──────────→ (same physical page!)
└────────────────┘
```

### TLB — Translation Lookaside Buffer
Page table lookup is slow (4+ memory accesses). The TLB caches recent translations. A TLB miss costs ~20ns extra.

### Huge Pages
- Normal page: **4 KB** → 1 million pages for 4 GB RAM
- Huge page: **2 MB** → 2048 pages for 4 GB RAM
- Fewer TLB entries needed → fewer TLB misses

```bash
# Enable huge pages for robotics workloads
echo 512 | sudo tee /proc/sys/vm/nr_hugepages  # 1 GB of huge pages

# Use in code
#include <sys/mman.h>
void *p = mmap(NULL, SIZE, PROT_READ|PROT_WRITE,
               MAP_PRIVATE|MAP_ANONYMOUS|MAP_HUGETLB, -1, 0);
```

---

## DMA — Direct Memory Access

DMA lets devices transfer data to/from RAM **without CPU involvement**.

```
WITHOUT DMA:                          WITH DMA:
CPU reads byte from device            CPU tells DMA controller:
CPU writes byte to RAM                  "Transfer 1MB from device to RAM"
CPU reads byte from device            DMA does the transfer
CPU writes byte to RAM                CPU does other work
... repeat 1 million times            DMA interrupts: "Done!"

CPU: 100% busy moving data            CPU: ~0% busy, doing useful work
```

### How camera capture works with DMA:

```
1. Camera driver allocates DMA buffer
2. Driver tells camera hardware: "Write frames to this address"
3. Camera writes frame data via DMA → directly into RAM
4. DMA controller signals completion (interrupt)
5. Driver notifies user space: "Frame ready"
6. User space maps the same memory (mmap) → ZERO COPY!
```

---

## Hands-On: Memory Bandwidth Benchmark

### `memory_benchmark.c`

```c
/*
 * memory_benchmark.c — Measure memory bandwidth and cache effects
 *
 * This program demonstrates why memory access patterns matter
 * for robotics performance.
 *
 * Build:  gcc -O2 -o mem_bench memory_benchmark.c -lrt
 * Run:    ./mem_bench
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <stdint.h>

#define NSEC_PER_SEC 1000000000LL

static long long time_diff_ns(struct timespec *a, struct timespec *b)
{
    return (b->tv_sec - a->tv_sec) * NSEC_PER_SEC +
           (b->tv_nsec - a->tv_nsec);
}

/* ──── Sequential vs Random Memory Access ──── */

static void benchmark_access_pattern(size_t size_mb)
{
    size_t size = size_mb * 1024 * 1024;
    size_t count = size / sizeof(uint64_t);
    uint64_t *data = malloc(size);
    struct timespec start, end;
    volatile uint64_t sum = 0;

    if (!data) {
        printf("  Failed to allocate %zu MB\n", size_mb);
        return;
    }

    /* Initialize */
    for (size_t i = 0; i < count; i++)
        data[i] = i;

    /* Sequential read */
    clock_gettime(CLOCK_MONOTONIC, &start);
    for (size_t i = 0; i < count; i++)
        sum += data[i];
    clock_gettime(CLOCK_MONOTONIC, &end);

    double seq_time = time_diff_ns(&start, &end) / 1e9;
    double seq_bw = size / seq_time / 1e9;

    /* Random read */
    /* Create random indices (Fisher-Yates shuffle) */
    uint32_t *indices = malloc(count * sizeof(uint32_t));
    for (size_t i = 0; i < count; i++)
        indices[i] = i;
    for (size_t i = count - 1; i > 0; i--) {
        size_t j = rand() % (i + 1);
        uint32_t tmp = indices[i];
        indices[i] = indices[j];
        indices[j] = tmp;
    }

    sum = 0;
    clock_gettime(CLOCK_MONOTONIC, &start);
    for (size_t i = 0; i < count; i++)
        sum += data[indices[i]];
    clock_gettime(CLOCK_MONOTONIC, &end);

    double rnd_time = time_diff_ns(&start, &end) / 1e9;
    double rnd_bw = size / rnd_time / 1e9;

    printf("  %4zu MB:  Sequential = %6.2f GB/s  |  Random = %6.2f GB/s  "
           "|  Ratio = %.1fx\n",
           size_mb, seq_bw, rnd_bw, seq_bw / rnd_bw);

    free(data);
    free(indices);
}

/* ──── Cache Line Effect ──── */

static void benchmark_cache_lines(void)
{
    /*
     * CPU cache lines are typically 64 bytes.
     * Accessing data within the same cache line is nearly free.
     * Accessing data in different cache lines forces extra loads.
     */
    size_t size = 64 * 1024 * 1024;  /* 64 MB */
    char *data = malloc(size);
    struct timespec start, end;
    volatile uint64_t sum = 0;

    memset(data, 1, size);

    printf("\n  Cache Line Effect (stride test on 64 MB):\n");
    printf("  %-12s  %-15s  %-15s\n", "Stride", "Time (ms)", "Bandwidth");
    printf("  %-12s  %-15s  %-15s\n", "──────", "─────────", "─────────");

    int strides[] = {1, 4, 16, 64, 256, 1024, 4096};
    for (int s = 0; s < 7; s++) {
        int stride = strides[s];
        sum = 0;

        clock_gettime(CLOCK_MONOTONIC, &start);
        for (size_t i = 0; i < size; i += stride)
            sum += data[i];
        clock_gettime(CLOCK_MONOTONIC, &end);

        double time_ms = time_diff_ns(&start, &end) / 1e6;
        size_t accesses = size / stride;
        double access_rate = accesses / (time_ms / 1000) / 1e6;

        printf("  %6d bytes  %10.2f ms    %10.1f M accesses/s\n",
               stride, time_ms, access_rate);
    }

    free(data);
}

/* ──── Working Set Size vs Cache ──── */

static void benchmark_working_set(void)
{
    printf("\n  Working Set Size (hit different cache levels):\n");
    printf("  %-12s  %-15s  ← Explanation\n", "Size", "Latency");
    printf("  %-12s  %-15s\n", "────", "───────");

    /* Pointer chasing benchmark — forces serial access */
    size_t sizes_kb[] = {4, 8, 16, 32, 64, 128, 256, 512,
                         1024, 2048, 4096, 8192, 16384, 32768, 65536};

    for (int s = 0; s < 15; s++) {
        size_t size = sizes_kb[s] * 1024;
        size_t count = size / sizeof(void *);
        void **chain = malloc(size);

        if (!chain) continue;

        /* Create a linked list that traverses all of memory */
        /* Shuffle to prevent hardware prefetcher from helping */
        size_t *indices = malloc(count * sizeof(size_t));
        for (size_t i = 0; i < count; i++)
            indices[i] = i;
        for (size_t i = count - 1; i > 0; i--) {
            size_t j = rand() % (i + 1);
            size_t tmp = indices[i];
            indices[i] = indices[j];
            indices[j] = tmp;
        }

        /* Build pointer chain */
        for (size_t i = 0; i < count - 1; i++)
            chain[indices[i]] = &chain[indices[i + 1]];
        chain[indices[count - 1]] = &chain[indices[0]];

        free(indices);

        /* Chase pointers */
        int iterations = 1000000;
        void **p = &chain[0];

        struct timespec t_start, t_end;
        clock_gettime(CLOCK_MONOTONIC, &t_start);

        for (int i = 0; i < iterations; i++)
            p = (void **)*p;

        clock_gettime(CLOCK_MONOTONIC, &t_end);

        double ns_per_access = (double)time_diff_ns(&t_start, &t_end) / iterations;

        const char *level = "";
        if (sizes_kb[s] <= 32) level = "← L1 cache";
        else if (sizes_kb[s] <= 256) level = "← L2 cache";
        else if (sizes_kb[s] <= 8192) level = "← L3 cache";
        else level = "← Main RAM";

        printf("  %7zu KB    %6.1f ns       %s\n", sizes_kb[s], ns_per_access, level);

        free(chain);
        (void)p;
    }
}

/* ──── memcpy Bandwidth ──── */

static void benchmark_memcpy(void)
{
    printf("\n  memcpy Bandwidth (simulates frame copy):\n");

    size_t sizes[] = {
        640 * 480 * 3,        /* VGA RGB */
        1280 * 720 * 3,       /* 720p RGB */
        1920 * 1080 * 3,      /* 1080p RGB */
        3840 * 2160 * 3,      /* 4K RGB */
    };
    const char *names[] = {"VGA (640×480)", "720p", "1080p", "4K (3840×2160)"};

    for (int i = 0; i < 4; i++) {
        char *src = malloc(sizes[i]);
        char *dst = malloc(sizes[i]);

        if (!src || !dst) {
            free(src); free(dst);
            continue;
        }

        memset(src, 0xAA, sizes[i]);

        int repeats = 100;
        struct timespec start, end;

        clock_gettime(CLOCK_MONOTONIC, &start);
        for (int r = 0; r < repeats; r++)
            memcpy(dst, src, sizes[i]);
        clock_gettime(CLOCK_MONOTONIC, &end);

        double time_s = time_diff_ns(&start, &end) / 1e9;
        double bw = (double)sizes[i] * repeats / time_s / 1e9;
        double per_frame_us = time_s / repeats * 1e6;

        printf("  %15s  %6.2f MB  BW: %5.1f GB/s  per-copy: %6.1f μs\n",
               names[i], sizes[i] / 1e6, bw, per_frame_us);

        free(src);
        free(dst);
    }

    printf("\n  LESSON: A single 1080p frame copy takes ~100+ μs.\n");
    printf("  At 30fps with 3 copies = 9+ ms/frame wasted just copying.\n");
    printf("  Zero-copy (mmap/DMA) eliminates this overhead.\n");
}

/* ──── Main ──── */

int main(void)
{
    srand(42);

    printf("═══════════════════════════════════════════════════════════\n");
    printf("  Memory System Benchmark — Understanding Data Movement\n");
    printf("═══════════════════════════════════════════════════════════\n\n");

    /* Sequential vs Random */
    printf("  Sequential vs Random Access:\n");
    printf("  %-8s  %-25s  %-25s  %-10s\n",
           "Size", "Sequential", "Random", "Ratio");
    printf("  %-8s  %-25s  %-25s  %-10s\n",
           "────", "──────────", "──────", "─────");

    benchmark_access_pattern(1);
    benchmark_access_pattern(4);
    benchmark_access_pattern(16);
    benchmark_access_pattern(64);
    benchmark_access_pattern(256);

    /* Cache lines */
    benchmark_cache_lines();

    /* Working set size */
    benchmark_working_set();

    /* memcpy bandwidth */
    benchmark_memcpy();

    printf("\n═══════════════════════════════════════════════════════════\n");
    printf("  KEY TAKEAWAYS FOR ROBOTICS:\n");
    printf("  1. Sequential access is 10-50× faster than random\n");
    printf("  2. Keep hot data in L1/L2 cache (< 256 KB)\n");
    printf("  3. Copying camera frames is expensive — use zero-copy\n");
    printf("  4. DMA lets hardware move data without CPU involvement\n");
    printf("  5. NUMA: access local memory, not remote node memory\n");
    printf("═══════════════════════════════════════════════════════════\n");

    return 0;
}
```

---

## NUMA — Non-Uniform Memory Access

On multi-socket servers (and even some AMD desktop CPUs):

```
Socket 0 (CPU cores 0-7)         Socket 1 (CPU cores 8-15)
┌─────────────────────┐          ┌─────────────────────┐
│  Cores  │  L3 Cache │          │  Cores  │  L3 Cache │
│  0-7    │  32 MB    │          │  8-15   │  32 MB    │
├─────────┴───────────┤          ├─────────┴───────────┤
│   Local RAM (16 GB) │←─ QPI ──→│   Local RAM (16 GB) │
│   Latency: ~80 ns   │  Link   │   Latency: ~80 ns   │
│                     │         │                     │
│   Remote access:    │         │   Remote access:    │
│   ~130 ns (+60%)    │         │   ~130 ns (+60%)    │
└─────────────────────┘          └─────────────────────┘
```

**Rule**: Always run your thread on the same socket as its memory.

```bash
# Check NUMA topology
numactl --hardware

# Pin a process to NUMA node 0
numactl --cpunodebind=0 --membind=0 ./my_robot_app

# Check which NUMA node a piece of memory is on
cat /proc/<pid>/numa_maps
```

---

## GPU Memory (AMD ROCm/HIP)

AMD GPUs have their own memory hierarchy:

```
┌─────────────────────────────────────────┐
│  AMD GPU (e.g., RX 7900 XT)            │
│                                         │
│  ┌──────────┐  ┌──────────┐            │
│  │ GDS      │  │ LDS      │  ← 64 KB per CU │
│  │ Registers│  │ (shared) │    (super fast)   │
│  └──────────┘  └──────────┘            │
│                                         │
│  ┌─────────────────────────────────┐   │
│  │         L2 Cache (4-6 MB)       │   │
│  └─────────────────────────────────┘   │
│                                         │
│  ┌─────────────────────────────────┐   │
│  │   VRAM (GDDR6/HBM) 16-24 GB    │   │  ← ~500 GB/s
│  │   (GPU's "main memory")         │   │
│  └───────────────┬─────────────────┘   │
│                  │                      │
└──────────────────┼──────────────────────┘
                   │ PCIe Gen4 x16 (~32 GB/s)
┌──────────────────┼──────────────────────┐
│  CPU             │                      │
│  ┌───────────────┴─────────────────┐   │
│  │      System RAM (DDR5)           │   │  ← ~40 GB/s
│  └─────────────────────────────────┘   │
└─────────────────────────────────────────┘

BOTTLENECK: PCIe transfer CPU↔GPU is ~32 GB/s
            GPU internal bandwidth is ~500 GB/s
            That's 15× faster inside the GPU!
```

### Zero-Copy GPU Access

```c
/* BAD — Copy to GPU, process, copy back */
hipMalloc(&gpu_buf, size);
hipMemcpy(gpu_buf, cpu_buf, size, hipMemcpyHostToDevice);  /* SLOW */
kernel<<<...>>>(gpu_buf);
hipMemcpy(cpu_buf, gpu_buf, size, hipMemcpyDeviceToHost);  /* SLOW */

/* BETTER — Pinned (page-locked) memory */
hipHostMalloc(&pinned_buf, size, hipHostMallocDefault);
/* DMA can transfer directly, no intermediate copy */
hipMemcpy(gpu_buf, pinned_buf, size, hipMemcpyHostToDevice); /* Faster */

/* BEST — Unified/Managed memory (AMD APU or with coherent access) */
hipMallocManaged(&unified_buf, size);
kernel<<<...>>>(unified_buf);
hipDeviceSynchronize();
/* No explicit copy needed — hardware handles it */
```

---

## Exercises

### Exercise 1: Run the Memory Benchmark

```bash
gcc -O2 -o mem_bench memory_benchmark.c -lrt
./mem_bench
```

Identify:
1. Your L1/L2/L3 cache sizes from the working set results
2. Your RAM bandwidth
3. How expensive a frame copy is

### Exercise 2: Explore /proc Memory Info

```bash
# Your process's memory map
cat /proc/$$/maps | head -30

# System memory zones
cat /proc/buddyinfo

# NUMA info (if available)
cat /proc/zoneinfo | head -50
numactl --hardware

# Huge pages status
cat /proc/meminfo | grep Huge
```

### Exercise 3: DMA Investigation

```bash
# See DMA allocations on your system
sudo cat /proc/vmallocinfo | grep dma | head -20

# Check if IOMMU is enabled (needed for DMA security)
dmesg | grep -i iommu

# V4L2 camera DMA buffers (if camera available)
v4l2-ctl --device=/dev/video0 --list-formats-ext
```

### Exercise 4: Cache-Friendly Data Structures

Write a program that:
1. Has a `Robot` struct with position (x,y,z), velocity (vx,vy,vz), and name (64 bytes)
2. Stores 10,000 robots
3. Updates only position+velocity in a loop
4. Compare **Array of Structures** vs **Structure of Arrays** performance

```c
/* AoS — Array of Structures (cache-unfriendly for partial access) */
struct Robot { float x, y, z, vx, vy, vz; char name[64]; };
struct Robot robots[10000];

/* SoA — Structure of Arrays (cache-friendly for batch processing) */
struct Robots {
    float x[10000], y[10000], z[10000];
    float vx[10000], vy[10000], vz[10000];
    char names[10000][64];
};
```

---

## What's Next

You've completed Phase 1! Now put it all together in a project:

👉 **[Phase 1 Project: Real-Time Sensor Pipeline](../projects/)**
