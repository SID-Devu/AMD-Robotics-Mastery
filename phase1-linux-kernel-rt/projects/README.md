# Phase 1 Project: Real-Time Sensor Data Pipeline

> **Week 6 | Estimated time: 20-25 hours**  
> **Goal:** Build a complete sensor data pipeline that ties together everything from Phase 1.

---

## Project Overview

Build a **real-time sensor data acquisition system** that:

1. Reads from multiple sensors (virtual or real)
2. Uses kernel modules for data collection
3. Applies real-time scheduling for deterministic timing
4. Uses DMA-style zero-copy buffers
5. Logs, monitors, and visualizes timing performance

```
┌─────────────────────────────────────────────────────────┐
│  REAL-TIME SENSOR DATA PIPELINE                         │
│                                                         │
│  ┌──────────┐   ┌──────────────┐   ┌─────────────┐    │
│  │  Sensor   │──→│ Ring Buffer  │──→│ Processing  │    │
│  │  Driver   │   │ (lock-free)  │   │ Thread      │    │
│  │  (kernel) │   │              │   │ (RT pri=60) │    │
│  └──────────┘   └──────────────┘   └──────┬──────┘    │
│                                            │            │
│  ┌──────────┐   ┌──────────────┐   ┌──────▼──────┐    │
│  │  Timer    │──→│ Control      │──→│ Actuator    │    │
│  │  Thread   │   │ Algorithm    │   │ Output      │    │
│  │ (RT p=80) │   │ (PID loop)  │   │ (RT pri=70) │    │
│  └──────────┘   └──────────────┘   └─────────────┘    │
│                                                         │
│  ┌──────────┐                      ┌─────────────┐    │
│  │  Latency │                      │ Logger      │    │
│  │  Monitor │                      │ (normal)    │    │
│  │  Thread  │                      │             │    │
│  └──────────┘                      └─────────────┘    │
└─────────────────────────────────────────────────────────┘
```

---

## Part 1: Lock-Free Ring Buffer

The core data structure for real-time systems. No mutexes, no blocking.

### `ring_buffer.h`

```c
/*
 * ring_buffer.h — Single-producer, single-consumer lock-free ring buffer
 *
 * This is THE data structure for real-time inter-thread communication.
 * Used in audio systems, video pipelines, and robotics control loops.
 *
 * Properties:
 *   - No locks — no priority inversion possible
 *   - O(1) push and pop
 *   - Fixed memory — no allocation in the hot path
 *   - Wait-free (producer and consumer never block each other)
 */

#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>

#define RING_BUFFER_SIZE 1024  /* Must be power of 2 */

struct sensor_sample {
    int32_t  values[6];      /* 6-axis sensor data */
    uint64_t timestamp_ns;   /* Kernel monotonic time */
    uint32_t sequence;       /* Sample sequence number */
    uint8_t  sensor_id;      /* Which sensor */
    uint8_t  flags;          /* Overrun, error flags */
};

struct ring_buffer {
    struct sensor_sample data[RING_BUFFER_SIZE];
    atomic_uint_least64_t head;  /* Written by producer */
    /* Padding to prevent false sharing between head and tail */
    char _pad[64 - sizeof(atomic_uint_least64_t)];
    atomic_uint_least64_t tail;  /* Written by consumer */
};

static inline struct ring_buffer *ring_buffer_create(void)
{
    struct ring_buffer *rb = aligned_alloc(64, sizeof(struct ring_buffer));
    if (rb) {
        memset(rb, 0, sizeof(*rb));
        atomic_store(&rb->head, 0);
        atomic_store(&rb->tail, 0);
    }
    return rb;
}

static inline void ring_buffer_destroy(struct ring_buffer *rb)
{
    free(rb);
}

static inline bool ring_buffer_push(struct ring_buffer *rb,
                                     const struct sensor_sample *sample)
{
    uint64_t head = atomic_load_explicit(&rb->head, memory_order_relaxed);
    uint64_t tail = atomic_load_explicit(&rb->tail, memory_order_acquire);

    if (head - tail >= RING_BUFFER_SIZE)
        return false;  /* Buffer full — sample dropped */

    rb->data[head & (RING_BUFFER_SIZE - 1)] = *sample;

    atomic_store_explicit(&rb->head, head + 1, memory_order_release);
    return true;
}

static inline bool ring_buffer_pop(struct ring_buffer *rb,
                                    struct sensor_sample *sample)
{
    uint64_t tail = atomic_load_explicit(&rb->tail, memory_order_relaxed);
    uint64_t head = atomic_load_explicit(&rb->head, memory_order_acquire);

    if (tail >= head)
        return false;  /* Buffer empty */

    *sample = rb->data[tail & (RING_BUFFER_SIZE - 1)];

    atomic_store_explicit(&rb->tail, tail + 1, memory_order_release);
    return true;
}

static inline uint64_t ring_buffer_count(struct ring_buffer *rb)
{
    return atomic_load(&rb->head) - atomic_load(&rb->tail);
}

#endif /* RING_BUFFER_H */
```

---

## Part 2: Sensor Pipeline Application

### `sensor_pipeline.c`

```c
/*
 * sensor_pipeline.c — Real-time sensor data pipeline
 *
 * Brings together: RT scheduling, lock-free buffers, timing measurement
 *
 * Architecture:
 *   Producer thread (RT FIFO 80) → Ring Buffer → Consumer thread (RT FIFO 60)
 *   Monitor thread (normal) watches timing statistics
 *
 * Build:  gcc -O2 -o sensor_pipeline sensor_pipeline.c -lpthread -lrt -lm
 * Run:    sudo ./sensor_pipeline --rate 1000 --duration 30
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include <sched.h>
#include <time.h>
#include <signal.h>
#include <math.h>
#include <sys/mman.h>
#include <getopt.h>

#include "ring_buffer.h"

#define NSEC_PER_SEC  1000000000LL
#define NSEC_PER_US   1000LL

/* ──── Configuration ──── */

struct pipeline_config {
    int sample_rate_hz;     /* Sensor sampling rate */
    int duration_sec;       /* Test duration */
    int producer_priority;  /* RT priority for sensor thread */
    int consumer_priority;  /* RT priority for processing thread */
    int producer_cpu;       /* CPU affinity */
    int consumer_cpu;
};

/* ──── Statistics (shared, updated atomically) ──── */

struct pipeline_stats {
    atomic_ulong produced;
    atomic_ulong consumed;
    atomic_ulong dropped;
    atomic_ulong overruns;      /* Deadline misses */
    atomic_long  max_latency_ns;
    atomic_long  max_jitter_ns;
};

static volatile int running = 1;
static struct ring_buffer *rb;
static struct pipeline_stats stats;

static void signal_handler(int sig) { (void)sig; running = 0; }

static inline void timespec_add_ns(struct timespec *ts, long long ns)
{
    ts->tv_nsec += ns;
    while (ts->tv_nsec >= NSEC_PER_SEC) {
        ts->tv_nsec -= NSEC_PER_SEC;
        ts->tv_sec++;
    }
}

/* ──── Producer Thread (Sensor Reader) ──── */

static void *producer_thread(void *arg)
{
    struct pipeline_config *cfg = arg;
    struct timespec next_wakeup, actual_wakeup;
    long long period_ns = NSEC_PER_SEC / cfg->sample_rate_hz;
    uint32_t sequence = 0;

    /* Pin to CPU */
    if (cfg->producer_cpu >= 0) {
        cpu_set_t mask;
        CPU_ZERO(&mask);
        CPU_SET(cfg->producer_cpu, &mask);
        pthread_setaffinity_np(pthread_self(), sizeof(mask), &mask);
    }

    /* Lock memory */
    mlockall(MCL_CURRENT | MCL_FUTURE);

    clock_gettime(CLOCK_MONOTONIC, &next_wakeup);

    while (running) {
        /* Wait for next sample time */
        timespec_add_ns(&next_wakeup, period_ns);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_wakeup, NULL);

        /* Measure actual wakeup time (jitter) */
        clock_gettime(CLOCK_MONOTONIC, &actual_wakeup);
        long long jitter = (actual_wakeup.tv_sec - next_wakeup.tv_sec) * NSEC_PER_SEC +
                           (actual_wakeup.tv_nsec - next_wakeup.tv_nsec);

        if (jitter < 0) jitter = 0;

        /* Check for deadline miss */
        if (jitter > period_ns / 2)
            atomic_fetch_add(&stats.overruns, 1);

        /* Update max jitter */
        long current_max = atomic_load(&stats.max_jitter_ns);
        while (jitter > current_max) {
            if (atomic_compare_exchange_weak(&stats.max_jitter_ns,
                                             &current_max, jitter))
                break;
        }

        /* Generate sensor sample */
        struct sensor_sample sample = {
            .values = {
                (int32_t)(1000.0 * sin(sequence * 0.01)),  /* Simulate sine wave */
                (int32_t)(1000.0 * cos(sequence * 0.01)),
                1000,  /* Gravity */
                (int32_t)(100 * sin(sequence * 0.005)),
                (int32_t)(100 * cos(sequence * 0.005)),
                0,
            },
            .timestamp_ns = actual_wakeup.tv_sec * NSEC_PER_SEC +
                            actual_wakeup.tv_nsec,
            .sequence = sequence++,
            .sensor_id = 0,
            .flags = 0,
        };

        /* Push to ring buffer */
        if (!ring_buffer_push(rb, &sample))
            atomic_fetch_add(&stats.dropped, 1);

        atomic_fetch_add(&stats.produced, 1);
    }

    return NULL;
}

/* ──── Consumer Thread (Data Processor) ──── */

static void *consumer_thread(void *arg)
{
    struct pipeline_config *cfg = arg;
    struct sensor_sample sample;
    uint64_t last_timestamp = 0;

    /* Pin to CPU */
    if (cfg->consumer_cpu >= 0) {
        cpu_set_t mask;
        CPU_ZERO(&mask);
        CPU_SET(cfg->consumer_cpu, &mask);
        pthread_setaffinity_np(pthread_self(), sizeof(mask), &mask);
    }

    while (running) {
        if (ring_buffer_pop(rb, &sample)) {
            /* Calculate end-to-end latency */
            struct timespec now;
            clock_gettime(CLOCK_MONOTONIC, &now);
            long long latency = (now.tv_sec * NSEC_PER_SEC + now.tv_nsec) -
                                sample.timestamp_ns;

            /* Update max latency */
            long current_max = atomic_load(&stats.max_latency_ns);
            while (latency > current_max) {
                if (atomic_compare_exchange_weak(&stats.max_latency_ns,
                                                 &current_max, latency))
                    break;
            }

            /* Process the data (simulate work) */
            volatile double magnitude = 0;
            for (int i = 0; i < 6; i++)
                magnitude += sample.values[i] * sample.values[i];
            magnitude = sqrt(magnitude);

            /* Check for dropped samples */
            if (last_timestamp > 0 && sample.timestamp_ns > last_timestamp) {
                /* We could detect gaps here */
            }
            last_timestamp = sample.timestamp_ns;

            atomic_fetch_add(&stats.consumed, 1);
        } else {
            /* Buffer empty — yield briefly */
            sched_yield();
        }
    }

    return NULL;
}

/* ──── Monitor Thread ──── */

static void *monitor_thread(void *arg)
{
    (void)arg;

    while (running) {
        unsigned long prod = atomic_load(&stats.produced);
        unsigned long cons = atomic_load(&stats.consumed);
        unsigned long drop = atomic_load(&stats.dropped);
        unsigned long over = atomic_load(&stats.overruns);
        long max_lat = atomic_load(&stats.max_latency_ns);
        long max_jit = atomic_load(&stats.max_jitter_ns);
        uint64_t buf_count = ring_buffer_count(rb);

        printf("\r  Produced: %8lu  Consumed: %8lu  Dropped: %4lu  "
               "Overruns: %4lu  MaxLat: %6ldμs  MaxJit: %6ldμs  "
               "BufLevel: %3lu",
               prod, cons, drop, over,
               max_lat / NSEC_PER_US, max_jit / NSEC_PER_US,
               buf_count);
        fflush(stdout);

        sleep(1);
    }
    printf("\n");
    return NULL;
}

/* ──── Thread Creation Helper ──── */

static int create_rt_thread(pthread_t *thread, void *(*func)(void *),
                            void *arg, int policy, int priority)
{
    pthread_attr_t attr;
    struct sched_param param;
    int ret;

    pthread_attr_init(&attr);

    if (policy == SCHED_FIFO || policy == SCHED_RR) {
        pthread_attr_setschedpolicy(&attr, policy);
        param.sched_priority = priority;
        pthread_attr_setschedparam(&attr, &param);
        pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    }

    ret = pthread_create(thread, &attr, func, arg);
    pthread_attr_destroy(&attr);

    return ret;
}

/* ──── Main ──── */

int main(int argc, char *argv[])
{
    struct pipeline_config cfg = {
        .sample_rate_hz = 1000,  /* 1 kHz */
        .duration_sec = 30,
        .producer_priority = 80,
        .consumer_priority = 60,
        .producer_cpu = 0,
        .consumer_cpu = 1,
    };

    /* Parse arguments */
    static struct option opts[] = {
        {"rate",     required_argument, 0, 'r'},
        {"duration", required_argument, 0, 'd'},
        {"help",     no_argument,       0, 'h'},
        {0, 0, 0, 0},
    };

    int opt;
    while ((opt = getopt_long(argc, argv, "r:d:h", opts, NULL)) != -1) {
        switch (opt) {
        case 'r': cfg.sample_rate_hz = atoi(optarg); break;
        case 'd': cfg.duration_sec = atoi(optarg); break;
        case 'h':
            printf("Usage: %s [--rate HZ] [--duration SEC]\n", argv[0]);
            return 0;
        }
    }

    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);

    printf("═══════════════════════════════════════════════════\n");
    printf("  Real-Time Sensor Data Pipeline\n");
    printf("  Rate: %d Hz | Duration: %d sec\n",
           cfg.sample_rate_hz, cfg.duration_sec);
    printf("═══════════════════════════════════════════════════\n\n");

    /* Create ring buffer */
    rb = ring_buffer_create();
    if (!rb) {
        fprintf(stderr, "Failed to create ring buffer\n");
        return 1;
    }

    /* Initialize stats */
    memset(&stats, 0, sizeof(stats));

    /* Create threads */
    pthread_t prod_tid, cons_tid, mon_tid;

    if (create_rt_thread(&prod_tid, producer_thread, &cfg,
                         SCHED_FIFO, cfg.producer_priority) != 0) {
        fprintf(stderr, "Failed to create producer (run with sudo)\n");
        ring_buffer_destroy(rb);
        return 1;
    }

    if (create_rt_thread(&cons_tid, consumer_thread, &cfg,
                         SCHED_FIFO, cfg.consumer_priority) != 0) {
        fprintf(stderr, "Failed to create consumer\n");
        running = 0;
        pthread_join(prod_tid, NULL);
        ring_buffer_destroy(rb);
        return 1;
    }

    pthread_create(&mon_tid, NULL, monitor_thread, NULL);

    /* Wait for duration */
    sleep(cfg.duration_sec);
    running = 0;

    /* Wait for threads */
    pthread_join(prod_tid, NULL);
    pthread_join(cons_tid, NULL);
    pthread_join(mon_tid, NULL);

    /* Final report */
    printf("\n═══════════════════════════════════════════════════\n");
    printf("  PIPELINE REPORT\n");
    printf("═══════════════════════════════════════════════════\n");
    printf("  Total produced:     %lu\n", atomic_load(&stats.produced));
    printf("  Total consumed:     %lu\n", atomic_load(&stats.consumed));
    printf("  Samples dropped:    %lu\n", atomic_load(&stats.dropped));
    printf("  Deadline overruns:  %lu\n", atomic_load(&stats.overruns));
    printf("  Max end-to-end:     %ld μs\n",
           atomic_load(&stats.max_latency_ns) / NSEC_PER_US);
    printf("  Max wakeup jitter:  %ld μs\n",
           atomic_load(&stats.max_jitter_ns) / NSEC_PER_US);

    double drop_pct = atomic_load(&stats.produced) > 0
        ? 100.0 * atomic_load(&stats.dropped) / atomic_load(&stats.produced)
        : 0.0;
    printf("  Drop rate:          %.4f%%\n", drop_pct);
    printf("═══════════════════════════════════════════════════\n");

    ring_buffer_destroy(rb);
    return 0;
}
```

### Build

```bash
gcc -O2 -o sensor_pipeline sensor_pipeline.c -lpthread -lrt -lm
sudo ./sensor_pipeline --rate 1000 --duration 30
```

---

## Project Extensions

### Extension 1: Add Multiple Sensors
- Create 3 producer threads (accelerometer, gyroscope, temperature)
- Each at a different rate (1kHz, 100Hz, 10Hz)
- Single consumer does sensor fusion

### Extension 2: Connect to the Virtual Sensor Driver
- Use the driver from 04-device-drivers
- Producer reads from `/dev/robot_sensor` via `ioctl`
- Kernel → user-space pipeline

### Extension 3: Add a PID Control Output
- Consumer runs a PID controller on the sensor data
- Outputs motor commands to a virtual actuator
- Measure the full control loop latency

### Extension 4: Visualize with Python
- Write a Python script that reads from a shared memory region
- Plot sensor data and latency histograms in real time
- Use matplotlib or pyqtgraph

---

## What You've Learned in Phase 1

| Topic | Skills Gained |
|-------|--------------|
| Linux Fundamentals | System calls, /proc, processes |
| Process Scheduling | CFS, RT policies, CPU affinity |
| Kernel Modules | Writing code that runs in the kernel |
| Device Drivers | Character devices, ioctl, /dev files |
| Real-Time Linux | PREEMPT_RT, latency measurement, RT best practices |
| Memory Systems | Cache hierarchy, DMA, NUMA, zero-copy |
| **Project** | Lock-free ring buffer, multi-threaded RT pipeline |

**You can now:**
- Debug any Linux system performance issue
- Write kernel modules and device drivers
- Build real-time control systems with bounded latency
- Understand how data moves through the hardware stack

---

## Next Phase

Now let's build on this foundation with ROS 2 — the robotics middleware:

👉 **[Phase 2: ROS 2 Internals](../../phase2-ros2-internals/)**
