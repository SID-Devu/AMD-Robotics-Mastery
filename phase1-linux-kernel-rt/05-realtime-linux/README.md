# 05 – Real-Time Linux (PREEMPT_RT)

> **Week 4-5 | Estimated time: 15-20 hours**  
> **Goal:** Make Linux deterministic. Guarantee that your robot's control loop runs exactly on time, every time.

---

## The Real-Time Problem

Standard Linux is a **general-purpose** OS. It optimizes for **throughput** (total work done) not **latency** (time to respond).

```
Standard Linux:                    Real-Time Linux:
                                   
Response time fluctuates:          Response time is bounded:
                                   
│ ████                             │ ██
│ ██   ████                        │ ██  ██
│ ██   ██████                      │ ████████
│ ██████████                       │ ████████
│ ████████████                     │ ████████████
│ ██████████████████               │ ████████████████
└─────────────────── time          └─────────────────── time
  10us    500us                      10us   100us

Worst case: ~500μs ← UNACCEPTABLE  Worst case: ~100μs ← PREDICTABLE
  for 1kHz motor control              for 1kHz motor control
```

**Real-time ≠ fast.** Real-time = **predictable**. A system that always responds in 100μs is better than one that usually responds in 10μs but sometimes takes 5ms.

---

## Why Standard Linux Isn't Real-Time

Several things can delay your high-priority task:

### 1. Non-Preemptible Kernel Sections
Standard Linux kernel code can **disable preemption** to protect data structures. During this time, your RT task waits.

### 2. Interrupt Handling
Interrupts are processed immediately, interrupting your task. A burst of network interrupts can delay motor control.

### 3. Spinlocks with IRQs Disabled
When a spinlock disables interrupts, nothing else can run — including your RT task.

### 4. Priority Inversion
A low-priority task holds a lock that your high-priority task needs.

---

## PREEMPT_RT Patch

The PREEMPT_RT patch transforms Linux into a real-time OS:

| Feature | Standard Linux | PREEMPT_RT |
|---------|---------------|------------|
| Spinlocks | Disable preemption | Converted to RT mutexes (sleepable) |
| IRQ handlers | Run in hard interrupt context | Run as kernel threads (schedulable) |
| Priority inheritance | Optional | Mandatory for all locks |
| Preemption | Only at certain points | Nearly everywhere in kernel |
| Worst-case latency | ~500μs - 10ms | ~10μs - 100μs |

### How to Build a PREEMPT_RT Kernel

```bash
# 1. Download kernel source and RT patch
KVER=6.6.30
RT_VER=6.6.30-rt30

wget https://cdn.kernel.org/pub/linux/kernel/v6.x/linux-${KVER}.tar.xz
wget https://cdn.kernel.org/pub/linux/kernel/projects/rt/6.6/patch-${RT_VER}.patch.xz

# 2. Extract and patch
tar xf linux-${KVER}.tar.xz
cd linux-${KVER}
xzcat ../patch-${RT_VER}.patch.xz | patch -p1

# 3. Configure
make menuconfig
# Navigate to:
#   General Setup →
#     Preemption Model →
#       (X) Fully Preemptible Kernel (Real-Time)
#
# Also enable:
#   Kernel hacking →
#     Tracers →
#       [*] Kernel function tracer
#       [*] Scheduling Latency Tracer

# 4. Build
make -j$(nproc)
sudo make modules_install
sudo make install

# 5. Update bootloader and reboot
sudo update-grub
sudo reboot

# 6. Verify
uname -r  # Should show -rt suffix
cat /sys/kernel/realtime  # Should show 1
```

---

## Measuring Latency with cyclictest

`cyclictest` is the standard tool for measuring real-time latency.

```bash
# Install
sudo apt install rt-tests

# Basic test: measure latency for 60 seconds
sudo cyclictest -t1 -p 80 -n -i 1000 -l 60000

# Parameters:
#   -t1     : 1 thread
#   -p 80   : priority 80 (SCHED_FIFO)
#   -n      : use clock_nanosleep
#   -i 1000 : interval 1000μs (1ms = 1kHz)
#   -l 60000: 60000 loops (60 seconds)

# Full test with histogram
sudo cyclictest -t4 -p 80 -n -i 1000 -l 100000 -h 200 -q > histogram.txt

# Stress test: run cyclictest while system is under load
stress-ng --cpu $(nproc) --io 4 --vm 2 --vm-bytes 256M &
sudo cyclictest -t1 -p 80 -n -i 1000 -l 60000
kill %1  # Stop stress test
```

**What to look for:**
- **Avg**: Average latency (should be < 30μs on PREEMPT_RT)
- **Max**: Worst-case latency (THE most important number)
- Standard Linux: max can be 500μs+
- PREEMPT_RT: max should be < 100μs

---

## Hands-On: Real-Time Latency Profiler

### `rt_latency_profiler.c`

```c
/*
 * rt_latency_profiler.c — Measure and profile real-time latency
 *
 * This is a simplified version of cyclictest that you build yourself.
 * Understanding this code is essential for robotics RT development.
 *
 * Build:  gcc -o rt_profiler rt_latency_profiler.c -lpthread -lrt -lm
 * Run:    sudo ./rt_profiler --period 1000 --duration 30
 *
 * What it does:
 *   1. Creates a real-time thread (SCHED_FIFO, priority 80)
 *   2. Sleeps for exactly 'period' microseconds
 *   3. Measures the actual wakeup time
 *   4. Records the difference (jitter/latency)
 *   5. Builds a histogram and reports statistics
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
#include <errno.h>
#include <getopt.h>
#include <sys/mman.h>

#define MAX_HIST_US  500    /* Histogram up to 500μs */
#define NSEC_PER_SEC 1000000000LL
#define NSEC_PER_US  1000LL

/* ──── Statistics ──── */

struct rt_stats {
    long long min_ns;
    long long max_ns;
    long long sum_ns;
    long long sum_sq_ns;   /* For standard deviation */
    unsigned long count;
    unsigned long overruns; /* Times latency exceeded threshold */
    unsigned long histogram[MAX_HIST_US];
};

static volatile int running = 1;

static void signal_handler(int sig)
{
    (void)sig;
    running = 0;
}

/* ──── Time helpers ──── */

static inline void timespec_add_ns(struct timespec *ts, long long ns)
{
    ts->tv_nsec += ns;
    while (ts->tv_nsec >= NSEC_PER_SEC) {
        ts->tv_nsec -= NSEC_PER_SEC;
        ts->tv_sec++;
    }
}

static inline long long timespec_diff_ns(struct timespec *a, struct timespec *b)
{
    return (b->tv_sec - a->tv_sec) * NSEC_PER_SEC +
           (b->tv_nsec - a->tv_nsec);
}

/* ──── RT Thread ──── */

struct rt_config {
    int period_us;       /* Target period in microseconds */
    int duration_sec;    /* Test duration */
    int priority;        /* RT priority */
    int cpu;             /* CPU to pin to (-1 = any) */
    int threshold_us;    /* Overrun threshold */
    struct rt_stats stats;
};

static void *rt_thread(void *arg)
{
    struct rt_config *cfg = (struct rt_config *)arg;
    struct timespec next, now;
    long long latency_ns;
    long period_ns = cfg->period_us * NSEC_PER_US;
    unsigned long target_loops = (unsigned long)cfg->duration_sec *
                                  (1000000 / cfg->period_us);

    /* Initialize statistics */
    cfg->stats.min_ns = NSEC_PER_SEC;  /* Start high */
    cfg->stats.max_ns = 0;
    cfg->stats.sum_ns = 0;
    cfg->stats.sum_sq_ns = 0;
    cfg->stats.count = 0;
    cfg->stats.overruns = 0;
    memset(cfg->stats.histogram, 0, sizeof(cfg->stats.histogram));

    /* Pin to CPU if requested */
    if (cfg->cpu >= 0) {
        cpu_set_t mask;
        CPU_ZERO(&mask);
        CPU_SET(cfg->cpu, &mask);
        pthread_setaffinity_np(pthread_self(), sizeof(mask), &mask);
    }

    /* Lock all current and future memory pages (prevent page faults) */
    mlockall(MCL_CURRENT | MCL_FUTURE);

    /* Get starting time */
    clock_gettime(CLOCK_MONOTONIC, &next);

    printf("RT thread started: period=%dμs, priority=%d, cpu=%d\n",
           cfg->period_us, cfg->priority,
           cfg->cpu >= 0 ? cfg->cpu : sched_getcpu());
    printf("Running for %d seconds (%lu iterations)...\n\n",
           cfg->duration_sec, target_loops);

    while (running && cfg->stats.count < target_loops) {
        /* Calculate next wakeup time */
        timespec_add_ns(&next, period_ns);

        /*
         * clock_nanosleep with TIMER_ABSTIME
         *
         * This is the KEY function for RT periodic tasks.
         * - CLOCK_MONOTONIC: not affected by NTP adjustments
         * - TIMER_ABSTIME:   sleep until absolute time, not relative
         *
         * Why absolute? Relative sleep accumulates drift:
         *   sleep(1ms) + work(0.5ms) = period of 1.5ms (WRONG)
         *
         * Absolute sleep removes drift:
         *   sleep_until(T+1ms) + work = period of exactly 1ms
         */
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);

        /* Measure actual wakeup time */
        clock_gettime(CLOCK_MONOTONIC, &now);

        /* Calculate latency (how late we woke up) */
        latency_ns = timespec_diff_ns(&next, &now);

        if (latency_ns < 0)
            latency_ns = 0;  /* Woke up early (shouldn't happen) */

        /* Update statistics */
        cfg->stats.count++;
        cfg->stats.sum_ns += latency_ns;
        cfg->stats.sum_sq_ns += (latency_ns / 1000) * (latency_ns / 1000);

        if (latency_ns < cfg->stats.min_ns)
            cfg->stats.min_ns = latency_ns;
        if (latency_ns > cfg->stats.max_ns)
            cfg->stats.max_ns = latency_ns;

        /* Histogram */
        long us = latency_ns / NSEC_PER_US;
        if (us < MAX_HIST_US)
            cfg->stats.histogram[us]++;
        else
            cfg->stats.histogram[MAX_HIST_US - 1]++;

        /* Overrun check */
        if (us > cfg->threshold_us)
            cfg->stats.overruns++;

        /* Progress indicator every second */
        if (cfg->stats.count % (1000000 / cfg->period_us) == 0) {
            int elapsed = cfg->stats.count / (1000000 / cfg->period_us);
            printf("\r  [%d/%d sec] cur=%lldμs avg=%lldμs max=%lldμs overruns=%lu",
                   elapsed, cfg->duration_sec,
                   latency_ns / NSEC_PER_US,
                   (cfg->stats.sum_ns / cfg->stats.count) / NSEC_PER_US,
                   cfg->stats.max_ns / NSEC_PER_US,
                   cfg->stats.overruns);
            fflush(stdout);
        }
    }

    printf("\n");
    return NULL;
}

/* ──── Report ──── */

static void print_report(struct rt_config *cfg)
{
    struct rt_stats *s = &cfg->stats;
    double avg_us = (double)s->sum_ns / s->count / NSEC_PER_US;
    double avg_ns = (double)s->sum_ns / s->count;
    double variance_ns2 = (double)s->sum_sq_ns / s->count - avg_ns * avg_ns;
    double stddev_us = sqrt(variance_ns2 > 0 ? variance_ns2 : 0) / NSEC_PER_US;

    printf("\n");
    printf("╔══════════════════════════════════════════════════════╗\n");
    printf("║          REAL-TIME LATENCY REPORT                   ║\n");
    printf("╠══════════════════════════════════════════════════════╣\n");
    printf("║  Period:      %6d μs (%d Hz)                     ║\n",
           cfg->period_us, 1000000 / cfg->period_us);
    printf("║  Duration:    %6d seconds                        ║\n",
           cfg->duration_sec);
    printf("║  Iterations:  %6lu                                ║\n",
           s->count);
    printf("║  CPU:         %6d                                ║\n",
           cfg->cpu >= 0 ? cfg->cpu : -1);
    printf("║  Priority:    %6d (SCHED_FIFO)                   ║\n",
           cfg->priority);
    printf("╠══════════════════════════════════════════════════════╣\n");
    printf("║  Min latency:    %8lld μs                       ║\n",
           s->min_ns / NSEC_PER_US);
    printf("║  Avg latency:    %8.1f μs                       ║\n", avg_us);
    printf("║  Max latency:    %8lld μs   ← MOST IMPORTANT   ║\n",
           s->max_ns / NSEC_PER_US);
    printf("║  Std deviation:  %8.1f μs                       ║\n", stddev_us);
    printf("║  Overruns:       %8lu (> %dμs)                  ║\n",
           s->overruns, cfg->threshold_us);
    printf("╠══════════════════════════════════════════════════════╣\n");

    /* Quality assessment */
    long max_us = s->max_ns / NSEC_PER_US;
    printf("║  Assessment:  ");
    if (max_us < 50)
        printf("EXCELLENT — Ready for 1kHz control         ║\n");
    else if (max_us < 100)
        printf("GOOD — Suitable for most robotics          ║\n");
    else if (max_us < 500)
        printf("MARGINAL — May miss deadlines under load   ║\n");
    else
        printf("POOR — NOT suitable for RT robotics        ║\n");

    printf("╚══════════════════════════════════════════════════════╝\n");

    /* Print histogram */
    printf("\nLatency Histogram:\n");
    unsigned long max_count = 0;
    for (int i = 0; i < MAX_HIST_US; i++) {
        if (s->histogram[i] > max_count)
            max_count = s->histogram[i];
    }

    /* Find meaningful range */
    int hist_end = MAX_HIST_US - 1;
    while (hist_end > 0 && s->histogram[hist_end] == 0)
        hist_end--;
    hist_end = (hist_end / 10 + 1) * 10;  /* Round up to 10 */
    if (hist_end > MAX_HIST_US) hist_end = MAX_HIST_US;

    /* Group into buckets of 5μs */
    for (int i = 0; i < hist_end; i += 5) {
        unsigned long bucket = 0;
        for (int j = i; j < i + 5 && j < MAX_HIST_US; j++)
            bucket += s->histogram[j];

        int bar_len = max_count > 0 ? (int)(50.0 * bucket / max_count) : 0;
        printf("  %3d-%3dμs │", i, i + 4);
        for (int b = 0; b < bar_len; b++)
            printf("█");
        if (bucket > 0)
            printf(" %lu", bucket);
        printf("\n");
    }
}

/* ──── Main ──── */

int main(int argc, char *argv[])
{
    struct rt_config cfg = {
        .period_us = 1000,     /* 1ms = 1kHz */
        .duration_sec = 10,
        .priority = 80,
        .cpu = -1,
        .threshold_us = 100,
    };

    /* Parse arguments */
    static struct option long_opts[] = {
        {"period",    required_argument, 0, 'p'},
        {"duration",  required_argument, 0, 'd'},
        {"priority",  required_argument, 0, 'r'},
        {"cpu",       required_argument, 0, 'c'},
        {"threshold", required_argument, 0, 't'},
        {"help",      no_argument,       0, 'h'},
        {0, 0, 0, 0},
    };

    int opt;
    while ((opt = getopt_long(argc, argv, "p:d:r:c:t:h", long_opts, NULL)) != -1) {
        switch (opt) {
        case 'p': cfg.period_us = atoi(optarg); break;
        case 'd': cfg.duration_sec = atoi(optarg); break;
        case 'r': cfg.priority = atoi(optarg); break;
        case 'c': cfg.cpu = atoi(optarg); break;
        case 't': cfg.threshold_us = atoi(optarg); break;
        case 'h':
            printf("Usage: %s [options]\n"
                   "  -p, --period N     Period in μs (default: 1000)\n"
                   "  -d, --duration N   Duration in seconds (default: 10)\n"
                   "  -r, --priority N   RT priority 1-99 (default: 80)\n"
                   "  -c, --cpu N        Pin to CPU N (default: any)\n"
                   "  -t, --threshold N  Overrun threshold μs (default: 100)\n",
                   argv[0]);
            return 0;
        }
    }

    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);

    printf("═══════════════════════════════════════════════════\n");
    printf("  Real-Time Latency Profiler\n");
    printf("═══════════════════════════════════════════════════\n");

    /* Check for RT kernel */
    if (access("/sys/kernel/realtime", F_OK) == 0)
        printf("  Kernel: PREEMPT_RT detected ✓\n");
    else
        printf("  Kernel: Standard (no PREEMPT_RT) — expect higher latency\n");

    /* Create RT thread */
    pthread_t thread;
    pthread_attr_t attr;
    struct sched_param param;

    pthread_attr_init(&attr);
    pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
    param.sched_priority = cfg.priority;
    pthread_attr_setschedparam(&attr, &param);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);

    int ret = pthread_create(&thread, &attr, rt_thread, &cfg);
    if (ret != 0) {
        fprintf(stderr, "Failed to create RT thread: %s\n", strerror(ret));
        if (ret == EPERM)
            fprintf(stderr, "Run with sudo for real-time scheduling\n");
        return 1;
    }

    pthread_join(thread, NULL);
    print_report(&cfg);

    return 0;
}
```

---

## RT Programming Best Practices

### 1. Memory Locking

```c
#include <sys/mman.h>

/* Lock ALL memory pages — prevents page faults in RT code */
mlockall(MCL_CURRENT | MCL_FUTURE);

/* Why? A page fault takes 1-100ms (disk access).
 * During a page fault, your motor control doesn't run. */
```

### 2. Pre-fault the Stack

```c
/* Touch all stack pages so they're in RAM before RT work starts */
static void prefault_stack(void)
{
    unsigned char dummy[8192];
    memset(dummy, 0, sizeof(dummy));
}
```

### 3. Avoid Dynamic Allocation in RT Paths

```c
/* BAD — malloc may trigger page faults or lock contention */
void rt_loop(void) {
    while (1) {
        char *buf = malloc(1024);  /* NEVER in RT path */
        process(buf);
        free(buf);
    }
}

/* GOOD — pre-allocate everything */
void rt_loop(void) {
    char buf[1024];  /* Stack allocation, pre-faulted */
    while (1) {
        process(buf);
    }
}
```

### 4. Use CLOCK_MONOTONIC

```c
/* BAD — CLOCK_REALTIME can jump (NTP, daylight saving) */
clock_gettime(CLOCK_REALTIME, &ts);

/* GOOD — monotonic never jumps backward */
clock_gettime(CLOCK_MONOTONIC, &ts);
```

### 5. Absolute vs Relative Sleep

```c
/* BAD — accumulates drift */
while (1) {
    do_work();
    usleep(1000);  /* 1ms relative — but work time adds up */
}

/* GOOD — no drift */
clock_gettime(CLOCK_MONOTONIC, &next);
while (1) {
    timespec_add_ns(&next, 1000000);  /* Exactly 1ms from last */
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    do_work();
}
```

---

## Exercises

### Exercise 1: Measure Your System

```bash
# Install rt-tests
sudo apt install rt-tests stress-ng

# Test without load
sudo cyclictest -t1 -p 80 -n -i 1000 -l 30000

# Test with CPU load
stress-ng --cpu $(nproc) &
sudo cyclictest -t1 -p 80 -n -i 1000 -l 30000
kill %1

# Test with I/O load
stress-ng --io 8 &
sudo cyclictest -t1 -p 80 -n -i 1000 -l 30000
kill %1

# Record max latency for each. How much does it change?
```

### Exercise 2: Build and Test the Profiler

```bash
gcc -o rt_profiler rt_latency_profiler.c -lpthread -lrt -lm
sudo ./rt_profiler --period 1000 --duration 30 --cpu 0
```

### Exercise 3: Compare Kernels

If possible, compare results between:
1. Standard kernel (default Ubuntu/Fedora)
2. `PREEMPT` kernel (linux-lowlatency package)
3. `PREEMPT_RT` kernel (full RT patch)

### Exercise 4: RT Motor Control Simulation

Write a program that:
1. Simulates a PID motor control loop at 1 kHz
2. Reads from the virtual sensor driver (04-device-drivers)
3. Runs with SCHED_FIFO priority 80
4. Logs every deadline miss
5. Compare with and without RT scheduling

---

## What's Next

The final piece: understanding how data moves between CPU, GPU, and devices:

👉 **[06 – Memory Systems](../06-memory-systems/)**
