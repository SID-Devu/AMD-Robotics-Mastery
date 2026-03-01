# 02 – Process Scheduling

> **Week 1-2 | Estimated time: 12-15 hours**  
> **Goal:** Understand how Linux decides which process runs on which CPU, and why this matters for real-time robotics.

---

## Why Scheduling Matters for Robotics

Your robot has multiple tasks competing for the CPU:

| Task | Deadline | What Happens If Late |
|------|----------|---------------------|
| Motor control loop | 1 ms | Robot jerks or crashes |
| Camera frame processing | 33 ms | Missed frames |
| SLAM computation | 100 ms | Wrong position estimate |
| Logging | 1 s | Missing data |
| UI update | 100 ms | Laggy display |

The scheduler decides which of these runs and when. A bad scheduling decision can make your robot crash into a wall because it updated the UI instead of processing an obstacle detection frame.

---

## How the CPU Runs Processes

A CPU core can only run **one process at a time**. The illusion of multitasking comes from switching between processes very quickly.

```
Time ──────────────────────────────────────────────→

Core 0:  [Process A][  B  ][  A  ][  C  ][  A  ]
Core 1:  [Process D][  E  ][  D  ][  D  ][  E  ]

         ↑         ↑      ↑      ↑      ↑
     Context    Context  ...   ...   ...
     Switch     Switch
```

A **context switch** saves the current process's state (registers, program counter) and loads another process's state. This takes ~1-5 microseconds.

---

## Linux Scheduling Policies

Linux has two categories of schedulers:

### 1. Normal (Fair) Scheduling — CFS

**Completely Fair Scheduler (CFS)** is the default. It tries to give every process a fair share of CPU time.

Key concepts:
- **Virtual runtime (vruntime)**: How much CPU time a process has used
- **Red-black tree**: CFS picks the process with the LOWEST vruntime
- **Nice value**: Priority adjustment (-20 = highest, 19 = lowest)
- **Time slice**: CFS doesn't use fixed time slices — it calculates them dynamically

```
Nice Value:  -20 ─────────── 0 ─────────── 19
Priority:    High          Normal           Low
CPU Share:   More                          Less
```

### 2. Real-Time Scheduling — FIFO and RR

For time-critical tasks (motor control, safety systems):

- **SCHED_FIFO**: Runs until it voluntarily yields or something higher priority arrives. First In, First Out.
- **SCHED_RR**: Like FIFO but with a time quantum. Round Robin among same-priority tasks.

Real-time priorities: **1-99** (higher number = higher priority)

**A real-time process ALWAYS preempts a normal process.** This is why we use RT scheduling for motor control.

```
Priority Hierarchy:
┌─────────────────────────────────────┐
│  RT Priority 99 — SCHED_FIFO/RR    │  ← Motor safety cutoff
│  RT Priority 80 — SCHED_FIFO       │  ← Motor control
│  RT Priority 50 — SCHED_FIFO       │  ← Sensor reading
│  RT Priority 1  — SCHED_RR         │  ← Camera capture
├─────────────────────────────────────┤
│  Nice -20       — SCHED_OTHER      │  ← SLAM computation
│  Nice  0        — SCHED_OTHER      │  ← ROS 2 nodes
│  Nice  19       — SCHED_OTHER      │  ← Logging, UI
└─────────────────────────────────────┘
```

---

## Hands-On: Scheduling Policy Explorer

### `sched_explorer.c`

```c
/*
 * sched_explorer.c — Explore and modify scheduling policies
 *
 * Demonstrates how to:
 *   1. Read the current scheduling policy and priority
 *   2. Create threads with different policies
 *   3. Measure the impact on execution timing
 *
 * Build:  gcc -o sched_explorer sched_explorer.c -lpthread -lrt
 * Run:    sudo ./sched_explorer
 *
 * Why sudo? Real-time scheduling requires CAP_SYS_NICE capability.
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include <sched.h>
#include <time.h>
#include <errno.h>
#include <sys/resource.h>

#define NUM_ITERATIONS  1000000
#define NUM_THREADS     4
#define BILLION         1000000000L

/* ──── Time measurement ──── */

static long long time_diff_ns(struct timespec *start, struct timespec *end)
{
    return (end->tv_sec - start->tv_sec) * BILLION +
           (end->tv_nsec - start->tv_nsec);
}

/* ──── Get scheduler name ──── */

static const char *policy_name(int policy)
{
    switch (policy) {
    case SCHED_OTHER: return "SCHED_OTHER (CFS/Normal)";
    case SCHED_FIFO:  return "SCHED_FIFO  (Real-Time)";
    case SCHED_RR:    return "SCHED_RR    (Real-Time Round-Robin)";
    case SCHED_BATCH: return "SCHED_BATCH (Batch)";
    case SCHED_IDLE:  return "SCHED_IDLE  (Idle)";
#ifdef SCHED_DEADLINE
    case SCHED_DEADLINE: return "SCHED_DEADLINE";
#endif
    default:          return "Unknown";
    }
}

/* ──── Print current scheduling info ──── */

static void print_sched_info(const char *label)
{
    int policy = sched_getscheduler(0);
    struct sched_param param;
    sched_getparam(0, &param);

    printf("  [%s]\n", label);
    printf("    Policy:   %s\n", policy_name(policy));
    printf("    Priority: %d\n", param.sched_priority);
    printf("    CPU:      %d\n", sched_getcpu());

    /* Nice value (only meaningful for SCHED_OTHER) */
    if (policy == SCHED_OTHER) {
        printf("    Nice:     %d\n", getpriority(PRIO_PROCESS, 0));
    }

    /* Time quantum (only for SCHED_RR) */
    if (policy == SCHED_RR) {
        struct timespec ts;
        sched_rr_get_interval(0, &ts);
        printf("    Quantum:  %ld ms\n",
               ts.tv_sec * 1000 + ts.tv_nsec / 1000000);
    }
}

/* ──── Busy work to measure scheduling ──── */

struct thread_result {
    int    thread_id;
    int    policy;
    int    priority;
    double elapsed_ms;
    long   jitter_max_us;  /* Maximum scheduling jitter */
};

static void *work_thread(void *arg)
{
    struct thread_result *result = (struct thread_result *)arg;
    struct timespec start, end, iter_start, iter_end;
    long max_jitter = 0;

    clock_gettime(CLOCK_MONOTONIC, &start);

    for (int i = 0; i < NUM_ITERATIONS; i++) {
        /* Measure time for each iteration to detect scheduling jitter */
        if (i % 10000 == 0) {
            clock_gettime(CLOCK_MONOTONIC, &iter_start);
        }

        /* Simulate work: floating point computation */
        volatile double x = 1.0;
        for (int j = 0; j < 10; j++) {
            x = x * 1.0001 + 0.0001;
        }

        if (i % 10000 == 0 && i > 0) {
            clock_gettime(CLOCK_MONOTONIC, &iter_end);
            long elapsed = time_diff_ns(&iter_start, &iter_end);
            /* Expected time is roughly constant; large values = preemption */
            if (elapsed > max_jitter) {
                max_jitter = elapsed;
            }
        }
    }

    clock_gettime(CLOCK_MONOTONIC, &end);
    result->elapsed_ms = time_diff_ns(&start, &end) / 1000000.0;
    result->jitter_max_us = max_jitter / 1000;

    return NULL;
}

/* ──── Experiment: Compare scheduling policies ──── */

static void run_experiment(int policy, int priority, const char *name)
{
    pthread_t threads[NUM_THREADS];
    struct thread_result results[NUM_THREADS];
    pthread_attr_t attr;
    struct sched_param param;

    printf("\n── Experiment: %s ──\n", name);

    pthread_attr_init(&attr);

    if (policy == SCHED_FIFO || policy == SCHED_RR) {
        pthread_attr_setschedpolicy(&attr, policy);
        param.sched_priority = priority;
        pthread_attr_setschedparam(&attr, &param);
        pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    }

    /* Create threads */
    for (int i = 0; i < NUM_THREADS; i++) {
        results[i].thread_id = i;
        results[i].policy = policy;
        results[i].priority = priority;

        int ret = pthread_create(&threads[i], &attr, work_thread, &results[i]);
        if (ret != 0) {
            fprintf(stderr, "    pthread_create failed: %s\n", strerror(ret));
            if (ret == EPERM) {
                fprintf(stderr, "    → Run with sudo for real-time scheduling\n");
            }
            return;
        }
    }

    /* Wait for all threads */
    for (int i = 0; i < NUM_THREADS; i++) {
        pthread_join(threads[i], NULL);
    }

    /* Print results */
    printf("    %-10s  %-12s  %-12s  %-15s\n",
           "Thread", "Time (ms)", "Jitter (us)", "Policy");
    printf("    %-10s  %-12s  %-12s  %-15s\n",
           "──────", "─────────", "──────────", "──────");

    double total_time = 0;
    long max_jitter = 0;
    for (int i = 0; i < NUM_THREADS; i++) {
        printf("    Thread %d   %10.2f    %10ld    %s (pri=%d)\n",
               results[i].thread_id,
               results[i].elapsed_ms,
               results[i].jitter_max_us,
               policy_name(results[i].policy),
               results[i].priority);
        total_time += results[i].elapsed_ms;
        if (results[i].jitter_max_us > max_jitter)
            max_jitter = results[i].jitter_max_us;
    }

    printf("    Average time: %.2f ms\n", total_time / NUM_THREADS);
    printf("    Max jitter:   %ld us\n", max_jitter);

    pthread_attr_destroy(&attr);
}

/* ──── CPU Affinity demonstration ──── */

static void demo_cpu_affinity(void)
{
    printf("\n── CPU Affinity ──\n");

    cpu_set_t mask;
    CPU_ZERO(&mask);

    /* Get current affinity */
    sched_getaffinity(0, sizeof(mask), &mask);
    int num_cpus = sysconf(_SC_NPROCESSORS_ONLN);

    printf("    Available CPUs: %d\n", num_cpus);
    printf("    Current mask:   ");
    for (int i = 0; i < num_cpus && i < 16; i++) {
        printf("%d", CPU_ISSET(i, &mask) ? 1 : 0);
    }
    printf("\n");

    /* Pin to CPU 0 */
    CPU_ZERO(&mask);
    CPU_SET(0, &mask);
    if (sched_setaffinity(0, sizeof(mask), &mask) == 0) {
        printf("    Pinned to CPU 0 (current CPU: %d)\n", sched_getcpu());
    }

    printf("\n    WHY THIS MATTERS FOR ROBOTICS:\n");
    printf("    • Pin motor control to CPU 0 (dedicated, no interference)\n");
    printf("    • Pin camera processing to CPU 1-2\n");
    printf("    • Let ROS 2 use remaining CPUs\n");
    printf("    • Prevents cache thrashing from thread migration\n");

    /* Restore all CPUs */
    CPU_ZERO(&mask);
    for (int i = 0; i < num_cpus; i++)
        CPU_SET(i, &mask);
    sched_setaffinity(0, sizeof(mask), &mask);
}

/* ──── Main ──── */

int main(void)
{
    printf("═══════════════════════════════════════════════════\n");
    printf("  Linux Scheduling Policy Explorer\n");
    printf("═══════════════════════════════════════════════════\n");

    /* Show current scheduling info */
    print_sched_info("Current Process");

    /* Print scheduler limits */
    printf("\n── Scheduler Priority Ranges ──\n");
    printf("    SCHED_FIFO:  %d to %d\n",
           sched_get_priority_min(SCHED_FIFO),
           sched_get_priority_max(SCHED_FIFO));
    printf("    SCHED_RR:    %d to %d\n",
           sched_get_priority_min(SCHED_RR),
           sched_get_priority_max(SCHED_RR));
    printf("    SCHED_OTHER: uses nice (-20 to 19)\n");

    /* Run experiments */
    run_experiment(SCHED_OTHER, 0, "Normal (CFS)");
    run_experiment(SCHED_FIFO, 50, "Real-Time FIFO (priority 50)");
    run_experiment(SCHED_RR, 50, "Real-Time Round-Robin (priority 50)");

    /* CPU affinity */
    demo_cpu_affinity();

    printf("\n═══════════════════════════════════════════════════\n");
    printf("  TAKEAWAY: Notice how RT policies have lower jitter.\n");
    printf("  This predictability is what robots need.\n");
    printf("═══════════════════════════════════════════════════\n");

    return 0;
}
```

---

## Hands-On: Real-Time Priority Setter for Robot Tasks

This is a practical tool you'd actually use on a real robot.

### `rt_priority_setter.py`

```python
#!/usr/bin/env python3
"""
rt_priority_setter.py — Set real-time scheduling for robot processes

Usage (as root):
    python3 rt_priority_setter.py --config robot_sched.yaml
    python3 rt_priority_setter.py --pid 1234 --policy fifo --priority 80
    python3 rt_priority_setter.py --name "motor_control" --policy fifo --priority 80

In a real robot, you'd run this at boot to set up the scheduling hierarchy.
"""

import os
import sys
import ctypes
import ctypes.util
import argparse
import subprocess
from dataclasses import dataclass
from typing import List, Optional


# ============================================================
# Low-level scheduling interface using ctypes
#
# We call the C library directly to show how it works.
# In production, you might use the `os.sched_*` functions or `psutil` module.
# ============================================================

# Load C library
libc = ctypes.CDLL(ctypes.util.find_library("c"), use_errno=True)

# Scheduling policies (from linux/sched.h)
SCHED_OTHER = 0   # CFS — normal tasks
SCHED_FIFO  = 1   # Real-time, first in first out
SCHED_RR    = 2   # Real-time, round robin
SCHED_BATCH = 3   # Batch processing
SCHED_IDLE  = 5   # Very low priority

POLICY_MAP = {
    "other": SCHED_OTHER,
    "fifo":  SCHED_FIFO,
    "rr":    SCHED_RR,
    "batch": SCHED_BATCH,
    "idle":  SCHED_IDLE,
}


class SchedParam(ctypes.Structure):
    """struct sched_param from <sched.h>"""
    _fields_ = [("sched_priority", ctypes.c_int)]


def set_scheduler(pid: int, policy: int, priority: int) -> bool:
    """
    Set the scheduling policy and priority for a process.

    Equivalent to: sched_setscheduler(pid, policy, &param)
    """
    param = SchedParam(priority)
    ret = libc.sched_setscheduler(pid, policy, ctypes.byref(param))
    if ret != 0:
        errno = ctypes.get_errno()
        print(f"  ERROR: sched_setscheduler failed: {os.strerror(errno)}")
        if errno == 1:  # EPERM
            print("  → Run with sudo")
        return False
    return True


def get_scheduler(pid: int) -> tuple:
    """Get current scheduling policy and priority."""
    policy = libc.sched_getscheduler(pid)
    param = SchedParam()
    libc.sched_getparam(pid, ctypes.byref(param))
    return policy, param.sched_priority


def set_cpu_affinity(pid: int, cpus: List[int]) -> bool:
    """Pin a process to specific CPU cores."""
    # cpu_set_t is typically 1024 bits = 128 bytes
    cpu_set = (ctypes.c_ulong * 16)()  # 16 * 64 bits = 1024 bits
    for cpu in cpus:
        word = cpu // 64
        bit = cpu % 64
        cpu_set[word] |= (1 << bit)

    ret = libc.sched_setaffinity(pid, ctypes.sizeof(cpu_set), cpu_set)
    if ret != 0:
        errno = ctypes.get_errno()
        print(f"  ERROR: sched_setaffinity failed: {os.strerror(errno)}")
        return False
    return True


# ============================================================
# Process finder
# ============================================================

def find_pids_by_name(name: str) -> List[int]:
    """Find PIDs by process name (like pgrep)."""
    pids = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        try:
            with open(f"/proc/{entry}/comm", "r") as f:
                comm = f.read().strip()
            if name in comm:
                pids.append(int(entry))
        except (FileNotFoundError, PermissionError):
            continue
    return pids


# ============================================================
# Robot scheduling profiles
# ============================================================

# Define typical robot task priorities
ROBOT_PROFILES = {
    "safety": {
        "description": "Emergency stop, collision avoidance",
        "policy": SCHED_FIFO,
        "priority": 99,
        "cpus": [0],
    },
    "motor_control": {
        "description": "PID loops, motor drivers",
        "policy": SCHED_FIFO,
        "priority": 80,
        "cpus": [0],
    },
    "sensor_read": {
        "description": "IMU, LiDAR, encoder reading",
        "policy": SCHED_FIFO,
        "priority": 60,
        "cpus": [1],
    },
    "camera": {
        "description": "Camera capture and basic processing",
        "policy": SCHED_RR,
        "priority": 40,
        "cpus": [2, 3],
    },
    "perception": {
        "description": "Object detection, SLAM",
        "policy": SCHED_OTHER,
        "priority": 0,  # Uses nice value instead
        "cpus": [2, 3, 4, 5],
        "nice": -10,
    },
    "planning": {
        "description": "Path planning, navigation",
        "policy": SCHED_OTHER,
        "priority": 0,
        "cpus": [4, 5],
        "nice": -5,
    },
    "logging": {
        "description": "Data logging, diagnostics",
        "policy": SCHED_OTHER,
        "priority": 0,
        "nice": 10,
    },
}


def show_profiles():
    """Display available scheduling profiles."""
    print("\n  Robot Scheduling Profiles:")
    print(f"  {'Profile':<18} {'Policy':<12} {'Pri':>4} {'CPUs':<12} {'Description'}")
    print(f"  {'─'*18} {'─'*12} {'─'*4} {'─'*12} {'─'*30}")

    for name, profile in ROBOT_PROFILES.items():
        policy_names = {0: "OTHER", 1: "FIFO", 2: "RR", 3: "BATCH", 5: "IDLE"}
        cpus = profile.get("cpus", ["any"])
        cpu_str = ",".join(str(c) for c in cpus)
        print(f"  {name:<18} {policy_names[profile['policy']]:<12} "
              f"{profile['priority']:>4} {cpu_str:<12} {profile['description']}")


def apply_profile(pid: int, profile_name: str) -> bool:
    """Apply a scheduling profile to a process."""
    if profile_name not in ROBOT_PROFILES:
        print(f"  Unknown profile: {profile_name}")
        return False

    profile = ROBOT_PROFILES[profile_name]
    print(f"  Applying profile '{profile_name}' to PID {pid}...")

    # Set scheduling policy
    if not set_scheduler(pid, profile["policy"], profile["priority"]):
        return False
    print(f"    ✓ Policy: {profile['policy']}, Priority: {profile['priority']}")

    # Set CPU affinity if specified
    if "cpus" in profile:
        if set_cpu_affinity(pid, profile["cpus"]):
            print(f"    ✓ Pinned to CPUs: {profile['cpus']}")

    # Set nice value if applicable
    if "nice" in profile and profile["policy"] == SCHED_OTHER:
        os.setpriority(os.PRIO_PROCESS, pid, profile["nice"])
        print(f"    ✓ Nice value: {profile['nice']}")

    return True


# ============================================================
# Main
# ============================================================

def main():
    parser = argparse.ArgumentParser(
        description="Set real-time scheduling for robot processes"
    )
    parser.add_argument("--pid", type=int, help="Target process ID")
    parser.add_argument("--name", type=str, help="Target process name")
    parser.add_argument("--policy", choices=list(POLICY_MAP.keys()),
                        help="Scheduling policy")
    parser.add_argument("--priority", type=int, default=50,
                        help="RT priority (1-99, default: 50)")
    parser.add_argument("--cpus", type=str,
                        help="CPU cores to pin to (e.g., '0,1,2')")
    parser.add_argument("--profile", type=str,
                        help="Apply a robot scheduling profile")
    parser.add_argument("--show-profiles", action="store_true",
                        help="Show available profiles")
    parser.add_argument("--show", action="store_true",
                        help="Show scheduling info for current/target process")

    args = parser.parse_args()

    if args.show_profiles:
        show_profiles()
        return

    # Determine target PID
    pid = args.pid or 0  # 0 = current process

    if args.name:
        pids = find_pids_by_name(args.name)
        if not pids:
            print(f"  No process found matching '{args.name}'")
            return
        print(f"  Found PIDs for '{args.name}': {pids}")
        pid = pids[0]

    # Show current info
    if args.show or (not args.policy and not args.profile):
        target = pid or os.getpid()
        curr_policy, curr_pri = get_scheduler(target)
        policy_names = {0: "OTHER", 1: "FIFO", 2: "RR", 3: "BATCH", 5: "IDLE"}
        print(f"\n  PID {target}:")
        print(f"    Policy:   {policy_names.get(curr_policy, 'unknown')}")
        print(f"    Priority: {curr_pri}")
        if not args.policy and not args.profile:
            show_profiles()
            return

    # Apply profile
    if args.profile:
        apply_profile(pid, args.profile)
        return

    # Set policy directly
    if args.policy:
        policy = POLICY_MAP[args.policy]
        priority = args.priority if policy in (SCHED_FIFO, SCHED_RR) else 0

        if set_scheduler(pid, policy, priority):
            print(f"  ✓ Set PID {pid} to {args.policy.upper()} priority {priority}")

        if args.cpus:
            cpus = [int(c) for c in args.cpus.split(",")]
            if set_cpu_affinity(pid, cpus):
                print(f"  ✓ Pinned to CPUs: {cpus}")


if __name__ == "__main__":
    main()
```

---

## Understanding the Completely Fair Scheduler (CFS)

CFS is beautiful in its simplicity. Here's the core algorithm:

```
REPEAT FOREVER:
  1. Pick the process with the lowest vruntime
     (from a red-black tree — O(log n) lookup)

  2. Run it for a time slice:
     time_slice = (scheduling_period / num_runnable) * (weight / total_weight)

  3. Update its vruntime:
     vruntime += actual_runtime * (NICE_0_WEIGHT / weight)

  4. Put it back in the tree
```

Key insights:
- **Lower nice = higher weight = bigger time slice = vruntime increases slower**
- A nice -20 process gets ~90× more CPU than nice 19
- The tree is always sorted by vruntime, so the "most starved" process runs next

### Why CFS is NOT good enough for robots

CFS is fair, but **fairness ≠ predictability**. CFS guarantees every process gets its share eventually, but it doesn't guarantee **when**.

For motor control running at 1 kHz, you need the loop to run every 1 ms, not "whenever CFS thinks it's fair." That's why we need real-time scheduling.

---

## Context Switching Deep Dive

What actually happens during a context switch:

```
Process A running
    │
    ▼
1. Timer interrupt fires (or process yields/blocks)
    │
    ▼
2. Save Process A's state:
   - All CPU registers (rax, rbx, rcx, rdx, rsi, rdi, rsp, rbp, r8-r15)
   - Program counter (rip)
   - Stack pointer
   - Floating point / SSE / AVX state
   - TLB state
    │
    ▼
3. Scheduler picks next process (O(log n) for CFS)
    │
    ▼
4. Load Process B's state:
   - Restore all registers
   - Switch page tables (flush TLB)
   - Restore FPU state
    │
    ▼
Process B running
```

**Cost**: ~1-5 microseconds (plus cache/TLB misses)

### Measuring context switches:

```bash
# How many context switches has your shell done?
grep ctxt /proc/$$/status

# System-wide context switches
grep ctxt /proc/stat

# Monitor in real-time
vmstat 1 | head -20
# Look at the 'cs' column
```

---

## Exercises

### Exercise 1: Observe the Scheduler

```bash
# 1. Watch scheduling in real-time
# Run 'top' and press '1' to see per-core usage
top

# 2. See nice values
ps -eo pid,ni,comm | head -20

# 3. Change a process's nice value
nice -n 10 sleep 100 &
renice -n -5 -p $!

# 4. See how many context switches a process has
cat /proc/$$/status | grep -i switch
```

### Exercise 2: Measure Jitter

```bash
# Build and run the scheduler explorer
gcc -o sched_explorer sched_explorer.c -lpthread -lrt
sudo ./sched_explorer

# Compare the jitter values between SCHED_OTHER and SCHED_FIFO
# Real-time should have LOWER maximum jitter
```

### Exercise 3: Build a Deadline Monitor

Write a program that:
1. Runs a loop at 1000 Hz (every 1 ms)
2. Measures the actual time between iterations
3. Reports how many iterations exceeded the deadline
4. Compare results with `SCHED_OTHER` vs `SCHED_FIFO`

```c
// Hint: use clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)
// to sleep until an absolute time, then measure the actual wakeup time
```

### Exercise 4: Multi-Priority Robot Simulation

Create a program that simulates a robot's task hierarchy:
1. Four threads: motor (1kHz), sensor (100Hz), planning (10Hz), logging (1Hz)
2. Run each at its required frequency
3. Measure deadline misses for each
4. Apply the scheduling profiles from `rt_priority_setter.py`
5. Compare results

---

## Key Concepts to Remember

| Concept | Why It Matters for Robotics |
|---------|---------------------------|
| CFS is FAIR but not PREDICTABLE | Your motor control needs predictability |
| RT priorities ALWAYS preempt normal | Safety-critical code must use RT scheduling |
| CPU affinity prevents migration | Dedicated cores prevent interference |
| Context switches have a cost | Too many threads = too many switches |
| Nice values are coarse-grained | RT priorities give much finer control |

---

## Common Pitfall: Priority Inversion

**Priority Inversion** happens when:
1. Low-priority thread holds a lock
2. High-priority thread needs that lock → blocks
3. Medium-priority thread runs instead of both

This caused the Mars Pathfinder reset bug in 1997.

**Solution**: Priority Inheritance — when a high-priority thread blocks on a lock, the lock holder temporarily gets the high priority.

```c
// Use this mutex type to enable priority inheritance:
pthread_mutexattr_t attr;
pthread_mutexattr_init(&attr);
pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_INHERIT);
pthread_mutex_init(&mutex, &attr);
```

---

## What's Next

Now that you understand how Linux schedules processes, let's learn how to extend the kernel itself:

👉 **[03 – Kernel Modules](../03-kernel-modules/)**
