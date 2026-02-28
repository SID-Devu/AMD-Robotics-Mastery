# 01 – Linux Fundamentals

> **Week 1 | Estimated time: 10-15 hours**
> **Goal:** Understand how Linux actually works — from boot to running your code.

---

## What is an Operating System?

An operating system is a **resource manager**. It manages:
- **CPU** — which program runs when
- **Memory** — who gets how much RAM
- **Devices** — who can talk to hardware
- **Files** — organized storage

Linux does all of this, and unlike Windows, you can **read and modify** every line of its code.

---

## The Two Worlds: User Space vs Kernel Space

This is the most important concept in Linux.

```
┌────────────────────────────────────────┐
│           USER SPACE                    │
│                                        │
│  Your Python script                    │
│  Your ROS 2 node                       │
│  Your robot application                │
│                                        │
│  ──── System Call Boundary ─────────   │
│                                        │
│           KERNEL SPACE                  │
│                                        │
│  Process scheduler                     │
│  Memory manager                        │
│  Device drivers (amdgpu, V4L2, USB)   │
│  Network stack                         │
│  File systems                          │
│                                        │
│           HARDWARE                      │
│  CPU  │  RAM  │  GPU  │  Sensors      │
└────────────────────────────────────────┘
```

**User space**: Where your applications run. They CANNOT directly access hardware.

**Kernel space**: Where the OS runs. Has full hardware access. A bug here crashes the entire system.

**System call**: The ONLY way user space can ask kernel space to do something.

When your robot's camera node reads a frame:
```
Your ROS node calls cv2.VideoCapture.read()
  → OpenCV calls read() system call
    → Kernel's V4L2 driver talks to camera hardware
      → Frame data copied to your process's memory
        → OpenCV returns the numpy array
```

This is not magic. It's system calls all the way down.

---

## System Calls — The Kernel's API

A system call is a **function call into the kernel**. There are about 450 system calls in Linux.

The most important ones:

| System Call | What It Does | Robotics Use |
|------------|-------------|-------------|
| `open()` | Open a file or device | Open camera device |
| `read()` | Read data from file/device | Read sensor data |
| `write()` | Write data to file/device | Send motor commands |
| `ioctl()` | Device-specific control | Configure camera resolution |
| `mmap()` | Map memory | Zero-copy frame access |
| `clone()` | Create new process/thread | Multi-threaded ROS nodes |
| `sched_setscheduler()` | Set scheduling policy | Real-time thread |

Let's see them in action.

---

## Hands-On: System Call Tracer

Create this file. **Type it, don't copy-paste.**

### `syscall_tracer.c`

```c
/*
 * syscall_tracer.c — Watch system calls in real time
 *
 * This program uses ptrace to intercept system calls made by
 * a child process. This is how strace works internally.
 *
 * Build:  gcc -o syscall_tracer syscall_tracer.c
 * Run:    ./syscall_tracer /bin/ls
 */

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <sys/ptrace.h>
#include <sys/wait.h>
#include <sys/user.h>
#include <sys/syscall.h>
#include <string.h>
#include <errno.h>

/* Names for common system calls (x86_64) */
static const char *syscall_name(long nr)
{
    switch (nr) {
    case SYS_read:            return "read";
    case SYS_write:           return "write";
    case SYS_open:            return "open";
    case SYS_close:           return "close";
    case SYS_mmap:            return "mmap";
    case SYS_mprotect:        return "mprotect";
    case SYS_munmap:          return "munmap";
    case SYS_brk:             return "brk";
    case SYS_ioctl:           return "ioctl";
    case SYS_access:          return "access";
    case SYS_execve:          return "execve";
    case SYS_clone:           return "clone";
    case SYS_fork:            return "fork";
    case SYS_exit_group:      return "exit_group";
    case SYS_openat:          return "openat";
    case SYS_newfstatat:      return "newfstatat";
    case SYS_getdents64:      return "getdents64";
    default:                  return "unknown";
    }
}

int main(int argc, char *argv[])
{
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <command> [args...]\n", argv[0]);
        return 1;
    }

    pid_t child = fork();
    if (child == 0) {
        /* Child: let parent trace us, then exec the command */
        ptrace(PTRACE_TRACEME, 0, NULL, NULL);
        execvp(argv[1], &argv[1]);
        perror("execvp failed");
        return 1;
    }

    /* Parent: trace system calls */
    int status;
    long syscall_count[512] = {0};
    int total = 0;
    int entering = 1; /* Toggle: 1 = entering syscall, 0 = exiting */

    waitpid(child, &status, 0);

    while (1) {
        /* Resume child, stop at next syscall */
        ptrace(PTRACE_SYSCALL, child, NULL, NULL);
        waitpid(child, &status, 0);

        if (WIFEXITED(status))
            break;

        if (entering) {
            /* Read the syscall number from register */
            struct user_regs_struct regs;
            ptrace(PTRACE_GETREGS, child, NULL, &regs);
            long nr = regs.orig_rax;

            if (nr >= 0 && nr < 512)
                syscall_count[nr]++;
            total++;
        }
        entering = !entering;
    }

    /* Print summary */
    printf("\n=== System Call Summary for '%s' ===\n", argv[1]);
    printf("%-20s %s\n", "Syscall", "Count");
    printf("%-20s %s\n", "-------", "-----");

    for (int i = 0; i < 512; i++) {
        if (syscall_count[i] > 0) {
            printf("%-20s %ld\n", syscall_name(i), syscall_count[i]);
        }
    }
    printf("\nTotal system calls: %d\n", total);

    return 0;
}
```

### Build and run it:

```bash
gcc -o syscall_tracer syscall_tracer.c
./syscall_tracer /bin/ls
```

You'll see every system call that `ls` makes. This is how programs talk to the kernel.

### Now run it on a more interesting program:

```bash
# See what Python does
./syscall_tracer python3 -c "print('hello')"

# See what reading a file does
./syscall_tracer cat /etc/hostname
```

**Key insight**: Even a simple `print('hello')` in Python makes dozens of system calls.

---

## Processes — The Basic Unit of Execution

A **process** is a running program. Every ROS 2 node is a process.

Each process has:
- **PID** — unique ID number
- **Memory** — its own virtual address space (isolated from other processes)
- **File descriptors** — open files, sockets, devices
- **Scheduling state** — running, sleeping, waiting
- **Parent PID** — who created it

### See your processes:

```bash
# All your processes
ps aux | head -20

# Tree view (see parent-child relationships)
pstree -p $$

# Detailed info about a specific process
cat /proc/$$/status
```

### `/proc` — The Kernel's Window

`/proc` is a virtual filesystem. It doesn't exist on disk — the kernel creates it on-the-fly to show you what's happening inside.

```bash
# CPU info
cat /proc/cpuinfo | head -20

# Memory info
cat /proc/meminfo | head -10

# Your process's memory map
cat /proc/$$/maps | head -20

# System uptime
cat /proc/uptime

# Kernel version
cat /proc/version

# All mounted filesystems
cat /proc/mounts | head -10
```

**This is critical for robotics debugging.** When your robot's CPU is at 100%, or memory is leaking, or a driver isn't loading — `/proc` is how you diagnose it.

---

## Hands-On: System Monitor Tool

Build a system monitor that reads from `/proc` — like a mini `htop`.

### `system_monitor.py`

```python
#!/usr/bin/env python3
"""
system_monitor.py — A system monitor built from /proc

This reads directly from Linux's /proc filesystem to show
real-time system information. No external libraries needed.

This is how tools like htop, top, and glances work internally.

Usage:
    python3 system_monitor.py
    python3 system_monitor.py --interval 0.5
"""

import os
import time
import argparse
from dataclasses import dataclass
from typing import List, Dict, Optional


# ============================================================
# Data structures
# ============================================================

@dataclass
class CPUStats:
    """CPU usage statistics from /proc/stat"""
    user: int       # Time in user mode
    nice: int       # Time in user mode with low priority
    system: int     # Time in kernel mode
    idle: int       # Time idle
    iowait: int     # Time waiting for I/O
    irq: int        # Time servicing interrupts
    softirq: int    # Time servicing soft interrupts
    steal: int      # Time stolen by hypervisor

    @property
    def total(self) -> int:
        return (self.user + self.nice + self.system + self.idle +
                self.iowait + self.irq + self.softirq + self.steal)

    @property
    def busy(self) -> int:
        return self.total - self.idle - self.iowait


@dataclass
class ProcessInfo:
    """Information about a single process from /proc/[pid]/stat"""
    pid: int
    name: str
    state: str
    ppid: int
    threads: int
    rss_kb: int       # Resident Set Size (actual RAM used)
    cpu_time: float   # Total CPU time in seconds


@dataclass
class MemoryInfo:
    """Memory information from /proc/meminfo"""
    total_kb: int
    free_kb: int
    available_kb: int
    buffers_kb: int
    cached_kb: int
    swap_total_kb: int
    swap_free_kb: int

    @property
    def used_kb(self) -> int:
        return self.total_kb - self.available_kb

    @property
    def usage_percent(self) -> float:
        return (self.used_kb / self.total_kb) * 100 if self.total_kb > 0 else 0


# ============================================================
# Reading from /proc
# ============================================================

def read_cpu_stats() -> List[CPUStats]:
    """
    Read CPU statistics from /proc/stat

    /proc/stat looks like:
        cpu  123 456 789 ...    (aggregate of all CPUs)
        cpu0 100 200 300 ...    (per-CPU)
        cpu1 23  256 489 ...
    """
    stats = []
    with open("/proc/stat", "r") as f:
        for line in f:
            if not line.startswith("cpu"):
                break
            parts = line.split()
            if len(parts) >= 9:
                stats.append(CPUStats(
                    user=int(parts[1]),
                    nice=int(parts[2]),
                    system=int(parts[3]),
                    idle=int(parts[4]),
                    iowait=int(parts[5]),
                    irq=int(parts[6]),
                    softirq=int(parts[7]),
                    steal=int(parts[8]),
                ))
    return stats


def read_memory_info() -> MemoryInfo:
    """
    Read memory statistics from /proc/meminfo

    /proc/meminfo looks like:
        MemTotal:       16384000 kB
        MemFree:         1234567 kB
        MemAvailable:   12345678 kB
        ...
    """
    info = {}
    with open("/proc/meminfo", "r") as f:
        for line in f:
            parts = line.split()
            if len(parts) >= 2:
                key = parts[0].rstrip(":")
                value = int(parts[1])
                info[key] = value

    return MemoryInfo(
        total_kb=info.get("MemTotal", 0),
        free_kb=info.get("MemFree", 0),
        available_kb=info.get("MemAvailable", 0),
        buffers_kb=info.get("Buffers", 0),
        cached_kb=info.get("Cached", 0),
        swap_total_kb=info.get("SwapTotal", 0),
        swap_free_kb=info.get("SwapFree", 0),
    )


def read_process_info(pid: int) -> Optional[ProcessInfo]:
    """
    Read information about a single process from /proc/[pid]/stat

    /proc/[pid]/stat has one line with 52+ fields:
        pid (name) state ppid ... threads ... rss ...

    Field positions (1-indexed):
        1: pid
        2: (name)
        3: state
        4: ppid
        14: utime (user CPU ticks)
        15: stime (system CPU ticks)
        20: num_threads
        24: rss (pages)
    """
    try:
        with open(f"/proc/{pid}/stat", "r") as f:
            line = f.read()

        # Name can contain spaces and parentheses, so parse carefully
        start = line.index("(")
        end = line.rindex(")")
        name = line[start + 1:end]
        rest = line[end + 2:].split()

        state = rest[0]
        ppid = int(rest[1])
        utime = int(rest[11])   # Field 14, offset by 3 (pid, name, state removed)
        stime = int(rest[12])   # Field 15
        threads = int(rest[17]) # Field 20
        rss_pages = int(rest[21])  # Field 24

        # Convert ticks to seconds (typically 100 ticks/second)
        clock_ticks = os.sysconf("SC_CLK_TCK")
        cpu_time = (utime + stime) / clock_ticks

        # Convert pages to KB (typically 4096 bytes/page)
        page_size = os.sysconf("SC_PAGE_SIZE")
        rss_kb = (rss_pages * page_size) // 1024

        return ProcessInfo(
            pid=pid,
            name=name,
            state=state,
            ppid=ppid,
            threads=threads,
            rss_kb=rss_kb,
            cpu_time=cpu_time,
        )
    except (FileNotFoundError, ValueError, IndexError, PermissionError):
        return None


def read_all_processes() -> List[ProcessInfo]:
    """Read info for all running processes."""
    processes = []
    for entry in os.listdir("/proc"):
        if entry.isdigit():
            info = read_process_info(int(entry))
            if info is not None:
                processes.append(info)
    return processes


def read_load_average() -> tuple:
    """
    Read load average from /proc/loadavg

    Format: 1min 5min 15min running/total last_pid
    """
    with open("/proc/loadavg", "r") as f:
        parts = f.read().split()
    return float(parts[0]), float(parts[1]), float(parts[2])


def read_uptime() -> float:
    """Read system uptime in seconds from /proc/uptime"""
    with open("/proc/uptime", "r") as f:
        return float(f.read().split()[0])


# ============================================================
# CPU usage calculation (requires two samples)
# ============================================================

def calculate_cpu_usage(prev: List[CPUStats], curr: List[CPUStats]) -> List[float]:
    """
    Calculate CPU usage percentage between two samples.

    CPU usage = (busy_delta / total_delta) * 100

    This is exactly how htop calculates CPU usage.
    """
    usage = []
    for p, c in zip(prev, curr):
        total_delta = c.total - p.total
        busy_delta = c.busy - p.busy
        if total_delta > 0:
            usage.append((busy_delta / total_delta) * 100)
        else:
            usage.append(0.0)
    return usage


# ============================================================
# Display
# ============================================================

def format_bytes(kb: int) -> str:
    """Format KB into human-readable size."""
    if kb >= 1048576:  # GB
        return f"{kb / 1048576:.1f} GB"
    elif kb >= 1024:   # MB
        return f"{kb / 1024:.1f} MB"
    else:
        return f"{kb} KB"


def format_uptime(seconds: float) -> str:
    """Format seconds into days/hours/minutes."""
    days = int(seconds // 86400)
    hours = int((seconds % 86400) // 3600)
    minutes = int((seconds % 3600) // 60)
    if days > 0:
        return f"{days}d {hours}h {minutes}m"
    elif hours > 0:
        return f"{hours}h {minutes}m"
    else:
        return f"{minutes}m"


def make_bar(percent: float, width: int = 30) -> str:
    """Create a text-based progress bar."""
    filled = int(width * percent / 100)
    bar = "█" * filled + "░" * (width - filled)
    return f"[{bar}] {percent:5.1f}%"


def display(
    cpu_usage: List[float],
    memory: MemoryInfo,
    processes: List[ProcessInfo],
    uptime: float,
    load_avg: tuple,
) -> None:
    """Clear screen and display system status."""
    os.system("clear")

    print("═" * 70)
    print("  LINUX SYSTEM MONITOR (reading from /proc)")
    print("═" * 70)

    # Uptime and load
    print(f"\n  Uptime: {format_uptime(uptime)}    "
          f"Load: {load_avg[0]:.2f} {load_avg[1]:.2f} {load_avg[2]:.2f}")

    # CPU usage
    print(f"\n  CPU Usage (overall): {make_bar(cpu_usage[0])}")
    if len(cpu_usage) > 1:
        # Show per-core usage (max 8 cores displayed)
        cores_to_show = min(len(cpu_usage) - 1, 8)
        for i in range(1, cores_to_show + 1):
            print(f"    Core {i-1}: {make_bar(cpu_usage[i], 20)}")
        if len(cpu_usage) - 1 > 8:
            print(f"    ... and {len(cpu_usage) - 9} more cores")

    # Memory
    print(f"\n  Memory:  {make_bar(memory.usage_percent)}")
    print(f"    Total: {format_bytes(memory.total_kb)}  "
          f"Used: {format_bytes(memory.used_kb)}  "
          f"Free: {format_bytes(memory.available_kb)}")

    if memory.swap_total_kb > 0:
        swap_used = memory.swap_total_kb - memory.swap_free_kb
        swap_pct = (swap_used / memory.swap_total_kb) * 100
        print(f"  Swap:    {make_bar(swap_pct)}")

    # Top processes by memory
    processes.sort(key=lambda p: p.rss_kb, reverse=True)
    print(f"\n  Top Processes by Memory:")
    print(f"  {'PID':>7}  {'Name':<25}  {'State':>5}  {'Threads':>7}  "
          f"{'Memory':>10}  {'CPU Time':>10}")
    print(f"  {'─'*7}  {'─'*25}  {'─'*5}  {'─'*7}  {'─'*10}  {'─'*10}")

    for proc in processes[:15]:
        state_names = {
            "R": "Run", "S": "Sleep", "D": "DiskW",
            "Z": "Zombie", "T": "Stop", "I": "Idle",
        }
        state = state_names.get(proc.state, proc.state)
        print(f"  {proc.pid:>7}  {proc.name:<25.25}  {state:>5}  "
              f"{proc.threads:>7}  {format_bytes(proc.rss_kb):>10}  "
              f"{proc.cpu_time:>9.1f}s")

    print(f"\n  Total processes: {len(processes)}")
    print(f"\n  Press Ctrl+C to exit")


# ============================================================
# Main loop
# ============================================================

def main():
    parser = argparse.ArgumentParser(description="System monitor from /proc")
    parser.add_argument("--interval", type=float, default=1.0,
                        help="Update interval in seconds")
    args = parser.parse_args()

    print("Starting system monitor... (reading from /proc)")

    prev_cpu = read_cpu_stats()
    time.sleep(0.1)  # Need a small delay for first CPU calculation

    try:
        while True:
            curr_cpu = read_cpu_stats()
            cpu_usage = calculate_cpu_usage(prev_cpu, curr_cpu)
            memory = read_memory_info()
            processes = read_all_processes()
            uptime = read_uptime()
            load_avg = read_load_average()

            display(cpu_usage, memory, processes, uptime, load_avg)

            prev_cpu = curr_cpu
            time.sleep(args.interval)

    except KeyboardInterrupt:
        print("\nMonitor stopped.")


if __name__ == "__main__":
    main()
```

---

## Exercises

### Exercise 1: Explore /proc
```bash
# 1. How many CPUs does your system have?
cat /proc/cpuinfo | grep "processor" | wc -l

# 2. How much total RAM?
grep MemTotal /proc/meminfo

# 3. What kernel version are you running?
cat /proc/version

# 4. How many processes are running right now?
ls /proc | grep -E '^[0-9]+$' | wc -l

# 5. What's the PID of your current shell?
echo $$

# 6. What file descriptors does your shell have open?
ls -la /proc/$$/fd
```

### Exercise 2: System Calls
```bash
# Use strace (the real version of our tracer) to see what common
# commands do at the kernel level:

# 1. What system calls does 'ls' make?
strace -c ls /tmp

# 2. What does Python's print() actually do?
strace -e write python3 -c "print('hello from kernel')"

# 3. What system calls does opening a camera involve?
# (If you have a webcam)
strace -e open,openat,ioctl python3 -c "import cv2; cv2.VideoCapture(0)"
```

### Exercise 3: Modify the Monitor
1. Add **network statistics** — read from `/proc/net/dev`
2. Add **disk I/O** — read from `/proc/diskstats`
3. Add a **process search** — filter by name
4. Add **GPU info** — if you have an AMD GPU, read from `/sys/class/drm/card*/device/`

---

## Key Concepts to Remember

1. **Everything is a file in Linux** — devices, processes, network sockets
2. **User space cannot touch hardware** — it must ask the kernel via system calls
3. **`/proc` is the kernel's dashboard** — always check here first when debugging
4. **System calls are expensive** — each one is a context switch (user → kernel → user)
5. **Processes are isolated** — each gets its own memory space, can't see other processes' data

---

## What's Next

Now that you understand the basics, let's learn how Linux decides **which process runs when**:

👉 **[02 – Process Scheduling](../02-process-scheduling/)**
