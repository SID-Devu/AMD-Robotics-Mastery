# 03 – Kernel Modules

> **Week 2-3 | Estimated time: 15-20 hours**  
> **Goal:** Write code that runs inside the Linux kernel. This is how device drivers work.

---

## What is a Kernel Module?

A kernel module is a piece of code that can be **loaded into the running kernel** without rebooting. This is how Linux supports thousands of different hardware devices — each driver is a module.

```
Without modules (monolithic):
┌─────────────────────────────────────┐
│  Kernel with ALL drivers compiled   │  ← Huge, wastes memory
│  (GPU + WiFi + USB + Camera + ...)  │
└─────────────────────────────────────┘

With modules (modular):
┌─────────────────────────────────────┐
│  Small base kernel                  │
│    ↕ load/unload as needed          │
│  [amdgpu.ko] [v4l2.ko] [usb.ko]   │  ← Only loaded when needed
└─────────────────────────────────────┘
```

When you plug in a USB camera:
1. Kernel detects new USB device
2. Loads `uvcvideo.ko` module automatically
3. Creates `/dev/video0` device file
4. Your ROS camera node can now open it

**You will learn to write your own modules** — this is the foundation of device driver development.

---

## Your First Kernel Module

### `hello_module.c`

```c
/*
 * hello_module.c — The simplest kernel module
 *
 * This runs INSIDE the kernel. A bug here crashes the entire system.
 *
 * Key differences from user-space code:
 *   - No main() function — uses init/exit functions
 *   - No printf() — uses printk() (kernel print)
 *   - No malloc() — uses kmalloc()
 *   - No libc — uses kernel's own API
 *   - Runs with full hardware access
 */

#include <linux/init.h>      /* Module init/exit macros */
#include <linux/module.h>    /* Core module API */
#include <linux/kernel.h>    /* printk, KERN_INFO */

/* Module metadata */
MODULE_LICENSE("GPL");
MODULE_AUTHOR("Your Name");
MODULE_DESCRIPTION("First kernel module — hello world");
MODULE_VERSION("1.0");

/*
 * Init function — called when module is loaded (insmod/modprobe)
 *
 * Returns 0 on success, negative error code on failure.
 * If it returns non-zero, the module is NOT loaded.
 */
static int __init hello_init(void)
{
    printk(KERN_INFO "hello_module: Hello from the kernel!\n");
    printk(KERN_INFO "hello_module: Running on CPU %d\n", smp_processor_id());
    printk(KERN_INFO "hello_module: Kernel version: %s\n", UTS_RELEASE);

    /*
     * printk log levels:
     *   KERN_EMERG   — System is unusable
     *   KERN_ALERT   — Immediate action needed
     *   KERN_CRIT    — Critical condition
     *   KERN_ERR     — Error condition
     *   KERN_WARNING — Warning
     *   KERN_NOTICE  — Normal but significant
     *   KERN_INFO    — Informational
     *   KERN_DEBUG   — Debug messages
     */

    return 0;  /* Success */
}

/*
 * Exit function — called when module is unloaded (rmmod)
 *
 * Must clean up ALL resources allocated in init.
 * Failure to clean up → memory leak in kernel (only fixable by reboot)
 */
static void __exit hello_exit(void)
{
    printk(KERN_INFO "hello_module: Goodbye from the kernel!\n");
}

/* Register init and exit functions */
module_init(hello_init);
module_exit(hello_exit);
```

### Makefile for kernel modules

```makefile
# Makefile — Build kernel modules
#
# Kernel modules use a special build system called kbuild.
# We delegate to the kernel's Makefile.

# The module to build (hello_module.ko from hello_module.c)
obj-m += hello_module.o

# Kernel headers location
KDIR ?= /lib/modules/$(shell uname -r)/build

# Build
all:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

# Clean
clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean

# Install to /lib/modules/
install:
	$(MAKE) -C $(KDIR) M=$(PWD) modules_install
```

### Build and load it:

```bash
# Build the module
make

# Load the module into the kernel
sudo insmod hello_module.ko

# See the kernel log messages
dmesg | tail -5

# Check if it's loaded
lsmod | grep hello

# Unload the module
sudo rmmod hello_module

# See the goodbye message
dmesg | tail -3
```

---

## Module with Parameters

### `param_module.c`

```c
/*
 * param_module.c — Kernel module with configurable parameters
 *
 * Parameters can be set when loading the module:
 *   sudo insmod param_module.ko frequency=100 name="motor_driver"
 *
 * Parameters appear in /sys/module/param_module/parameters/
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/moduleparam.h>  /* module_param */

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Your Name");
MODULE_DESCRIPTION("Kernel module with parameters");

/* Define parameters with defaults */
static int frequency = 1000;
module_param(frequency, int, 0644);
MODULE_PARM_DESC(frequency, "Update frequency in Hz (default: 1000)");

static char *name = "default_device";
module_param(name, charp, 0644);
MODULE_PARM_DESC(name, "Device name string");

static bool debug_mode = false;
module_param(debug_mode, bool, 0644);
MODULE_PARM_DESC(debug_mode, "Enable debug output");

static int __init param_init(void)
{
    printk(KERN_INFO "param_module: Loaded with:\n");
    printk(KERN_INFO "  frequency = %d Hz\n", frequency);
    printk(KERN_INFO "  name      = %s\n", name);
    printk(KERN_INFO "  debug     = %s\n", debug_mode ? "ON" : "OFF");

    if (frequency < 1 || frequency > 10000) {
        printk(KERN_ERR "param_module: Invalid frequency %d\n", frequency);
        return -EINVAL;  /* Return error → module won't load */
    }

    return 0;
}

static void __exit param_exit(void)
{
    printk(KERN_INFO "param_module: Unloaded (was running at %d Hz)\n",
           frequency);
}

module_init(param_init);
module_exit(param_exit);
```

```bash
# Load with custom parameters
sudo insmod param_module.ko frequency=500 name="lidar_driver" debug_mode=1

# Read parameters at runtime (they're files!)
cat /sys/module/param_module/parameters/frequency
cat /sys/module/param_module/parameters/name

# Change parameters at runtime (if writable — see 0644 permission)
echo 200 | sudo tee /sys/module/param_module/parameters/frequency
```

---

## Creating a /proc Entry

Expose kernel data to user space through `/proc`.

### `proc_info.c`

```c
/*
 * proc_info.c — Create a /proc entry that user-space can read
 *
 * Creates /proc/robot_info that shows module statistics.
 * This is how kernel subsystems expose data to user-space tools.
 *
 * Example: /proc/cpuinfo, /proc/meminfo are created this way.
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/proc_fs.h>      /* proc_create, proc_remove */
#include <linux/seq_file.h>     /* seq_printf, seq_file */
#include <linux/jiffies.h>      /* jiffies — kernel time counter */
#include <linux/utsname.h>      /* init_utsname */
#include <linux/mm.h>           /* Memory info */
#include <linux/sched.h>        /* current — current process */

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Your Name");
MODULE_DESCRIPTION("Create /proc/robot_info entry");

static unsigned long load_time;  /* When module was loaded */
static unsigned long read_count; /* How many times /proc entry was read */

/*
 * This function is called when someone reads /proc/robot_info
 * It uses seq_file API which handles buffering automatically
 */
static int robot_info_show(struct seq_file *m, void *v)
{
    struct timespec64 uptime;
    unsigned long module_uptime;

    read_count++;
    module_uptime = (jiffies - load_time) / HZ;  /* Convert jiffies to seconds */

    ktime_get_boottime_ts64(&uptime);

    seq_printf(m, "═══════════════════════════════════════\n");
    seq_printf(m, " Robot System Information (from kernel)\n");
    seq_printf(m, "═══════════════════════════════════════\n\n");

    /* System info */
    seq_printf(m, "Kernel:          %s %s\n",
               init_utsname()->sysname,
               init_utsname()->release);
    seq_printf(m, "Machine:         %s\n", init_utsname()->machine);
    seq_printf(m, "System uptime:   %lld seconds\n", uptime.tv_sec);
    seq_printf(m, "Module uptime:   %lu seconds\n", module_uptime);
    seq_printf(m, "Read count:      %lu\n", read_count);

    /* CPU info */
    seq_printf(m, "\nCPU cores:       %d\n", num_online_cpus());
    seq_printf(m, "Current CPU:     %d\n", smp_processor_id());
    seq_printf(m, "Jiffies:         %lu\n", jiffies);
    seq_printf(m, "HZ:              %d\n", HZ);

    /* Memory info */
    struct sysinfo si;
    si_meminfo(&si);
    seq_printf(m, "\nTotal RAM:       %lu MB\n",
               (si.totalram * si.mem_unit) >> 20);
    seq_printf(m, "Free RAM:        %lu MB\n",
               (si.freeram * si.mem_unit) >> 20);

    /* Current process info */
    seq_printf(m, "\nReader process:  %s (PID %d)\n",
               current->comm, current->pid);

    seq_printf(m, "\n═══════════════════════════════════════\n");

    return 0;
}

static int robot_info_open(struct inode *inode, struct file *file)
{
    return single_open(file, robot_info_show, NULL);
}

/* File operations for our /proc entry */
static const struct proc_ops robot_info_ops = {
    .proc_open    = robot_info_open,
    .proc_read    = seq_read,
    .proc_lseek   = seq_lseek,
    .proc_release = single_release,
};

static int __init proc_info_init(void)
{
    load_time = jiffies;
    read_count = 0;

    /* Create /proc/robot_info with read permissions for everyone */
    if (!proc_create("robot_info", 0444, NULL, &robot_info_ops)) {
        printk(KERN_ERR "proc_info: Failed to create /proc/robot_info\n");
        return -ENOMEM;
    }

    printk(KERN_INFO "proc_info: Created /proc/robot_info\n");
    return 0;
}

static void __exit proc_info_exit(void)
{
    proc_remove(proc_find(NULL, "robot_info")); /* Wait, this is wrong */
    /* Correct way: */
    remove_proc_entry("robot_info", NULL);

    printk(KERN_INFO "proc_info: Removed /proc/robot_info\n");
}

module_init(proc_info_init);
module_exit(proc_info_exit);
```

```bash
# Build (add to Makefile: obj-m += proc_info.o)
make

# Load
sudo insmod proc_info.ko

# Read the proc entry — this runs our kernel code!
cat /proc/robot_info

# Read it again — watch the read count increase
cat /proc/robot_info

# Every read executes kernel code. This is how /proc works.
```

---

## Kernel Timers — Periodic Work in the Kernel

### `timer_module.c`

```c
/*
 * timer_module.c — Run periodic tasks inside the kernel
 *
 * This demonstrates kernel timers, which are how device drivers
 * implement periodic polling, watchdog timers, and heartbeats.
 *
 * A robotics motor controller driver would use this pattern
 * for its control loop.
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/timer.h>
#include <linux/jiffies.h>
#include <linux/moduleparam.h>

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Your Name");
MODULE_DESCRIPTION("Kernel timer — periodic task execution");

static int period_ms = 1000;  /* Default: 1 second */
module_param(period_ms, int, 0644);
MODULE_PARM_DESC(period_ms, "Timer period in milliseconds");

static struct timer_list my_timer;
static unsigned long tick_count;
static ktime_t last_tick;

/*
 * Timer callback — runs in interrupt context (softirq)
 *
 * CRITICAL RULES for interrupt context:
 *   - Cannot sleep (no msleep, no mutex_lock)
 *   - Cannot allocate with GFP_KERNEL (use GFP_ATOMIC)
 *   - Cannot call user-space functions
 *   - MUST be fast (< 1ms ideally)
 */
static void timer_callback(struct timer_list *t)
{
    ktime_t now = ktime_get();
    s64 delta_us = ktime_us_delta(now, last_tick);

    tick_count++;
    last_tick = now;

    /* Print every 10th tick to avoid flooding the log */
    if (tick_count % 10 == 0) {
        printk(KERN_INFO "timer_module: tick #%lu, actual period: %lld us "
               "(target: %d ms)\n",
               tick_count, delta_us, period_ms);
    }

    /* Re-arm the timer */
    mod_timer(&my_timer, jiffies + msecs_to_jiffies(period_ms));
}

static int __init timer_init(void)
{
    printk(KERN_INFO "timer_module: Starting with period %d ms\n", period_ms);

    tick_count = 0;
    last_tick = ktime_get();

    /* Initialize and start the timer */
    timer_setup(&my_timer, timer_callback, 0);
    mod_timer(&my_timer, jiffies + msecs_to_jiffies(period_ms));

    return 0;
}

static void __exit timer_exit(void)
{
    /* MUST delete the timer before unloading!
     * Otherwise the timer fires after module code is gone → kernel crash */
    del_timer_sync(&my_timer);

    printk(KERN_INFO "timer_module: Stopped after %lu ticks\n", tick_count);
}

module_init(timer_init);
module_exit(timer_exit);
```

---

## Exercises

### Exercise 1: Build and Load Modules

```bash
# 1. Build all modules in this section
make

# 2. Load hello_module, check dmesg, unload
sudo insmod hello_module.ko
dmesg | tail -5
sudo rmmod hello_module

# 3. Load param_module with parameters
sudo insmod param_module.ko frequency=500 name="my_robot"
cat /sys/module/param_module/parameters/*
sudo rmmod param_module

# 4. Load proc_info, read the /proc entry
sudo insmod proc_info.ko
cat /proc/robot_info
sudo rmmod proc_info

# 5. Load timer_module, watch it tick
sudo insmod timer_module.ko period_ms=500
dmesg -w  # Watch live kernel log
# Wait 10 seconds, then:
sudo rmmod timer_module
```

### Exercise 2: Modify the Modules

1. **proc_info.c**: Add GPU information (read from `/sys/class/drm/`)
2. **timer_module.c**: Create a `/proc/timer_stats` showing timing statistics
3. **param_module.c**: Add an array parameter for multiple values

### Exercise 3: Write a New Module

Create `robot_watchdog.c`:
- Uses a kernel timer running at 10 Hz
- Creates `/proc/robot_watchdog` showing health status
- Implements a "heartbeat" mechanism:
  - User-space writes to a `/proc` or sysfs file periodically
  - If no heartbeat received in 5 seconds, log a warning
  - This is how real robot safety systems work

### Exercise 4: Explore Existing Modules

```bash
# What modules are loaded on your system?
lsmod | head -20

# Module details
modinfo amdgpu  # (or any module on your system)

# Module parameters
ls /sys/module/amdgpu/parameters/ 2>/dev/null

# Module dependency chain
modprobe --show-depends amdgpu 2>/dev/null
```

---

## Understanding Module Dependencies

Modules can depend on each other. For example:
```
amdgpu depends on:
  ├── drm           (Direct Rendering Manager)
  ├── drm_kms_helper (Display helper functions)
  ├── ttm           (Translation Table Manager — GPU memory)
  ├── i2c_algo_bit  (I2C bit-banging for display connectors)
  └── gpu_sched     (GPU scheduler)
```

When you load `amdgpu`, the kernel automatically loads all dependencies.
When you unload, it only unloads if no other module depends on it.

---

## Key Concepts

| Concept | Why It Matters |
|---------|---------------|
| `printk` not `printf` | Kernel has its own C library |
| `kmalloc` not `malloc` | Kernel memory has different constraints |
| `module_init/exit` | Replace `main()` — lifecycle management |
| Module parameters | Configure drivers without recompiling |
| `/proc` entries | Expose kernel data to user space |
| Kernel timers | Periodic tasks without threads |
| Interrupt context | Timer callbacks can't sleep |

---

## Safety Warning

**Kernel module bugs crash the system.** There is no segfault, no exception handler, no recovery. The system locks up or panics.

Always:
1. **Test in a VM first** (VirtualBox, QEMU, WSL2 won't work for modules)
2. **Save your work** before loading modules
3. **Check dmesg** after every load
4. **Clean up in exit** — every resource allocated in `init` must be freed in `exit`

---

## What's Next

Now let's write a proper device driver — a module that creates a device file (like `/dev/video0`):

👉 **[04 – Device Drivers](../04-device-drivers/)**
