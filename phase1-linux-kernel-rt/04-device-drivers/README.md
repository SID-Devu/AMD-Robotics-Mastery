# 04 – Device Drivers

> **Week 3-4 | Estimated time: 15-20 hours**  
> **Goal:** Write a character device driver — the type of driver used for sensors, cameras, and motor controllers.

---

## What is a Device Driver?

A device driver is kernel code that **translates between hardware and software**.

```
Your robot application
    │
    │  open("/dev/motor0")
    │  write(fd, "speed:100")
    │  ioctl(fd, SET_DIRECTION, FORWARD)
    │  read(fd, buffer)     ← read encoder value
    │  close(fd)
    ▼
┌────────────────────────┐
│  Character Device      │  ← YOUR DRIVER
│  Driver (motor.ko)     │
│                        │
│  • open()   → init HW  │
│  • write()  → set speed │
│  • ioctl()  → configure │
│  • read()   → read data │
│  • close()  → shutdown  │
└────────────────────────┘
    │
    │  I/O registers, DMA, interrupts
    ▼
┌────────────────────────┐
│  Motor Controller HW   │
│  (PWM, encoder, ...)   │
└────────────────────────┘
```

## Types of Device Drivers

| Type | Device File | Used For |
|------|------------|----------|
| **Character** (`c`) | `/dev/video0`, `/dev/ttyUSB0` | Sensors, serial ports, cameras |
| **Block** (`b`) | `/dev/sda`, `/dev/nvme0n1` | Storage devices |
| **Network** | No device file | Ethernet, WiFi |

For robotics, you'll mostly write **character device drivers**.

---

## Virtual Sensor Driver

Let's build a complete driver that simulates a robot sensor (IMU-like).

### `virtual_sensor.c`

```c
/*
 * virtual_sensor.c — A virtual sensor device driver
 *
 * Creates /dev/robot_sensor that applications can open, read, and configure.
 * Simulates an IMU (Inertial Measurement Unit) with:
 *   - Accelerometer (x, y, z)
 *   - Gyroscope (x, y, z)
 *   - Temperature
 *
 * This teaches the complete character device driver pattern that
 * real sensor drivers (MPU6050, BNO055, etc.) use.
 *
 * Build:  make
 * Load:   sudo insmod virtual_sensor.ko
 * Test:   cat /dev/robot_sensor
 *         echo "rate 100" > /dev/robot_sensor
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/fs.h>           /* file_operations, register_chrdev_region */
#include <linux/cdev.h>         /* cdev_init, cdev_add */
#include <linux/device.h>       /* class_create, device_create */
#include <linux/uaccess.h>      /* copy_to_user, copy_from_user */
#include <linux/mutex.h>        /* mutex for thread safety */
#include <linux/random.h>       /* get_random_bytes */
#include <linux/slab.h>         /* kmalloc, kfree */
#include <linux/ioctl.h>        /* ioctl definitions */

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Your Name");
MODULE_DESCRIPTION("Virtual robot sensor — character device driver");
MODULE_VERSION("1.0");

#define DEVICE_NAME     "robot_sensor"
#define CLASS_NAME      "robot_sensors"

/* ──── IOCTL Commands ──── */
/*
 * ioctl() is the "escape hatch" for device-specific operations
 * that don't fit into read/write.
 *
 * Convention: _IO(type, nr) — no data
 *             _IOR(type, nr, datatype) — read data from device
 *             _IOW(type, nr, datatype) — write data to device
 *             _IOWR(type, nr, datatype) — read and write
 *
 * 'R' is the magic number (arbitrary, but must be unique per driver)
 */
#define SENSOR_MAGIC 'R'
#define SENSOR_IOCTL_RESET       _IO(SENSOR_MAGIC, 0)
#define SENSOR_IOCTL_GET_RATE    _IOR(SENSOR_MAGIC, 1, int)
#define SENSOR_IOCTL_SET_RATE    _IOW(SENSOR_MAGIC, 2, int)
#define SENSOR_IOCTL_GET_DATA    _IOR(SENSOR_MAGIC, 3, struct sensor_data)
#define SENSOR_IOCTL_CALIBRATE   _IO(SENSOR_MAGIC, 4)

/* ──── Data Structures ──── */

struct sensor_data {
    s32 accel_x;    /* Accelerometer X (milli-g) */
    s32 accel_y;    /* Accelerometer Y (milli-g) */
    s32 accel_z;    /* Accelerometer Z (milli-g) */
    s32 gyro_x;     /* Gyroscope X (milli-deg/s) */
    s32 gyro_y;     /* Gyroscope Y (milli-deg/s) */
    s32 gyro_z;     /* Gyroscope Z (milli-deg/s) */
    s32 temperature; /* Temperature (milli-Celsius) */
    u64 timestamp;   /* Kernel timestamp (nanoseconds) */
};

struct sensor_device {
    struct cdev cdev;
    struct device *device;
    struct mutex lock;          /* Protects concurrent access */
    struct sensor_data data;    /* Latest reading */
    int sample_rate_hz;         /* Sampling rate */
    int open_count;             /* Number of open file handles */
    bool calibrated;            /* Has been calibrated */
    s32 cal_offset[6];          /* Calibration offsets */
    unsigned long total_reads;  /* Statistics */
};

/* ──── Global State ──── */

static dev_t dev_number;         /* Major:minor number */
static struct class *sensor_class;
static struct sensor_device *sensor_dev;

/* ──── Simulate Sensor Reading ──── */

static void generate_sensor_data(struct sensor_device *dev)
{
    u8 noise[7];    /* 7 x 1-byte noise values, cast to s8 for +/- range */
    get_random_bytes(noise, sizeof(noise));

    /*
     * Simulate a sensor sitting on a table:
     *   accel: (0, 0, 1000) milli-g (gravity pointing down)
     *   gyro:  (0, 0, 0) milli-deg/s (not rotating)
     *   + small random noise
     */
    dev->data.accel_x = 0   + (s32)(s8)noise[0] + dev->cal_offset[0];
    dev->data.accel_y = 0   + (s32)(s8)noise[1] + dev->cal_offset[1];
    dev->data.accel_z = 1000 + (s32)(s8)noise[2] + dev->cal_offset[2];
    dev->data.gyro_x  = 0   + (s32)(s8)noise[3] + dev->cal_offset[3];
    dev->data.gyro_y  = 0   + (s32)(s8)noise[4] + dev->cal_offset[4];
    dev->data.gyro_z  = 0   + (s32)(s8)noise[5] + dev->cal_offset[5];
    dev->data.temperature = 25000 + (s32)(s8)noise[6] * 10; /* ~25°C */
    dev->data.timestamp = ktime_get_ns();
}

/* ──── File Operations ──── */

/*
 * open() — Called when user does open("/dev/robot_sensor", ...)
 *
 * Use this to initialize per-file state and validate access.
 */
static int sensor_open(struct inode *inode, struct file *file)
{
    struct sensor_device *dev;

    /* Get our device structure from the inode */
    dev = container_of(inode->i_cdev, struct sensor_device, cdev);
    file->private_data = dev;  /* Store for later use in read/write/ioctl */

    mutex_lock(&dev->lock);
    dev->open_count++;
    printk(KERN_INFO "%s: opened (count: %d)\n", DEVICE_NAME, dev->open_count);
    mutex_unlock(&dev->lock);

    return 0;  /* Success */
}

/*
 * release() — Called when user does close(fd)
 *
 * Called when the last reference to the file is closed.
 */
static int sensor_release(struct inode *inode, struct file *file)
{
    struct sensor_device *dev = file->private_data;

    mutex_lock(&dev->lock);
    dev->open_count--;
    printk(KERN_INFO "%s: closed (count: %d)\n", DEVICE_NAME, dev->open_count);
    mutex_unlock(&dev->lock);

    return 0;
}

/*
 * read() — Called when user does read(fd, buffer, count)
 *
 * Returns sensor data as human-readable text.
 * A real driver might return binary data instead.
 */
static ssize_t sensor_read(struct file *file, char __user *buf,
                           size_t count, loff_t *offset)
{
    struct sensor_device *dev = file->private_data;
    char output[512];
    int len;

    mutex_lock(&dev->lock);

    /* Generate new reading */
    generate_sensor_data(dev);
    dev->total_reads++;

    len = snprintf(output, sizeof(output),
        "timestamp_ns: %llu\n"
        "accel_x_mg:   %d\n"
        "accel_y_mg:   %d\n"
        "accel_z_mg:   %d\n"
        "gyro_x_mdps:  %d\n"
        "gyro_y_mdps:  %d\n"
        "gyro_z_mdps:  %d\n"
        "temp_mc:      %d\n"
        "rate_hz:      %d\n"
        "calibrated:   %s\n"
        "total_reads:  %lu\n",
        dev->data.timestamp,
        dev->data.accel_x, dev->data.accel_y, dev->data.accel_z,
        dev->data.gyro_x, dev->data.gyro_y, dev->data.gyro_z,
        dev->data.temperature,
        dev->sample_rate_hz,
        dev->calibrated ? "yes" : "no",
        dev->total_reads);

    mutex_unlock(&dev->lock);

    /* Handle offset (for partial reads) */
    if (*offset >= len)
        return 0;  /* EOF */

    if (count > len - *offset)
        count = len - *offset;

    /*
     * copy_to_user() — Safe way to copy data to user space
     *
     * NEVER use memcpy() to user-space pointers!
     * User pointers might be invalid, and the kernel must handle
     * that gracefully (return -EFAULT) instead of crashing.
     */
    if (copy_to_user(buf, output + *offset, count))
        return -EFAULT;

    *offset += count;
    return count;
}

/*
 * write() — Called when user does write(fd, data, len)
 *
 * Accept simple text commands.
 */
static ssize_t sensor_write(struct file *file, const char __user *buf,
                            size_t count, loff_t *offset)
{
    struct sensor_device *dev = file->private_data;
    char command[64];
    int rate;

    if (count >= sizeof(command))
        return -EINVAL;

    if (copy_from_user(command, buf, count))
        return -EFAULT;

    command[count] = '\0';

    /* Remove trailing newline */
    if (count > 0 && command[count - 1] == '\n')
        command[count - 1] = '\0';

    mutex_lock(&dev->lock);

    if (sscanf(command, "rate %d", &rate) == 1) {
        if (rate >= 1 && rate <= 10000) {
            dev->sample_rate_hz = rate;
            printk(KERN_INFO "%s: rate set to %d Hz\n", DEVICE_NAME, rate);
        } else {
            mutex_unlock(&dev->lock);
            return -EINVAL;
        }
    } else if (strcmp(command, "reset") == 0) {
        dev->total_reads = 0;
        dev->calibrated = false;
        memset(dev->cal_offset, 0, sizeof(dev->cal_offset));
        printk(KERN_INFO "%s: reset\n", DEVICE_NAME);
    } else if (strcmp(command, "calibrate") == 0) {
        dev->calibrated = true;
        /* In a real driver, you'd take multiple samples and average */
        printk(KERN_INFO "%s: calibrated\n", DEVICE_NAME);
    } else {
        mutex_unlock(&dev->lock);
        printk(KERN_WARNING "%s: unknown command: %s\n", DEVICE_NAME, command);
        return -EINVAL;
    }

    mutex_unlock(&dev->lock);
    return count;
}

/*
 * ioctl() — Device-specific control operations
 *
 * For binary data exchange and complex operations.
 * Used by V4L2 (camera), DRM (GPU), and many other subsystems.
 */
static long sensor_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
    struct sensor_device *dev = file->private_data;
    int rate;
    struct sensor_data data;

    mutex_lock(&dev->lock);

    switch (cmd) {
    case SENSOR_IOCTL_RESET:
        dev->total_reads = 0;
        dev->calibrated = false;
        break;

    case SENSOR_IOCTL_GET_RATE:
        rate = dev->sample_rate_hz;
        mutex_unlock(&dev->lock);
        if (copy_to_user((int __user *)arg, &rate, sizeof(rate)))
            return -EFAULT;
        return 0;

    case SENSOR_IOCTL_SET_RATE:
        if (copy_from_user(&rate, (int __user *)arg, sizeof(rate))) {
            mutex_unlock(&dev->lock);
            return -EFAULT;
        }
        if (rate < 1 || rate > 10000) {
            mutex_unlock(&dev->lock);
            return -EINVAL;
        }
        dev->sample_rate_hz = rate;
        break;

    case SENSOR_IOCTL_GET_DATA:
        generate_sensor_data(dev);
        data = dev->data;
        mutex_unlock(&dev->lock);
        if (copy_to_user((struct sensor_data __user *)arg, &data, sizeof(data)))
            return -EFAULT;
        return 0;

    case SENSOR_IOCTL_CALIBRATE:
        dev->calibrated = true;
        break;

    default:
        mutex_unlock(&dev->lock);
        return -ENOTTY;  /* Unknown ioctl */
    }

    mutex_unlock(&dev->lock);
    return 0;
}

/* ──── Register file operations ──── */

static const struct file_operations sensor_fops = {
    .owner          = THIS_MODULE,
    .open           = sensor_open,
    .release        = sensor_release,
    .read           = sensor_read,
    .write          = sensor_write,
    .unlocked_ioctl = sensor_ioctl,
};

/* ──── Module Init/Exit ──── */

static int __init sensor_init(void)
{
    int ret;

    printk(KERN_INFO "%s: Initializing virtual sensor driver\n", DEVICE_NAME);

    /* Step 1: Allocate a major:minor number */
    ret = alloc_chrdev_region(&dev_number, 0, 1, DEVICE_NAME);
    if (ret < 0) {
        printk(KERN_ERR "%s: Failed to allocate device number\n", DEVICE_NAME);
        return ret;
    }
    printk(KERN_INFO "%s: Registered with major=%d, minor=%d\n",
           DEVICE_NAME, MAJOR(dev_number), MINOR(dev_number));

    /* Step 2: Create device class (shows up in /sys/class/) */
    sensor_class = class_create(CLASS_NAME);
    if (IS_ERR(sensor_class)) {
        unregister_chrdev_region(dev_number, 1);
        return PTR_ERR(sensor_class);
    }

    /* Step 3: Allocate our device structure */
    sensor_dev = kzalloc(sizeof(*sensor_dev), GFP_KERNEL);
    if (!sensor_dev) {
        class_destroy(sensor_class);
        unregister_chrdev_region(dev_number, 1);
        return -ENOMEM;
    }

    /* Step 4: Initialize the cdev structure */
    cdev_init(&sensor_dev->cdev, &sensor_fops);
    sensor_dev->cdev.owner = THIS_MODULE;

    ret = cdev_add(&sensor_dev->cdev, dev_number, 1);
    if (ret < 0) {
        kfree(sensor_dev);
        class_destroy(sensor_class);
        unregister_chrdev_region(dev_number, 1);
        return ret;
    }

    /* Step 5: Create device node (/dev/robot_sensor) */
    sensor_dev->device = device_create(sensor_class, NULL, dev_number,
                                        NULL, DEVICE_NAME);
    if (IS_ERR(sensor_dev->device)) {
        cdev_del(&sensor_dev->cdev);
        kfree(sensor_dev);
        class_destroy(sensor_class);
        unregister_chrdev_region(dev_number, 1);
        return PTR_ERR(sensor_dev->device);
    }

    /* Step 6: Initialize our device state */
    mutex_init(&sensor_dev->lock);
    sensor_dev->sample_rate_hz = 100;  /* Default: 100 Hz */
    sensor_dev->open_count = 0;
    sensor_dev->total_reads = 0;
    sensor_dev->calibrated = false;

    printk(KERN_INFO "%s: Device created at /dev/%s\n",
           DEVICE_NAME, DEVICE_NAME);

    return 0;
}

static void __exit sensor_exit(void)
{
    /* Cleanup in REVERSE order of init */
    device_destroy(sensor_class, dev_number);
    cdev_del(&sensor_dev->cdev);
    kfree(sensor_dev);
    class_destroy(sensor_class);
    unregister_chrdev_region(dev_number, 1);

    printk(KERN_INFO "%s: Driver removed\n", DEVICE_NAME);
}

module_init(sensor_init);
module_exit(sensor_exit);
```

### User-space test program

### `test_sensor.c`

```c
/*
 * test_sensor.c — Test the virtual sensor driver from user space
 *
 * Build: gcc -o test_sensor test_sensor.c
 * Run:   ./test_sensor
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <stdint.h>

/* Must match the driver's definitions */
#define SENSOR_MAGIC 'R'
#define SENSOR_IOCTL_RESET       _IO(SENSOR_MAGIC, 0)
#define SENSOR_IOCTL_GET_RATE    _IOR(SENSOR_MAGIC, 1, int)
#define SENSOR_IOCTL_SET_RATE    _IOW(SENSOR_MAGIC, 2, int)
#define SENSOR_IOCTL_CALIBRATE   _IO(SENSOR_MAGIC, 4)

struct sensor_data {
    int32_t accel_x, accel_y, accel_z;
    int32_t gyro_x, gyro_y, gyro_z;
    int32_t temperature;
    uint64_t timestamp;
};

#define SENSOR_IOCTL_GET_DATA    _IOR(SENSOR_MAGIC, 3, struct sensor_data)

int main(void)
{
    int fd, rate;
    char buffer[512];
    struct sensor_data data;

    /* Open the device */
    fd = open("/dev/robot_sensor", O_RDWR);
    if (fd < 0) {
        perror("Failed to open /dev/robot_sensor");
        printf("Did you load the module? sudo insmod virtual_sensor.ko\n");
        return 1;
    }

    printf("=== Virtual Sensor Driver Test ===\n\n");

    /* Test 1: Read via read() */
    printf("--- Test 1: read() ---\n");
    int n = read(fd, buffer, sizeof(buffer) - 1);
    if (n > 0) {
        buffer[n] = '\0';
        printf("%s\n", buffer);
    }

    /* Test 2: Write command */
    printf("--- Test 2: write('rate 200') ---\n");
    write(fd, "rate 200", 8);

    /* Test 3: ioctl — get rate */
    printf("--- Test 3: ioctl GET_RATE ---\n");
    if (ioctl(fd, SENSOR_IOCTL_GET_RATE, &rate) == 0) {
        printf("Current rate: %d Hz\n\n", rate);
    }

    /* Test 4: ioctl — set rate */
    printf("--- Test 4: ioctl SET_RATE(500) ---\n");
    rate = 500;
    ioctl(fd, SENSOR_IOCTL_SET_RATE, &rate);
    ioctl(fd, SENSOR_IOCTL_GET_RATE, &rate);
    printf("Rate after set: %d Hz\n\n", rate);

    /* Test 5: ioctl — get binary data */
    printf("--- Test 5: ioctl GET_DATA (binary) ---\n");
    if (ioctl(fd, SENSOR_IOCTL_GET_DATA, &data) == 0) {
        printf("Accel: (%d, %d, %d) mg\n",
               data.accel_x, data.accel_y, data.accel_z);
        printf("Gyro:  (%d, %d, %d) mdps\n",
               data.gyro_x, data.gyro_y, data.gyro_z);
        printf("Temp:  %.1f °C\n", data.temperature / 1000.0);
        printf("Time:  %lu ns\n\n", data.timestamp);
    }

    /* Test 6: Calibrate */
    printf("--- Test 6: Calibrate ---\n");
    ioctl(fd, SENSOR_IOCTL_CALIBRATE);

    /* Read again after calibration */
    lseek(fd, 0, SEEK_SET);
    n = read(fd, buffer, sizeof(buffer) - 1);
    if (n > 0) {
        buffer[n] = '\0';
        printf("%s\n", buffer);
    }

    /* Test 7: Reset */
    printf("--- Test 7: Reset ---\n");
    ioctl(fd, SENSOR_IOCTL_RESET);
    printf("Device reset complete\n");

    close(fd);
    printf("\n=== All tests passed ===\n");
    return 0;
}
```

---

## How Real Robot Drivers Work — AMD GPU Example

The `amdgpu` driver (Linux's AMD GPU driver) follows the same pattern, just much larger:

```
amdgpu driver (~500,000 lines of code)
├── DRM (Direct Rendering Manager) — char device /dev/dri/card0
│   ├── open()    → Initialize GPU context for this process
│   ├── ioctl()   → Submit GPU commands, allocate VRAM
│   │   ├── DRM_IOCTL_AMDGPU_CS         — submit command buffer
│   │   ├── DRM_IOCTL_AMDGPU_GEM_CREATE — allocate GPU memory
│   │   └── DRM_IOCTL_AMDGPU_INFO       — query GPU status
│   ├── mmap()    → Map GPU memory into user space (zero-copy!)
│   └── close()   → Free GPU context
│
├── Power Management — sysfs /sys/class/drm/card0/device/
│   ├── pp_dpm_sclk     — GPU clock speed
│   ├── gpu_busy_percent — GPU utilization
│   └── hwmon/           — Temperature, fan speed
│
└── Display — DRM KMS (Kernel Mode Setting)
    ├── /dev/dri/card0 — primary display
    └── Handles resolution, refresh rate, multi-monitor
```

Every concept you learned applies:
- `file_operations` → the amdgpu driver has its own
- `ioctl` → DRM uses hundreds of ioctls
- `mmap` → zero-copy GPU memory mapping
- Kernel timers → GPU watchdog timer
- Interrupts → GPU completion interrupts

---

## Exercises

### Exercise 1: Enhance the Virtual Sensor
1. Add a **configurable noise level** (module parameter)
2. Add a **data ready** mechanism using `poll()` / `select()`
3. Add **sysfs attributes** (files you can read/write in `/sys/devices/`)

### Exercise 2: Multi-Device Driver
Modify the driver to create **4 device nodes**:
- `/dev/robot_sensor0` — Accelerometer
- `/dev/robot_sensor1` — Gyroscope  
- `/dev/robot_sensor2` — Temperature
- `/dev/robot_sensor3` — Combined

### Exercise 3: GPIO Simulation
Write a driver for virtual GPIO pins:
- Create `/dev/robot_gpio`
- Support `write(fd, "PIN5=HIGH")` and `write(fd, "PIN5=LOW")`
- Support `read(fd)` to read all pin states
- This is how robot motor controllers work (direction pin = GPIO)

### Exercise 4: Platform Driver
Convert the char device to a **platform driver** — the proper Linux way:
- Register as a platform device
- Use device tree (DT) binding
- This is how all real embedded drivers work

---

## What's Next

Now that you can write drivers, let's make them run with deterministic timing using PREEMPT_RT:

👉 **[05 – Real-Time Linux](../05-realtime-linux/)**
