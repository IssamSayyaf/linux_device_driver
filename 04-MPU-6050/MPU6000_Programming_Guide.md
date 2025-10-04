# MPU-6000 Programming Guide
**Quick Reference for I2C Communication**

## Device Overview
- **Device**: MPU-6000 (6-axis Motion Tracking Device)
- **I2C Address**: 0x68 (AD0=LOW) or 0x69 (AD0=HIGH)
- **Features**: 3-axis Gyroscope + 3-axis Accelerometer
- **Interface**: I2C (up to 400kHz) or SPI

---

## Essential Registers Map

### 1. Power Management & Configuration

| Register | Address | Description | Important Values |
|----------|---------|-------------|------------------|
| **PWR_MGMT_1** | 0x6B | Power management 1 | 0x80=Reset, 0x00=Wake up, 0x40=Sleep |
| **PWR_MGMT_2** | 0x6C | Power management 2 | 0x00=All sensors enabled |
| **SMPLRT_DIV** | 0x19 | Sample rate divider | Sample_Rate = Gyro_Rate / (1 + SMPLRT_DIV) |
| **CONFIG** | 0x1A | Configuration | DLPF settings (bits 0-2) |

### 2. Gyroscope Configuration

| Register | Address | Description | Important Values |
|----------|---------|-------------|------------------|
| **GYRO_CONFIG** | 0x1B | Gyroscope configuration | FS_SEL bits [4:3] |

**FS_SEL Values (Full Scale Range):**
- `0x00` (bits 4:3 = 00): ± 250 °/s → Sensitivity: 131 LSB/°/s
- `0x08` (bits 4:3 = 01): ± 500 °/s → Sensitivity: 65.5 LSB/°/s
- `0x10` (bits 4:3 = 10): ± 1000 °/s → Sensitivity: 32.8 LSB/°/s
- `0x18` (bits 4:3 = 11): ± 2000 °/s → Sensitivity: 16.4 LSB/°/s

### 3. Accelerometer Configuration

| Register | Address | Description | Important Values |
|----------|---------|-------------|------------------|
| **ACCEL_CONFIG** | 0x1C | Accelerometer configuration | AFS_SEL bits [4:3] |

**AFS_SEL Values (Full Scale Range):**
- `0x00` (bits 4:3 = 00): ± 2g → Sensitivity: 16384 LSB/g
- `0x08` (bits 4:3 = 01): ± 4g → Sensitivity: 8192 LSB/g
- `0x10` (bits 4:3 = 10): ± 8g → Sensitivity: 4096 LSB/g
- `0x18` (bits 4:3 = 11): ± 16g → Sensitivity: 2048 LSB/g

### 4. Data Registers (Read Only)

| Register | Address | Description | Data Type |
|----------|---------|-------------|-----------|
| **ACCEL_XOUT_H** | 0x3B | Accel X-axis High Byte | 16-bit signed |
| **ACCEL_XOUT_L** | 0x3C | Accel X-axis Low Byte | 16-bit signed |
| **ACCEL_YOUT_H** | 0x3D | Accel Y-axis High Byte | 16-bit signed |
| **ACCEL_YOUT_L** | 0x3E | Accel Y-axis Low Byte | 16-bit signed |
| **ACCEL_ZOUT_H** | 0x3F | Accel Z-axis High Byte | 16-bit signed |
| **ACCEL_ZOUT_L** | 0x40 | Accel Z-axis Low Byte | 16-bit signed |
| **TEMP_OUT_H** | 0x41 | Temperature High Byte | 16-bit signed |
| **TEMP_OUT_L** | 0x42 | Temperature Low Byte | 16-bit signed |
| **GYRO_XOUT_H** | 0x43 | Gyro X-axis High Byte | 16-bit signed |
| **GYRO_XOUT_L** | 0x44 | Gyro X-axis Low Byte | 16-bit signed |
| **GYRO_YOUT_H** | 0x45 | Gyro Y-axis High Byte | 16-bit signed |
| **GYRO_YOUT_L** | 0x46 | Gyro Y-axis Low Byte | 16-bit signed |
| **GYRO_ZOUT_H** | 0x47 | Gyro Z-axis High Byte | 16-bit signed |
| **GYRO_ZOUT_L** | 0x48 | Gyro Z-axis Low Byte | 16-bit signed |

### 5. Device Identification

| Register | Address | Description | Expected Value |
|----------|---------|-------------|----------------|
| **WHO_AM_I** | 0x75 | Device ID | 0x68 |

### 6. Interrupt Configuration

| Register | Address | Description | Important Bits |
|----------|---------|-------------|----------------|
| **INT_PIN_CFG** | 0x37 | INT pin config | Bit 7: Active low, Bit 6: Open drain, Bit 5: Latch enable |
| **INT_ENABLE** | 0x38 | Interrupt enable | Bit 0: Data ready interrupt enable |
| **INT_STATUS** | 0x3A | Interrupt status | Bit 0: Data ready interrupt flag |

### 7. FIFO Configuration

| Register | Address | Description | Important Values |
|----------|---------|-------------|------------------|
| **FIFO_EN** | 0x23 | FIFO enable | Enable specific sensors for FIFO |
| **FIFO_COUNTH** | 0x72 | FIFO count high byte | Number of bytes in FIFO |
| **FIFO_COUNTL** | 0x73 | FIFO count low byte | Number of bytes in FIFO |
| **FIFO_R_W** | 0x74 | FIFO read/write | Read FIFO data |
| **USER_CTRL** | 0x6A | User control | Bit 6: FIFO enable, Bit 2: FIFO reset |

---

## Initialization Sequence

### Step 1: Reset Device
```c
// Write 0x80 to PWR_MGMT_1 (0x6B)
i2c_write_byte(MPU6000_ADDR, 0x6B, 0x80);
delay_ms(100); // Wait for reset to complete
```

### Step 2: Wake Up Device
```c
// Write 0x00 to PWR_MGMT_1 (0x6B) - Select internal 8MHz oscillator
i2c_write_byte(MPU6000_ADDR, 0x6B, 0x00);
delay_ms(10);
```

### Step 3: Configure Sample Rate
```c
// Set sample rate to 1kHz (gyro output rate 8kHz / (1 + 7) = 1kHz)
i2c_write_byte(MPU6000_ADDR, 0x19, 0x07);
```

### Step 4: Configure Digital Low Pass Filter (DLPF)
```c
// CONFIG register (0x1A) - DLPF_CFG = 6 (5Hz bandwidth)
i2c_write_byte(MPU6000_ADDR, 0x1A, 0x06);
```

### Step 5: Configure Gyroscope
```c
// GYRO_CONFIG register (0x1B) - ±250°/s
i2c_write_byte(MPU6000_ADDR, 0x1B, 0x00);
```

### Step 6: Configure Accelerometer
```c
// ACCEL_CONFIG register (0x1C) - ±2g
i2c_write_byte(MPU6000_ADDR, 0x1C, 0x00);
```

### Step 7: Verify Device (Optional but Recommended)
```c
uint8_t who_am_i = i2c_read_byte(MPU6000_ADDR, 0x75);
if (who_am_i != 0x68) {
    // Error: Wrong device or communication failure
}
```

---

## Reading Sensor Data

### Read All Sensor Data (Burst Read)
The most efficient way is to read all 14 bytes at once (starting from 0x3B):

```c
uint8_t data[14];
i2c_read_bytes(MPU6000_ADDR, 0x3B, data, 14);

// Parse accelerometer data (16-bit signed, big-endian)
int16_t accel_x = (data[0] << 8) | data[1];
int16_t accel_y = (data[2] << 8) | data[3];
int16_t accel_z = (data[4] << 8) | data[5];

// Parse temperature data
int16_t temp_raw = (data[6] << 8) | data[7];

// Parse gyroscope data
int16_t gyro_x = (data[8] << 8) | data[9];
int16_t gyro_y = (data[10] << 8) | data[11];
int16_t gyro_z = (data[12] << 8) | data[13];
```

### Convert Raw Data to Physical Units

#### Accelerometer (assuming ±2g range):
```c
float accel_x_g = accel_x / 16384.0;  // g units
float accel_y_g = accel_y / 16384.0;
float accel_z_g = accel_z / 16384.0;
```

#### Gyroscope (assuming ±250°/s range):
```c
float gyro_x_dps = gyro_x / 131.0;  // degrees per second
float gyro_y_dps = gyro_y / 131.0;
float gyro_z_dps = gyro_z / 131.0;
```

#### Temperature:
```c
float temperature = (temp_raw / 340.0) + 36.53;  // Celsius
```

---

## Data Ready Detection

### Using Interrupt Pin
```c
// Enable data ready interrupt
i2c_write_byte(MPU6000_ADDR, 0x38, 0x01);

// In interrupt handler:
uint8_t int_status = i2c_read_byte(MPU6000_ADDR, 0x3A);
if (int_status & 0x01) {
    // Data is ready to read
    read_sensor_data();
}
```

### Polling INT_STATUS Register
```c
while (1) {
    uint8_t int_status = i2c_read_byte(MPU6000_ADDR, 0x3A);
    if (int_status & 0x01) {
        // Data is ready
        read_sensor_data();
    }
}
```

---

## Common Configuration Examples

### 1. High-Speed Motion Detection (±2000°/s, ±16g)
```c
i2c_write_byte(MPU6000_ADDR, 0x6B, 0x00);  // Wake up
i2c_write_byte(MPU6000_ADDR, 0x1B, 0x18);  // Gyro: ±2000°/s
i2c_write_byte(MPU6000_ADDR, 0x1C, 0x18);  // Accel: ±16g
i2c_write_byte(MPU6000_ADDR, 0x1A, 0x00);  // DLPF: 260Hz bandwidth
```

### 2. Precision/Slow Motion (±250°/s, ±2g)
```c
i2c_write_byte(MPU6000_ADDR, 0x6B, 0x00);  // Wake up
i2c_write_byte(MPU6000_ADDR, 0x1B, 0x00);  // Gyro: ±250°/s
i2c_write_byte(MPU6000_ADDR, 0x1C, 0x00);  // Accel: ±2g
i2c_write_byte(MPU6000_ADDR, 0x1A, 0x06);  // DLPF: 5Hz bandwidth (smooth)
```

### 3. Low Power Mode
```c
i2c_write_byte(MPU6000_ADDR, 0x6B, 0x40);  // Sleep mode
// Or disable specific sensors:
i2c_write_byte(MPU6000_ADDR, 0x6C, 0x07);  // Disable all gyros
```

---

## Digital Low Pass Filter (DLPF) Settings

| DLPF_CFG | Accel BW (Hz) | Gyro BW (Hz) | Sample Rate (kHz) |
|----------|---------------|--------------|-------------------|
| 0 | 260 | 256 | 8 |
| 1 | 184 | 188 | 1 |
| 2 | 94 | 98 | 1 |
| 3 | 44 | 42 | 1 |
| 4 | 21 | 20 | 1 |
| 5 | 10 | 10 | 1 |
| 6 | 5 | 5 | 1 |

---

## Troubleshooting Tips

1. **Device Not Responding (WHO_AM_I returns wrong value)**
   - Check I2C connections (SDA, SCL, GND, VCC)
   - Verify I2C address (0x68 or 0x69)
   - Check pull-up resistors on I2C lines (typically 4.7kΩ)

2. **Data Always Reads Zero**
   - Device might be in sleep mode - write 0x00 to PWR_MGMT_1
   - Check if sensors are enabled in PWR_MGMT_2

3. **Noisy Data**
   - Enable DLPF (write 0x06 to CONFIG register)
   - Reduce sample rate
   - Add decoupling capacitors (0.1µF and 10µF)

4. **Incorrect Scale**
   - Verify sensitivity settings match your configuration
   - Check FS_SEL and AFS_SEL bit settings

---

## Complete Register Map Reference

### Essential Registers Summary
```
0x19: SMPLRT_DIV   - Sample Rate Divider
0x1A: CONFIG       - DLPF Configuration
0x1B: GYRO_CONFIG  - Gyroscope Full Scale Range
0x1C: ACCEL_CONFIG - Accelerometer Full Scale Range
0x23: FIFO_EN      - FIFO Enable
0x37: INT_PIN_CFG  - Interrupt Pin Configuration
0x38: INT_ENABLE   - Interrupt Enable
0x3A: INT_STATUS   - Interrupt Status (Read to clear)
0x3B-0x48: SENSOR_DATA - All sensor readings (14 bytes)
0x6A: USER_CTRL    - User Control (FIFO enable)
0x6B: PWR_MGMT_1   - Power Management 1 (Sleep/Reset)
0x6C: PWR_MGMT_2   - Power Management 2 (Sensor enable)
0x72-0x73: FIFO_COUNT - FIFO byte count
0x74: FIFO_R_W     - FIFO Read/Write
0x75: WHO_AM_I     - Device ID (0x68)
```

---

## Quick Start Code Template

```c
#define MPU6000_ADDR 0x68
#define PWR_MGMT_1   0x6B
#define GYRO_CONFIG  0x1B
#define ACCEL_CONFIG 0x1C
#define ACCEL_XOUT_H 0x3B

void mpu6000_init(void) {
    // Reset
    i2c_write_byte(MPU6000_ADDR, PWR_MGMT_1, 0x80);
    delay_ms(100);
    
    // Wake up
    i2c_write_byte(MPU6000_ADDR, PWR_MGMT_1, 0x00);
    delay_ms(10);
    
    // Configure gyro: ±250°/s
    i2c_write_byte(MPU6000_ADDR, GYRO_CONFIG, 0x00);
    
    // Configure accel: ±2g
    i2c_write_byte(MPU6000_ADDR, ACCEL_CONFIG, 0x00);
}

void mpu6000_read_data(int16_t *accel, int16_t *gyro, int16_t *temp) {
    uint8_t data[14];
    i2c_read_bytes(MPU6000_ADDR, ACCEL_XOUT_H, data, 14);
    
    accel[0] = (data[0] << 8) | data[1];   // X
    accel[1] = (data[2] << 8) | data[3];   // Y
    accel[2] = (data[4] << 8) | data[5];   // Z
    *temp    = (data[6] << 8) | data[7];   // Temperature
    gyro[0]  = (data[8] << 8) | data[9];   // X
    gyro[1]  = (data[10] << 8) | data[11]; // Y
    gyro[2]  = (data[12] << 8) | data[13]; // Z
}
```

---

## Notes
- All multi-byte values are **big-endian** (MSB first)
- All sensor data registers are **16-bit signed integers**
- Reading from address 0x3B automatically reads all sensor data sequentially
- After reset, device is in sleep mode - must write 0x00 to PWR_MGMT_1
- Default I2C address is 0x68 when AD0 pin is pulled LOW

----
# MPU6050 Linux IIO Device Driver

## Overview

This is a comprehensive Linux kernel driver for the InvenSense MPU-6050/MPU-6000 6-axis motion processing unit (IMU) that includes a 3-axis accelerometer and 3-axis gyroscope. The driver is implemented using the Linux IIO (Industrial I/O) subsystem, which is the standard framework for sensor devices in the Linux kernel.

## Features

- **Full sensor support**: 3-axis accelerometer, 3-axis gyroscope, and temperature sensor
- **Configurable scales**: 
  - Accelerometer: ±2g, ±4g, ±8g, ±16g
  - Gyroscope: ±250°/s, ±500°/s, ±1000°/s, ±2000°/s
- **Configurable sample rate**: 1Hz to 1000Hz
- **Digital Low-Pass Filter (DLPF)** configuration
- **Triggered buffer support** for continuous data acquisition
- **I2C  interfaces** (I2C implemented,)
- **Device Tree support**
- **Power management** features
- **Self-test capabilities**

## Hardware Requirements

- MPU-6050 or MPU-6000 sensor module
- I2C bus connection (SDA, SCL, VDD, GND)
- Power supply: 2.375V-3.46V (VDD), 1.71V-3.45V (VLOGIC for MPU-6050)

## Building the Driver

### Out-of-tree Build

1. Ensure kernel headers are installed:
```bash
sudo apt-get install linux-headers-$(uname -r)  # Debian/Ubuntu
sudo yum install kernel-devel                    # RHEL/CentOS
```

2. Build the module:
```bash
make
```

3. Load the module:
```bash
sudo insmod mpu6050.ko
```

### In-kernel Build

1. Copy `mpu6050.c` to `drivers/iio/imu/`
2. Add Kconfig entry to `drivers/iio/imu/Kconfig`
3. Add to `drivers/iio/imu/Makefile`:
```makefile
obj-$(CONFIG_MPU6050_IIO) += mpu6050.o
```
4. Configure kernel: `make menuconfig`
   - Navigate to: Device Drivers → Industrial I/O support → Inertial measurement units
   - Enable MPU6050 support
5. Build and install kernel

## Device Tree Configuration

### I2C Connection

```dts
&i2c1 {
    mpu6050@68 {
        compatible = "invensense,mpu6050";
        reg = <0x68>;  /* I2C address */
        interrupt-parent = <&gpio1>;
        interrupts = <15 IRQ_TYPE_EDGE_RISING>;
    };
};
```



## Usage

### Sysfs Interface

Once loaded, the driver creates sysfs entries under `/sys/bus/iio/devices/iio:deviceX/`

#### Reading Sensor Data

```bash
# Read accelerometer (m/s²)
cat /sys/bus/iio/devices/iio:device0/in_accel_x_raw
cat /sys/bus/iio/devices/iio:device0/in_accel_scale

# Read gyroscope (rad/s)
cat /sys/bus/iio/devices/iio:device0/in_anglvel_x_raw
cat /sys/bus/iio/devices/iio:device0/in_anglvel_scale

# Read temperature (°C)
cat /sys/bus/iio/devices/iio:device0/in_temp_raw
cat /sys/bus/iio/devices/iio:device0/in_temp_scale
cat /sys/bus/iio/devices/iio:device0/in_temp_offset
```

#### Configuration

```bash
# Set sample rate (Hz)
echo 100 > /sys/bus/iio/devices/iio:device0/sampling_frequency

# Set accelerometer scale
echo 0.000598550 > /sys/bus/iio/devices/iio:device0/in_accel_scale  # ±2g

# Set gyroscope scale  
echo 0.000133090 > /sys/bus/iio/devices/iio:device0/in_anglvel_scale  # ±250°/s
```

### Using the Test Application

Compile and run the test application:
```bash
gcc -o mpu6050_test mpu6050_test.c -lm
sudo ./mpu6050_test 100  # Read 100 samples
```

### Triggered Buffer Usage

Enable buffer and triggers for continuous sampling:
```bash
# Enable channels
echo 1 > /sys/bus/iio/devices/iio:device0/scan_elements/in_accel_x_en
echo 1 > /sys/bus/iio/devices/iio:device0/scan_elements/in_accel_y_en
echo 1 > /sys/bus/iio/devices/iio:device0/scan_elements/in_accel_z_en
echo 1 > /sys/bus/iio/devices/iio:device0/scan_elements/in_anglvel_x_en
echo 1 > /sys/bus/iio/devices/iio:device0/scan_elements/in_anglvel_y_en
echo 1 > /sys/bus/iio/devices/iio:device0/scan_elements/in_anglvel_z_en
echo 1 > /sys/bus/iio/devices/iio:device0/scan_elements/in_timestamp_en

# Set buffer length
echo 100 > /sys/bus/iio/devices/iio:device0/buffer/length

# Enable buffer
echo 1 > /sys/bus/iio/devices/iio:device0/buffer/enable

# Read from character device
cat /dev/iio:device0 | hexdump -C
```

## Calculating Physical Values

### Accelerometer
```
physical_value = raw_value * scale
```
Where scale is in m/s²

### Gyroscope
```
physical_value = raw_value * scale
```
Where scale is in rad/s

### Temperature
```
temperature_celsius = (raw_value * scale) + offset
```
Typically: temperature = raw_value/340 + 36.53

## Troubleshooting

### Device Not Detected

1. Check I2C connection:
```bash
i2cdetect -y 1  # Bus 1
```
Should show device at 0x68 or 0x69

2. Check kernel messages:
```bash
dmesg | grep mpu6050
```

3. Verify device tree:
```bash
ls /proc/device-tree/i2c*/mpu*
```

### Wrong Readings

1. Verify power supply voltages
2. Check I2C pull-up resistors (typically 4.7kΩ)
3. Ensure proper grounding
4. Check sample rate and filter settings

### Performance Issues

1. Adjust sample rate for your application
2. Use triggered buffer for continuous readings
3. Consider using DMA for I2C transfers

## Advanced Features (To Implement)

- [ ] DMP (Digital Motion Processor) support
- [ ] Motion detection interrupts
- [ ] Free-fall detection
- [ ] FIFO buffer management
- [ ] I2C master mode for external magnetometer
- [ ] Power management (sleep/wake cycles)
- [ ] Self-test implementation
- [ ] Calibration support

## Register Map Summary

Key registers used by the driver:

| Register | Address | Description |
|----------|---------|-------------|
| WHO_AM_I | 0x75 | Device identification (0x68) |
| PWR_MGMT_1 | 0x6B | Power management |
| SMPLRT_DIV | 0x19 | Sample rate divider |
| CONFIG | 0x1A | DLPF configuration |
| GYRO_CONFIG | 0x1B | Gyroscope full scale |
| ACCEL_CONFIG | 0x1C | Accelerometer full scale |
| ACCEL_*OUT_* | 0x3B-0x40 | Accelerometer data |
| TEMP_OUT_* | 0x41-0x42 | Temperature data |
| GYRO_*OUT_* | 0x43-0x48 | Gyroscope data |

## Contributing

To contribute to this driver:

1. Follow Linux kernel coding style
2. Test on actual hardware
3. Run checkpatch.pl before submitting
4. Document any new features
5. Update device tree bindings if needed

## License

This driver is licensed under GPL v2. See the source code header for details.

## References

- [MPU-6000/MPU-6050 Register Map and Descriptions](https://invensense.tdk.com/products/motion-tracking/6-axis/mpu-6050/)
- [Linux IIO Documentation](https://www.kernel.org/doc/html/latest/driver-api/iio/index.html)
- [Device Tree Bindings](https://www.kernel.org/doc/Documentation/devicetree/bindings/iio/imu/)

>
