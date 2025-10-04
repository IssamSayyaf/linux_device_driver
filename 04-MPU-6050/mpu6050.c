/*
 * MPU-6050 6-axis Motion Processing Unit IIO driver with Calibration
 * 
 * Copyright (C) 2024 
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/spi/spi.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/iio/buffer.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/regmap.h>

/* MPU6050 Register Map */
#define MPU6050_REG_SELF_TEST_X        0x0D
#define MPU6050_REG_SELF_TEST_Y        0x0E
#define MPU6050_REG_SELF_TEST_Z        0x0F
#define MPU6050_REG_SELF_TEST_A        0x10

/* Offset registers for calibration */
#define MPU6050_REG_XG_OFFSET_H        0x13
#define MPU6050_REG_XG_OFFSET_L        0x14
#define MPU6050_REG_YG_OFFSET_H        0x15
#define MPU6050_REG_YG_OFFSET_L        0x16
#define MPU6050_REG_ZG_OFFSET_H        0x17
#define MPU6050_REG_ZG_OFFSET_L        0x18

#define MPU6050_REG_SMPLRT_DIV         0x19
#define MPU6050_REG_CONFIG             0x1A
#define MPU6050_REG_GYRO_CONFIG        0x1B
#define MPU6050_REG_ACCEL_CONFIG       0x1C
#define MPU6050_REG_FIFO_EN            0x23
#define MPU6050_REG_I2C_MST_CTRL       0x24
#define MPU6050_REG_INT_PIN_CFG        0x37
#define MPU6050_REG_INT_ENABLE         0x38
#define MPU6050_REG_INT_STATUS         0x3A
#define MPU6050_REG_ACCEL_XOUT_H       0x3B
#define MPU6050_REG_ACCEL_XOUT_L       0x3C
#define MPU6050_REG_ACCEL_YOUT_H       0x3D
#define MPU6050_REG_ACCEL_YOUT_L       0x3E
#define MPU6050_REG_ACCEL_ZOUT_H       0x3F
#define MPU6050_REG_ACCEL_ZOUT_L       0x40
#define MPU6050_REG_TEMP_OUT_H         0x41
#define MPU6050_REG_TEMP_OUT_L         0x42
#define MPU6050_REG_GYRO_XOUT_H        0x43
#define MPU6050_REG_GYRO_XOUT_L        0x44
#define MPU6050_REG_GYRO_YOUT_H        0x45
#define MPU6050_REG_GYRO_YOUT_L        0x46
#define MPU6050_REG_GYRO_ZOUT_H        0x47
#define MPU6050_REG_GYRO_ZOUT_L        0x48
#define MPU6050_REG_USER_CTRL          0x6A
#define MPU6050_REG_PWR_MGMT_1         0x6B
#define MPU6050_REG_PWR_MGMT_2         0x6C
#define MPU6050_REG_FIFO_COUNTH        0x72
#define MPU6050_REG_FIFO_COUNTL        0x73
#define MPU6050_REG_FIFO_R_W           0x74
#define MPU6050_REG_WHO_AM_I           0x75

/* Accelerometer offset registers */
#define MPU6050_REG_XA_OFFSET_H        0x77
#define MPU6050_REG_XA_OFFSET_L        0x78
#define MPU6050_REG_YA_OFFSET_H        0x7A
#define MPU6050_REG_YA_OFFSET_L        0x7B
#define MPU6050_REG_ZA_OFFSET_H        0x7D
#define MPU6050_REG_ZA_OFFSET_L        0x7E

/* Configuration bits */
#define MPU6050_DEVICE_RESET_BIT       7
#define MPU6050_SLEEP_BIT              6
#define MPU6050_TEMP_DIS_BIT           3

/* WHO_AM_I register value */
#define MPU6050_WHO_AM_I_VALUE         0x68
#define MPU6000_WHO_AM_I_VALUE         0x68

/* Full scale ranges */
#define MPU6050_GYRO_FS_250            0x00
#define MPU6050_GYRO_FS_500            0x01
#define MPU6050_GYRO_FS_1000           0x02
#define MPU6050_GYRO_FS_2000           0x03

#define MPU6050_ACCEL_FS_2G            0x00
#define MPU6050_ACCEL_FS_4G            0x01
#define MPU6050_ACCEL_FS_8G            0x02
#define MPU6050_ACCEL_FS_16G           0x03

/* Sample rate divider */
#define MPU6050_SAMPLE_RATE_DIV_MAX    255

/* Digital Low Pass Filter */
#define MPU6050_DLPF_CFG_MASK          0x07

/* Calibration samples */
#define MPU6050_CALIBRATION_SAMPLES    100

struct mpu6050_data {
    struct regmap *regmap;
    struct device *dev;
    struct iio_trigger *trig;
    struct mutex lock;
    
    /* Configuration */
    u8 gyro_scale;
    u8 accel_scale;
    u8 dlpf_cfg;
    u8 sample_rate_div;
    
    /* Software calibration offsets */
    s16 accel_offset[3];
    s16 gyro_offset[3];
    
    /* Hardware offset registers (cached) */
    s16 hw_gyro_offset[3];
    s16 hw_accel_offset[3];
    
    /* Calibration status */
    bool calibrated;
    
    /* Buffers for bulk reads */
    __be16 buffer[8]; /* 3 accel + temp + 3 gyro + timestamp */
    s64 timestamp;
};

/* Scale values for accelerometer (m/s^2) per LSB */
static const int mpu6050_accel_scale[][2] = {
    {0, 598602},  /* ±2g:  (2 * 9.81 / 32768) = 0.000598602 m/s² per LSB */
    {0, 1197205}, /* ±4g:  (4 * 9.81 / 32768) = 0.001197205 m/s² per LSB */
    {0, 2394409}, /* ±8g:  (8 * 9.81 / 32768) = 0.002394409 m/s² per LSB */
    {0, 4788818}, /* ±16g: (16 * 9.81 / 32768) = 0.004788818 m/s² per LSB */
};

/* Scale values for gyroscope (rad/s) per LSB */
static const int mpu6050_gyro_scale[][2] = {
    {0, 133161},  /* ±250°/s:  (250 * PI / 180 / 32768) = 0.000133161 rad/s per LSB */
    {0, 266323},  /* ±500°/s:  (500 * PI / 180 / 32768) = 0.000266323 rad/s per LSB */
    {0, 532646},  /* ±1000°/s: (1000 * PI / 180 / 32768) = 0.000532646 rad/s per LSB */
    {0, 1065292}, /* ±2000°/s: (2000 * PI / 180 / 32768) = 0.001065292 rad/s per LSB */
};

/* Write gyroscope hardware offset registers */
static int mpu6050_write_gyro_offset(struct mpu6050_data *data, int axis, s16 offset)
{
    __be16 val = cpu_to_be16(offset);
    u8 reg_h, reg_l;
    int ret;
    
    switch (axis) {
    case 0:
        reg_h = MPU6050_REG_XG_OFFSET_H;
        reg_l = MPU6050_REG_XG_OFFSET_L;
        break;
    case 1:
        reg_h = MPU6050_REG_YG_OFFSET_H;
        reg_l = MPU6050_REG_YG_OFFSET_L;
        break;
    case 2:
        reg_h = MPU6050_REG_ZG_OFFSET_H;
        reg_l = MPU6050_REG_ZG_OFFSET_L;
        break;
    default:
        return -EINVAL;
    }
    
    ret = regmap_bulk_write(data->regmap, reg_h, &val, 2);
    if (ret == 0)
        data->hw_gyro_offset[axis] = offset;
    
    return ret;
}

/* Write accelerometer hardware offset registers */
static int mpu6050_write_accel_offset(struct mpu6050_data *data, int axis, s16 offset)
{
    __be16 val = cpu_to_be16(offset);
    u8 reg_h, reg_l;
    int ret;
    
    switch (axis) {
    case 0:
        reg_h = MPU6050_REG_XA_OFFSET_H;
        reg_l = MPU6050_REG_XA_OFFSET_L;
        break;
    case 1:
        reg_h = MPU6050_REG_YA_OFFSET_H;
        reg_l = MPU6050_REG_YA_OFFSET_L;
        break;
    case 2:
        reg_h = MPU6050_REG_ZA_OFFSET_H;
        reg_l = MPU6050_REG_ZA_OFFSET_L;
        break;
    default:
        return -EINVAL;
    }
    
    /* Accelerometer offset registers store 15-bit values */
    ret = regmap_bulk_write(data->regmap, reg_h, &val, 2);
    if (ret == 0)
        data->hw_accel_offset[axis] = offset;
    
    return ret;
}

/* Perform automatic calibration */
static int mpu6050_calibrate(struct mpu6050_data *data)
{
    int ret, i, j;
    __be16 raw_vals[7];  /* 3 accel + 1 temp + 3 gyro */
    s32 accel_sum[3] = {0, 0, 0};
    s32 gyro_sum[3] = {0, 0, 0};
    s16 values[7];
    
    dev_info(data->dev, "Starting MPU6050 calibration...\n");
    
    /* Reset hardware offsets to zero first */
    for (i = 0; i < 3; i++) {
        mpu6050_write_gyro_offset(data, i, 0);
        mpu6050_write_accel_offset(data, i, 0);
    }
    
    /* Let sensor stabilize */
    msleep(100);
    
    /* Collect samples for calibration */
    for (i = 0; i < MPU6050_CALIBRATION_SAMPLES; i++) {
        /* Read all sensor data */
        ret = regmap_bulk_read(data->regmap, MPU6050_REG_ACCEL_XOUT_H,
                               raw_vals, sizeof(raw_vals));
        if (ret)
            return ret;
        
        /* Convert to signed values */
        for (j = 0; j < 7; j++)
            values[j] = be16_to_cpu(raw_vals[j]);
        
        /* Accumulate accelerometer values */
        accel_sum[0] += values[0];
        accel_sum[1] += values[1];
        accel_sum[2] += values[2];
        
        /* Accumulate gyroscope values (skip temp at index 3) */
        gyro_sum[0] += values[4];
        gyro_sum[1] += values[5];
        gyro_sum[2] += values[6];
        
        msleep(5);  /* 5ms between samples */
    }
    
    /* Calculate average offsets */
    for (i = 0; i < 3; i++) {
        data->gyro_offset[i] = gyro_sum[i] / MPU6050_CALIBRATION_SAMPLES;
        data->accel_offset[i] = accel_sum[i] / MPU6050_CALIBRATION_SAMPLES;
    }
    
    /* For Z-axis accelerometer, subtract 1g (sensor lying flat) */
    /* At ±2g scale: 1g = 16384 LSB */
    s16 one_g = 16384 >> data->accel_scale;  /* Adjust for current scale */
    data->accel_offset[2] -= one_g;
    
    /* Write offsets to hardware registers */
    /* Note: Hardware offsets are subtracted from raw readings */
    /* So we negate our calculated offsets */
    for (i = 0; i < 3; i++) {
        ret = mpu6050_write_gyro_offset(data, i, -data->gyro_offset[i]);
        if (ret) {
            dev_err(data->dev, "Failed to write gyro offset[%d]\n", i);
            return ret;
        }
        
        /* Accel hardware offsets are in different units (divide by 8) */
        s16 hw_offset = -(data->accel_offset[i] / 8);
        ret = mpu6050_write_accel_offset(data, i, hw_offset);
        if (ret) {
            dev_err(data->dev, "Failed to write accel offset[%d]\n", i);
            return ret;
        }
    }
    
    data->calibrated = true;
    
    dev_info(data->dev, "Calibration complete!\n");
    dev_info(data->dev, "Gyro offsets: X=%d, Y=%d, Z=%d\n",
             data->gyro_offset[0], data->gyro_offset[1], data->gyro_offset[2]);
    dev_info(data->dev, "Accel offsets: X=%d, Y=%d, Z=%d\n",
             data->accel_offset[0], data->accel_offset[1], data->accel_offset[2]);
    
    return 0;
}

/* Sysfs attribute for triggering calibration */
static ssize_t mpu6050_calibrate_store(struct device *dev,
                                       struct device_attribute *attr,
                                       const char *buf, size_t len)
{
    struct iio_dev *indio_dev = dev_to_iio_dev(dev);
    struct mpu6050_data *data = iio_priv(indio_dev);
    bool val;
    int ret;
    
    ret = kstrtobool(buf, &val);
    if (ret)
        return ret;
    
    if (!val)
        return -EINVAL;
    
    mutex_lock(&data->lock);
    ret = mpu6050_calibrate(data);
    mutex_unlock(&data->lock);
    
    if (ret)
        return ret;
    
    return len;
}

/* Sysfs attribute to show calibration status */
static ssize_t mpu6050_calibrated_show(struct device *dev,
                                       struct device_attribute *attr,
                                       char *buf)
{
    struct iio_dev *indio_dev = dev_to_iio_dev(dev);
    struct mpu6050_data *data = iio_priv(indio_dev);
    
    return sprintf(buf, "%d\n", data->calibrated);
}

static IIO_DEVICE_ATTR(calibrate, 0200, NULL, mpu6050_calibrate_store, 0);
static IIO_DEVICE_ATTR(calibrated, 0444, mpu6050_calibrated_show, NULL, 0);

static struct attribute *mpu6050_attributes[] = {
    &iio_dev_attr_calibrate.dev_attr.attr,
    &iio_dev_attr_calibrated.dev_attr.attr,
    NULL
};

static const struct attribute_group mpu6050_attribute_group = {
    .attrs = mpu6050_attributes,
};

/* IIO channels definition */
enum mpu6050_channels {
    MPU6050_ACCEL_X,
    MPU6050_ACCEL_Y,
    MPU6050_ACCEL_Z,
    MPU6050_TEMP,
    MPU6050_GYRO_X,
    MPU6050_GYRO_Y,
    MPU6050_GYRO_Z,
    MPU6050_TIMESTAMP,
};

#define MPU6050_CHANNEL(_type, _mod, _index, _address) {        \
    .type = _type,                                              \
    .modified = 1,                                              \
    .channel2 = _mod,                                           \
    .info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |              \
                          BIT(IIO_CHAN_INFO_CALIBBIAS),         \
    .info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |      \
                                BIT(IIO_CHAN_INFO_SAMP_FREQ),   \
    .scan_index = _index,                                       \
    .scan_type = {                                             \
        .sign = 's',                                            \
        .realbits = 16,                                         \
        .storagebits = 16,                                      \
        .shift = 0,                                             \
        .endianness = IIO_BE,                                   \
    },                                                          \
    .address = _address,                                        \
}

static const struct iio_chan_spec mpu6050_channels[] = {
    MPU6050_CHANNEL(IIO_ACCEL, IIO_MOD_X, MPU6050_ACCEL_X, MPU6050_REG_ACCEL_XOUT_H),
    MPU6050_CHANNEL(IIO_ACCEL, IIO_MOD_Y, MPU6050_ACCEL_Y, MPU6050_REG_ACCEL_YOUT_H),
    MPU6050_CHANNEL(IIO_ACCEL, IIO_MOD_Z, MPU6050_ACCEL_Z, MPU6050_REG_ACCEL_ZOUT_H),
    {
        .type = IIO_TEMP,
        .info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
                             BIT(IIO_CHAN_INFO_OFFSET) |
                             BIT(IIO_CHAN_INFO_SCALE),
        .scan_index = MPU6050_TEMP,
        .scan_type = {
            .sign = 's',
            .realbits = 16,
            .storagebits = 16,
            .shift = 0,
            .endianness = IIO_BE,
        },
        .address = MPU6050_REG_TEMP_OUT_H,
    },
    MPU6050_CHANNEL(IIO_ANGL_VEL, IIO_MOD_X, MPU6050_GYRO_X, MPU6050_REG_GYRO_XOUT_H),
    MPU6050_CHANNEL(IIO_ANGL_VEL, IIO_MOD_Y, MPU6050_GYRO_Y, MPU6050_REG_GYRO_YOUT_H),
    MPU6050_CHANNEL(IIO_ANGL_VEL, IIO_MOD_Z, MPU6050_GYRO_Z, MPU6050_REG_GYRO_ZOUT_H),
    IIO_CHAN_SOFT_TIMESTAMP(MPU6050_TIMESTAMP),
};

static int mpu6050_init_device(struct mpu6050_data *data)
{
    int ret;
    unsigned int val;
    
    /* Reset device */
    ret = regmap_write(data->regmap, MPU6050_REG_PWR_MGMT_1, BIT(MPU6050_DEVICE_RESET_BIT));
    if (ret)
        return ret;
        
    msleep(100);
    
    /* Check WHO_AM_I register */
    ret = regmap_read(data->regmap, MPU6050_REG_WHO_AM_I, &val);
    if (ret)
        return ret;
        
    if (val != MPU6050_WHO_AM_I_VALUE) {
        dev_err(data->dev, "Invalid device ID: 0x%02x\n", val);
        return -ENODEV;
    }
    
    /* Wake up device, use internal 8MHz oscillator */
    ret = regmap_write(data->regmap, MPU6050_REG_PWR_MGMT_1, 0x00);
    if (ret)
        return ret;
    
    msleep(10);
        
    /* Configure sample rate divider */
    ret = regmap_write(data->regmap, MPU6050_REG_SMPLRT_DIV, data->sample_rate_div);
    if (ret)
        return ret;
        
    /* Configure DLPF */
    ret = regmap_write(data->regmap, MPU6050_REG_CONFIG, data->dlpf_cfg);
    if (ret)
        return ret;
        
    /* Set gyro full scale range */
    ret = regmap_write(data->regmap, MPU6050_REG_GYRO_CONFIG, data->gyro_scale << 3);
    if (ret)
        return ret;
        
    /* Set accelerometer full scale range */
    ret = regmap_write(data->regmap, MPU6050_REG_ACCEL_CONFIG, data->accel_scale << 3);
    if (ret)
        return ret;
    
    /* Enable all axes */
    ret = regmap_write(data->regmap, MPU6050_REG_PWR_MGMT_2, 0x00);
    if (ret)
        return ret;
    
    dev_info(data->dev, "MPU6050 initialized: accel_scale=%d, gyro_scale=%d\n", 
             data->accel_scale, data->gyro_scale);
        
    return 0;
}

static int mpu6050_read_raw(struct iio_dev *indio_dev,
                            struct iio_chan_spec const *chan,
                            int *val, int *val2, long mask)
{
    struct mpu6050_data *data = iio_priv(indio_dev);
    int ret;
    __be16 raw_val;
    s16 value;
    int chan_index;
    
    switch (mask) {
    case IIO_CHAN_INFO_RAW:
        mutex_lock(&data->lock);
        ret = regmap_bulk_read(data->regmap, chan->address, &raw_val, sizeof(raw_val));
        mutex_unlock(&data->lock);
        
        if (ret)
            return ret;
        
        value = be16_to_cpu(raw_val);
        *val = value;
        return IIO_VAL_INT;
    
    case IIO_CHAN_INFO_CALIBBIAS:
        switch (chan->type) {
        case IIO_ACCEL:
            if (chan->channel2 == IIO_MOD_X)
                chan_index = 0;
            else if (chan->channel2 == IIO_MOD_Y)
                chan_index = 1;
            else if (chan->channel2 == IIO_MOD_Z)
                chan_index = 2;
            else
                return -EINVAL;
            *val = data->accel_offset[chan_index];
            break;
        case IIO_ANGL_VEL:
            if (chan->channel2 == IIO_MOD_X)
                chan_index = 0;
            else if (chan->channel2 == IIO_MOD_Y)
                chan_index = 1;
            else if (chan->channel2 == IIO_MOD_Z)
                chan_index = 2;
            else
                return -EINVAL;
            *val = data->gyro_offset[chan_index];
            break;
        default:
            return -EINVAL;
        }
        return IIO_VAL_INT;
        
    case IIO_CHAN_INFO_SCALE:
        switch (chan->type) {
        case IIO_ACCEL:
            *val = mpu6050_accel_scale[data->accel_scale][0];
            *val2 = mpu6050_accel_scale[data->accel_scale][1];
            return IIO_VAL_INT_PLUS_MICRO;
            
        case IIO_ANGL_VEL:
            *val = mpu6050_gyro_scale[data->gyro_scale][0];
            *val2 = mpu6050_gyro_scale[data->gyro_scale][1];
            return IIO_VAL_INT_PLUS_MICRO;
            
        case IIO_TEMP:
            *val = 0;
            *val2 = 2941;
            return IIO_VAL_INT_PLUS_MICRO;
            
        default:
            return -EINVAL;
        }
        
    case IIO_CHAN_INFO_OFFSET:
        if (chan->type == IIO_TEMP) {
            *val = 36;
            *val2 = 530000;
            return IIO_VAL_INT_PLUS_MICRO;
        }
        return -EINVAL;
        
    case IIO_CHAN_INFO_SAMP_FREQ:
        *val = 1000 / (1 + data->sample_rate_div);
        return IIO_VAL_INT;
        
    default:
        return -EINVAL;
    }
}

static int mpu6050_write_raw(struct iio_dev *indio_dev,
                             struct iio_chan_spec const *chan,
                             int val, int val2, long mask)
{
    struct mpu6050_data *data = iio_priv(indio_dev);
    int i, ret = -EINVAL;
    int chan_index;
    
    mutex_lock(&data->lock);
    
    switch (mask) {
    case IIO_CHAN_INFO_SCALE:
        switch (chan->type) {
        case IIO_ACCEL:
            for (i = 0; i < ARRAY_SIZE(mpu6050_accel_scale); i++) {
                if (val == mpu6050_accel_scale[i][0] &&
                    val2 == mpu6050_accel_scale[i][1]) {
                    data->accel_scale = i;
                    ret = regmap_write(data->regmap, MPU6050_REG_ACCEL_CONFIG, i << 3);
                    /* Recalibrate if scale changes */
                    if (ret == 0 && data->calibrated) {
                        data->calibrated = false;
                        dev_info(data->dev, "Scale changed, recalibration needed\n");
                    }
                    break;
                }
            }
            break;
            
        case IIO_ANGL_VEL:
            for (i = 0; i < ARRAY_SIZE(mpu6050_gyro_scale); i++) {
                if (val == mpu6050_gyro_scale[i][0] &&
                    val2 == mpu6050_gyro_scale[i][1]) {
                    data->gyro_scale = i;
                    ret = regmap_write(data->regmap, MPU6050_REG_GYRO_CONFIG, i << 3);
                    if (ret == 0 && data->calibrated) {
                        data->calibrated = false;
                        dev_info(data->dev, "Scale changed, recalibration needed\n");
                    }
                    break;
                }
            }
            break;
            
        default:
            break;
        }
        break;
    
    case IIO_CHAN_INFO_CALIBBIAS:
        /* Manual calibration offset */
        switch (chan->type) {
        case IIO_ACCEL:
            if (chan->channel2 == IIO_MOD_X)
                chan_index = 0;
            else if (chan->channel2 == IIO_MOD_Y)
                chan_index = 1;
            else if (chan->channel2 == IIO_MOD_Z)
                chan_index = 2;
            else
                break;
            data->accel_offset[chan_index] = val;
            ret = mpu6050_write_accel_offset(data, chan_index, -(val / 8));
            break;
        case IIO_ANGL_VEL:
            if (chan->channel2 == IIO_MOD_X)
                chan_index = 0;
            else if (chan->channel2 == IIO_MOD_Y)
                chan_index = 1;
            else if (chan->channel2 == IIO_MOD_Z)
                chan_index = 2;
            else
                break;
            data->gyro_offset[chan_index] = val;
            ret = mpu6050_write_gyro_offset(data, chan_index, -val);
            break;
        default:
            break;
        }
        break;
        
    case IIO_CHAN_INFO_SAMP_FREQ:
        if (val <= 0 || val > 1000) {
            ret = -EINVAL;
            break;
        }
        data->sample_rate_div = (1000 / val) - 1;
        ret = regmap_write(data->regmap, MPU6050_REG_SMPLRT_DIV, data->sample_rate_div);
        break;
        
    default:
        break;
    }
    
    mutex_unlock(&data->lock);
    return ret;
}

static irqreturn_t mpu6050_trigger_handler(int irq, void *p)
{
    struct iio_poll_func *pf = p;
    struct iio_dev *indio_dev = pf->indio_dev;
    struct mpu6050_data *data = iio_priv(indio_dev);
    int ret;
    s64 timestamp;
    
    timestamp = iio_get_time_ns(indio_dev);
    
    mutex_lock(&data->lock);
    ret = regmap_bulk_read(data->regmap, MPU6050_REG_ACCEL_XOUT_H,
                           data->buffer, 14);
    mutex_unlock(&data->lock);
    
    if (ret < 0)
        goto done;
        
    iio_push_to_buffers_with_timestamp(indio_dev, data->buffer, timestamp);
    
done:
    iio_trigger_notify_done(indio_dev->trig);
    return IRQ_HANDLED;
}

static const struct iio_info mpu6050_info = {
    .read_raw = mpu6050_read_raw,
    .write_raw = mpu6050_write_raw,
    .attrs = &mpu6050_attribute_group,
};

static const struct regmap_config mpu6050_regmap_config = {
    .reg_bits = 8,
    .val_bits = 8,
    .max_register = MPU6050_REG_ZA_OFFSET_L,
    .cache_type = REGCACHE_NONE,
};

static int mpu6050_i2c_probe(struct i2c_client *client)
{
    struct iio_dev *indio_dev;
    struct mpu6050_data *data;
    int ret;
    
    indio_dev = devm_iio_device_alloc(&client->dev, sizeof(*data));
    if (!indio_dev)
        return -ENOMEM;
        
    data = iio_priv(indio_dev);
    data->dev = &client->dev;
    mutex_init(&data->lock);
    
    /* Initialize default configuration */
    data->gyro_scale = MPU6050_GYRO_FS_250;
    data->accel_scale = MPU6050_ACCEL_FS_2G;
    data->dlpf_cfg = 3; /* 44Hz bandwidth */
    data->sample_rate_div = 4; /* 200Hz sample rate */
    data->calibrated = false;
    
    /* Initialize offsets to zero */
    memset(data->accel_offset, 0, sizeof(data->accel_offset));
    memset(data->gyro_offset, 0, sizeof(data->gyro_offset));
    memset(data->hw_accel_offset, 0, sizeof(data->hw_accel_offset));
    memset(data->hw_gyro_offset, 0, sizeof(data->hw_gyro_offset));
    
    /* Setup regmap */
    data->regmap = devm_regmap_init_i2c(client, &mpu6050_regmap_config);
    if (IS_ERR(data->regmap)) {
        dev_err(&client->dev, "Failed to initialize regmap\n");
        return PTR_ERR(data->regmap);
    }
    
    /* Initialize device */
    ret = mpu6050_init_device(data);
    if (ret) {
        dev_err(&client->dev, "Device initialization failed\n");
        return ret;
    }
    
    /* Setup IIO device */
    indio_dev->name = "mpu6050";
    indio_dev->modes = INDIO_DIRECT_MODE | INDIO_BUFFER_TRIGGERED;
    indio_dev->info = &mpu6050_info;
    indio_dev->channels = mpu6050_channels;
    indio_dev->num_channels = ARRAY_SIZE(mpu6050_channels);
    
    i2c_set_clientdata(client, indio_dev);
    
    /* Setup triggered buffer */
    ret = devm_iio_triggered_buffer_setup(&client->dev, indio_dev,
                                          NULL,
                                          mpu6050_trigger_handler, NULL);
    if (ret) {
        dev_err(&client->dev, "Failed to setup triggered buffer\n");
        return ret;
    }
    
    /* Register IIO device */
    ret = devm_iio_device_register(&client->dev, indio_dev);
    if (ret) {
        dev_err(&client->dev, "IIO device registration failed\n");
        return ret;
    }
    
    dev_info(&client->dev, "MPU6050 driver probed successfully\n");
    dev_info(&client->dev, "Run calibration: echo 1 > /sys/bus/iio/devices/iio:deviceX/calibrate\n");
    
    return 0;
}

static const struct i2c_device_id mpu6050_i2c_id[] = {
    { "mpu6050", 0 },
    { "mpu6000", 0 },
    { }
};
MODULE_DEVICE_TABLE(i2c, mpu6050_i2c_id);

static const struct of_device_id mpu6050_of_match[] = {
    { .compatible = "invensense,mpu6050" },
    { .compatible = "invensense,mpu6000" },
    { }
};
MODULE_DEVICE_TABLE(of, mpu6050_of_match);

static struct i2c_driver mpu6050_i2c_driver = {
    .driver = {
        .name = "mpu6050",
        .of_match_table = mpu6050_of_match,
    },
    .probe = mpu6050_i2c_probe,
    .id_table = mpu6050_i2c_id,
};

module_i2c_driver(mpu6050_i2c_driver);

MODULE_AUTHOR("Your Name");
MODULE_DESCRIPTION("MPU6050 6-axis IMU IIO driver with calibration");
MODULE_LICENSE("GPL v2");