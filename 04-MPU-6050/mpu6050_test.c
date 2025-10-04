/*
 * MPU6050 Test Application with Calibration
 * Compile: gcc -o mpu6050_test mpu6050_test.c -lm
 */

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <time.h>

#define SYSFS_PATH "/sys/bus/iio/devices/iio:device0"
#define CALIBRATION_SAMPLES 100

typedef struct {
    double accel_scale;
    double gyro_scale;
    double temp_scale;
    double temp_offset;
    int accel_offset[3];
    int gyro_offset[3];
    int calibrated;
} calibration_data_t;

/* Read a single integer value from sysfs */
int read_sysfs_int(const char* filename) {
    char path[256];
    FILE *fp;
    int value = 0;
    
    snprintf(path, sizeof(path), "%s/%s", SYSFS_PATH, filename);
    fp = fopen(path, "r");
    if (fp) {
        fscanf(fp, "%d", &value);
        fclose(fp);
    }
    return value;
}

/* Read a single double value from sysfs */
double read_sysfs_double(const char* filename) {
    char path[256];
    FILE *fp;
    double value = 0.0;
    
    snprintf(path, sizeof(path), "%s/%s", SYSFS_PATH, filename);
    fp = fopen(path, "r");
    if (fp) {
        fscanf(fp, "%lf", &value);
        fclose(fp);
    }
    return value;
}

/* Perform calibration */
void calibrate_sensor(calibration_data_t *cal) {
    printf("\n=== CALIBRATION PHASE ===\n");
    printf("Keep the sensor COMPLETELY STILL and LEVEL!\n");
    printf("Starting calibration in 3 seconds...\n\n");
    sleep(3);
    
    /* Read scale values */
    double raw_accel_scale = read_sysfs_double("in_accel_scale");
    double raw_gyro_scale = read_sysfs_double("in_anglvel_scale");
    double raw_temp_scale = read_sysfs_double("in_temp_scale");
    cal->temp_offset = read_sysfs_double("in_temp_offset");
    
    /* Convert to SI units (IIO reports in milli-units) */
    cal->accel_scale = raw_accel_scale / 1000.0;
    cal->gyro_scale = raw_gyro_scale / 1000.0;
    cal->temp_scale = raw_temp_scale / 1000.0;
    
    printf("Scale factors:\n");
    printf("  Accel: %.9f m/s²/LSB\n", cal->accel_scale);
    printf("  Gyro:  %.9f rad/s/LSB (%.6f deg/s/LSB)\n", 
           cal->gyro_scale, cal->gyro_scale * 180.0 / M_PI);
    
    /* Collect calibration samples */
    printf("\nCollecting %d samples...\n", CALIBRATION_SAMPLES);
    
    long accel_sum[3] = {0, 0, 0};
    long gyro_sum[3] = {0, 0, 0};
    
    /* Progress bar */
    printf("[");
    for (int i = 0; i < 50; i++) printf(" ");
    printf("]\r[");
    fflush(stdout);
    
    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
        /* Read accelerometer */
        accel_sum[0] += read_sysfs_int("in_accel_x_raw");
        accel_sum[1] += read_sysfs_int("in_accel_y_raw");
        accel_sum[2] += read_sysfs_int("in_accel_z_raw");
        
        /* Read gyroscope */
        gyro_sum[0] += read_sysfs_int("in_anglvel_x_raw");
        gyro_sum[1] += read_sysfs_int("in_anglvel_y_raw");
        gyro_sum[2] += read_sysfs_int("in_anglvel_z_raw");
        
        /* Update progress bar */
        if (i % 2 == 0) {
            printf("=");
            fflush(stdout);
        }
        
        usleep(10000); /* 10ms between samples */
    }
    printf("]\n");
    
    /* Calculate average offsets */
    for (int i = 0; i < 3; i++) {
        cal->accel_offset[i] = accel_sum[i] / CALIBRATION_SAMPLES;
        cal->gyro_offset[i] = gyro_sum[i] / CALIBRATION_SAMPLES;
    }
    
    /* For Z-axis, we expect 1g (9.81 m/s²) when level */
    int expected_z = (int)(9.81 / cal->accel_scale);
    
    printf("\n=== Calibration Results ===\n");
    printf("Gyroscope biases (raw):\n");
    printf("  X: %d (%.2f deg/s)\n", cal->gyro_offset[0], 
           cal->gyro_offset[0] * cal->gyro_scale * 180.0 / M_PI);
    printf("  Y: %d (%.2f deg/s)\n", cal->gyro_offset[1], 
           cal->gyro_offset[1] * cal->gyro_scale * 180.0 / M_PI);
    printf("  Z: %d (%.2f deg/s)\n", cal->gyro_offset[2], 
           cal->gyro_offset[2] * cal->gyro_scale * 180.0 / M_PI);
    
    printf("\nAccelerometer offsets (raw):\n");
    printf("  X: %d (%.3f m/s²)\n", cal->accel_offset[0], 
           cal->accel_offset[0] * cal->accel_scale);
    printf("  Y: %d (%.3f m/s²)\n", cal->accel_offset[1], 
           cal->accel_offset[1] * cal->accel_scale);
    printf("  Z: %d actual vs %d expected for 1g\n", cal->accel_offset[2], expected_z);
    printf("     Offset to apply: %d\n", cal->accel_offset[2] - expected_z);
    
    /* Adjust Z-axis offset for gravity */
    cal->accel_offset[2] = cal->accel_offset[2] - expected_z;
    
    cal->calibrated = 1;
    printf("\nCalibration complete!\n");
}

/* Display real-time calibrated data */
void display_calibrated_data(calibration_data_t *cal, int num_samples) {
    printf("\n=== CALIBRATED MEASUREMENTS ===\n");
    printf("Sample |   Accel X  |   Accel Y  |   Accel Z  | Total g |  Gyro X  |  Gyro Y  |  Gyro Z  |  Temp  | Roll  | Pitch\n");
    printf("-------|------------|------------|------------|---------|----------|----------|----------|--------|-------|------\n");
    printf("       |    (m/s²)  |    (m/s²)  |    (m/s²)  |   (g)   |  (deg/s) |  (deg/s) |  (deg/s) |  (°C)  | (deg) | (deg)\n");
    printf("-------|------------|------------|------------|---------|----------|----------|----------|--------|-------|------\n");
    
    double avg_accel[3] = {0, 0, 0};
    double avg_gyro[3] = {0, 0, 0};
    double max_gyro[3] = {0, 0, 0};
    double min_gyro[3] = {1000, 1000, 1000};
    
    for (int sample = 0; sample < num_samples; sample++) {
        /* Read raw values */
        int accel_raw[3], gyro_raw[3], temp_raw;
        accel_raw[0] = read_sysfs_int("in_accel_x_raw");
        accel_raw[1] = read_sysfs_int("in_accel_y_raw");
        accel_raw[2] = read_sysfs_int("in_accel_z_raw");
        gyro_raw[0] = read_sysfs_int("in_anglvel_x_raw");
        gyro_raw[1] = read_sysfs_int("in_anglvel_y_raw");
        gyro_raw[2] = read_sysfs_int("in_anglvel_z_raw");
        temp_raw = read_sysfs_int("in_temp_raw");
        
        /* Apply calibration */
        double accel[3], gyro[3], temp;
        for (int i = 0; i < 3; i++) {
            if (cal->calibrated) {
                accel[i] = (accel_raw[i] - cal->accel_offset[i]) * cal->accel_scale;
                gyro[i] = (gyro_raw[i] - cal->gyro_offset[i]) * cal->gyro_scale * 180.0 / M_PI;
            } else {
                accel[i] = accel_raw[i] * cal->accel_scale;
                gyro[i] = gyro_raw[i] * cal->gyro_scale * 180.0 / M_PI;
            }
            
            /* Statistics */
            avg_accel[i] += accel[i];
            avg_gyro[i] += gyro[i];
            if (gyro[i] > max_gyro[i]) max_gyro[i] = gyro[i];
            if (gyro[i] < min_gyro[i]) min_gyro[i] = gyro[i];
        }
        
        /* Correct Z-axis for gravity */
        if (cal->calibrated) {
            accel[2] = (accel_raw[2] - cal->accel_offset[2]) * cal->accel_scale;
        }
        
        /* Temperature */
        temp = temp_raw * cal->temp_scale + cal->temp_offset;
        
        /* Calculate total acceleration and angles */
        double total_g = sqrt(accel[0]*accel[0] + accel[1]*accel[1] + accel[2]*accel[2]) / 9.81;
        double roll = atan2(accel[1], accel[2]) * 180.0 / M_PI;
        double pitch = atan2(-accel[0], sqrt(accel[1]*accel[1] + accel[2]*accel[2])) * 180.0 / M_PI;
        
        /* Display */
        printf("%6d | %10.3f | %10.3f | %10.3f | %7.3f | %8.2f | %8.2f | %8.2f | %6.1f | %5.1f | %5.1f\n",
               sample, accel[0], accel[1], accel[2], total_g,
               gyro[0], gyro[1], gyro[2], temp, roll, pitch);
        
        usleep(50000); /* 50ms between samples for 20Hz */
    }
    
    /* Display statistics */
    printf("\n=== STATISTICS ===\n");
    printf("Average Acceleration (m/s²): X=%.3f, Y=%.3f, Z=%.3f\n",
           avg_accel[0]/num_samples, avg_accel[1]/num_samples, avg_accel[2]/num_samples);
    printf("Average Gyro (deg/s): X=%.3f, Y=%.3f, Z=%.3f\n",
           avg_gyro[0]/num_samples, avg_gyro[1]/num_samples, avg_gyro[2]/num_samples);
    printf("Gyro drift range (deg/s):\n");
    printf("  X: [%.3f to %.3f]\n", min_gyro[0], max_gyro[0]);
    printf("  Y: [%.3f to %.3f]\n", min_gyro[1], max_gyro[1]);
    printf("  Z: [%.3f to %.3f]\n", min_gyro[2], max_gyro[2]);
}

/* Save calibration to file */
void save_calibration(calibration_data_t *cal) {
    FILE *fp = fopen("/tmp/mpu6050_calibration.dat", "w");
    if (fp) {
        fprintf(fp, "%f %f %f %f\n", cal->accel_scale, cal->gyro_scale, 
                cal->temp_scale, cal->temp_offset);
        fprintf(fp, "%d %d %d\n", cal->accel_offset[0], cal->accel_offset[1], 
                cal->accel_offset[2]);
        fprintf(fp, "%d %d %d\n", cal->gyro_offset[0], cal->gyro_offset[1], 
                cal->gyro_offset[2]);
        fprintf(fp, "%d\n", cal->calibrated);
        fclose(fp);
        printf("Calibration saved to /tmp/mpu6050_calibration.dat\n");
    }
}

/* Load calibration from file */
int load_calibration(calibration_data_t *cal) {
    FILE *fp = fopen("/tmp/mpu6050_calibration.dat", "r");
    if (fp) {
        fscanf(fp, "%lf %lf %lf %lf", &cal->accel_scale, &cal->gyro_scale, 
               &cal->temp_scale, &cal->temp_offset);
        fscanf(fp, "%d %d %d", &cal->accel_offset[0], &cal->accel_offset[1], 
               &cal->accel_offset[2]);
        fscanf(fp, "%d %d %d", &cal->gyro_offset[0], &cal->gyro_offset[1], 
               &cal->gyro_offset[2]);
        fscanf(fp, "%d", &cal->calibrated);
        fclose(fp);
        printf("Calibration loaded from /tmp/mpu6050_calibration.dat\n");
        return 1;
    }
    return 0;
}

/* Main function */
int main(int argc, char *argv[]) {
    calibration_data_t cal = {0};
    int option;
    
    printf("MPU6050 Test Application with Calibration\n");
    printf("=========================================\n\n");
    
    /* Check for existing device */
    FILE *fp = fopen(SYSFS_PATH "/name", "r");
    if (!fp) {
        printf("Error: MPU6050 device not found at %s\n", SYSFS_PATH);
        return 1;
    }
    fclose(fp);
    
    /* Menu */
    printf("Options:\n");
    printf("  1. Run calibration (sensor must be still and level)\n");
    printf("  2. Load saved calibration\n");
    printf("  3. Run without calibration\n");
    printf("  4. Exit\n");
    printf("\nSelect option: ");
    scanf("%d", &option);
    
    switch (option) {
    case 1:
        /* Run calibration */
        calibrate_sensor(&cal);
        save_calibration(&cal);
        break;
        
    case 2:
        /* Load calibration */
        if (!load_calibration(&cal)) {
            printf("No saved calibration found. Running new calibration...\n");
            calibrate_sensor(&cal);
            save_calibration(&cal);
        } else {
            printf("\nLoaded calibration:\n");
            printf("  Gyro offsets: X=%d, Y=%d, Z=%d\n", 
                   cal.gyro_offset[0], cal.gyro_offset[1], cal.gyro_offset[2]);
            printf("  Accel offsets: X=%d, Y=%d, Z=%d\n",
                   cal.accel_offset[0], cal.accel_offset[1], cal.accel_offset[2]);
        }
        break;
        
    case 3:
        /* No calibration */
        printf("Running without calibration...\n");
        cal.accel_scale = read_sysfs_double("in_accel_scale") / 1000.0;
        cal.gyro_scale = read_sysfs_double("in_anglvel_scale") / 1000.0;
        cal.temp_scale = read_sysfs_double("in_temp_scale") / 1000.0;
        cal.temp_offset = read_sysfs_double("in_temp_offset");
        cal.calibrated = 0;
        break;
        
    case 4:
        printf("Exiting...\n");
        return 0;
        
    default:
        printf("Invalid option\n");
        return 1;
    }
    
    /* Display calibrated measurements */
    printf("\nHow many samples to display? (0 for continuous): ");
    int num_samples;
    scanf("%d", &num_samples);
    
    if (num_samples == 0) {
        printf("Continuous mode - Press Ctrl+C to stop\n");
        num_samples = 10000;  /* Large number for "continuous" */
    }
    
    display_calibrated_data(&cal, num_samples);
    
    /* Test motion detection */
    printf("\n=== MOTION DETECTION TEST ===\n");
    printf("Move the sensor and watch the values change...\n");
    printf("Press Enter to continue...\n");
    getchar();
    getchar();
    
    printf("\nSample | Motion Detected | Gyro Magnitude (deg/s)\n");
    printf("-------|-----------------|----------------------\n");
    
    for (int i = 0; i < 50; i++) {
        int gyro_raw[3];
        gyro_raw[0] = read_sysfs_int("in_anglvel_x_raw");
        gyro_raw[1] = read_sysfs_int("in_anglvel_y_raw");
        gyro_raw[2] = read_sysfs_int("in_anglvel_z_raw");
        
        double gyro[3];
        double magnitude = 0;
        for (int j = 0; j < 3; j++) {
            if (cal.calibrated) {
                gyro[j] = (gyro_raw[j] - cal.gyro_offset[j]) * cal.gyro_scale * 180.0 / M_PI;
            } else {
                gyro[j] = gyro_raw[j] * cal.gyro_scale * 180.0 / M_PI;
            }
            magnitude += gyro[j] * gyro[j];
        }
        magnitude = sqrt(magnitude);
        
        const char *motion = (magnitude > 5.0) ? "YES" : "NO";
        printf("%6d | %15s | %20.2f\n", i, motion, magnitude);
        
        usleep(100000);
    }
    
    printf("\nTest complete!\n");
    return 0;
}