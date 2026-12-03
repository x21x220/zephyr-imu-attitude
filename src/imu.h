#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

#define IMU_HZ 120U
#define IMU_WATERMARK 16U
#define RAD_PER_DEG 0.01745329252f

struct imu_sample {
	uint32_t seq;
	float accel[3]; /* g */
	float gyro[3];  /* rad/s */
};

struct imu_pair {
	struct imu_sample sample;
	uint8_t slot;
	uint8_t seen;
	bool valid;
};

struct fifo_status {
	uint16_t count;
	bool overrun;
};

int imu_start(uint8_t *address, uint8_t *identity);
int imu_fifo_status(struct fifo_status *status);
int imu_fifo_read(uint8_t word[7]);
int imu_fifo_restart(void);

#endif
