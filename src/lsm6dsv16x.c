#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include "imu.h"

enum {
	FIFO_CTRL1 = 0x07,
	FIFO_CTRL3 = 0x09,
	FIFO_CTRL4 = 0x0a,
	INT1_CTRL = 0x0d,
	WHO_AM_I = 0x0f,
	CTRL1 = 0x10,
	CTRL2 = 0x11,
	CTRL3 = 0x12,
	CTRL6 = 0x15,
	CTRL8 = 0x17,
	FIFO_STATUS1 = 0x1b,
	FIFO_DATA_OUT_TAG = 0x78,
};

enum {
	DEVICE_ID = 0x70,
	SW_RESET = BIT(0),
	IF_INC = BIT(2),
	BDU = BIT(6),
	ODR_120_HZ = 6,
	FS_500_DPS = 2,
	FS_4_G = 1,
	BATCH_BOTH_120_HZ = 0x66,
	FIFO_BYPASS = 0,
	FIFO_CONTINUOUS = 6,
	INT1_FIFO_WATERMARK = BIT(3),
};

static const struct device *const bus = DEVICE_DT_GET(DT_NODELABEL(i2c1));
static uint8_t active_address;

static int write_reg(uint8_t reg, uint8_t value)
{
	return i2c_reg_write_byte(bus, active_address, reg, value);
}

static int reset(void)
{
	int rc = write_reg(CTRL3, SW_RESET | IF_INC | BDU);

	if (rc < 0) {
		return rc;
	}
	for (int i = 0; i < 25; i++) {
		uint8_t value;

		k_msleep(2);
		rc = i2c_reg_read_byte(bus, active_address, CTRL3, &value);
		if (rc == 0 && (value & SW_RESET) == 0) {
			return 0;
		}
	}
	return -ETIMEDOUT;
}

int imu_start(uint8_t *address, uint8_t *identity)
{
	static const struct {
		uint8_t reg;
		uint8_t value;
	} setup[] = {
		{CTRL3, BDU | IF_INC},
		{CTRL6, FS_500_DPS},
		{CTRL8, FS_4_G},
		{FIFO_CTRL1, IMU_WATERMARK},
		{FIFO_CTRL3, BATCH_BOTH_120_HZ},
		{INT1_CTRL, INT1_FIFO_WATERMARK},
		{CTRL1, ODR_120_HZ},
		{CTRL2, ODR_120_HZ},
	};
	int rc;

	*address = 0;
	*identity = 0;
	if (!device_is_ready(bus)) {
		return -ENODEV;
	}
	for (uint8_t candidate = 0x6a; candidate <= 0x6b; candidate++) {
		uint8_t value;

		rc = i2c_reg_read_byte(bus, candidate, WHO_AM_I, &value);
		if (rc == 0) {
			*address = candidate;
			*identity = value;
			if (value == DEVICE_ID) {
				break;
			}
		}
	}
	if (*identity != DEVICE_ID) {
		return -ENODEV;
	}
	active_address = *address;
	rc = reset();
	if (rc < 0) {
		return rc;
	}
	for (size_t i = 0; i < ARRAY_SIZE(setup); i++) {
		rc = write_reg(setup[i].reg, setup[i].value);
		if (rc < 0) {
			return rc;
		}
	}
	/* Let both sensing chains settle before opening the FIFO. */
	k_msleep(50);
	return write_reg(FIFO_CTRL4, FIFO_CONTINUOUS);
}

int imu_fifo_status(struct fifo_status *status)
{
	uint8_t bytes[2];
	int rc = i2c_burst_read(bus, active_address, FIFO_STATUS1, bytes, sizeof(bytes));

	if (rc == 0) {
		status->count = bytes[0] | ((bytes[1] & BIT(0)) << 8);
		status->overrun = (bytes[1] & (BIT(6) | BIT(3))) != 0;
	}
	return rc;
}

int imu_fifo_read(uint8_t word[7])
{
	return i2c_burst_read(bus, active_address, FIFO_DATA_OUT_TAG, word, 7);
}

int imu_fifo_restart(void)
{
	int rc = write_reg(FIFO_CTRL4, FIFO_BYPASS);

	return rc < 0 ? rc : write_reg(FIFO_CTRL4, FIFO_CONTINUOUS);
}
