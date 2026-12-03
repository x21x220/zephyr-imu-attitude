#include <math.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/shell/shell_uart.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/sys/util.h>

#include "imu.h"
#include "madgwick.h"

#define FRAME_CAPACITY 128
#define OUTPUT_DIVISOR (IMU_HZ / 10)

enum message_type { POSE, EVENT, STATS };

struct counters {
	uint32_t samples, irq, irq_timeouts, overrun, tag_gap, i2c_error, ring_drop, msg_drop;
};

struct message {
	enum message_type type;
	union {
		struct {
			uint32_t seq;
			int millideg[3];
		} pose;
		struct {
			const char *name;
			int detail;
		} event;
		struct {
			struct counters totals;
			uint32_t rate;
		} stats;
	};
};

RING_BUF_DECLARE(sample_ring, FRAME_CAPACITY * sizeof(struct imu_sample));
K_SEM_DEFINE(samples_ready, 0, 1);
K_MSGQ_DEFINE(messages, sizeof(struct message), 24, 4);

static atomic_t sample_count, irq_count, irq_timeout_count, overrun_count, tag_gap_count;
static atomic_t i2c_errors, ring_drops, msg_drops, active, calibrated, sample_rate, device_info;
static const char *const source_name = IS_ENABLED(CONFIG_APP_MOCK_IMU) ? "mock" : "hardware";
static uint32_t next_sample;

static struct counters counters_get(void)
{
	return (struct counters){
		.samples = atomic_get(&sample_count),
		.irq = atomic_get(&irq_count),
		.irq_timeouts = atomic_get(&irq_timeout_count),
		.overrun = atomic_get(&overrun_count),
		.tag_gap = atomic_get(&tag_gap_count),
		.i2c_error = atomic_get(&i2c_errors),
		.ring_drop = atomic_get(&ring_drops),
		.msg_drop = atomic_get(&msg_drops),
	};
}

static void send_message(const struct message *msg)
{
	if (k_msgq_put(&messages, msg, K_NO_WAIT) != 0) {
		atomic_inc(&msg_drops);
	}
}

static void event(const char *name, int detail)
{
	const struct message msg = {.type = EVENT, .event = {name, detail}};

	send_message(&msg);
}

static void publish_sample(struct imu_sample *sample)
{
	static bool dropping_samples;

	sample->seq = next_sample++;
	atomic_inc(&sample_count);
	if (ring_buf_space_get(&sample_ring) < sizeof(*sample)) {
		atomic_inc(&ring_drops);
		if (!dropping_samples) {
			dropping_samples = true;
			event("RING_FULL", 0);
		}
		return;
	}
	dropping_samples = false;
	ring_buf_put(&sample_ring, (const uint8_t *)sample, sizeof(*sample));
	k_sem_give(&samples_ready);
}

#ifdef CONFIG_APP_MOCK_IMU
static void run_sensor(void)
{
	const uint32_t batch = IMU_WATERMARK / 2;
	const int64_t started = k_uptime_get();
	uint32_t index = 0;

	atomic_set(&active, 1);
	event("MOCK_READY", IMU_HZ);
	for (;;) {
		int64_t next_ms = started + (index + batch) * 1000LL / IMU_HZ;
		int64_t remaining = next_ms - k_uptime_get();

		if (remaining > 0) {
			k_msleep((int32_t)remaining);
		}
		for (uint32_t i = 0; i < batch; i++, index++) {
			uint32_t phase = index % (10 * IMU_HZ);
			float rising = ((float)phase - 2 * IMU_HZ) * 45.0f / IMU_HZ;
			float falling = (8 * IMU_HZ - (float)phase) * 45.0f / IMU_HZ;
			float roll = CLAMP(MIN(rising, falling), 0.0f, 90.0f);
			float rate = 0.0f;

			/* The rate describes the interval that ends at this sample. */
			if (phase > 2 * IMU_HZ && phase <= 4 * IMU_HZ) {
				rate = 45.0f;
			} else if (phase > 6 * IMU_HZ && phase <= 8 * IMU_HZ) {
				rate = -45.0f;
			}
			struct imu_sample sample = {
				.accel = {0.0f, sinf(roll * RAD_PER_DEG), cosf(roll * RAD_PER_DEG)},
				.gyro = {rate * RAD_PER_DEG, 0.0f, 0.0f},
			};

			publish_sample(&sample);
		}
	}
}
#else
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/byteorder.h>

K_SEM_DEFINE(watermark_ready, 0, 1);
static const struct gpio_dt_spec int1 =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), imu_int_gpios);
static struct gpio_callback irq_callback;

static void on_watermark(const struct device *port, struct gpio_callback *callback, uint32_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(callback);
	ARG_UNUSED(pins);
	atomic_inc(&irq_count);
	k_sem_give(&watermark_ready);
}

static int setup_interrupt(void)
{
	int rc;

	if (!gpio_is_ready_dt(&int1)) {
		return -ENODEV;
	}
	rc = gpio_pin_configure_dt(&int1, GPIO_INPUT);
	if (rc < 0) {
		return rc;
	}
	gpio_init_callback(&irq_callback, on_watermark, BIT(int1.pin));
	rc = gpio_add_callback(int1.port, &irq_callback);
	if (rc < 0) {
		return rc;
	}
	return gpio_pin_interrupt_configure_dt(&int1, GPIO_INT_EDGE_TO_ACTIVE);
}

static void process_word(struct imu_pair *pair, const uint8_t word[7])
{
	uint8_t type = word[0] >> 3;
	uint8_t slot = (word[0] >> 1) & 3U;
	uint8_t channel;
	float *axes;
	float scale;

	if (type == 1) {
		channel = BIT(0);
		axes = pair->sample.gyro;
		scale = 0.0175f * RAD_PER_DEG;
	} else if (type == 2) {
		channel = BIT(1);
		axes = pair->sample.accel;
		scale = 0.000122f;
	} else {
		return;
	}
	if (!pair->valid || slot != pair->slot || (pair->seen & channel) != 0) {
		if (pair->valid) {
			unsigned int steps = (slot - pair->slot) & 3U;
			unsigned int missed = (steps == 0 ? 4 : steps) - 1;

			missed += pair->seen != (BIT(0) | BIT(1));
			if (missed > 0) {
				next_sample += missed;
				atomic_add(&tag_gap_count, missed);
			}
		}
		pair->valid = true;
		pair->slot = slot;
		pair->seen = 0;
	}
	for (size_t i = 0; i < 3; i++) {
		axes[i] = (int16_t)sys_get_le16(&word[1 + 2 * i]) * scale;
	}
	pair->seen |= channel;
	if (pair->seen == (BIT(0) | BIT(1))) {
		publish_sample(&pair->sample);
	}
}

static int drain_fifo(struct imu_pair *pair)
{
	for (;;) {
		struct fifo_status status;
		int rc = imu_fifo_status(&status);

		if (rc < 0) {
			return rc;
		}
		if (status.overrun) {
			atomic_inc(&overrun_count);
			event("FIFO_OVERRUN", status.count);
			pair->valid = false;
			next_sample++;
			return imu_fifo_restart();
		}
		if (status.count == 0) {
			return 0;
		}
		for (uint16_t i = 0; i < MIN(status.count, 32); i++) {
			uint8_t word[7];

			rc = imu_fifo_read(word);
			if (rc < 0) {
				return rc;
			}
			process_word(pair, word);
		}
	}
}

static void run_sensor(void)
{
	int rc = setup_interrupt();

	if (rc < 0) {
		event("GPIO_SETUP_ERROR", rc);
		return;
	}
	for (;;) {
		struct imu_pair pair = {0};
		uint8_t addr, id;

		k_sem_reset(&watermark_ready);
		rc = imu_start(&addr, &id);
		atomic_set(&device_info, (addr << 8) | id);
		if (rc == 0) {
			bool timed_out = false;

			atomic_set(&active, 1);
			event("IMU_READY", addr);
			for (;;) {
				if (k_sem_take(&watermark_ready, K_MSEC(150)) == 0) {
					timed_out = false;
				} else {
					atomic_inc(&irq_timeout_count);
					if (!timed_out) {
						event("INT1_TIMEOUT", 150);
					}
					timed_out = true;
				}
				rc = drain_fifo(&pair);
				if (rc < 0) {
					break;
				}
			}
			atomic_clear(&active);
			next_sample++;
		}
		atomic_inc(&i2c_errors);
		event("I2C_ERROR", rc);
		k_sleep(K_SECONDS(2));
	}
}
#endif

static void sensor_task(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	run_sensor();
}

static bool is_still(const struct imu_sample *sample)
{
	const float *g = sample->gyro;
	const float *a = sample->accel;
	float speed_squared = g[0] * g[0] + g[1] * g[1] + g[2] * g[2];
	float acceleration_squared = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];

	return speed_squared < 0.08f * 0.08f &&
	       acceleration_squared > 0.9f * 0.9f && acceleration_squared < 1.1f * 1.1f;
}

static void fusion_task(void *a, void *b, void *c)
{
	struct imu_sample sample;
	struct attitude q;
	float bias[3] = {0};
	unsigned int still_samples = 0;
	uint32_t last_seq = 0;
	uint32_t last_output = 0;
	bool ready = false;

	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	for (;;) {
		k_sem_take(&samples_ready, K_FOREVER);
		while (ring_buf_size_get(&sample_ring) >= sizeof(sample)) {
			ring_buf_get(&sample_ring, (uint8_t *)&sample, sizeof(sample));
			if (!ready) {
				if (!is_still(&sample) ||
				    (still_samples > 0 && sample.seq != last_seq + 1)) {
					still_samples = 0;
					bias[0] = bias[1] = bias[2] = 0.0f;
					continue;
				}
				last_seq = sample.seq;
				for (size_t i = 0; i < 3; i++) {
					bias[i] += sample.gyro[i];
				}
				if (++still_samples < IMU_HZ) {
					continue;
				}
				for (size_t i = 0; i < 3; i++) {
					bias[i] /= still_samples;
				}
				attitude_init(&q, sample.accel);
				ready = true;
				atomic_set(&calibrated, 1);
				event("CALIBRATED", still_samples);
			} else if (sample.seq == last_seq + 1) {
				float gyro[3];

				for (size_t i = 0; i < 3; i++) {
					gyro[i] = sample.gyro[i] - bias[i];
				}
				madgwick_update(&q, sample.accel, gyro, 1.0f / IMU_HZ);
			} else {
				event("SAMPLE_GAP", (int)(sample.seq - last_seq - 1));
			}
			last_seq = sample.seq;
			if (sample.seq - last_output >= OUTPUT_DIVISOR) {
				struct message msg = {.type = POSE, .pose.seq = sample.seq};
				float angles[3];

				attitude_euler(&q, angles);
				for (size_t i = 0; i < 3; i++) {
					msg.pose.millideg[i] = lroundf(angles[i] * 1000 / RAD_PER_DEG);
				}
				send_message(&msg);
				last_output = sample.seq;
			}
#ifdef CONFIG_APP_TEST_FUSION_STALL
			/* Stall after the simulated board returns to rest in each cycle. */
			if (sample.seq == 8 * IMU_HZ + IMU_HZ / 4 ||
			    sample.seq == 18 * IMU_HZ + IMU_HZ / 4) {
				event("TEST_FUSION_PAUSE", 1500);
				k_msleep(1500);
			}
#endif
		}
	}
}

static void stats_timer(struct k_timer *timer)
{
	static uint32_t last_count;
	struct message msg = {.type = STATS, .stats.totals = counters_get()};

	ARG_UNUSED(timer);
	msg.stats.rate = msg.stats.totals.samples - last_count;
	last_count = msg.stats.totals.samples;
	atomic_set(&sample_rate, msg.stats.rate);
	send_message(&msg);
}

K_TIMER_DEFINE(report_timer, stats_timer, NULL);

static void print_stats(const struct shell *sh, unsigned int rate, struct counters s)
{
	shell_print(sh, "STATS,%u,%u,%u,%u,%u,%u,%u,%u,%u", rate, s.samples, s.irq,
		    s.irq_timeouts, s.overrun, s.tag_gap, s.i2c_error, s.ring_drop, s.msg_drop);
}

static void output_task(void *a, void *b, void *c)
{
	const struct shell *sh = shell_backend_uart_get_ptr();
	struct message msg;

	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	while (!shell_ready(sh)) {
		k_msleep(20);
	}
	k_timer_start(&report_timer, K_SECONDS(1), K_SECONDS(1));
	for (;;) {
		k_msgq_get(&messages, &msg, K_FOREVER);
		switch (msg.type) {
		case POSE:
			shell_print(sh, "DATA,%u,%d,%d,%d", msg.pose.seq,
				    msg.pose.millideg[0], msg.pose.millideg[1], msg.pose.millideg[2]);
			break;
		case EVENT:
			shell_print(sh, "EVENT,%s,%d", msg.event.name, msg.event.detail);
			break;
		case STATS:
			print_stats(sh, msg.stats.rate, msg.stats.totals);
			break;
		}
	}
}

static int command_status(const struct shell *sh, size_t argc, char **argv)
{
	unsigned int id = atomic_get(&device_info);

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_print(sh, "STATUS,mode=%s,state=%s,i2c_addr=0x%02x,whoami=0x%02x,odr=%u,watermark=%u",
		    source_name, !atomic_get(&active) ? "offline" :
		    (atomic_get(&calibrated) ? "running" : "keep_still"),
		    id >> 8, id & 0xff, IMU_HZ, IMU_WATERMARK);
	print_stats(sh, atomic_get(&sample_rate), counters_get());
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(imu_commands,
	SHELL_CMD_ARG(status, NULL, "Show IMU state and counters", command_status, 1, 0),
	SHELL_SUBCMD_SET_END
);
SHELL_CMD_REGISTER(imu, &imu_commands, "IMU diagnostics", NULL);

K_THREAD_DEFINE(sensor, 2048, sensor_task, NULL, NULL, NULL, 3, K_FP_REGS, 0);
K_THREAD_DEFINE(fusion, 2048, fusion_task, NULL, NULL, NULL, 4, K_FP_REGS, 0);
K_THREAD_DEFINE(output, 2048, output_task, NULL, NULL, NULL, 5, 0, 0);
