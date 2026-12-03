#include <math.h>

#include "madgwick.h"

void attitude_init(struct attitude *q, const float accel[3])
{
	float roll = atan2f(accel[1], accel[2]) * 0.5f;
	float pitch = atan2f(-accel[0], hypotf(accel[1], accel[2])) * 0.5f;

	*q = (struct attitude){
		.w = cosf(roll) * cosf(pitch),
		.x = sinf(roll) * cosf(pitch),
		.y = cosf(roll) * sinf(pitch),
		.z = -sinf(roll) * sinf(pitch),
	};
}

void madgwick_update(struct attitude *q, const float accel[3], const float gyro[3], float dt)
{
	const float beta = 0.06f;
	const float w = q->w, x = q->x, y = q->y, z = q->z;
	const float gx = gyro[0], gy = gyro[1], gz = gyro[2];
	float dw = 0.5f * (-x * gx - y * gy - z * gz);
	float dx = 0.5f * (w * gx + y * gz - z * gy);
	float dy = 0.5f * (w * gy - x * gz + z * gx);
	float dz = 0.5f * (w * gz + x * gy - y * gx);
	float magnitude = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] +
				accel[2] * accel[2]);

	/* Correct against gravity only when acceleration is near 1 g. */
	if (magnitude > 0.8f && magnitude < 1.2f) {
		float fx = 2.0f * (x * z - w * y) - accel[0] / magnitude;
		float fy = 2.0f * (w * x + y * z) - accel[1] / magnitude;
		float fz = 1.0f - 2.0f * (x * x + y * y) - accel[2] / magnitude;
		float sw = -2.0f * y * fx + 2.0f * x * fy;
		float sx = 2.0f * z * fx + 2.0f * w * fy - 4.0f * x * fz;
		float sy = -2.0f * w * fx + 2.0f * z * fy - 4.0f * y * fz;
		float sz = 2.0f * x * fx + 2.0f * y * fy;
		float norm = sqrtf(sw * sw + sx * sx + sy * sy + sz * sz);

		if (norm > 1.0e-6f) {
			float correction = beta / norm;

			dw -= sw * correction;
			dx -= sx * correction;
			dy -= sy * correction;
			dz -= sz * correction;
		}
	}

	*q = (struct attitude){w + dw * dt, x + dx * dt, y + dy * dt, z + dz * dt};
	float norm = sqrtf(q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z);

	q->w /= norm;
	q->x /= norm;
	q->y /= norm;
	q->z /= norm;
}

void attitude_euler(const struct attitude *q, float angles[3])
{
	float w = q->w, x = q->x, y = q->y, z = q->z;
	float pitch_sine = 2.0f * (w * y - z * x);

	angles[0] = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
	angles[1] = asinf(fminf(1.0f, fmaxf(-1.0f, pitch_sine)));
	angles[2] = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
}
