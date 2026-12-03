#ifndef MADGWICK_H
#define MADGWICK_H

struct attitude {
	float w;
	float x;
	float y;
	float z;
};

void attitude_init(struct attitude *q, const float accel[3]);
void madgwick_update(struct attitude *q, const float accel[3], const float gyro[3], float dt);
void attitude_euler(const struct attitude *q, float angles[3]);

#endif
