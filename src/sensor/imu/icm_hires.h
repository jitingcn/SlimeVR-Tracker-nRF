/* FIFO decoding derived from the ICM42686/ICM42688 drivers.
 * 01/14/2022 Copyright Tlera Corporation; created by Kris Winer.
 * Library may be used freely and without limit with attribution.
 */
#ifndef SLIMENRF_ICM_HIRES_H
#define SLIMENRF_ICM_HIRES_H

#include <stdint.h>
#include <string.h>

#include "sensor/sensor.h"

#define ICM_HIRES_PACKET_SIZE 20

/* Family-private, no-I/O decoder. Scales apply to signed 20-bit samples
 * left-aligned in int32_t, not to right-aligned 20-bit counts.
 * Return a bitmask of SENSOR_FIFO_ACCEL / SENSOR_FIFO_GYRO for valid channels,
 * or 0 to skip. Skipped packets leave outputs untouched; an invalid vector in
 * an otherwise usable packet is zeroed and omitted from the mask. The legacy
 * invalid sentinel compares only the upper 16 bits of all three axes.
 */
static inline int icm_hires_decode(
	const uint8_t *packet, float accel_scale, float gyro_scale, float a[3], float g[3]
)
{
	static const uint8_t invalid[6] = {0x80, 0x00, 0x80, 0x00, 0x80, 0x00};

	if ((packet[0] & 0xF0) != 0x70 || (packet[0] & 0x7F) == 0x7F) {
		return 0;
	}

	int channels = 0;
	float a_raw[3] = {0};
	float g_raw[3] = {0};

	if (memcmp(&packet[1], invalid, sizeof(invalid)) != 0) {
		for (int i = 0; i < 3; i++) {
			a_raw[i] = (int32_t)((((uint32_t)packet[1 + (i * 2)]) << 24)
							 | (((uint32_t)packet[2 + (i * 2)]) << 16)
							 | (((uint32_t)packet[17 + i] & 0xF0) << 8)) * accel_scale;
		}
		channels |= SENSOR_FIFO_ACCEL;
	}

	if (memcmp(&packet[7], invalid, sizeof(invalid)) != 0) {
		for (int i = 0; i < 3; i++) {
			g_raw[i] = (int32_t)((((uint32_t)packet[7 + (i * 2)]) << 24)
							 | (((uint32_t)packet[8 + (i * 2)]) << 16)
							 | (((uint32_t)packet[17 + i] & 0x0F) << 12)) * gyro_scale;
		}
		channels |= SENSOR_FIFO_GYRO;
	}

	if (!channels) {
		return 0;
	}

	memcpy(a, a_raw, sizeof(a_raw));
	memcpy(g, g_raw, sizeof(g_raw));
	return channels;
}

/* DS-000347/DS-000639 packet 4 carries the full 16-bit temperature at 13:14.
 * Use the newest valid sample, not a batch average, to preserve thermal response.
 * The caller invalidates its cache before each acquisition. */
static inline int icm426xx_hires_temperature(const uint8_t *data, uint16_t packets, float *temperature)
{
	while (packets > 0) {
		const uint8_t *packet = &data[--packets * ICM_HIRES_PACKET_SIZE];
		if ((packet[0] & 0xF0) != 0x70 || (packet[0] & 0x7F) == 0x7F) {
			continue;
		}
		int16_t raw = (int16_t)(((uint16_t)packet[13] << 8) | packet[14]);
		if (raw == INT16_MIN) {
			continue;
		}
		*temperature = (float)raw / 132.48f + 25.0f;
		return 0;
	}
	return 1;
}

#endif
