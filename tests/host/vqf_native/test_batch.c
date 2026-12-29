#include "sensor/motion_state.h"
#include "util.h"

#define SENSOR_FIFO_ACCEL (1 << 0)
#define SENSOR_FIFO_GYRO (1 << 1)

enum { GYRO_HZ = 400, TURN_START = 4 * GYRO_HZ, TURN_END = 5 * GYRO_HZ,
       SAMPLES = 36 * GYRO_HZ + 2 };
static const float gyro_actual_time = 1.0f / GYRO_HZ;
static const float accel_actual_time = 2.0f / GYRO_HZ;

struct sample {
    float g[3], a[3];
    int channels;
};

struct observation {
    float q[4], bias[3];
    bool rest, fresh;
};

typedef struct {
    uint16_t packets;
    int g_count, a_count, processed_packets;
    float a_sum[3];
} sensor_loop_frame_t;

static uint8_t *sensor_fifo_raw_buffer;
static int valid_packets;
static struct sensor_rest_detector rest_detector;
static struct { bool frame_invalid; } sensor_motion_state;
static const bool sensor_fusion_init = true;

static int decode(uint16_t i, uint8_t *data, float *a, float *g)
{
    if (i == valid_packets) return 0; /* Trailing FIFO metadata has no sample time. */
    const struct sample *s = &((const struct sample *)data)[i];
    memcpy(g, s->g, sizeof(s->g));
    memcpy(a, s->a, sizeof(s->a));
    return s->channels;
}

static const struct {
    int (*fifo_process)(uint16_t, uint8_t *, float *, float *);
} imu = {decode};
static const struct { const typeof(imu) *imu; } binding = {&imu};

#define sensor_diagnostics_reset_frame() ((void)0)
#define sensor_diagnostics_on_decoded_gyro(g) ((void)(g))
#define sensor_diagnostics_on_raw_gyro(g) ((void)(g))
#define sensor_diagnostics_on_cal_gyro(g) ((void)(g))
#define sensor_diagnostics_on_raw_accel(a) ((void)(a))
#define sensor_raw_collection_on_sample(...) ((void)0)
#define sensor_calibration_begin_gyro_frame() ((void)0)
#define sensor_calibration_end_gyro_frame() ((void)0)
#define sensor_calibration_process_accel(a) ((void)(a))

static bool sensor_calibration_process_gyro(float *g, float dt, float *delta)
{
    assert(dt == gyro_actual_time && v_finite(g, 3));
    memset(delta, 0, 3 * sizeof(float));
    return false;
}

#include "batch_feed.h"

static struct observation observe(void)
{
    struct observation out;
    sensor_fusion->get_quat(out.q);
    sensor_fusion->get_gyro_bias(out.bias);
    out.rest = sensor_fusion->get_rest_detected();
    bool reported;
    out.fresh = sensor_fusion->take_rest_observation(&reported);
    if (out.fresh) assert(reported == out.rest);
    assert(v_finite(out.q, 4) && v_finite(out.bias, 3));
    return out;
}

static void replay(struct sample *stream, const struct observation *reference, int period_ms)
{
    sensor_fusion->init(gyro_actual_time, accel_actual_time, .01f);
    sensor_rest_detector_reset(&rest_detector);
    int first = 0;
    for (int deadline = period_ms; first < SAMPLES; deadline += period_ms) {
        /* Fractional records per wake accumulate against absolute sample time. */
        int end = deadline * GYRO_HZ / 1000;
        if (end > SAMPLES) end = SAMPLES;
        valid_packets = end - first;
        sensor_fifo_raw_buffer = (uint8_t *)&stream[first];
        sensor_loop_frame_t frame = {.packets = valid_packets + 1};
        sensor_loop_process_fifo(&frame);
        assert(!sensor_motion_state.frame_invalid);
        assert(frame.processed_packets == valid_packets && frame.g_count == valid_packets);
        assert(frame.a_count == end / 2 - first / 2);

        struct observation actual = observe();
        const struct observation *expected = &reference[end - 1];
        bool fresh = false;
        for (int i = first; i < end; i++) fresh |= reference[i].fresh;
        assert(actual.fresh == fresh && actual.rest == expected->rest);
        for (int j = 0; j < 4; j++) assert(fabsf(actual.q[j] - expected->q[j]) < 1e-6f);
        for (int j = 0; j < 3; j++) assert(fabsf(actual.bias[j] - expected->bias[j]) < 1e-6f);
        first = end;
    }
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    struct sample stream[SAMPLES];
    struct observation reference[SAMPLES];
    sensor_fusion->init(gyro_actual_time, accel_actual_time, .01f);
    for (int i = 0; i < SAMPLES; i++) {
        bool turning = i >= TURN_START && i < TURN_END;
        float wave = sinf(i * .037f);
        stream[i] = (struct sample){
            .g = {.08f, -.05f, .15f + (turning ? 65.f + 12.f * wave : 0.f)},
            .a = {turning ? .035f * wave : 0.f, 0.f, 1.f},
            .channels = SENSOR_FIFO_GYRO | (i % 2 ? SENSOR_FIFO_ACCEL : 0),
        };
        sensor_fusion->update_gyro(stream[i].g, gyro_actual_time);
        if (stream[i].channels & SENSOR_FIFO_ACCEL)
            sensor_fusion->update_accel(stream[i].a, accel_actual_time);
        reference[i] = observe();
    }
    assert(reference[TURN_START - 1].rest && !reference[TURN_END - 1].rest);
    assert(reference[SAMPLES - 1].rest && fabsf(reference[SAMPLES - 1].bias[2]) > .01f);
    float dot = 0.f;
    for (int j = 0; j < 4; j++)
        dot += reference[TURN_START - 1].q[j] * reference[TURN_END - 1].q[j];
    assert(fabsf(dot) < .98f);

    replay(stream, reference, 6);
    replay(stream, reference, 16);
    replay(stream, reference, 24);
    printf("%s: 6/16/24 ms FIFO attitude, bias and rest match per-sample replay\n", argv[1]);
    return 0;
}
