/* Included by sensor.py with the production motion, publication, watermark and wait bodies. */
static void rates(int imu_id, float gyro_hz, float accel_hz)
{
    binding.imu_id = imu_id;
    gyro_actual_time = 1.0f / gyro_hz;
    accel_actual_time = 1.0f / accel_hz;
    gyro_effective_time = gyro_actual_time * CONFIG_SENSOR_GYRO_OVERSAMPLING;
    sensor_actual_time = MIN(gyro_actual_time, accel_actual_time);
}

static void start_fifo(void)
{
    reset_motion();
    rates(IMU_ICM45686, 400, 200);
    main_ok = imu_ready = binding.mag_available = true;
    mag_enabled = test_mode = raw_batch = ota_active = ota_suppressed = false;
    auto_cal = boot_cal = sampling = heated = false;
    write_error = irq_during_write = false;
    bus = SENSOR_INTERFACE_SPEC_SPI;
    sensor_startup_discard_until_ms = no_packets_since_ms = 0;
    no_packets_timeout_logged = false;
    packet_errors = sensor_recovery_pending = relay = 0;
    sensor_int_sem.count = sensor_int_timeouts = timed_waits = yields = 0;
    watermark_writes = idle_calls = 0;
    assert(init_watermark() && sensor_fast_first_update_pending && sensor_fifo_threshold == 1);
    sensor_loop_frame_t frame = {0};
    fifo_records = 1;
    read_fifo(&frame);
    assert(frame.packets == 1 && !sensor_fast_first_update_pending);
    assert(sensor_update_time_ms == CONFIG_SENSOR_UPDATE_TIME_LOW_NOISE_MS);
    records_read = 0;
}

static void still_until(unsigned end)
{
    for (unsigned t = now_ms + 10; t <= end; t += 10) sample(t, 1, 1, 0);
}

static void at_rest(unsigned end)
{
    start_fifo();
    sample(0, 1, 1, 0);
    still_until(end);
    assert(sensor_rest_confirmed());
}

static void dwell(void)
{
    at_rest(1990);
    assert(sensor_update_time_ms == CONFIG_SENSOR_UPDATE_TIME_LOW_NOISE_MS);
    assert(sensor_fifo_rest.quiet_ms == 990);
    assert(!sample(2000, 0, 0, 0) && sensor_rest_confirmed());
    assert(sensor_fifo_rest.quiet_ms == 990);
    assert(sample(2010, 1, 1, 0));
    int first = CONFIG_SENSOR_UPDATE_TIME_LOW_NOISE_MS < 16 ? 16 : CONFIG_SENSOR_UPDATE_TIME_LOW_NOISE_MS;
    assert(sensor_update_time_ms == first);
    still_until(6000);
    assert(sensor_update_time_ms == first);
    assert(sample(6010, 1, 1, 0));
    assert(sensor_update_time_ms == CONFIG_SENSOR_REST_FIFO_MAX_MS);
    unsigned writes = watermark_writes;
    for (unsigned t = 6020; t <= 8100; t += 10) {
        assert(sample(t, 1, 1, t % 20 ? .05f : -.05f));
        assert(sensor_update_time_ms == CONFIG_SENSOR_REST_FIFO_MAX_MS);
    }
    assert(writes == watermark_writes && idle_calls == writes - 1);
}

static void fast_exit(void)
{
    at_rest(6000);
    assert(sensor_update_time_ms == 24 && sensor_motion_gyro_freshness_ms() >= 58);
    /* 24 ms is longer than the 6 ms policy's 22 ms freshness limit. */
    assert(sample(6024, 1, 1, 3) && sensor_motion_state.motion_ms);
    assert(sensor_update_time_ms == 6 && sensor_rest_confirmed());
    for (unsigned t = 6034; t < 6274; t += 10) assert(sample(t, 1, 1, 3));
    assert(!sample(6274, 1, 1, 3) && !sensor_rest_confirmed());

    for (int sign = -1; sign <= 1; sign += 2) {
        at_rest(6000);
        sensor_fifo_observe_gyro((float[]){0, 0, 5}, false);
        assert(!sensor_fifo_rest.fast_motion);
        sensor_fifo_observe_gyro((float[]){0, 0, sign * 5}, false);
        assert(sensor_fifo_rest.fast_motion);
        assert(sample(6024, 1, 1, sign == 1 ? .12f : 0));
        assert(!sensor_motion_state.motion_ms && sensor_update_time_ms == 6);
        still_until(7024);
        assert(sensor_update_time_ms == 6);
        assert(sample(7034, 1, 1, 0) && sensor_update_time_ms == 16);
    }
    at_rest(1990);
    sensor_fifo_observe_gyro((float[]){10.01f, 0, 0}, false);
    assert(sample(2000, 1, 1, 0) && sensor_update_time_ms == 6);
    assert(!sensor_fifo_rest.tracking);
    still_until(3000);
    assert(sensor_update_time_ms == 6);
    assert(sample(3010, 1, 1, 0) && sensor_update_time_ms == 16);
}

static void hard_vetoes(void)
{
    bool *switches[] = {&mag_enabled, &sampling, &auto_cal, &boot_cal, &heated, &test_mode,
                        &raw_collection_active, &raw_batch, &ota_active, &ota_suppressed};
    for (unsigned i = 0; i < sizeof(switches) / sizeof(*switches); i++) {
        at_rest(6000);
        *switches[i] = true;
        sample(6024, 1, 1, 0);
        assert(sensor_update_time_ms == 6 && !sensor_fifo_rest.tracking);
        *switches[i] = false;
        still_until(7024);
        assert(sensor_update_time_ms == 6);
    }
    at_rest(6000);
    binding.mag_available = false;
    mag_enabled = true;
    assert(sample(6024, 1, 1, 0) && sensor_update_time_ms == 24);
    relay = 1;
    sample(6048, 1, 1, 0);
    assert(sensor_update_time_ms == 6);
    for (int i = 0; i < 11; i++) {
        at_rest(6000);
        switch (i) {
        case 0: status_state = SYS_STATUS_SENSOR_ERROR; break;
        case 1: status_state = SYS_STATUS_CALIBRATION_RUNNING; break;
        case 2: sensor_recovery_pending = 1; break;
        case 3: sensor_motion_discontinuity_pending = 1; break;
        case 4: imu_ready = false; break;
        case 5: wom_planned = wom_manual = true; break;
        case 6: invalid_6d = true; break;
        case 7: tracker_events_sensor_invalidate(TRACKER_REST_INITIALIZING); break;
        case 8: sensor_startup_discard_until_ms = 6100; break;
        case 9: main_suspended = true; break;
        case 10: break; /* expired observation */
        }
        sample(i == 10 ? 6060 : 6024, 1, 1, 0);
        assert(sensor_update_time_ms == 6 && !sensor_fifo_rest.tracking);
    }
    at_rest(6000);
    sensor_loop_frame_t frame = {.sensor_epoch = tracker_events_sensor_epoch(), .rest = SENSOR_REST_OBSERVED};
    main_ok = false;
    sensor_loop_apply_mode(&frame);
    assert(!sensor_fifo_rest.tracking && !sensor_fifo_rest.quiet_ms);
    main_ok = true;
    sensor_fast_first_update_pending = true;
    assert(sensor_fifo_veto(&frame));
}

static void capacity(void)
{
    const bool n4 = CONFIG_SENSOR_GYRO_OVERSAMPLING == 4;
    assert(sizeof(sensor_fifo_raw_buffer) == (n4 ? 1536 : 1024));
    const struct {int id, g, a, n1, n4;} cases[] = {
        {IMU_ICM45686,1600,200,16,24}, {IMU_ICM56686,2000,200,0,24},
        {IMU_ICM45686,3200,200,0,0}, {IMU_ICM42688,1600,200,0,24},
        {IMU_ICM42686,1600,1600,16,24}, {IMU_ICM42688,2000,200,0,16},
        {IMU_ICM42686,3200,200,0,0}, {IMU_LSM6DSO,1600,200,24,24},
        {IMU_LSM6DSV,2000,200,24,24}, {IMU_LSM6DSV,3200,200,24,24},
        {IMU_LSM6DSO,3200,3200,0,16}, {IMU_LSM6DSM,400,200,0,0},
        {IMU_ICM45686,200,1600,16,24}, {IMU_ICM45686,200,3200,0,0},
    };
    start_fifo();
    for (unsigned i = 0; i < sizeof(cases)/sizeof(*cases); i++) {
        rates(cases[i].id, cases[i].g, cases[i].a);
        watermark_writes = 0;
        assert(init_watermark());
        assert(sensor_fifo_max_interval == (n4 ? cases[i].n4 : cases[i].n1));
    }
    rates(IMU_ICM45686, 400, 200);
    bus = SENSOR_INTERFACE_SPEC_I2C;
    assert(init_watermark() && !sensor_fifo_max_interval);
    sample(0, 1, 1, 0);
    still_until(6100);
    assert(sensor_update_time_ms == 6);
    bus = SENSOR_INTERFACE_SPEC_SPI;
    gyro_actual_time = NAN;
    assert(!sensor_fifo_fits(16));
    gyro_actual_time = .0025f;
    accel_actual_time = 0;
    assert(!sensor_fifo_fits(16));

    start_fifo();
    rates(IMU_LSM6DSO, 50, 50);
    assert(init_watermark());
    fifo_records = 1;
    read_fifo(&(sensor_loop_frame_t){0});
    unsigned before = watermark_writes;
    sample(0, 1, 1, 0);
    still_until(6100);
    assert(sensor_update_time_ms == 24 && sensor_fifo_threshold == 1 && before == watermark_writes);
    test_mode = true;
    sample(6124, 1, 1, 0);
    assert(sensor_update_time_ms == 6 && !sensor_fifo_drain_pending && before == watermark_writes);
}

static void drain_orders(void)
{
    for (unsigned order = 0; order < 4; order++) for (unsigned count = 0; count <= 3; count++) {
        at_rest(6000);
        fifo_records = count; /* 0, below, at, or above the new two-record threshold. */
        if (order == 1) sensor_interrupt_handler(NULL, NULL, 0);
        irq_during_write = order == 2;
        unsigned before = idle_calls;
        test_mode = true;
        sample(6024, 1, 1, 0);
        assert(sensor_fifo_threshold == 2 && sensor_fifo_drain_pending && idle_calls == before + 1);
        if (order == 3) sensor_interrupt_handler(NULL, NULL, 0);
        max_loop_time = 0;
        sensor_loop_wait(now_ms - 12, 24);
        assert(!max_loop_time && !timed_waits && yields == 1 && !sensor_int_sem.count);
        assert(!sensor_fifo_drain_pending && sensor_int_during_loop && !sensor_int_timeouts);
        sensor_loop_frame_t frame = {0};
        read_fifo(&frame);
        frame.processed_packets = frame.packets;
        check_packets(&frame);
        assert(records_read == count && !fifo_records && !packet_errors && !no_packets_since_ms);
        assert(!sensor_int_during_loop && !sensor_recovery_pending);
        sensor_loop_wait(now_ms, 6);
        assert(timed_waits == 1 && last_wait_ms == 16 && sensor_int_timeouts == 1);
        for (int i = 0; i < 10; i++) {
            read_fifo(&frame);
            frame.processed_packets = frame.packets;
            check_packets(&frame);
        }
        assert(packet_errors == 10 && sensor_recovery_pending && get_status(SYS_STATUS_SENSOR_ERROR));
    }
}

static void failures_and_lifecycle(void)
{
    at_rest(1990);
    write_error = true;
    sample(2000, 1, 1, 0);
    assert(!main_ok && sensor_recovery_pending && get_status(SYS_STATUS_SENSOR_ERROR));
    assert(sensor_update_time_ms == 6 && sensor_fifo_threshold == 2);
    unsigned before = watermark_writes;
    still_until(6010);
    assert(sensor_update_time_ms == 6 && watermark_writes == before);
    at_rest(6000);
    write_error = test_mode = true;
    sample(6024, 1, 1, 0);
    assert(!main_ok && sensor_recovery_pending && sensor_update_time_ms == 24);
    assert(sensor_fifo_threshold == 9 && !sensor_fifo_drain_pending);
    assert(!init_watermark() && sensor_fifo_threshold == 9);
    write_error = false;
    assert(init_watermark() && sensor_fifo_threshold == 1 && sensor_update_time_ms == 6);
    write_error = main_ok = true;
    sensor_recovery_pending = 0;
    fifo_records = 1;
    read_fifo(&(sensor_loop_frame_t){0});
    assert(!main_ok && sensor_recovery_pending && sensor_fast_first_update_pending && sensor_fifo_threshold == 1);

    for (int action = 0; action < 4; action++) {
        at_rest(6000);
        if (action == 0) {
            assert(main_imu_suspend() == 0);
            main_imu_resume();
        } else if (action == 1) {
            assert(main_imu_restart() == 0);
        } else if (action == 2) {
            assert(main_imu_suspend() == 0);
            mag_enabled = true;
            assert(main_imu_restart() == 0);
            main_imu_resume();
        } else {
            tracker_events_sensor_invalidate(TRACKER_REST_INITIALIZING);
            assert(init_watermark() && !sensor_fifo_rest.tracking && sensor_update_time_ms == 6);
            fifo_records = 1;
            read_fifo(&(sensor_loop_frame_t){0});
        }
        assert(!sample(6024, 1, 1, 0));
        assert(sensor_update_time_ms == 6 && !sensor_fifo_rest.tracking);
        if (mag_enabled) {
            assert(main_imu_suspend() == 0);
            mag_enabled = false;
            assert(main_imu_restart() == 0);
            main_imu_resume();
        }
        still_until(7014);
        assert(sensor_update_time_ms == 6);
    }
}

int main(void)
{
    assert(host_init() == 0);
    dwell();
    if (CONFIG_SENSOR_REST_FIFO_MAX_MS == 24 && CONFIG_SENSOR_UPDATE_TIME_LOW_NOISE_MS == 6) {
        fast_exit();
        capacity();
        hard_vetoes();
        drain_orders();
        failures_and_lifecycle();
    }
    printf("PASS FIFO dwell, watermark, motion and capacity (low=%d max=%d N=%d)\n",
           CONFIG_SENSOR_UPDATE_TIME_LOW_NOISE_MS, CONFIG_SENSOR_REST_FIFO_MAX_MS,
           CONFIG_SENSOR_GYRO_OVERSAMPLING);
    return 0;
}
