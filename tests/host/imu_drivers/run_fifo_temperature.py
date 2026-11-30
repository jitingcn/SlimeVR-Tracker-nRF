#!/usr/bin/env python3
"""Link the ICM426xx driver against a register/FIFO model."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = Path(os.environ.get('SOURCE_ROOT', HERE.parents[2]))
# Baseline trees may contain only saved changed files; unchanged headers come from HEADER_ROOT.
HEADERS = Path(os.environ.get('HEADER_ROOT', HERE.parents[2]))

preamble = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "sensor/sensor_none.h"
#include "sensor/imu/ICM42688.h"
#include "sensor/imu/ICM42686.h"

int ssi_burst_write(enum sensor_interface_dev dev, uint8_t reg, const uint8_t *buf, uint32_t len) {
    (void)dev;(void)reg;(void)buf;(void)len;return 0;
}
int imu_none_ext_setup(enum sensor_ext_mode mode) { (void)mode; return -1; }
static uint8_t fifo_model[80];
static uint16_t available, next_chunk_available;
static unsigned model_offset, data_reads;
static bool fail_second_data;
static int count_error, data_error, reg_error, init_error;
static int16_t register_temp;
static unsigned register_reads;
static bool fail_second_count;
static unsigned count_reads;
static unsigned gyro_discontinuities;
void sensor_gyro_report_discontinuity(void) { gyro_discontinuities++; }
int sensor_interface_spi_configure(enum sensor_interface_dev dev, uint32_t hz, uint32_t mode) {
    (void)dev;(void)hz;(void)mode;return 0;
}
int ssi_reg_write_byte(enum sensor_interface_dev dev, uint8_t reg, uint8_t value) {
    (void)dev;(void)reg;(void)value;return init_error;
}
int ssi_reg_update_byte(enum sensor_interface_dev dev, uint8_t reg, uint8_t mask, uint8_t value) {
    (void)dev;(void)reg;(void)mask;(void)value; return init_error;
}
int ssi_reg_read_byte(enum sensor_interface_dev dev, uint8_t reg, uint8_t *value) {
    (void)dev;(void)reg;*value=0;return 0;
}
int ssi_burst_read(enum sensor_interface_dev dev, uint8_t reg, uint8_t *out, uint32_t len) {
    (void)dev; assert(len == 2);
    if (reg == COUNT_REG) {
        count_reads++;
        if (count_error || (fail_second_count && count_reads == 2)) return -1;
        if (available == 0 && next_chunk_available != 0) {
            available=next_chunk_available;next_chunk_available=0;
        }
        out[0]=available>>8;out[1]=available;return 0;
    }
    assert(reg == TEMP_REG);
    register_reads++;
    if (reg_error) return -1;
    out[0]=(uint16_t)register_temp>>8;out[1]=register_temp;return 0;
}
int ssi_burst_read_interval(enum sensor_interface_dev dev, uint8_t reg, uint8_t *out, uint32_t len, uint32_t stride) {
    (void)dev;(void)reg;assert(stride == 20);assert(model_offset+len <= sizeof(fifo_model));
    data_reads++;
    if (data_error || (fail_second_data && data_reads == 2)) return -1;
    memcpy(out,&fifo_model[model_offset],len);model_offset+=len;available=0;return 0;
}
'''
main = r'''
static uint8_t buffer[100];
static void packet(unsigned index, uint8_t header, int16_t temperature) {
    uint8_t *p = &fifo_model[index*20];
    memset(p, 0, 20);p[0]=header;
    p[13]=(uint16_t)temperature>>8;p[14]=temperature;
}
static void load(uint16_t n) {
    available=n;count_reads=0;data_reads=0;model_offset=0;next_chunk_available=0;
}
static void close_to(float actual, float expected) {assert(isfinite(actual));assert(fabsf(actual-expected)<0.00001f);}
static void cache_one(int16_t raw) {
    packet(0,0x78,raw);load(1);
    assert(FIFO_READ(buffer,sizeof(buffer)) == 1);
}
int main(void) {
    float a,g;
    assert(INIT(0,0.0025f,0.0025f,&a,&g) == 0);
    register_temp=1325;
    close_to(TEMP_READ(),(float)1325/132.48f+25);
    packet(0,0x78,1325);packet(1,0x7A,2650);packet(2,0x80,0);load(3);
    unsigned reads_before=register_reads;
    assert(FIFO_READ(buffer,sizeof(buffer)) == 3);
    close_to(TEMP_READ(),(float)2650/132.48f+25); /* newest real sample, not mean or empty read */
    assert(register_reads == reads_before);
    /* A new sample arriving during the drain supersedes the first burst. */
    packet(0,0x78,2000);packet(1,0x78,3000);load(1);next_chunk_available=1;
    reads_before=register_reads;
    assert(FIFO_READ(buffer,sizeof(buffer)) == 2);
    close_to(TEMP_READ(),(float)3000/132.48f+25);
    assert(register_reads == reads_before);
    /* Valid high-res negative temperature and malformed/invalid trailing records. */
    packet(0,0x78,-5300);packet(1,0x78,INT16_MIN);packet(2,0x68,4000);packet(3,0x7F,5000);load(4);
    assert(FIFO_READ(buffer,sizeof(buffer)) == 4);
    close_to(TEMP_READ(),(float)-5300/132.48f+25);
    load(0);assert(FIFO_READ(buffer,sizeof(buffer)) == 0);
    close_to(TEMP_READ(),(float)register_temp/132.48f+25); /* empty acquisition cannot reuse prior batch */
    load(2);
    assert(FIFO_READ(buffer,39) == 1 && data_reads == 1 && gyro_discontinuities == 0);
    cache_one(2000);load(1);count_error=1;
    assert(FIFO_READ(buffer,sizeof(buffer)) == 0 && data_reads == 0 && gyro_discontinuities == 0);
    count_error=0;reg_error=1;
    assert(isnan(TEMP_READ()));reg_error=0;
    cache_one(2000);load(1);data_error=1;
    assert(FIFO_READ(buffer,sizeof(buffer)) == 0 && data_reads == 1 && gyro_discontinuities == 1);
    data_error=0;reg_error=1;
    assert(isnan(TEMP_READ()));reg_error=0;
    cache_one(2000);packet(0,0x78,3000);load(1);fail_second_count=true;
    assert(FIFO_READ(buffer,sizeof(buffer)) == 1 && data_reads == 1 && gyro_discontinuities == 1);
    fail_second_count=false;reg_error=1;
    assert(isnan(TEMP_READ()));reg_error=0; /* partial FIFO followed by bus failure invalidates cache */
    packet(0,0x78,2000);packet(1,0x78,3000);load(1);next_chunk_available=1;fail_second_data=true;
    assert(FIFO_READ(buffer,sizeof(buffer)) == 1 && data_reads == 2 && gyro_discontinuities == 2);
    assert(buffer[0] == 0x78 && buffer[13] == (2000 >> 8) && buffer[14] == (2000 & 0xff));
    fail_second_data=false;reg_error=1;
    assert(isnan(TEMP_READ()));reg_error=0;
    cache_one(2000);SHUTDOWN();reg_error=1;assert(isnan(TEMP_READ()));reg_error=0;
    cache_one(2000);init_error=-1;assert(INIT(0,0.0025f,0.0025f,&a,&g)<0);
    init_error=0;reg_error=1;assert(isnan(TEMP_READ()));reg_error=0;
    packet(0,0x78,INT16_MIN);load(1);assert(FIFO_READ(buffer,sizeof(buffer))==1);
    close_to(TEMP_READ(),(float)register_temp/132.48f+25);
    puts("FIFO temperature: full-resolution newest sample; empty, invalid, read failures and lifecycle invalidate");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='sensor-temp-') as directory:
    tmp=Path(directory)
    source_dir = ROOT / 'src/sensor/imu'
    shared_driver = source_dir / 'icm426xx.c'
    for model, prefix in [('ICM42688', 'icm'), ('ICM42686', 'icm42686')]:
        driver = shared_driver if shared_driver.exists() else source_dir / f'{model}.c'
        names = {'INIT': f'{prefix}_init', 'SHUTDOWN': f'{prefix}_shutdown',
                 'FIFO_READ': f'{prefix}_fifo_read', 'TEMP_READ': f'{prefix}_temp_read',
                 'COUNT_REG': f'{model}_FIFO_COUNTH', 'TEMP_REG': f'{model}_TEMP_DATA1'}
        aliases = '\n'.join(f'#define {key} {value}' for key, value in names.items())
        unit = tmp / f'{model}.c'
        unit.write_text(aliases + '\n' + preamble + main)
        binary = tmp / model
        subprocess.run(shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=c11', '-Wall', '-Wextra', '-Werror', '-g', '-O1',
            '-fsanitize=address,undefined', '-fno-omit-frame-pointer', '-fno-pie', '-no-pie',
            '-I', str(HERE), '-I', str(ROOT / 'src'), '-I', str(HEADERS / 'src'),
            '-I', str(HEADERS / 'src/sensor/imu'), '-include', 'zephyr/kernel.h',
            f'-DCONFIG_SENSOR_DRV_{model}=1', str(unit), str(driver), '-lm', '-o', str(binary),
        ], check=True)
        subprocess.run([str(binary)],check=True)
