/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
#include "sensor/sensors_enum.h"
#include "system/status.h"

#include "app_version.h"
#include "fw_build_stamp.h"

#ifdef CONFIG_NCS_APPLICATION_BOOT_BANNER_STRING
#define FW_NAME CONFIG_NCS_APPLICATION_BOOT_BANNER_STRING
#else
#define FW_NAME "SlimeNRF Tracker"
#endif
#define FW_VERSION_MAJOR APP_VERSION_MAJOR
#define FW_VERSION_MINOR APP_VERSION_MINOR
#define FW_VERSION_PATCH APP_PATCHLEVEL

// Build-time VCS metadata (injected by CMake). Keep safe fallbacks for non-git builds.
#ifndef FW_GIT_REPO_URL
#define FW_GIT_REPO_URL "unknown"
#endif
#ifndef FW_GIT_BRANCH
#define FW_GIT_BRANCH "unknown"
#endif

// constants from server, should include BoardType, MCUType, IMUType, MagType (not yet)
// https://github.com/SlimeVR/SlimeVR-Server/blob/main/server/core/src/main/java/dev/slimevr/tracking/trackers/udp/FirmwareConstants.kt
#define SVR_IMU_UNKNOWN 0
#define SVR_IMU_MPU9250 1
#define SVR_IMU_MPU6500 2
#define SVR_IMU_BNO080 3
#define SVR_IMU_BNO085 4
#define SVR_IMU_BNO055 5
#define SVR_IMU_MPU6050 6
#define SVR_IMU_BNO086 7
#define SVR_IMU_BMI160 8
#define SVR_IMU_ICM20948 9
#define SVR_IMU_ICM42688 10
#define SVR_IMU_BMI270 11 // Historical server ID; BMI270 is no longer supported.
#define SVR_IMU_LSM6DS3TRC 12
#define SVR_IMU_LSM6DSV 13
#define SVR_IMU_LSM6DSO 14
#define SVR_IMU_LSM6DSR 15
#define SVR_IMU_ICM45686 16
#define SVR_IMU_ICM45605 17
#define SVR_IMU_ADC_RESISTANCE 18
#define SVR_IMU_ICM56686 19
#define SVR_IMU_ISM330BX 20
#define SVR_IMU_DEV_RESERVED 250

#define SVR_BOARD_UNKNOWN 0
#define SVR_BOARD_SLIMEVR_LEGACY 1
#define SVR_BOARD_SLIMEVR_DEV 2
#define SVR_BOARD_NODEMCU 3
#define SVR_BOARD_CUSTOM 4
#define SVR_BOARD_WROOM32 5
#define SVR_BOARD_WEMOSD1MINI 6
#define SVR_BOARD_TTGO_TBASE 7
#define SVR_BOARD_ESP01 8
#define SVR_BOARD_SLIMEVR 9
#define SVR_BOARD_LOLIN_C3_MINI 10
#define SVR_BOARD_BEETLE32C32 11
#define SVR_BOARD_ES32C3DEVKITM1 12
#define SVR_BOARD_OWOTRACK 13
#define SVR_BOARD_WRANGLER 14
#define SVR_BOARD_MOCOPI 15
#define SVR_BOARD_WEMOSWROOM02 16
#define SVR_BOARD_XIAO_ESP32C3 17
#define SVR_BOARD_HARITORA 18
#define SVR_BOARD_ESP32C6DEVKITC1 19
#define SVR_BOARD_GLOVE_IMU_SLIMEVR_DEV 20
#define SVR_BOARD_GESTURES 21
#define SVR_BOARD_SLIMEVR_V1_2 22
#define SVR_BOARD_ESP32S3_SUPERMINI 23
#define SVR_BOARD_GENERIC_NRF 24
#define SVR_BOARD_SLIMEVR_BUTTERFLY_DEV 25
#define SVR_BOARD_SLIMEVR_BUTTERFLY 26
#define SVR_BOARD_DEV_RESERVED 250

#define SVR_MCU_UNKNOWN 0
#define SVR_MCU_ESP8266 1
#define SVR_MCU_ESP32 2
#define SVR_MCU_OWOTRACK_ANDROID 3
#define SVR_MCU_WRANGLER 4
#define SVR_MCU_OWOTRACK_IOS 5
#define SVR_MCU_ESP32_C3 6
#define SVR_MCU_MOCOPI 7
#define SVR_MCU_HARITORA 8
#define SVR_MCU_NRF52 9
#define SVR_MCU_NRF54L 10
#define SVR_MCU_DEV_RESERVED 250

#define SVR_MAG_STATUS_NOT_SUPPORTED 0
#define SVR_MAG_STATUS_DISABLED 1
#define SVR_MAG_STATUS_ENABLED 2

// https://github.com/SlimeVR/SlimeVR-Server/blob/main/server/core/src/main/java/dev/slimevr/tracking/trackers/TrackerStatus.kt
#define SVR_STATUS_DISCONNECTED 0
#define SVR_STATUS_OK 1
#define SVR_STATUS_BUSY 2
#define SVR_STATUS_ERROR 3
#define SVR_STATUS_OCCLUDED 4
#define SVR_STATUS_TIMED_OUT 5

#define FW_BOARD SVR_BOARD_GENERIC_NRF

#if CONFIG_SOC_SERIES_NRF52
#define FW_MCU SVR_MCU_NRF52
#elif CONFIG_SOC_SERIES_NRF54L
#define FW_MCU SVR_MCU_NRF54L
#else
#define FW_MCU 0
#endif


#define BUILD_TIMESTAMP (((((((BUILD_YEAR - 2020) & 127) * 12 + (BUILD_MONTH & 15)) * 31 + (BUILD_DAY & 31)) * 24 + (BUILD_HOUR % 24)) * 60 + (BUILD_MIN % 60)) * 60 + (BUILD_SEC % 60))

#define TOSTRING(x) STRINGIFY(x)

// The Git description names a commit, not any uncommitted changes in the image.
#define FW_STRING FW_NAME " " APP_VERSION_EXTENDED_STRING " "\
	"(Commit " TOSTRING(APP_BUILD_VERSION) ", Build %d-%02d-%02d %02d:%02d:%02d)\n",\
	BUILD_YEAR, BUILD_MONTH, BUILD_DAY, BUILD_HOUR, BUILD_MIN, BUILD_SEC
