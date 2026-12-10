/**
 * Copyright (c) 2026 Rockchip Electronic Co.,Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 ******************************************************************************
 * @file    drv_gc20c3.c
 * @version V0.0.1
 *
 * @note    dual-cam thunder boot:
 *          MCU stage uses 2-lane 960x540@90fps for fast AE,
 *          then switches to 2-lane 1920x1080@30fps and hands
 *          over to kernel gc20c3 driver.
 *          BoardConfig --rk_rtt_stream_buf_cnt=0 recommended
 *          (4K/large frames captured by kernel side).
 *
 * Change Logs:
 * 2026-09-03     first implementation
 *
 ******************************************************************************
 */

#include "camera.h"
#include <rthw.h>
#include <rtdevice.h>
#include <rtthread.h>
#include <rtconfig.h>
#include "hal_base.h"
#include "board.h"
#include "drv_clock.h"

#ifdef RT_USING_GC20C3

#define GC20C3_DEBUG_PRT 1

#if GC20C3_DEBUG_PRT
#include <stdio.h>
#define gc20c3_dbg(fmt, args...)         rt_kprintf("[GC20C3] " fmt "", ##args)
#else
#define gc20c3_dbg(fmt, args...)
#endif

#define gc20c3_info(fmt, args...)        rt_kprintf("[GC20C3] "fmt"", ##args)
#define gc20c3_err(fmt, args...)         rt_kprintf("[GC20C3] ERR: "fmt"", ##args)

#define CHIP_ID                     0x20c3
#define GC20C3_REG_CHIP_ID_H        0x03f0
#define GC20C3_REG_CHIP_ID_L        0x03f1

#define GC20C3_REG_CTRL_MODE        0x0100
#define GC20C3_MODE_SW_STANDBY      0x00
#define GC20C3_MODE_STREAMING       0x03

#define GC20C3_REG_SEXPOSURE_H      0x0200
#define GC20C3_REG_SEXPOSURE_L      0x0201
#define GC20C3_REG_EXPOSURE_H       0x0202
#define GC20C3_REG_EXPOSURE_L       0x0203
#define GC20C3_EXPOSURE_MIN         4
#define GC20C3_EXPOSURE_STEP        1
#define GC20C3_EXP_MIN              1
#define GC20C3_VTS_MAX              0x7fff

#define GC20C3_GAIN_MIN             64
#define GC20C3_GAIN_MAX             0xffff
#define GC20C3_GAIN_STEP            1
#define GC20C3_GAIN_DEFAULT         256

#define GC20C3_REG_VTS_H            0x0340
#define GC20C3_REG_VTS_L            0x0341

#define GC20C3_OTP_MIRROR_FLIP_REG  0x0a73
#define GC20C3_FLIP_MIRROR_REG      0x022c
#define GC20C3_FLIP_MIR_MOD_REG     0x0063
#define GC20C3_MIRROR_BIT_MASK      BIT(0)
#define GC20C3_FLIP_BIT_MASK        BIT(1)

#define REG_END                     (0xFFFF)
#define REG_DELAY                   (0xFFFF)

#define ARRAY_SIZE(x)                (sizeof(x) / sizeof((x)[0]))

/* redefine system err code */
#define RET_SYS_EOK                  (RT_EOK)
#define RET_SYS_ERROR                (-RT_ERROR)
#define RET_SYS_ETIMEOUT             (-RT_ETIMEOUT)  /**< Timed out */
#define RET_SYS_EFULL                (-RT_EFULL)     /**< The resource is full */
#define RET_SYS_EEMPTY               (-RT_EEMPTY)    /**< The resource is empty */
#define RET_SYS_ENOMEM               (-RT_ENOMEM)    /**< No memory */
#define RET_SYS_ENOSYS               (-RT_ENOSYS)    /**< No system */
#define RET_SYS_EBUSY                (-RT_EBUSY)     /**< Busy */
#define RET_SYS_EIO                  (-RT_EIO)       /**< IO error */
#define RET_SYS_EINTR                (-RT_EINTR)     /**< Interrupted system call */
#define RET_SYS_EINVAL               (-RT_EINVAL)    /**< Invalid argument */

struct rt_i2c_bus_device;

struct gc20c3_sensor_reg
{
    uint16_t reg_addr;
    uint8_t val;
} __attribute__((__packed__));

struct gc20c3_mode
{
    uint16_t bus_fmt;
    uint16_t width;
    uint16_t height;
    struct v4l2_fract max_fps;
    uint16_t hts_def;
    uint16_t vts_def;
    uint16_t exp_def;
    uint32_t xvclk;
    uint32_t link_freq;
#ifndef REG_LIST_CONVERSION_DEBUG
    const uint8_t *reg_list;
#else
    const struct gc20c3_sensor_reg *reg_list;
#endif
    const int reg_list_size;
    const int stream_on_reg_list_size;
    const struct gc20c3_sensor_reg *stream_on_reg_list;
    uint8_t hdr_mode;
} __attribute__((__packed__));

struct gc20c3_dev
{
    struct rk_camera_device parent;
    char name[RK_CAMERA_DEVICE_NAME_SIZE];
    uint8_t time_valid_delay;
    uint8_t gain_valid_delay;
    char i2c_name[RK_CAMERA_I2C_NAME_SIZE];
    struct rt_i2c_bus_device *i2c_bus;
    uint8_t i2c_addr;
    uint32_t lanes;
    uint8_t flip;
    struct rt_mutex mutex_lock;
    struct rk_camera_exp_val init_exp;
    const struct gc20c3_mode *cur_mode;
    const struct gc20c3_mode *pdst_mode;
    struct gc20c3_mode *dst_mode;
    const struct gc20c3_mode *supported_modes;
    uint32_t modes_num;
    uint32_t mclk_id;
    uint32_t mclk_out_gate_id;

    bool has_init_exp;
    bool streaming;
};
#pragma pack()

typedef struct gc20c3_dev *rt_gc20c3_dev_t;


static const uint32_t gain_reg_val_table[13][7] =
{
    /* 0d04  0d05  0e36  0e39  04a8  04a9  0052 | gain */
    {0x00, 0x01, 0x15, 0x15, 0x01, 0x00, 0x64}, /* x1.00 */
    {0x00, 0x02, 0x15, 0x15, 0x01, 0x1b, 0x64}, /* x1.43 */
    {0x00, 0x03, 0x16, 0x16, 0x02, 0x00, 0x64}, /* x2.01 */
    {0x00, 0x04, 0x17, 0x17, 0x02, 0x37, 0x64}, /* x2.87 */
    {0x00, 0x05, 0x17, 0x17, 0x04, 0x02, 0x84}, /* x4.03 */
    {0x00, 0x06, 0x18, 0x18, 0x05, 0x32, 0x84}, /* x5.79 */
    {0x00, 0x07, 0x19, 0x19, 0x08, 0x05, 0x84}, /* x8.09 */
    {0x04, 0x97, 0x1a, 0x1a, 0x0b, 0x10, 0x84}, /* x11.25 */
    {0x08, 0x07, 0x1b, 0x1b, 0x10, 0x04, 0x84}, /* x16.07 */
    {0x0a, 0x4f, 0x1c, 0x1c, 0x16, 0x22, 0x88}, /* x22.54 */
    {0x0c, 0x07, 0x1d, 0x1d, 0x20, 0x06, 0x88}, /* x32.10 */
    {0x0d, 0x2f, 0x1e, 0x1e, 0x2d, 0x10, 0x88}, /* x45.26 */
    {0x0e, 0x07, 0x20, 0x20, 0x3f, 0x23, 0x72}, /* x63.56 */
};

static const uint32_t gain_level_table[14] =
{
    64,
    91,
    128,
    183,
    257,
    370,
    517,
    720,
    1028,
    1442,
    2054,
    2896,
    4067,
    0xffffffff,
};

#ifndef REG_LIST_CONVERSION_DEBUG
/*
 * mclk 27MHz, 2lane, mipi_rate 411.75 Mbps/lane
 * frame lines: FL 610 (hts 500, vts 610 per 0x0342/0x0343, 0x0340/0x0341)
 * 960x540 90fps raw10 linear, BAYERMODE GRBG
 * MODE_1: release_v2.1.0_0004_GC20C3_MIPI2L_27M_960x540_90fps_raw10_linear.txt
 */
static const uint8_t g_gc20c3_960x540_90fps_2lane_reg_table[] =
{
    0x03, 0x03, 0xfe, 0xff, // 0x03fe
    0x03, 0x03, 0xfe, 0x00, // 0x03fe
    0x03, 0x03, 0xfe, 0x10, // 0x03fe
    0x03, 0x01, 0x90, 0x03, // 0x0190
    0x03, 0x0b, 0x4d, 0x02, // 0x0b4d
    0x03, 0x0d, 0x40, 0x01, // 0x0d40
    0x03, 0x00, 0x87, 0x50, // 0x0087
    0x03, 0x02, 0x09, 0x00, // 0x0209
    0x03, 0x03, 0xb5, 0x11, // 0x03b5
    0x03, 0x03, 0x1c, 0x18, // 0x031c
    0x03, 0x03, 0xb2, 0x03, // 0x03b2
    0x03, 0x03, 0xbb, 0xff, // 0x03bb
    0x03, 0x03, 0xbe, 0xff, // 0x03be
    0x03, 0x0d, 0x11, 0x0b, // 0x0d11
    0x03, 0x0d, 0x15, 0x04, // 0x0d15
    0x03, 0x0d, 0x12, 0x05, // 0x0d12
    0x04, 0x0d, 0x16, 0x00, 0x7a, // 0x0d16
    0x03, 0x0d, 0x10, 0x06, // 0x0d10
    0x03, 0x0d, 0x10, 0x07, // 0x0d10
    0x03, 0x0d, 0x1a, 0x02, // 0x0d1a
    0x04, 0x0d, 0x18, 0x22, 0x68, // 0x0d18
    0x04, 0x01, 0x0d, 0x04, 0xb0, // 0x010d
    0x03, 0x01, 0x45, 0x12, // 0x0145
    0x03, 0x01, 0x44, 0x02, // 0x0144
    0x04, 0x01, 0x42, 0x03, 0x0d, // 0x0142
    0x03, 0x01, 0x46, 0x04, // 0x0146
    0x03, 0x01, 0x41, 0x03, // 0x0141
    0x05, 0x01, 0x49, 0x03, 0x05, 0x05, // 0x0149
    0x03, 0x0b, 0x4e, 0x88, // 0x0b4e
    0x03, 0x0e, 0x0c, 0x00, // 0x0e0c
    0x03, 0x0e, 0x0f, 0x00, // 0x0e0f
    0x03, 0x0e, 0x3a, 0x98, // 0x0e3a
    0x03, 0x0b, 0x45, 0x06, // 0x0b45
    0x03, 0x0b, 0x47, 0xf0, // 0x0b47
    0x03, 0x0d, 0x30, 0x07, // 0x0d30
    0x03, 0x0d, 0x2f, 0x05, // 0x0d2f
    0x03, 0x0b, 0x40, 0x57, // 0x0b40
    0x03, 0x0b, 0x43, 0x00, // 0x0b43
    0x03, 0x0b, 0x41, 0x0c, // 0x0b41
    0x03, 0x0d, 0x31, 0x03, // 0x0d31
    0x03, 0x0c, 0x23, 0x40, // 0x0c23
    0x03, 0x0e, 0x23, 0x1a, // 0x0e23
    0x04, 0x0e, 0x2a, 0x09, 0xc9, // 0x0e2a
    0x03, 0x0e, 0x41, 0x87, // 0x0e41
    0x03, 0x0e, 0x3b, 0xb5, // 0x0e3b
    0x03, 0x0e, 0x3a, 0x15, // 0x0e3a
    0x03, 0x0e, 0x37, 0x1f, // 0x0e37
    0x03, 0x0e, 0x0f, 0x00, // 0x0e0f
    0x03, 0x0e, 0x13, 0x00, // 0x0e13
    0x03, 0x03, 0xbd, 0x40, // 0x03bd
    0x03, 0x0d, 0x41, 0x00, // 0x0d41
    0x04, 0x02, 0x17, 0x02, 0x10, // 0x0217
    0x03, 0x02, 0x13, 0x04, // 0x0213
    0x03, 0x02, 0x19, 0xc2, // 0x0219
    0x04, 0x02, 0x59, 0x04, 0x5e, // 0x0259
    0x03, 0x02, 0x11, 0x01, // 0x0211
    0x06, 0x03, 0x40, 0x02, 0x62, 0x02, 0x71, // 0x0340
    0x03, 0x02, 0x12, 0x18, // 0x0212
    0x03, 0x03, 0x50, 0x06, // 0x0350
    0x06, 0x03, 0x48, 0x07, 0x88, 0x04, 0x40, // 0x0348
    0x03, 0x03, 0x47, 0x00, // 0x0347
    0x06, 0x0b, 0x0c, 0x00, 0x02, 0x07, 0x8a, // 0x0b0c
    0x04, 0x03, 0x4e, 0x07, 0xa8, // 0x034e
    0x03, 0x03, 0x0e, 0x01, // 0x030e
    0x03, 0x00, 0x04, 0x0f, // 0x0004
    0x03, 0x04, 0x44, 0x00, // 0x0444
    0x06, 0x00, 0x38, 0x20, 0x20, 0x20, 0x20, // 0x0038
    0x04, 0x04, 0x92, 0x00, 0x00, // 0x0492
    0x03, 0x00, 0x70, 0x00, // 0x0070
    0x06, 0x00, 0x94, 0x03, 0xc0, 0x02, 0x1c, // 0x0094
    0x03, 0x00, 0x99, 0x02, // 0x0099
    0x03, 0x00, 0x9b, 0x02, // 0x009b
    0x04, 0x04, 0x38, 0x0f, 0xf0, // 0x0438
    0x03, 0x02, 0x1a, 0x10, // 0x021a
    0x03, 0x04, 0x76, 0x01, // 0x0476
    0x03, 0x04, 0x30, 0x23, // 0x0430
    0x03, 0x04, 0x43, 0x02, // 0x0443
    0x06, 0x00, 0x38, 0x00, 0x00, 0x00, 0x00, // 0x0038
    0x03, 0x00, 0x70, 0x80, // 0x0070
    0x0a, 0x04, 0x48, 0x0d, 0x0d, 0x0d, 0x0d, 0x74, 0x74, 0x74, 0x74, // 0x0448
    0x03, 0x04, 0x85, 0x68, // 0x0485
    0x04, 0x0d, 0x38, 0x07, 0x57, // 0x0d38
    0x03, 0x0e, 0x4e, 0xa9, // 0x0e4e
    0x04, 0x00, 0x72, 0x09, 0x05, // 0x0072
    0x03, 0x0c, 0x20, 0x09, // 0x0c20
    0x05, 0x0c, 0x1d, 0x02, 0x2c, 0xe6, // 0x0c1d
    0x06, 0x0c, 0x19, 0x00, 0x11, 0x00, 0x80, // 0x0c19
    0x03, 0x02, 0x61, 0x13, // 0x0261
    0x03, 0x00, 0x04, 0x0f, // 0x0004
    0x03, 0x00, 0x40, 0x2c, // 0x0040
    0x05, 0x00, 0x4c, 0x10, 0x40, 0xc0, // 0x004c
    0x06, 0x00, 0x43, 0x03, 0x11, 0x58, 0x57, // 0x0043
    0x04, 0x00, 0x52, 0x84, 0xa0, // 0x0052
    0x03, 0x00, 0x55, 0x20, // 0x0055
    0x03, 0x01, 0x52, 0x14, // 0x0152
    // 0x03, 0x01, 0x00, 0x03, // 0x0100
    // 0x03, 0x03, 0x1c, 0x1f, // 0x031c
    // 0x03, 0x03, 0x36, 0x01, // 0x0336
    // 0x03, 0x03, 0x36, 0x00, // 0x0336
    0x03, 0x03, 0xfe, 0x00, // 0x03fe
    0x60, // total groups
};

/*
 * mclk 24MHz, 2lane, mipi_rate 540 Mbps/lane (wpclk 135MHz, rpclk 108MHz)
 * frame lines: hts 1000 (0x3e8), vts 3375 (0xd2f, table写0x0340/0x0341)
 * release_v2.1.0_0000_2lane_raw10_1920x1080_24mhz_30fps_GC20C3_540mbps.txt
 * Legacy (full_direct=0) mode - paired dual-master tuning
 * from kernel gc20c3.c gc20c3_1920x1080_regs_2lane_legacy (v1.0d)
 */
static const uint8_t g_gc20c3_1920x1080_30fps_2lane_reg_table[] =
{
    0x03, 0x03, 0xfe, 0xff, // 0x03fe
    0x03, 0x03, 0xfe, 0x00, // 0x03fe
    0x03, 0x03, 0xfe, 0x10, // 0x03fe
    0x03, 0x01, 0x90, 0x03, // 0x0190
    0x03, 0x0b, 0x4d, 0x02, // 0x0b4d
    0x03, 0x0d, 0x40, 0x01, // 0x0d40
    0x03, 0x00, 0x87, 0x50, // 0x0087
    0x03, 0x02, 0x09, 0x00, // 0x0209
    0x03, 0x03, 0xb5, 0x11, // 0x03b5
    0x03, 0x03, 0x1c, 0x18, // 0x031c
    0x03, 0x03, 0xb2, 0x03, // 0x03b2
    0x03, 0x03, 0xbb, 0xff, // 0x03bb
    0x03, 0x03, 0xbe, 0xff, // 0x03be
    0x03, 0x0d, 0x11, 0x0b, // 0x0d11
    0x03, 0x0d, 0x15, 0x03, // 0x0d15
    0x03, 0x0d, 0x12, 0x05, // 0x0d12
    0x04, 0x0d, 0x16, 0x00, 0x87, // 0x0d16
    0x03, 0x0d, 0x10, 0x06, // 0x0d10
    0x03, 0x0d, 0x10, 0x07, // 0x0d10
    0x03, 0x0d, 0x1a, 0x02, // 0x0d1a
    0x04, 0x0d, 0x18, 0x01, 0x48, // 0x0d18
    0x03, 0x01, 0x45, 0x0d, // 0x0145
    0x03, 0x01, 0x44, 0x02, // 0x0144
    0x04, 0x01, 0x42, 0x04, 0x14, // 0x0142
    0x03, 0x01, 0x46, 0x05, // 0x0146
    0x03, 0x01, 0x41, 0x05, // 0x0141
    0x05, 0x01, 0x49, 0x05, 0x07, 0x06, // 0x0149
    0x03, 0x0b, 0x4e, 0x88, // 0x0b4e
    0x03, 0x0e, 0x0c, 0x00, // 0x0e0c
    0x03, 0x0e, 0x0f, 0x00, // 0x0e0f
    0x03, 0x0e, 0x3a, 0x98, // 0x0e3a
    0x03, 0x0b, 0x45, 0x06, // 0x0b45
    0x03, 0x0b, 0x47, 0xf0, // 0x0b47
    0x03, 0x0d, 0x30, 0x06, // 0x0d30
    0x03, 0x0d, 0x2f, 0x05, // 0x0d2f
    0x03, 0x0b, 0x40, 0x57, // 0x0b40
    0x03, 0x0b, 0x43, 0x00, // 0x0b43
    0x03, 0x0b, 0x41, 0x0c, // 0x0b41
    0x03, 0x0d, 0x31, 0x03, // 0x0d31
    0x03, 0x0b, 0x4f, 0x00, // 0x0b4f
    0x03, 0x0c, 0x23, 0x40, // 0x0c23
    0x03, 0x0e, 0x23, 0x1a, // 0x0e23
    0x04, 0x0e, 0x2a, 0x09, 0xc9, // 0x0e2a
    0x03, 0x0e, 0x41, 0x87, // 0x0e41
    0x03, 0x0e, 0x3b, 0xb5, // 0x0e3b
    0x03, 0x0e, 0x3a, 0x15, // 0x0e3a
    0x03, 0x0e, 0x37, 0x1f, // 0x0e37
    0x03, 0x0e, 0x0f, 0x00, // 0x0e0f
    0x03, 0x0e, 0x13, 0x00, // 0x0e13
    0x03, 0x03, 0xbd, 0x40, // 0x03bd
    0x03, 0x0d, 0x41, 0x00, // 0x0d41
    0x03, 0x02, 0x17, 0x02, // 0x0217
    0x03, 0x02, 0x13, 0x04, // 0x0213
    0x03, 0x02, 0x19, 0xc2, // 0x0219
    0x04, 0x02, 0x59, 0x04, 0x5e, // 0x0259
    0x03, 0x02, 0x11, 0x01, // 0x0211
    0x06, 0x03, 0x40, 0x0d, 0x2f, 0x03, 0xe8, // 0x0340
    0x03, 0x02, 0x12, 0x14, // 0x0212
    0x03, 0x03, 0x50, 0x06, // 0x0350
    0x06, 0x03, 0x48, 0x07, 0x88, 0x04, 0x40, // 0x0348
    0x03, 0x03, 0x47, 0x00, // 0x0347
    0x06, 0x0b, 0x0c, 0x00, 0x02, 0x07, 0x8a, // 0x0b0c
    0x04, 0x03, 0x4e, 0x07, 0xa8, // 0x034e
    0x03, 0x00, 0x04, 0x0f, // 0x0004
    0x03, 0x04, 0x44, 0x00, // 0x0444
    0x06, 0x00, 0x38, 0x20, 0x20, 0x20, 0x20, // 0x0038
    0x04, 0x04, 0x92, 0x00, 0x00, // 0x0492
    0x03, 0x00, 0x70, 0x00, // 0x0070
    0x06, 0x00, 0x94, 0x07, 0x80, 0x04, 0x38, // 0x0094
    0x03, 0x00, 0x99, 0x04, // 0x0099
    0x03, 0x00, 0x9b, 0x04, // 0x009b
    0x04, 0x04, 0x38, 0x0f, 0xf0, // 0x0438
    0x03, 0x02, 0x1a, 0x10, // 0x021a
    0x03, 0x04, 0x76, 0x01, // 0x0476
    0x03, 0x04, 0x30, 0x23, // 0x0430
    0x03, 0x04, 0x43, 0x02, // 0x0443
    0x06, 0x00, 0x38, 0x00, 0x00, 0x00, 0x00, // 0x0038
    0x03, 0x00, 0x70, 0x80, // 0x0070
    0x0a, 0x04, 0x48, 0x0d, 0x0d, 0x0d, 0x0d, 0x74, 0x74, 0x74, 0x74, // 0x0448
    0x03, 0x04, 0x85, 0x68, // 0x0485
    0x04, 0x0d, 0x38, 0x07, 0x57, // 0x0d38
    0x03, 0x0e, 0x4e, 0xa9, // 0x0e4e
    0x04, 0x00, 0x72, 0x09, 0x05, // 0x0072
    0x03, 0x0c, 0x20, 0x09, // 0x0c20
    0x05, 0x0c, 0x1d, 0x02, 0x2c, 0xe6, // 0x0c1d
    0x06, 0x0c, 0x19, 0x00, 0x11, 0x00, 0x80, // 0x0c19
    0x03, 0x02, 0x61, 0x13, // 0x0261
    0x03, 0x00, 0x04, 0x0f, // 0x0004
    0x03, 0x00, 0x40, 0x2c, // 0x0040
    0x05, 0x00, 0x4c, 0x10, 0x40, 0xc0, // 0x004c
    0x06, 0x00, 0x43, 0x03, 0x11, 0x58, 0x57, // 0x0043
    0x04, 0x00, 0x52, 0x84, 0xa0, // 0x0052
    0x03, 0x00, 0x55, 0x20, // 0x0055
    0x03, 0x01, 0x52, 0x14, // 0x0152
    0x03, 0x03, 0x0e, 0x00, // 0x030e
    0x03, 0x00, 0x04, 0x0f, // 0x0004
    // 0x03, 0x01, 0x00, 0x03, // 0x0100
    // 0x03, 0x03, 0x1c, 0x1f, // 0x031c
    // 0x03, 0x03, 0x36, 0x01, // 0x0336
    // 0x03, 0x03, 0x36, 0x00, // 0x0336
    0x03, 0x03, 0xfe, 0x00, // 0x03fe
    0x61, // total groups
};

#else

/*
 * mclk 27MHz, 2lane, mipi_rate 411.75 Mbps/lane
 * frame lines: FL 610 (hts 500, vts 610 per 0x0342/0x0343, 0x0340/0x0341)
 * 960x540 90fps raw10 linear, BAYERMODE GRBG
 * MODE_1: release_v2.1.0_0004_GC20C3_MIPI2L_27M_960x540_90fps_raw10_linear.txt
 */
static const struct gc20c3_sensor_reg g_gc20c3_960x540_90fps_2lane_reg_table[] =
{
    {0x03fe, 0xff},
    {0x03fe, 0x00},
    {0x03fe, 0x10},
    {0x0190, 0x03},
    {0x0b4d, 0x02},
    {0x0d40, 0x01},
    {0x0087, 0x50},
    {0x0209, 0x00},
    {0x03b5, 0x11},
    {0x031c, 0x18},
    {0x03b2, 0x03},
    {0x03bb, 0xff},
    {0x03be, 0xff},
    {0x0d11, 0x0b},
    {0x0d15, 0x04},
    {0x0d12, 0x05},
    {0x0d16, 0x00},
    {0x0d17, 0x7a},
    {0x0d10, 0x06},
    {0x0d10, 0x07},
    {0x0d1a, 0x02},
    {0x0d18, 0x22},
    {0x0d19, 0x68},
    {0x010d, 0x04},
    {0x010e, 0xb0},
    {0x0145, 0x12},
    {0x0144, 0x02},
    {0x0142, 0x03},
    {0x0143, 0x0d},
    {0x0146, 0x04},
    {0x0141, 0x03},
    {0x0149, 0x03},
    {0x014a, 0x05},
    {0x014b, 0x05},
    {0x0b4e, 0x88},
    {0x0e0c, 0x00},
    {0x0e0f, 0x00},
    {0x0e3a, 0x98},
    {0x0b45, 0x06},
    {0x0b47, 0xf0},
    {0x0d30, 0x07},
    {0x0d2f, 0x05},
    {0x0b40, 0x57},
    {0x0b43, 0x00},
    {0x0b41, 0x0c},
    {0x0d31, 0x03},
    {0x0c23, 0x40},
    {0x0e23, 0x1a},
    {0x0e2a, 0x09},
    {0x0e2b, 0xc9},
    {0x0e41, 0x87},
    {0x0e3b, 0xb5},
    {0x0e3a, 0x15},
    {0x0e37, 0x1f},
    {0x0e0f, 0x00},
    {0x0e13, 0x00},
    {0x03bd, 0x40},
    {0x0d41, 0x00},
    {0x0217, 0x02},
    {0x0218, 0x10},
    {0x0213, 0x04},
    {0x0219, 0xc2},
    {0x0259, 0x04},
    {0x025a, 0x5e},
    {0x0211, 0x01},
    {0x0340, 0x02},
    {0x0341, 0x62},
    {0x0342, 0x02},
    {0x0343, 0x71},
    {0x0212, 0x18},
    {0x0350, 0x06},
    {0x0348, 0x07},
    {0x0349, 0x88},
    {0x034a, 0x04},
    {0x034b, 0x40},
    {0x0347, 0x00},
    {0x0b0c, 0x00},
    {0x0b0d, 0x02},
    {0x0b0e, 0x07},
    {0x0b0f, 0x8a},
    {0x034e, 0x07},
    {0x034f, 0xa8},
    {0x030e, 0x01},
    {0x0004, 0x0f},
    {0x0444, 0x00},
    {0x0038, 0x20},
    {0x0039, 0x20},
    {0x003a, 0x20},
    {0x003b, 0x20},
    {0x0492, 0x00},
    {0x0493, 0x00},
    {0x0070, 0x00},
    {0x0094, 0x03},
    {0x0095, 0xc0},
    {0x0096, 0x02},
    {0x0097, 0x1c},
    {0x0099, 0x02},
    {0x009b, 0x02},
    {0x0438, 0x0f},
    {0x0439, 0xf0},
    {0x021a, 0x10},
    {0x0476, 0x01},
    {0x0430, 0x23},
    {0x0443, 0x02},
    {0x0038, 0x00},
    {0x0039, 0x00},
    {0x003a, 0x00},
    {0x003b, 0x00},
    {0x0070, 0x80},
    {0x0448, 0x0d},
    {0x0449, 0x0d},
    {0x044a, 0x0d},
    {0x044b, 0x0d},
    {0x044c, 0x74},
    {0x044d, 0x74},
    {0x044e, 0x74},
    {0x044f, 0x74},
    {0x0485, 0x68},
    {0x0d38, 0x07},
    {0x0d39, 0x57},
    {0x0e4e, 0xa9},
    {0x0072, 0x09},
    {0x0073, 0x05},
    {0x0c20, 0x09},
    {0x0c1d, 0x02},
    {0x0c1e, 0x2c},
    {0x0c1f, 0xe6},
    {0x0c19, 0x00},
    {0x0c1a, 0x11},
    {0x0c1b, 0x00},
    {0x0c1c, 0x80},
    {0x0261, 0x13},
    {0x0004, 0x0f},
    {0x0040, 0x2c},
    {0x004c, 0x10},
    {0x004d, 0x40},
    {0x004e, 0xc0},
    {0x0043, 0x03},
    {0x0044, 0x11},
    {0x0045, 0x58},
    {0x0046, 0x57},
    {0x0052, 0x84},
    {0x0053, 0xa0},
    {0x0055, 0x20},
    {0x0152, 0x14},
    // {0x0100, 0x03},
    // {0x031c, 0x1f},
    // {0x0336, 0x01},
    // {0x0336, 0x00},
    {0x03fe, 0x00},
    {REG_END, 0x00},
};

/*
 * mclk 24MHz, 2lane, mipi_rate 540 Mbps/lane (wpclk 135MHz, rpclk 108MHz)
 * frame lines: hts 1000 (0x3e8), vts 3375 (0xd2f, table写0x0340/0x0341)
 * release_v2.1.0_0000_2lane_raw10_1920x1080_24mhz_30fps_GC20C3_540mbps.txt
 * Legacy (full_direct=0) mode - paired dual-master tuning
 * from kernel gc20c3.c gc20c3_1920x1080_regs_2lane_legacy (v1.0d)
 */
static const struct gc20c3_sensor_reg g_gc20c3_1920x1080_30fps_2lane_reg_table[] =
{
    {0x03fe, 0xff},
    {0x03fe, 0x00},
    {0x03fe, 0x10},
    {0x0190, 0x03},
    {0x0b4d, 0x02},
    {0x0d40, 0x01},
    {0x0087, 0x50},
    {0x0209, 0x00},
    {0x03b5, 0x11},
    {0x031c, 0x18},
    {0x03b2, 0x03},
    {0x03bb, 0xff},
    {0x03be, 0xff},
    {0x0d11, 0x0b},
    {0x0d15, 0x03},
    {0x0d12, 0x05},
    {0x0d16, 0x00},
    {0x0d17, 0x87},
    {0x0d10, 0x06},
    {0x0d10, 0x07},
    {0x0d1a, 0x02},
    {0x0d18, 0x01},
    {0x0d19, 0x48},
    {0x0145, 0x0d},
    {0x0144, 0x02},
    {0x0142, 0x04},
    {0x0143, 0x14},
    {0x0146, 0x05},
    {0x0141, 0x05},
    {0x0149, 0x05},
    {0x014a, 0x07},
    {0x014b, 0x06},
    {0x0b4e, 0x88},
    {0x0e0c, 0x00},
    {0x0e0f, 0x00},
    {0x0e3a, 0x98},
    {0x0b45, 0x06},
    {0x0b47, 0xf0},
    {0x0d30, 0x06},
    {0x0d2f, 0x05},
    {0x0b40, 0x57},
    {0x0b43, 0x00},
    {0x0b41, 0x0c},
    {0x0d31, 0x03},
    {0x0b4f, 0x00},
    {0x0c23, 0x40},
    {0x0e23, 0x1a},
    {0x0e2a, 0x09},
    {0x0e2b, 0xc9},
    {0x0e41, 0x87},
    {0x0e3b, 0xb5},
    {0x0e3a, 0x15},
    {0x0e37, 0x1f},
    {0x0e0f, 0x00},
    {0x0e13, 0x00},
    {0x03bd, 0x40},
    {0x0d41, 0x00},
    {0x0217, 0x02},
    {0x0213, 0x04},
    {0x0219, 0xc2},
    {0x0259, 0x04},
    {0x025a, 0x5e},
    {0x0211, 0x01},
    {0x0340, 0x0d},
    {0x0341, 0x2f},
    {0x0342, 0x03},
    {0x0343, 0xe8},
    {0x0212, 0x14},
    {0x0350, 0x06},
    {0x0348, 0x07},
    {0x0349, 0x88},
    {0x034a, 0x04},
    {0x034b, 0x40},
    {0x0347, 0x00},
    {0x0b0c, 0x00},
    {0x0b0d, 0x02},
    {0x0b0e, 0x07},
    {0x0b0f, 0x8a},
    {0x034e, 0x07},
    {0x034f, 0xa8},
    {0x0004, 0x0f},
    {0x0444, 0x00},
    {0x0038, 0x20},
    {0x0039, 0x20},
    {0x003a, 0x20},
    {0x003b, 0x20},
    {0x0492, 0x00},
    {0x0493, 0x00},
    {0x0070, 0x00},
    {0x0094, 0x07},
    {0x0095, 0x80},
    {0x0096, 0x04},
    {0x0097, 0x38},
    {0x0099, 0x04},
    {0x009b, 0x04},
    {0x0438, 0x0f},
    {0x0439, 0xf0},
    {0x021a, 0x10},
    {0x0476, 0x01},
    {0x0430, 0x23},
    {0x0443, 0x02},
    {0x0038, 0x00},
    {0x0039, 0x00},
    {0x003a, 0x00},
    {0x003b, 0x00},
    {0x0070, 0x80},
    {0x0448, 0x0d},
    {0x0449, 0x0d},
    {0x044a, 0x0d},
    {0x044b, 0x0d},
    {0x044c, 0x74},
    {0x044d, 0x74},
    {0x044e, 0x74},
    {0x044f, 0x74},
    {0x0485, 0x68},
    {0x0d38, 0x07},
    {0x0d39, 0x57},
    {0x0e4e, 0xa9},
    {0x0072, 0x09},
    {0x0073, 0x05},
    {0x0c20, 0x09},
    {0x0c1d, 0x02},
    {0x0c1e, 0x2c},
    {0x0c1f, 0xe6},
    {0x0c19, 0x00},
    {0x0c1a, 0x11},
    {0x0c1b, 0x00},
    {0x0c1c, 0x80},
    {0x0261, 0x13},
    {0x0004, 0x0f},
    {0x0040, 0x2c},
    {0x004c, 0x10},
    {0x004d, 0x40},
    {0x004e, 0xc0},
    {0x0043, 0x03},
    {0x0044, 0x11},
    {0x0045, 0x58},
    {0x0046, 0x57},
    {0x0052, 0x84},
    {0x0053, 0xa0},
    {0x0055, 0x20},
    {0x0152, 0x14},
    /* 0x030e: binning switch - vendor requires 0x00 for full-size
     * output (the 90fps AE table leaves 0x01 behind; commit with
     * 0x0004 like the AE table does) */
    {0x030e, 0x00},
    {0x0004, 0x0f},
    // {0x0100, 0x03},
    // {0x031c, 0x1f},
    // {0x0336, 0x01},
    // {0x0336, 0x00},
    {0x03fe, 0x00},
    {REG_END, 0x00},
};

#endif

static const struct gc20c3_mode supported_modes[] =
{
    {
        .bus_fmt = MEDIA_BUS_FMT_SGRBG10_1X10,
        .width = 960,
        .height = 540,
        .max_fps = {
            .numerator = 10000,
            .denominator = 900000,
        },
        .exp_def = 0x0100,
        .hts_def = 0x01f4, /* 500 */
        .vts_def = 0x0262, /* 610 */
        .xvclk = 27000000,
        .link_freq = 270000000,
        .reg_list = g_gc20c3_960x540_90fps_2lane_reg_table,
        .reg_list_size = ARRAY_SIZE(g_gc20c3_960x540_90fps_2lane_reg_table),
        .stream_on_reg_list = NULL,
        .stream_on_reg_list_size = 0,
        .hdr_mode = NO_HDR,
    },
    {
        .bus_fmt = MEDIA_BUS_FMT_SGRBG10_1X10,
        .width = 1920,
        .height = 1080,
        .max_fps = {
            .numerator = 10000,
            .denominator = 100000,
        },
        .exp_def = 0x0460,
        .hts_def = 0x03e8,
        /* vts 0xd2f = 3375 (10fps), 30fps时为1125(0x465)与kernel
         * vts_min4delay_stream一致; kernel模式按此语义调vts */
        .vts_def = 0x0d2f,
        .xvclk = 24000000,
        .link_freq = 270000000,
        .reg_list = g_gc20c3_1920x1080_30fps_2lane_reg_table,
        .reg_list_size = ARRAY_SIZE(g_gc20c3_1920x1080_30fps_2lane_reg_table),
        .stream_on_reg_list = NULL,
        .stream_on_reg_list_size = 0,
        .hdr_mode = NO_HDR,
    },
};

const struct gc20c3_mode *get_sensor_mode(uint32_t width, uint32_t height,
        uint32_t fmt, uint32_t maxfps, uint32_t hdr_mode)
{
    int i;
    const struct gc20c3_mode *mode;

    for (i = 0; i < (int)ARRAY_SIZE(supported_modes); i++)
    {
        mode = &supported_modes[i];
        if ((width == mode->width) &&
                (height == mode->height) &&
                (fmt == mode->bus_fmt) &&
                (hdr_mode == mode->hdr_mode) &&
                (maxfps == (mode->max_fps.denominator / mode->max_fps.numerator)))
        {
            gc20c3_info("find sensor mode id = %d, w = %d, h = %d, fmt = %d, hdr_mode = %d, maxfps = %d\n",
                        i, width, height, fmt, hdr_mode, maxfps);
            return mode;
        }
    }
    gc20c3_err("not find sensor mode w = %d, h = %d, fmt = %d, hdr_mode = %d, maxfps = %d\n",
               width, height, fmt, hdr_mode, maxfps);
    return RT_NULL;
}

struct gc20c3_ops
{
    ret_err_t (*init)(struct gc20c3_dev *dev);
    ret_err_t (*open)(struct gc20c3_dev *dev, uint16_t oflag);
    ret_err_t (*close)(struct gc20c3_dev *dev);
    ret_err_t (*control)(struct gc20c3_dev *dev, dt_cmd_t cmd, void *arg);
};

static ret_err_t gc20c3_read_reg(struct gc20c3_dev *dev,
                                 uint16_t reg, uint8_t *data)
{
    struct rt_i2c_msg msg[2];
    uint8_t send_buf[2];
    uint8_t recv_buf[1];
    int retry = 10;
    ret_err_t ret;

    RT_ASSERT(dev->i2c_bus != RT_NULL);

    send_buf[0] = ((reg >> 8) & 0xff);
    send_buf[1] = ((reg >> 0) & 0xff);
    msg[0].addr = dev->i2c_addr;
    msg[0].flags = RT_I2C_WR;
    msg[0].len = 2;
    msg[0].buf = send_buf;

    msg[1].addr = dev->i2c_addr;
    msg[1].flags = RT_I2C_RD;
    msg[1].len = 1;
    msg[1].buf = recv_buf;
    while (1)
    {
        ret = rt_i2c_transfer(dev->i2c_bus, msg, 2);
        if (ret == 2)
        {
            *data = recv_buf[0];
            return RET_SYS_EOK;
        }
        else
        {
            gc20c3_err("read reg, retry:%d, reg [0x%04x]\n", retry, reg);
            if (--retry)
                continue;
            else
                return RET_SYS_ERROR;
        }
    }

    return ret;
}

static ret_err_t gc20c3_write_reg(struct gc20c3_dev *dev,
                                  uint16_t reg, uint8_t data)
{
    uint8_t send_buf[3];
    struct rt_i2c_msg msg;
    int ret = 0;
    int retry = 5;

    RT_ASSERT(dev->i2c_bus != RT_NULL);

    send_buf[0] = ((reg >> 8) & 0xff);
    send_buf[1] = ((reg >> 0) & 0xff);
    send_buf[2] = data;

    msg.addr = dev->i2c_addr;
    msg.flags = RT_I2C_WR;
    msg.buf = send_buf;
    msg.len = 3;
    while (1)
    {
        ret = rt_i2c_transfer(dev->i2c_bus, &msg, 1);
        if (ret == 1)
        {
            return RET_SYS_EOK;
        }
        else
        {
            gc20c3_err("write reg, retry:%d, reg [0x%04x]-->0x%02x\n", retry, reg, data);
            if (--retry)
                continue;
            else
            {
                gc20c3_err("write reg, reg [0x%04x]-->0x%02x failed\n", retry, reg, data);
                return RET_SYS_ERROR;
            }
        }
    }
}

#ifndef REG_LIST_CONVERSION_DEBUG
static int gc20c3_write_multiple_reg_continue(struct gc20c3_dev *dev,
        const uint8_t *i2c_data, int len)
{
    uint16_t i;
    struct rt_i2c_bus_device *i2c_bus;
    struct rt_i2c_msg msgs;
    int ret = 0;
    int offset = 0;
    int retry = 10;
    uint16_t addr;

    RT_ASSERT(dev != RT_NULL && i2c_data != RT_NULL);

    i2c_bus = dev->i2c_bus;
    RT_ASSERT(i2c_bus != RT_NULL);

    for (i = 0; i < i2c_data[len - 1];)
    {
        addr = (i2c_data[offset + 1] << 8) | i2c_data[offset + 2];
        if (addr != REG_DELAY)
        {
            msgs.addr = dev->i2c_addr;
            msgs.flags = RT_I2C_WR;
            msgs.buf = (uint8_t *)&i2c_data[offset + 1];
            msgs.len = i2c_data[offset];
            ret = rt_i2c_transfer(i2c_bus, &msgs, 1);

            if (ret != 1)
            {
                gc20c3_err("write multi-regs, retry=%d, addr=0x%02x%02x\n", retry, i2c_data[offset + 1], i2c_data[offset + 2]);
                if (--retry)
                    continue;
                else
                    return RET_SYS_ERROR;
            }
        }
        else
        {
            gc20c3_info("delay %d ms\n", i2c_data[offset + 3]);
            HAL_DelayUs(i2c_data[offset + 3] * 1000);
        }

        offset += (i2c_data[offset] + 1);
        retry = 10;
        i++;
    }
    return RET_SYS_EOK;
}

#else

static ret_err_t gc20c3_write_reg_discontinued(struct gc20c3_dev *dev,
        char *data, uint32_t len)
{
    struct rt_i2c_msg msg;
    int ret = 0;
    int retry = 10;

    RT_ASSERT(dev->i2c_bus != RT_NULL);

    msg.addr = dev->i2c_addr;
    msg.flags = RT_I2C_WR;
    msg.buf = (unsigned char *)data;
    msg.len = len;

    while (1)
    {
        ret = rt_i2c_transfer(dev->i2c_bus, &msg, 1);
        if (ret == 1)
        {
            return RET_SYS_EOK;
        }
        else
        {
            gc20c3_err("write discontinued reg, retry:%d\n", retry);
            if (--retry)
                continue;
            else
                return RET_SYS_ERROR;
        }
    }
}

static void gc20c3_write_multiple_reg(struct gc20c3_dev *dev,
                                      const struct gc20c3_sensor_reg *reg, int len)
{
    uint16_t i;
    struct  rt_i2c_bus_device *i2c_bus;
    int k = 0;
    char *data = rt_malloc(len);
    uint16_t reg_addr;
    int j = 0;
    int cnt = 0;

    RT_ASSERT(dev != RT_NULL && i2c_data != RT_NULL);
    i2c_bus = dev->i2c_bus;
    RT_ASSERT(i2c_bus != RT_NULL);

    for (i = 0;; i++)
    {
        if (reg[i].reg_addr == REG_END)
        {
            if (k > 0)
            {
                cnt++;
                rt_kprintf("0x%x, ", k + 2);
                for (j = 0; j < k + 2; j++)
                    rt_kprintf("0x%02x, ", data[j]);
                rt_kprintf("\n");
                gc20c3_write_reg_discontinued(dev, data, k + 2);
                k = 0;
            }
            break;
        }

        if (reg[i].reg_addr == REG_DELAY)
        {
            if (k > 0)
            {
                cnt++;
                rt_kprintf("0x%x, ", k + 2);
                for (j = 0; j < k + 2; j++)
                    rt_kprintf("0x%02x, ", data[j]);
                rt_kprintf("\n");
                gc20c3_write_reg_discontinued(dev, data, k + 2);
                k = 0;
            }
            HAL_DelayUs(reg[i].val);
        }
        else
        {
            if (k == 0)
            {
                reg_addr = reg[i].reg_addr;
                data[0] = ((reg_addr >> 8) & 0xff);
                data[1] = ((reg_addr >> 0) & 0xff);
                data[2] = reg[i].val;
                k++;
            }
            else
            {
                if ((reg[i - 1].reg_addr + 1) == reg[i].reg_addr)
                {
                    data[k + 2] = reg[i].val;
                    k++;
                    // rt_kprintf(">>>k %d, addr %04x\n", k, reg[i].reg_addr);
                }
                else
                {
                    cnt++;
                    rt_kprintf("0x%x, ", k + 2);
                    for (j = 0; j < k + 2; j++)
                        rt_kprintf("0x%02x, ", data[j]);
                    rt_kprintf("\n");
                    gc20c3_write_reg_discontinued(dev, data, k + 2);
                    reg_addr = reg[i].reg_addr;
                    data[0] = ((reg_addr >> 8) & 0xff);
                    data[1] = ((reg_addr >> 0) & 0xff);
                    data[2] = reg[i].val;
                    k = 1;
                }
            }
        }
    }
    rt_kprintf("0x%x,\n", cnt);
}

static void rk_continuous_reg_dump(struct gc20c3_dev *dev)
{
    int id = 0;

    for (id = 0; id < sizeof(supported_modes) / sizeof(supported_modes[0]); id++)
    {
        gc20c3_info("id: %d, width: %d, height: %d\n",
                    id, supported_modes[id].width, supported_modes[id].height);
        gc20c3_write_multiple_reg((struct gc20c3_dev *)dev,
                                  supported_modes[id].reg_list,
                                  supported_modes[id].reg_list_size);
    }
}
#endif

static void gc20c3_get_gain_reg(int *line, uint32_t *tol_dig_gain, uint32_t gain)
{
    int total;
    if (gain < 64)
        gain = 64;

    total = sizeof(gain_level_table) / sizeof(uint32_t) - 1;
    for (*line = 0; *line < total; (*line)++)
    {
        if (gain_level_table[*line] <= gain &&
                gain < gain_level_table[*line + 1])
            break;
    }

    *tol_dig_gain = (gain * 1024 / gain_level_table[*line]);
    if (*line >= total)
        *line = total - 1;
}

static ret_err_t rk_gc20c3_set_expval(struct gc20c3_dev *dev, struct rk_camera_exp_val *exp)
{
    ret_err_t ret = RET_SYS_EOK;
    uint32_t l_exp_time, gain, tol_dig_gain = 0;
    int line;
    struct rk_camera_device *camera = (struct rk_camera_device *)&dev->parent;

    RT_ASSERT(dev != RT_NULL);

    rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
    /* align with drv_sc200ai.c dual-camera handling: the assist camera
     * always gets its exposure written, only the main camera records
     * the exposure while not streaming */
    if (strcmp(camera->name, RK_ISP_ASSIST_SUBDEV_NAME) &&
        !dev->has_init_exp && !dev->streaming)
    {
        dev->init_exp = *exp;
        dev->has_init_exp = true;
        gc20c3_dbg("gc20c3 don't stream, record exp for hdr!\n");
        rt_mutex_release(&dev->mutex_lock);
        return ret;
    }

    l_exp_time = exp->reg_time[0];
    gain = exp->reg_gain[0];

    if (l_exp_time < GC20C3_EXP_MIN)
        l_exp_time = GC20C3_EXP_MIN;
    gc20c3_dbg("gc20c3: exp req: L_exp: 0x%x, 0x%x\n",
               l_exp_time, gain);
    ret = gc20c3_write_reg(dev, GC20C3_REG_EXPOSURE_H,
                           (uint8_t)(l_exp_time >> 8));
    ret |= gc20c3_write_reg(dev, GC20C3_REG_EXPOSURE_L,
                            (uint8_t)(l_exp_time & 0xff));

    gc20c3_get_gain_reg(&line, &tol_dig_gain, gain);
    gc20c3_dbg("gain: %d, line: %d tol_dig_gain: %d\n",  gain, line, tol_dig_gain);

    //again
    ret |= gc20c3_write_reg(dev, 0x0d04, gain_reg_val_table[line][0]);
    ret |= gc20c3_write_reg(dev, 0x0d05, gain_reg_val_table[line][1]);
    ret |= gc20c3_write_reg(dev, 0x0e36, gain_reg_val_table[line][2]);
    ret |= gc20c3_write_reg(dev, 0x0e39, gain_reg_val_table[line][3]);
    ret |= gc20c3_write_reg(dev, 0x04a8, gain_reg_val_table[line][4]);
    ret |= gc20c3_write_reg(dev, 0x04a9, gain_reg_val_table[line][5]);
    ret |= gc20c3_write_reg(dev, 0x0052, gain_reg_val_table[line][6]);

    //dgain
    ret |= gc20c3_write_reg(dev, 0x0474, (tol_dig_gain >> 8) & 0xff);
    ret |= gc20c3_write_reg(dev, 0x0475, tol_dig_gain & 0xff);
    rt_mutex_release(&dev->mutex_lock);
    return ret;
}

static ret_err_t rk_gc20c3_set_vts(struct gc20c3_dev *dev, uint32_t dst_vts)
{
    ret_err_t ret = RET_SYS_ENOSYS;
    RT_ASSERT(dev != RT_NULL);

    gc20c3_dbg("(%s) set vts: 0x%x \n", __FUNCTION__, dst_vts);
    dev->dst_mode->vts_def = dst_vts;

    ret = gc20c3_write_reg(dev, GC20C3_REG_VTS_H,
                           (uint8_t)(dst_vts >> 8));
    ret |= gc20c3_write_reg(dev, GC20C3_REG_VTS_L,
                            (uint8_t)(dst_vts & 0xff));
    return ret;
}

static ret_err_t rk_gc20c3_set_flip_mirror(struct gc20c3_dev *dev, uint32_t flip)
{
    ret_err_t ret = RET_SYS_ENOSYS;
    uint8_t val = 0;
    uint8_t otp_val = 0, ops_val = 0;

    RT_ASSERT(dev != RT_NULL);
    otp_val = 0x60;
    gc20c3_dbg("set_flip_mirror enter, flip=%d tick:%u\n", flip, rt_tick_get());

    ret  = gc20c3_read_reg(dev, GC20C3_FLIP_MIRROR_REG, &val);
    ret |= gc20c3_read_reg(dev, GC20C3_OTP_MIRROR_FLIP_REG, &ops_val);

    gc20c3_dbg("flip 0x%x, reg val 0x%x\n", flip, val);
    // according to the input parameter to set the mirror and flip operation
    val &= ~(GC20C3_MIRROR_BIT_MASK | GC20C3_FLIP_BIT_MASK);
    val |= flip;

    // write new flip_mirror register value
    ret = gc20c3_write_reg(dev, GC20C3_FLIP_MIRROR_REG, val);
    if (ret)
    {
        gc20c3_err("write flip_mirror reg failed\n");
        return ret;
    }

    // set otp mirror flip
    if (flip & GC20C3_FLIP_BIT_MASK)
        otp_val |= 0x02;
    if (flip & GC20C3_MIRROR_BIT_MASK)
        otp_val |= 0x01;

    gc20c3_dbg("otp val: %d\n", otp_val);

    /* 0x022c 已按 [1:0]=flip 位写入(上方 val), 不再覆盖写 0x01/0x00:
     * 硬编码会清掉 bit1(flip), 与寄存器表 H+V=11 不符 */

    if (flip & 0x3)
    {
        ret = gc20c3_write_reg(dev, GC20C3_FLIP_MIR_MOD_REG, 0x05);
    }
    else if (flip & 0x2)
    {
        ret = gc20c3_write_reg(dev, GC20C3_FLIP_MIR_MOD_REG, 0x02);
    }
    else if (flip & 0x1)
    {
        ret = gc20c3_write_reg(dev, GC20C3_FLIP_MIR_MOD_REG, 0x05);
    }
    else
    {
        ret = gc20c3_write_reg(dev, GC20C3_FLIP_MIR_MOD_REG, 0x00);
    }
    gc20c3_dbg("set_flip_mirror done, reg=0x%x tick:%u\n", val, rt_tick_get());

    //otp autoload normal
    ret |= gc20c3_write_reg(dev, 0x0a67, 0x80);
    ret |= gc20c3_write_reg(dev, 0x0a98, 0x04);
    ret |= gc20c3_write_reg(dev, 0x05be, 0x00);
    ret |= gc20c3_write_reg(dev, 0x05a9, 0x01);
    ret |= gc20c3_write_reg(dev, 0x0a70, 0x03);
    ret |= gc20c3_write_reg(dev, 0x0a73, otp_val);
    ret |= gc20c3_write_reg(dev, 0x0a5a, 0x80);

    HAL_DelayUs(500);

    ret |= gc20c3_write_reg(dev, 0x05be, 0x01);
    ret |= gc20c3_write_reg(dev, 0x0a70, 0x00);
    ret |= gc20c3_write_reg(dev, 0x0080, 0x02);
    ret |= gc20c3_write_reg(dev, 0x0a67, 0x00);
    return ret;
}

static void gc20c3_stream_on(struct gc20c3_dev *dev)
{
    gc20c3_dbg("stream_on enter tick:%u\n", rt_tick_get());
    RT_ASSERT(dev != RT_NULL);

    rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
#ifndef REG_LIST_CONVERSION_DEBUG
    gc20c3_write_multiple_reg_continue((struct gc20c3_dev *)dev, dev->cur_mode->reg_list, dev->cur_mode->reg_list_size);
#endif
#ifndef RT_USING_CAM_STREAM_ON_LATE
    if (dev->has_init_exp)
    {
        rt_mutex_release(&dev->mutex_lock);
        rk_gc20c3_set_expval(dev, &dev->init_exp);
        rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
    }
    rk_gc20c3_set_flip_mirror(dev, dev->flip);
    gc20c3_write_reg(dev, GC20C3_REG_CTRL_MODE, GC20C3_MODE_STREAMING);
    /* gc20c3_write_multiple_reg_continue((struct gc20c3_dev *)dev, dev->cur_mode->stream_on_reg_list, dev->cur_mode->stream_on_reg_list_size); */
    dev->streaming = true;
#endif
    rt_mutex_release(&dev->mutex_lock);
    gc20c3_dbg("stream_on exit tick:%u\n", rt_tick_get());
}

static void gc20c3_stream_on_late(struct gc20c3_dev *dev)
{
    gc20c3_dbg("stream_on_late enter tick:%u\n", rt_tick_get());
    RT_ASSERT(dev != RT_NULL);

    rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
    if (dev->has_init_exp)
    {
        rt_mutex_release(&dev->mutex_lock);
        rk_gc20c3_set_expval(dev, &dev->init_exp);
        rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
    }

    gc20c3_dbg("stream_on_late set reg 0x031c, 0x1f, 0x0336, 0x01, 0x0336, 0x00\n");
    gc20c3_write_reg(dev, 0x031c, 0x1f);
    gc20c3_write_reg(dev, 0x0336, 0x01);
    gc20c3_write_reg(dev, 0x0336, 0x00);
    rk_gc20c3_set_flip_mirror(dev, dev->flip);
    gc20c3_write_reg(dev, GC20C3_REG_CTRL_MODE, GC20C3_MODE_STREAMING);
#ifndef REG_LIST_CONVERSION_DEBUG
    // gc20c3_write_multiple_reg_continue((struct gc20c3_dev *)dev, g_gc20c3_otp_regs,
    //                                    ARRAY_SIZE(g_gc20c3_otp_regs));
#endif
    rt_mutex_release(&dev->mutex_lock);
    dev->streaming = true;
    gc20c3_dbg("stream_on_late exit tick:%u\n", rt_tick_get());
}

static void gc20c3_stream_off(struct gc20c3_dev *dev)
{
    struct  rt_i2c_bus_device *i2c_bus;
    gc20c3_dbg("stream off\n");
    RT_ASSERT(dev != RT_NULL);

    i2c_bus = dev->i2c_bus;
    if (i2c_bus)
    {
        rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
        gc20c3_write_reg(dev, GC20C3_REG_CTRL_MODE, GC20C3_MODE_SW_STANDBY);
        rt_mutex_release(&dev->mutex_lock);
    }
    else
    {
        gc20c3_err("not find out i2c bus!\n");
    }
    dev->streaming = false;
}

ret_err_t rk_gc20c3_init(struct rk_camera_device *dev)
{
    ret_err_t ret = RET_SYS_EOK;
    struct gc20c3_dev *gc20c3;

    gc20c3 = (struct gc20c3_dev *)dev;
    struct rk_camera_device *camera = (struct rk_camera_device *)&gc20c3->parent;
#ifdef REG_LIST_CONVERSION_DEBUG
    rk_continuous_reg_dump(gc20c3);
#endif
    if (gc20c3)
    {
        camera->info.mbus_fmt.width = gc20c3->cur_mode->width;
        camera->info.mbus_fmt.height = gc20c3->cur_mode->height;
        camera->info.mbus_fmt.pixelcode = gc20c3->cur_mode->bus_fmt;
        camera->info.mbus_fmt.field = 0;
        camera->info.mbus_fmt.colorspace = 0;
        camera->info.mbus_config.linked_freq = gc20c3->cur_mode->link_freq;;
        camera->info.mbus_config.mbus_type = CAMERA_MBUS_CSI2_DPHY;
        if (gc20c3->lanes == 4)
            camera->info.mbus_config.flags = MEDIA_BUS_FLAGS_CSI2_LVDS_LANES_4 |
                                             MEDIA_BUS_FLAGS_CSI2_LVDS_CLOCK_MODE_CONTIN;
        else if (gc20c3->lanes == 2)
            camera->info.mbus_config.flags = MEDIA_BUS_FLAGS_CSI2_LVDS_LANES_2 |
                                             MEDIA_BUS_FLAGS_CSI2_LVDS_CLOCK_MODE_CONTIN;
        camera->info.hdr_mode = gc20c3->cur_mode->hdr_mode;

        gc20c3->i2c_bus = (struct rt_i2c_bus_device *)rt_device_find(gc20c3->i2c_name);
        if (!gc20c3->i2c_bus)
        {
            gc20c3_dbg("not find i2c source 2:%s !!!\n",
                       gc20c3->i2c_name);
            return RET_SYS_ENOSYS;
        }
        else
        {
            gc20c3_dbg("s0 find i2c_bus:%s\n", gc20c3->i2c_name);
        }
    }
    else
    {
        gc20c3_err("not gc20c3 init\n");
        ret = RET_SYS_ENOSYS;
    }
    return ret;
}

static ret_err_t rk_gc20c3_open(struct rk_camera_device *dev, rt_uint16_t oflag)
{
    ret_err_t ret = RET_SYS_EOK;
    RT_ASSERT(dev != RT_NULL);
    return ret;
}

ret_err_t rk_GC20C3_close(struct rk_camera_device *dev)
{
    ret_err_t ret = RET_SYS_EOK;
    RT_ASSERT(dev != RT_NULL);
    return ret;
}

static ret_err_t rk_gc20c3_get_expinf(struct gc20c3_dev *dev, struct rk_camera_exp_info *exp)
{
    ret_err_t ret = RET_SYS_EOK;
    const struct gc20c3_mode *mode;
    RT_ASSERT(dev != RT_NULL);
    mode = dev->cur_mode;
    exp->width = mode->width;
    exp->height = mode->height;
    exp->hts = mode->hts_def;
    exp->vts = mode->vts_def;
    exp->pix_clk = (uint64_t)exp->hts * (uint64_t)exp->vts * (uint64_t)mode->max_fps.denominator /
                   (uint64_t)mode->max_fps.numerator;
    exp->time_valid_delay = dev->time_valid_delay;
    exp->gain_valid_delay = dev->gain_valid_delay;
    exp->dst_width = dev->dst_mode->width;
    exp->dst_height = dev->dst_mode->height;
    exp->dst_hts = dev->dst_mode->hts_def;
    exp->dst_vts = dev->dst_mode->vts_def;
    exp->dst_pix_clk = (uint64_t)exp->dst_hts * (uint64_t)exp->dst_vts *
                       (uint64_t)dev->dst_mode->max_fps.denominator /
                       (uint64_t)dev->dst_mode->max_fps.numerator;
    return ret;
}

static ret_err_t rk_gc20c3_get_intput_fmt(struct gc20c3_dev *dev, struct rk_camera_mbus_framefmt *mbus_fmt)
{
    ret_err_t ret = RET_SYS_EOK;
    const struct gc20c3_mode *mode;

    RT_ASSERT(dev != RT_NULL);

    mode = dev->cur_mode;
    mbus_fmt->width = mode->width;
    mbus_fmt->height = mode->height;
    mbus_fmt->field = 0;
    mbus_fmt->pixelcode = mode->bus_fmt;
    return ret;
}

static ret_err_t rk_gc20c3_set_intput_fmt(struct gc20c3_dev *dev, struct rk_camera_mbus_framefmt *mbus_fmt)
{
    ret_err_t ret = RET_SYS_EOK;
    const struct gc20c3_mode *mode = RT_NULL;
    struct rk_camera_device *camera = NULL;
    int i;
    bool is_find_fmt = false;

    RT_ASSERT(dev != RT_NULL);
    camera = (struct rk_camera_device *)&dev->parent;

    gc20c3_info("set format: width %d, height %d\n",
                mbus_fmt->width, mbus_fmt->height);

    if ((mbus_fmt->width == dev->dst_mode->width) &&
            (mbus_fmt->height == dev->dst_mode->height))
    {
        mode = dev->dst_mode;
        is_find_fmt = true;
    }
    else
    {
        for (i = 0; i < (int)ARRAY_SIZE(supported_modes); i++)
        {
            mode = &supported_modes[i];
            if ((mbus_fmt->width == mode->width) &&
                    (mbus_fmt->height == mode->height))
            {
                is_find_fmt = true;
                break;
            }
        }
    }

    /* align with drv_sc200ai.c dual-camera handling: the assist camera
     * always rewrites the register table, the main camera only when the
     * resolution actually changes */
    if (is_find_fmt)
    {
        if ((mode->width != dev->cur_mode->width) ||
                !strcmp(camera->name, RK_ISP_ASSIST_SUBDEV_NAME))
        {
            dev->cur_mode = mode;
            camera->info.mbus_config.linked_freq = dev->cur_mode->link_freq;
            camera->info.mbus_fmt.pixelcode = dev->cur_mode->bus_fmt;
            gc20c3_info("switch to dst fmt, dst_width %d, dst_height %d dst_fps %d, hdr: %d, dst_vts: 0x%x\n",
                        dev->cur_mode->width, dev->cur_mode->height,
                        dev->cur_mode->max_fps.denominator / dev->cur_mode->max_fps.numerator,
                        dev->cur_mode->hdr_mode, dev->cur_mode->vts_def);

            /* 流中不写表: 时序本就不 latch, 表内默认值反而清掉 0x022c(flip)
             * 等即时生效寄存器, 补写又需帧边界锁存(前两帧不翻转根因)。
             * 表+flip 只在 standby 态写; 流中仅记账, 实际切换由停流后的
             * switch resolution 路径(standby)完成 */
            if (!dev->streaming)
            {
                rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);

#ifndef REG_LIST_CONVERSION_DEBUG
                gc20c3_write_multiple_reg_continue((struct gc20c3_dev *)dev, dev->cur_mode->reg_list,
                                                   dev->cur_mode->reg_list_size);
#endif
                ret = rk_gc20c3_set_flip_mirror(dev, dev->flip);
                rt_mutex_release(&dev->mutex_lock);
            }
            else
            {
                gc20c3_dbg("streaming, defer table+flip write, tick:%u\n", rt_tick_get());
            }
        }
    }

    return ret;
}

static rt_err_t rk_gc20c3_match_dst_config(struct gc20c3_dev *dev, struct rk_camera_dst_config *dst_config)
{
    ret_err_t ret = RET_SYS_ENOSYS;
    const struct gc20c3_mode *mode;
    int i, cur_fps, dst_fps, cur_vts, dst_vts;

    RT_ASSERT(dev != RT_NULL);

    dst_fps = dst_config->cam_fps_denominator / dst_config->cam_fps_numerator;
    dev->flip = dst_config->cam_mirror_flip;

    gc20c3_info("cur resulotion, width %d, height %d, fps %d!\n",
                dev->cur_mode->width, dev->cur_mode->height,
                dev->cur_mode->max_fps.denominator / dev->cur_mode->max_fps.numerator);
    //match current resolution config, by width/height only (align with drv_sc200ai.c)
    for (i = 0; i < (int)ARRAY_SIZE(supported_modes); i++)
    {
        mode = &supported_modes[i];
        if ((dst_config->width == mode->width) &&
                (dst_config->height == mode->height))
        {
            dev->dst_mode = (struct gc20c3_mode *)mode;
            ret = RET_SYS_EOK;
            gc20c3_info("find dst resolution, width %d, height %d, fps %d!\n",
                        dev->dst_mode->width, dev->dst_mode->height,
                        dev->dst_mode->max_fps.denominator / dev->dst_mode->max_fps.numerator);
            break;
        }
    }
    if (i == (int)ARRAY_SIZE(supported_modes))
    {
        gc20c3_err("not find match resolution\n");
        return RET_SYS_EINVAL;
    }

    cur_fps = dev->dst_mode->max_fps.denominator / dev->dst_mode->max_fps.numerator;
    cur_vts = dev->dst_mode->vts_def;
    //match fps config
    if (cur_fps == dst_fps)
        return RET_SYS_EOK;
    if (dst_fps > cur_fps)
    {
        gc20c3_err("dst fps is larger than cur fps\n");
        return RET_SYS_EINVAL;
    }

    dst_vts = cur_fps * cur_vts / dst_fps;
    dev->dst_mode->max_fps.denominator = dst_config->cam_fps_denominator;
    dev->dst_mode->max_fps.numerator = dst_config->cam_fps_numerator;
    dev->dst_mode->vts_def = dst_vts;

    return ret;
}

static void gc20c3_quick_stream(struct gc20c3_dev *dev, int on)
{
    gc20c3_dbg("quick stream enter tick:%u\n", rt_tick_get());

    rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);

    if (on)
    {
        gc20c3_write_reg(dev, GC20C3_REG_CTRL_MODE, GC20C3_MODE_STREAMING);
    }
    else
    {
        gc20c3_write_reg(dev, GC20C3_REG_CTRL_MODE, GC20C3_MODE_SW_STANDBY);
    }
    rt_mutex_release(&dev->mutex_lock);
    dev->streaming = true;
    gc20c3_dbg("quick stream exit tick:%u\n", rt_tick_get());
}

ret_err_t rk_gc20c3_control(struct rk_camera_device *dev,
                            int cmd,
                            void *args)
{
    ret_err_t ret = RET_SYS_EOK;
    struct gc20c3_dev *gc20c3;
    RT_ASSERT(dev != RT_NULL);
    gc20c3 = (struct gc20c3_dev *)dev;
    // gc20c3_info("tag2\n");
    switch (cmd)
    {
    case RK_DEVICE_CTRL_DEVICE_INIT:
    {
        // gc20c3_info("tag3\n");
        ret = rk_gc20c3_init(dev);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_STREAM_ON:
    {
        // gc20c3_info("tag4\n");
        gc20c3_stream_on(gc20c3);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_STREAM_OFF:
    {
        // gc20c3_info("tag5\n");
        gc20c3_stream_off(gc20c3);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_GET_EXP_INF:
    {
        ret = rk_gc20c3_get_expinf(gc20c3, (struct rk_camera_exp_info *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_SET_EXP_VAL:
    {
        ret = rk_gc20c3_set_expval(gc20c3, (struct rk_camera_exp_val *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_SET_VTS_VAL:
    {
        ret = rk_gc20c3_set_vts(gc20c3, *(uint32_t *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_GET_FORMAT:
    {
        ret = rk_gc20c3_get_intput_fmt(gc20c3, (struct rk_camera_mbus_framefmt *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_SET_FORMAT:
    {
        // gc20c3_info("tag6\n");
        ret = rk_gc20c3_set_intput_fmt(gc20c3, (struct rk_camera_mbus_framefmt *)args);
    }
    break;
    case RK_DEVICE_CTRL_CID_MATCH_CAM_CONFIG:
    {
        // gc20c3_info("tag7\n");
        ret = rk_gc20c3_match_dst_config(gc20c3, (struct rk_camera_dst_config *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_SET_FLIPMIRROR:
    {
        ret = rk_gc20c3_set_flip_mirror(gc20c3, *(uint32_t *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_STREAM_ON_LATE:
    {
        // gc20c3_info("tag8\n");
        gc20c3_stream_on_late(gc20c3);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_QUICK_STREAM:
    {
        gc20c3_quick_stream(gc20c3, *(int *)args);
    }
    break;
    default:
        gc20c3_dbg("(%s) exit CMD %d\n", __FUNCTION__, cmd);
        break;
    }
    return ret;
}

struct rk_camera_ops rk_gc20c3_ops =
{
    rk_gc20c3_init,
    rk_gc20c3_open,
    NULL,
    rk_gc20c3_control
};

static int rk_gc20c3_check_sensor_id(struct gc20c3_dev *dev)
{
    ret_err_t ret = RT_EOK;
    uint16_t id = 0;
    uint8_t reg_h = 0, reg_l = 0;

    ret  = gc20c3_read_reg(dev, GC20C3_REG_CHIP_ID_H, &reg_h);
    ret |= gc20c3_read_reg(dev, GC20C3_REG_CHIP_ID_L, &reg_l);

    id = (((reg_h << 8) & 0xff00) | (reg_l & 0xff));
    if (id != CHIP_ID)
    {
        gc20c3_err("Unexpected sensor id(0x%04x), ret(%d)\n", id, ret);
        return RT_EINVAL;
    }

    gc20c3_info("Detected GC20C3 (0x%04x) sensor\n", id);
    return ret;
}

int rk_camera_gc20c3_init(void)
{
    ret_err_t ret = RET_SYS_EOK;
    const struct camera_board_desc *gc20c3_desc;

    gc20c3_info("=========== gc20c3 dual-cam driver init ===========\n");

    for (gc20c3_desc = camera_gc20c3; gc20c3_desc->i2c_addr != 0; gc20c3_desc++)
    {
        struct gc20c3_dev *instance;
        struct rk_camera_device *camera;

        gc20c3_info("probe gc20c3 desc: i2c_addr=0x%02x, isp_subdev=%s\n",
                    gc20c3_desc->i2c_addr, gc20c3_desc->isp_subdev_name);

        instance = rt_malloc(sizeof(struct gc20c3_dev));
        if (!instance)
        {
            gc20c3_err("malloc gc20c3 failed\n");
            return -RT_ENOMEM;
        }
        rt_memset(instance, 0, sizeof(struct gc20c3_dev));
        camera = &instance->parent;
        camera->ops = &rk_gc20c3_ops;

        rt_memcpy(instance->name, gc20c3_desc->isp_subdev_name, RK_CAMERA_DEVICE_NAME_SIZE);
        rt_memcpy(instance->i2c_name, gc20c3_desc->i2c_bus, RK_CAMERA_I2C_NAME_SIZE);

        instance->i2c_bus = (struct rt_i2c_bus_device *)rt_device_find(instance->i2c_name);
        if (instance->i2c_bus == RT_NULL)
        {
            gc20c3_err("can't find i2c bus:%s\n", instance->i2c_name);
            rt_free(instance);
            continue;
        }

        instance->supported_modes = supported_modes;
        instance->modes_num = ARRAY_SIZE(supported_modes);

        instance->cur_mode = get_sensor_mode(gc20c3_desc->width, gc20c3_desc->height,
                                             gc20c3_desc->pixelcode, gc20c3_desc->maxfps,
                                             gc20c3_desc->hdr_mode);
        if (instance->cur_mode == RT_NULL)
            instance->cur_mode = &instance->supported_modes[0];
        instance->pdst_mode = get_sensor_mode(gc20c3_desc->dst_width, gc20c3_desc->dst_height,
                                              gc20c3_desc->dst_pixelcode, gc20c3_desc->dst_maxfps,
                                              gc20c3_desc->dst_hdr_mode);
        if (instance->pdst_mode == RT_NULL)
            instance->pdst_mode = &instance->supported_modes[1];
        instance->dst_mode = (struct gc20c3_mode *)instance->pdst_mode;
        instance->time_valid_delay = gc20c3_desc->time_valid_delay;
        instance->gain_valid_delay = gc20c3_desc->gain_valid_delay;
        instance->i2c_addr = gc20c3_desc->i2c_addr;
        instance->lanes = gc20c3_desc->lanes;
        instance->mclk_id = gc20c3_desc->mclk_id;
        instance->mclk_out_gate_id = gc20c3_desc->mclk_out_gate_id;
        instance->flip = 0;

        if (gc20c3_desc->rst_gpio.gpio_group)
        {
            gc20c3_dbg("set reset gpio, rst_active=%d\n", gc20c3_desc->rst_active);
            HAL_GPIO_SetPinDirection((struct GPIO_REG *)gc20c3_desc->rst_gpio.gpio_group,
                                     gc20c3_desc->rst_gpio.gpio_pin,
                                     GPIO_OUT);
            HAL_GPIO_SetPinLevel((struct GPIO_REG *)gc20c3_desc->rst_gpio.gpio_group,
                                 gc20c3_desc->rst_gpio.gpio_pin,
                                 gc20c3_desc->rst_active);
        }

        HAL_DelayUs(1000);

        if (gc20c3_desc->pwdn_gpio.gpio_group)
        {
            HAL_GPIO_SetPinDirection((struct GPIO_REG *)gc20c3_desc->pwdn_gpio.gpio_group,
                                     gc20c3_desc->pwdn_gpio.gpio_pin,
                                     GPIO_OUT);
            HAL_GPIO_SetPinLevel((struct GPIO_REG *)gc20c3_desc->pwdn_gpio.gpio_group,
                                 gc20c3_desc->pwdn_gpio.gpio_pin,
                                 gc20c3_desc->pwdn_active);
        }

        if (gc20c3_desc->mclk_out_gate_id && gc20c3_desc->mclk_id)
        {
            clk_set_rate(gc20c3_desc->mclk_id, instance->cur_mode->xvclk);
            HAL_CRU_ClkEnable(gc20c3_desc->mclk_id ? gc20c3_desc->mclk_out_gate_id : 0);
        }

        rt_mutex_init(&instance->mutex_lock, "GC20C3_mutex", RT_IPC_FLAG_FIFO);
        RT_ASSERT(rt_object_get_type(&instance->mutex_lock.parent.parent) == RT_Object_Class_Mutex);
        camera->i2c_bus = instance->i2c_bus;
        rt_memcpy(camera->name, instance->name, RK_CAMERA_DEVICE_NAME_SIZE);
        ret = rk_camera_register(camera, camera->name, instance);
        if (ret)
        {
            gc20c3_err("regster failed\n");
            rt_free(instance);
            continue;
        }

        rk_gc20c3_check_sensor_id(instance);
    }

    return ret;
}


#if defined(__RT_THREAD__)
INIT_DEVICE_EXPORT(rk_camera_gc20c3_init);
#ifdef RT_USING_FINSH
#include <finsh.h>
#endif
#endif
#endif
