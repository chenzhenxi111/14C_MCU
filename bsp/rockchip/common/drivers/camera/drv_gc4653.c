/**
 * Copyright (c) 2024 Rockchip Electronic Co.,Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 ******************************************************************************
 * @file    drv_gc4653.c
 * @version V0.0.2
 *
 * Change Logs:
 * 2024-04-19     Chujing zhou, Add Sensor Driver
 * 2024-12-30     Chad Ma, fit to rv1103b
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

#ifdef RT_USING_GC4653

#define GC4653_DEBUG_PRT 1

#if GC4653_DEBUG_PRT
#include <stdio.h>
#define gc4653_dbg(fmt, args...)         rt_kprintf("[GC4653] " fmt "", ##args)
#else
#define gc4653_dbg(fmt, args...)
#endif

#define gc4653_info(fmt, args...)        rt_kprintf("[GC4653] "fmt"", ##args)
#define gc4653_err(fmt, args...)         rt_kprintf("[GC4653] ERR "fmt"", ##args)

#define CHIP_ID                     0x4653
#define GC4653_REG_CHIP_ID_H        0x03f0
#define GC4653_REG_CHIP_ID_L        0x03f1

#define GC4653_REG_CTRL_MODE        0x100
#define GC4653_MODE_SW_STANDBY      0x00
#define GC4653_MODE_STREAMING       0x09

#define GC4653_REG_EXPOSURE_H       0x0202
#define GC4653_REG_EXPOSURE_L       0x0203
#define GC4653_EXPOSURE_MIN         4
#define GC4653_EXPOSURE_STEP        1
#define GC4653_EXP_MIN              1
#define GC4653_VTS_MAX              0x7fff

#define GC4653_GAIN_MIN             64
#define GC4653_GAIN_MAX             0xffff
#define GC4653_GAIN_STEP            1
#define GC4653_GAIN_DEFAULT         256

#define GC4653_FLIP_MIRROR_REG      0x0101
#define GC4653_FLIP_MIRROR_REG_1    0x0d15 // todo

#define GC4653_REG_VTS_H            0x0340
#define GC4653_REG_VTS_L            0x0341
// #define GC4653_REG_VTS_H 0x0000
// #define GC4653_REG_VTS_L 0x0001

#define GC4653_FETCH_MIRROR(VAL, ENABLE)     (ENABLE ? VAL | 0x01 : VAL & 0xfe)
#define GC4653_FETCH_FLIP(VAL, ENABLE)       (ENABLE ? VAL | 0x02 : VAL & 0xfd)
#define REG_END                      (0x0)
#define REG_DELAY                    (0xff)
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

struct gc4653_sensor_reg
{
    uint16_t reg_addr;
    uint8_t val;
} __attribute__((__packed__));

struct gc4653_mode
{
    struct v4l2_fract max_fps;
    uint16_t bus_fmt;
    uint16_t width;
    uint16_t height;
    uint16_t hts_def;
    uint16_t vts_def;
    uint16_t exp_def;
    uint32_t xvclk;
    uint32_t link_freq;
#ifndef REG_LIST_CONVERSION_DEBUG
    const uint8_t *reg_list;
    const uint8_t *stream_on_reg_list;
#else
    const struct gc4653_sensor_reg *reg_list;
    const struct gc4653_sensor_reg *stream_on_reg_list;
#endif
    const int reg_list_size;
    const int stream_on_reg_list_size;
    uint8_t hdr_mode;
} __attribute__((__packed__));

#pragma pack(1)
struct gc4653_dev
{
    struct rk_camera_device parent;
    char name[RK_CAMERA_DEVICE_NAME_SIZE];
    uint8_t time_valid_delay;
    uint8_t gain_valid_delay;
    char i2c_name[RK_CAMERA_I2C_NAME_SIZE];
    struct rt_i2c_bus_device *i2c_bus;
    uint8_t i2c_addr;
    uint8_t flip;
    struct rt_mutex mutex_lock;
    struct rk_camera_exp_val init_exp;
    uint8_t modes_num;
    const struct gc4653_mode *supported_modes;
    const struct gc4653_mode *cur_mode;
    const struct gc4653_mode *pdst_mode;
    struct gc4653_mode dst_mode;
    bool has_init_exp;
    bool streaming;
};
#pragma pack()

typedef struct gc4653_dev *rt_gc4653_dev_t;

static struct gc4653_dev g_gc4653;

static const uint32_t reg_val_table_liner[26][7] =
{
    {0x00,  0x00,  0x01,  0x00,  0x30,  0x1e,  0x5C},
    {0x20,  0x00,  0x01,  0x0B,  0x30,  0x1e,  0x5C},
    {0x01,  0x00,  0x01,  0x19,  0x30,  0x1d,  0x5B},
    {0x21,  0x00,  0x01,  0x2A,  0x30,  0x1e,  0x5C},
    {0x02,  0x00,  0x02,  0x00,  0x30,  0x1e,  0x5C},
    {0x22,  0x00,  0x02,  0x17,  0x30,  0x1d,  0x5B},
    {0x03,  0x00,  0x02,  0x33,  0x20,  0x16,  0x54},
    {0x23,  0x00,  0x03,  0x14,  0x20,  0x17,  0x55},
    {0x04,  0x00,  0x04,  0x00,  0x20,  0x17,  0x55},
    {0x24,  0x00,  0x04,  0x2F,  0x20,  0x19,  0x57},
    {0x05,  0x00,  0x05,  0x26,  0x20,  0x19,  0x57},
    {0x25,  0x00,  0x06,  0x28,  0x20,  0x1b,  0x59},
    {0x0c,  0x00,  0x08,  0x00,  0x20,  0x1d,  0x5B},
    {0x2C,  0x00,  0x09,  0x1E,  0x20,  0x1f,  0x5D},
    {0x0D,  0x00,  0x0B,  0x0C,  0x20,  0x21,  0x5F},
    {0x2D,  0x00,  0x0D,  0x11,  0x20,  0x24,  0x62},
    {0x1C,  0x00,  0x10,  0x00,  0x20,  0x26,  0x64},
    {0x3C,  0x00,  0x12,  0x3D,  0x18,  0x2a,  0x68},
    {0x5C,  0x00,  0x16,  0x19,  0x18,  0x2c,  0x6A},
    {0x7C,  0x00,  0x1A,  0x22,  0x18,  0x2e,  0x6C},
    {0x9C,  0x00,  0x20,  0x00,  0x18,  0x32,  0x70},
    {0xBC,  0x00,  0x25,  0x3A,  0x18,  0x35,  0x73},
    {0xDC,  0x00,  0x2C,  0x33,  0x10,  0x36,  0x74},
    {0xFC,  0x00,  0x35,  0x05,  0x10,  0x38,  0x76},
    {0x1C,  0x01,  0x40,  0x00,  0x10,  0x3c,  0x7A},
    {0x3C,  0x01,  0x4B,  0x35,  0x10,  0x42,  0x80},
};

static const uint32_t gain_level_table[27] =
{
    64,
    75,
    89,
    106,
    128,
    151,
    179,
    212,
    256,
    303,
    358,
    424,
    512,
    606,
    716,
    849,
    1024,
    1213,
    1433,
    1698,
    2048,
    2426,
    2867,
    3397,
    4096,
    4853,
    0xffffffff,
};

#ifndef REG_LIST_CONVERSION_DEBUG
/*
 * Xclk 24Mhz
 * max_framerate 60fps
 */
static const uint8_t g_gc4653_1280x720_60fps_reg_table[] =
{
    0x3, 0x03, 0xfe, 0xf0,
    0x3, 0x03, 0xfe, 0x00,
    0x3, 0x03, 0x17, 0x00,
    0x3, 0x03, 0x20, 0x77,
    0x6, 0x03, 0x24, 0xc8, 0x06, 0x6c, 0x03,
    0x3, 0x03, 0x34, 0x40,
    0x4, 0x03, 0x36, 0x6c, 0x82,
    0x3, 0x03, 0x35, 0x55,
    0x3, 0x03, 0x15, 0x25,
    0x3, 0x03, 0x1c, 0xc6,
    0x3, 0x02, 0x87, 0x18,
    0x3, 0x00, 0x84, 0x00,
    0x3, 0x00, 0x87, 0x50,
    0x3, 0x02, 0x9d, 0x08,
    0x3, 0x02, 0x90, 0x00,
    0x3, 0x02, 0x17, 0x40,
    0x3, 0x02, 0x34, 0x20,
    0x4, 0x03, 0x40, 0x05, 0xd0,
    0x3, 0x03, 0x45, 0x06,
    0x4, 0x03, 0x4b, 0xb0, 0x05,
    0x4, 0x03, 0x4e, 0x02, 0xd0,
    0x3, 0x03, 0x52, 0x08,
    0x3, 0x03, 0x54, 0x08,
    0x3, 0x02, 0xd1, 0xe0,
    0x3, 0x02, 0x23, 0xf2,
    0x3, 0x02, 0x38, 0xa4,
    0x3, 0x02, 0xce, 0x7f,
    0x3, 0x02, 0x32, 0xc4,
    0x3, 0x02, 0xd3, 0x05,
    0x3, 0x02, 0x43, 0x06,
    0x3, 0x02, 0xee, 0x30,
    0x3, 0x02, 0x6f, 0x70,
    0x3, 0x02, 0x57, 0x09,
    0x3, 0x02, 0x11, 0x02,
    0x3, 0x02, 0x19, 0x09,
    0x3, 0x02, 0x3f, 0x2d,
    0x4, 0x05, 0x18, 0x00, 0x01,
    0x3, 0x05, 0x15, 0x08,
    0x5, 0x02, 0xd9, 0x3f, 0x02, 0xe8,
    0x3, 0x02, 0xe6, 0x20,
    0x3, 0x02, 0x1b, 0x10,
    0x3, 0x02, 0x52, 0x22,
    0x3, 0x02, 0x4e, 0x22,
    0x3, 0x02, 0xc4, 0x01,
    0x3, 0x02, 0x1d, 0x17,
    0x3, 0x02, 0x4a, 0x01,
    0x3, 0x02, 0xca, 0x02,
    0x3, 0x02, 0x62, 0x10,
    0x3, 0x02, 0x9a, 0x20,
    0x3, 0x02, 0x1c, 0x0e,
    0x3, 0x02, 0x98, 0x03,
    0x3, 0x02, 0x9c, 0x00,
    0x3, 0x02, 0x7e, 0x14,
    0x3, 0x02, 0xc2, 0x10,
    0x3, 0x05, 0x40, 0x20,
    0x3, 0x05, 0x46, 0x01,
    0x3, 0x05, 0x48, 0x01,
    0x3, 0x05, 0x44, 0x01,
    0x3, 0x02, 0x42, 0x1b,
    0x3, 0x02, 0xc0, 0x1b,
    0x3, 0x02, 0xc3, 0x20,
    0x3, 0x02, 0xe4, 0x10,
    0x3, 0x02, 0x2e, 0x00,
    0x3, 0x02, 0x7b, 0x3f,
    0x3, 0x02, 0x69, 0x0f,
    0x3, 0x02, 0xd2, 0x40,
    0x3, 0x02, 0x7c, 0x08,
    0x3, 0x02, 0x3a, 0x2e,
    0x3, 0x02, 0x45, 0xce,
    0x4, 0x05, 0x30, 0x20, 0x02,
    0x3, 0x02, 0x28, 0x50,
    0x3, 0x02, 0xab, 0x00,
    0x3, 0x02, 0x50, 0x00,
    0x3, 0x02, 0x21, 0x50,
    0x3, 0x02, 0xac, 0x00,
    0x3, 0x02, 0xa5, 0x02,
    0x3, 0x02, 0x60, 0x0b,
    0x3, 0x02, 0x16, 0x04,
    0x3, 0x02, 0x99, 0x1c,
    0x3, 0x02, 0xbb, 0x0d,
    0x4, 0x02, 0xa3, 0x02, 0x02,
    0x3, 0x02, 0x1e, 0x02,
    0x3, 0x02, 0x4f, 0x08,
    0x3, 0x02, 0x8c, 0x08,
    0x4, 0x05, 0x32, 0x3f, 0x02,
    0x3, 0x02, 0x77, 0xc0,
    0x3, 0x02, 0x76, 0xc0,
    0x3, 0x02, 0x39, 0xc0,
    0x4, 0x02, 0x02, 0x05, 0xd0,
    0x3, 0x02, 0x05, 0xc0,
    0x3, 0x02, 0xb0, 0x68,
    0x3, 0x00, 0x02, 0xa9,
    0x3, 0x00, 0x04, 0x01,
    0x3, 0x02, 0x1a, 0x98,
    0x3, 0x02, 0x66, 0xa0,
    0x6, 0x00, 0x20, 0x01, 0x03, 0x00, 0x04,
    0x4, 0x03, 0x42, 0x06, 0x40,
    0x3, 0x03, 0xfe, 0x10,
    0x3, 0x03, 0xfe, 0x00,
    0x3, 0x01, 0x06, 0x78,
    0x3, 0x01, 0x08, 0x0c,
    0x4, 0x01, 0x14, 0x01, 0x12,
    0x5, 0x01, 0x80, 0x46, 0x30, 0x05,
    0x3, 0x01, 0x85, 0x01,
    0x3, 0x03, 0xfe, 0x10,
    0x3, 0x03, 0xfe, 0x00,
    //0x3, 0x01, 0x00, 0x09,
    0x6a,
};

static const uint8_t g_gc4653_2560x1440_30fps_reg_table[] =
{
    0x3, 0x03, 0xfe, 0xf0,
    0x3, 0x03, 0xfe, 0x00,
    0x3, 0x03, 0x17, 0x00,
    0x3, 0x03, 0x20, 0x77,
    0x6, 0x03, 0x24, 0xc8, 0x06, 0x6c, 0x03,
    0x3, 0x03, 0x34, 0x40,
    0x4, 0x03, 0x36, 0x6c, 0x82,
    0x3, 0x03, 0x15, 0x25,
    0x3, 0x03, 0x1c, 0xc6,
    0x3, 0x02, 0x87, 0x18,
    0x3, 0x00, 0x84, 0x00,
    0x3, 0x00, 0x87, 0x50,
    0x3, 0x02, 0x9d, 0x08,
    0x3, 0x02, 0x90, 0x00,
    0x4, 0x03, 0x40, 0x05, 0xdc,
    0x3, 0x03, 0x45, 0x06,
    0x3, 0x03, 0x4b, 0xb0,
    0x3, 0x03, 0x52, 0x08,
    0x3, 0x03, 0x54, 0x08,
    0x3, 0x02, 0xd1, 0xe0,
    0x3, 0x02, 0x23, 0xf2,
    0x3, 0x02, 0x38, 0xa4,
    0x3, 0x02, 0xce, 0x7f,
    0x3, 0x02, 0x32, 0xc4,
    0x3, 0x02, 0xd3, 0x05,
    0x3, 0x02, 0x43, 0x06,
    0x3, 0x02, 0xee, 0x30,
    0x3, 0x02, 0x6f, 0x70,
    0x3, 0x02, 0x57, 0x09,
    0x3, 0x02, 0x11, 0x02,
    0x3, 0x02, 0x19, 0x09,
    0x3, 0x02, 0x3f, 0x2d,
    0x4, 0x05, 0x18, 0x00, 0x01,
    0x3, 0x05, 0x15, 0x08,
    0x5, 0x02, 0xd9, 0x3f, 0x02, 0xe8,
    0x3, 0x02, 0xe6, 0x20,
    0x3, 0x02, 0x1b, 0x10,
    0x3, 0x02, 0x52, 0x22,
    0x3, 0x02, 0x4e, 0x22,
    0x3, 0x02, 0xc4, 0x01,
    0x3, 0x02, 0x1d, 0x17,
    0x3, 0x02, 0x4a, 0x01,
    0x3, 0x02, 0xca, 0x02,
    0x3, 0x02, 0x62, 0x10,
    0x3, 0x02, 0x9a, 0x20,
    0x3, 0x02, 0x1c, 0x0e,
    0x3, 0x02, 0x98, 0x03,
    0x3, 0x02, 0x9c, 0x00,
    0x3, 0x02, 0x7e, 0x14,
    0x3, 0x02, 0xc2, 0x10,
    0x3, 0x05, 0x40, 0x20,
    0x3, 0x05, 0x46, 0x01,
    0x3, 0x05, 0x48, 0x01,
    0x3, 0x05, 0x44, 0x01,
    0x3, 0x02, 0x42, 0x1b,
    0x3, 0x02, 0xc0, 0x1b,
    0x3, 0x02, 0xc3, 0x20,
    0x3, 0x02, 0xe4, 0x10,
    0x3, 0x02, 0x2e, 0x00,
    0x3, 0x02, 0x7b, 0x3f,
    0x3, 0x02, 0x69, 0x0f,
    0x3, 0x02, 0xd2, 0x40,
    0x3, 0x02, 0x7c, 0x08,
    0x3, 0x02, 0x3a, 0x2e,
    0x3, 0x02, 0x45, 0xce,
    0x4, 0x05, 0x30, 0x20, 0x02,
    0x3, 0x02, 0x28, 0x50,
    0x3, 0x02, 0xab, 0x00,
    0x3, 0x02, 0x50, 0x00,
    0x3, 0x02, 0x21, 0x50,
    0x3, 0x02, 0xac, 0x00,
    0x3, 0x02, 0xa5, 0x02,
    0x3, 0x02, 0x60, 0x0b,
    0x3, 0x02, 0x16, 0x04,
    0x3, 0x02, 0x99, 0x1c,
    0x3, 0x02, 0xbb, 0x0d,
    0x4, 0x02, 0xa3, 0x02, 0x02,
    0x3, 0x02, 0x1e, 0x02,
    0x3, 0x02, 0x4f, 0x08,
    0x3, 0x02, 0x8c, 0x08,
    0x4, 0x05, 0x32, 0x3f, 0x02,
    0x3, 0x02, 0x77, 0xc0,
    0x3, 0x02, 0x76, 0xc0,
    0x3, 0x02, 0x39, 0xc0,
    0x4, 0x02, 0x02, 0x05, 0xd0,
    0x3, 0x02, 0x05, 0xc0,
    0x3, 0x02, 0xb0, 0x68,
    0x3, 0x00, 0x02, 0xa9,
    0x3, 0x00, 0x04, 0x01,
    0x3, 0x02, 0x1a, 0x98,
    0x3, 0x02, 0x66, 0xa0,
    0x6, 0x00, 0x20, 0x01, 0x03, 0x00, 0x04,
    0x4, 0x03, 0x42, 0x06, 0x40,
    0x3, 0x03, 0xfe, 0x10,
    0x3, 0x03, 0xfe, 0x00,
    0x3, 0x01, 0x06, 0x78,
    0x3, 0x01, 0x08, 0x0c,
    0x4, 0x01, 0x14, 0x01, 0x12,
    0x5, 0x01, 0x80, 0x46, 0x30, 0x05,
    0x3, 0x01, 0x85, 0x01,
    0x3, 0x03, 0xfe, 0x10,
    0x3, 0x03, 0xfe, 0x00,
    0x3, 0x00, 0x0f, 0x00,
    //0x3, 0x01, 0x00, 0x09,
    0x67,
};

static const uint8_t g_gc4653_otp_regs[] =
{
    0x3, 0x00, 0x80, 0x02,
    0x6, 0x00, 0x97, 0x0a, 0x10, 0x05, 0xb0,
    0x3, 0x03, 0x17, 0x08,
    0x3, 0x0a, 0x67, 0x80,
    0x3, 0x0a, 0x70, 0x03,
    0x4, 0x08, 0x82, 0x00, 0x10,
    0x3, 0x0a, 0x80, 0x2b,
    0x3, 0x05, 0xbe, 0x00,
    0x3, 0x05, 0xa9, 0x01,
    0x3, 0x03, 0x13, 0x80,
    0x3, 0x05, 0xbe, 0x01,
    0x3, 0x03, 0x17, 0x00,
    0x3, 0x0a, 0x67, 0x00,
    0x0d,
};
#else
/*
 * Xclk 27Mhz
 * max_framerate 120fps
 * mipi_datarate per lane 630Mbps, 2lane
 * binning to 320x240 then centered crop
 */
static const struct gc4653_sensor_reg g_gc4653_640x360_120fps_reg_table[] =
{
    {0x03fe, 0xf0},
    {0x03fe, 0xf0},
    {0x03fe, 0xf0},
    {0x03fe, 0x00},
    {0x03f2, 0x00},
    {0x03f3, 0x00},
    {0x03f4, 0x36},
    {0x03f5, 0xc0},
    {0x03f6, 0x13},
    {0x03f7, 0x01},
    {0x03f8, 0x51},
    {0x03f9, 0x21},
    {0x03fc, 0xae},
    {0x0d05, 0x07},
    {0x0d06, 0x08},
    {0x0d08, 0x10},
    {0x0d0a, 0x02},
    {0x000c, 0x03},
    {0x0d0d, 0x02},
    {0x0d0e, 0xd0},
    {0x000f, 0x05},
    {0x0010, 0x00},
    {0x0017, 0x08},
    {0x0d73, 0x92},
    {0x0076, 0x00},
    {0x0d76, 0x00},
    {0x0d41, 0x02},
    {0x0d42, 0xf0},
    {0x0d7a, 0x0a},
    {0x006b, 0x18},
    {0x0db0, 0x9d},
    {0x0db1, 0x00},
    {0x0db2, 0xac},
    {0x0db3, 0xd5},
    {0x0db4, 0x00},
    {0x0db5, 0x97},
    {0x0db6, 0x09},
    {0x00d2, 0xfc},
    {0x0d19, 0x31},
    {0x0d20, 0x40},
    {0x0d25, 0xcb},
    {0x0d27, 0x03},
    {0x0d29, 0x40},
    {0x0d43, 0x20},
    {0x0058, 0x60},
    {0x00d6, 0x66},
    {0x00d7, 0x19},
    {0x0093, 0x02},
    {0x00d9, 0x14},
    {0x00da, 0xc1},
    {0x0d2a, 0x00},
    {0x0d28, 0x04},
    {0x0dc2, 0x84},
    {0x0050, 0x30},
    {0x0080, 0x07},
    {0x008c, 0x05},
    {0x008d, 0xa8},
    {0x0077, 0x01},
    {0x0078, 0xee},
    {0x0079, 0x02},
    {0x0067, 0xc0},
    {0x0054, 0xff},
    {0x0055, 0x02},
    {0x0056, 0x00},
    {0x0057, 0x04},
    {0x005a, 0xff},
    {0x005b, 0x07},
    {0x00d5, 0x03},
    {0x0102, 0xa9},
    {0x0d03, 0x02},
    {0x0d04, 0xe0},
    {0x007a, 0x60},
    {0x04e0, 0xff},
    {0x0414, 0x75},
    {0x0415, 0x75},
    {0x0416, 0x75},
    {0x0417, 0x75},
    {0x0122, 0x00},
    {0x0121, 0x80},
    {0x0428, 0x10},
    {0x0429, 0x10},
    {0x042a, 0x10},
    {0x042b, 0x10},
    {0x042c, 0x14},
    {0x042d, 0x14},
    {0x042e, 0x18},
    {0x042f, 0x18},
    {0x0430, 0x05},
    {0x0431, 0x05},
    {0x0432, 0x05},
    {0x0433, 0x05},
    {0x0434, 0x05},
    {0x0435, 0x05},
    {0x0436, 0x05},
    {0x0437, 0x05},
    {0x0153, 0x00},
    {0x0190, 0x01},
    {0x0192, 0x00},
    {0x0194, 0x00},
    {0x0195, 0x01},
    {0x0196, 0x68},
    {0x0197, 0x02},
    {0x0198, 0x80},
    {0x0201, 0x23},
    {0x0202, 0x53},
    {0x0203, 0xce},
    {0x0208, 0x39},
    {0x0212, 0x03},
    {0x0213, 0x20},
    {0x0215, 0x12},
    {0x0229, 0x05},
    {0x023e, 0x98},
    {0x031e, 0x3e},
    {0x0040, 0x0a},
    {0x0015, 0x04},
    {0x0d15, 0x04},
    {0x03fc, 0x8e},
    {REG_END, 0x00},
};

/*
 * Xclk 27Mhz
 * max_framerate 30fps
 * mipi_datarate per lane 630Mbps, 2lane
 * full resolution
 */
static const struct gc4653_sensor_reg g_gc4653_1280x720_30fps_reg_table[] =
{
    {0x03fe, 0xf0},
    {0x03fe, 0xf0},
    {0x03fe, 0xf0},
    {0x03fe, 0x00},
    {0x03f2, 0x00},
    {0x03f3, 0x00},
    {0x03f4, 0x36},
    {0x03f5, 0xc0},
    {0x03f6, 0x13},
    {0x03f7, 0x01},
    {0x03f8, 0x32},
    {0x03f9, 0x21},
    {0x03fc, 0xae},
    {0x0d05, 0x08},
    {0x0d06, 0xae},
    {0x0d08, 0x10},
    {0x0d0a, 0x02},
    {0x000c, 0x03},
    {0x0d0d, 0x02},
    {0x0d0e, 0xd4},
    {0x000f, 0x05},
    {0x0010, 0x08},
    {0x0017, 0x08},
    {0x0d73, 0x92},
    {0x0076, 0x00},
    {0x0d76, 0x00},
    {0x0d41, 0x02},
    {0x0d42, 0xee},
    {0x0d7a, 0x0a},
    {0x006b, 0x18},
    {0x0db0, 0x9d},
    {0x0db1, 0x00},
    {0x0db2, 0xac},
    {0x0db3, 0xd5},
    {0x0db4, 0x00},
    {0x0db5, 0x97},
    {0x0db6, 0x09},
    {0x00d2, 0xfc},
    {0x0d19, 0x31},
    {0x0d20, 0x40},
    {0x0d25, 0xcb},
    {0x0d27, 0x03},
    {0x0d29, 0x40},
    {0x0d43, 0x20},
    {0x0058, 0x60},
    {0x00d6, 0x66},
    {0x00d7, 0x19},
    {0x0093, 0x02},
    {0x00d9, 0x14},
    {0x00da, 0xc1},
    {0x0d2a, 0x00},
    {0x0d28, 0x04},
    {0x0dc2, 0x84},
    {0x0050, 0x30},
    {0x0080, 0x07},
    {0x008c, 0x05},
    {0x008d, 0xa8},
    {0x0077, 0x01},
    {0x0078, 0xee},
    {0x0079, 0x02},
    {0x0067, 0xc0},
    {0x0054, 0xff},
    {0x0055, 0x02},
    {0x0056, 0x00},
    {0x0057, 0x04},
    {0x005a, 0xff},
    {0x005b, 0x07},
    {0x00d5, 0x03},
    {0x0102, 0xa9},
    {0x0d03, 0x02},
    {0x0d04, 0xd0},
    {0x007a, 0x60},
    {0x04e0, 0xff},
    {0x0414, 0x75},
    {0x0415, 0x75},
    {0x0416, 0x75},
    {0x0417, 0x75},
    {0x0122, 0x00},
    {0x0121, 0x80},
    {0x0428, 0x10},
    {0x0429, 0x10},
    {0x042a, 0x10},
    {0x042b, 0x10},
    {0x042c, 0x14},
    {0x042d, 0x14},
    {0x042e, 0x18},
    {0x042f, 0x18},
    {0x0430, 0x05},
    {0x0431, 0x05},
    {0x0432, 0x05},
    {0x0433, 0x05},
    {0x0434, 0x05},
    {0x0435, 0x05},
    {0x0436, 0x05},
    {0x0437, 0x05},
    {0x0153, 0x00},
    {0x0190, 0x01},
    {0x0192, 0x02},
    {0x0194, 0x04},
    {0x0195, 0x02},
    {0x0196, 0xd0},
    {0x0197, 0x05},
    {0x0198, 0x00},
    {0x0201, 0x23},
    {0x0202, 0x53},
    {0x0203, 0xce},
    {0x0208, 0x39},
    {0x0212, 0x06},
    {0x0213, 0x40},
    {0x0215, 0x12},
    {0x0229, 0x05},
    {0x023e, 0x98},
    {0x031e, 0x3e},
    {REG_END, 0x00},
};

static const struct gc4653_sensor_reg g_gc4653_otp_regs[] =
{
    {0x0080, 0x02},
    {0x0097, 0x0a},
    {0x0098, 0x10},
    {0x0099, 0x05},
    {0x009a, 0xb0},
    {0x0317, 0x08},
    {0x0a67, 0x80},
    {0x0a70, 0x03},
    {0x0a82, 0x00},
    {0x0a83, 0x10},
    {0x0a80, 0x2b},
    {0x05be, 0x00},
    {0x05a9, 0x01},
    {0x0313, 0x80},
    {0x05be, 0x01},
    {0x0317, 0x00},
    {0x0a67, 0x00},
    {REG_NULL, 0x00},
};
#endif

static const struct gc4653_mode supported_modes[] =
{
    {
        .bus_fmt = MEDIA_BUS_FMT_SGRBG10_1X10,
        .width = 1280,
        .height = 720,
        .max_fps = {
            .numerator = 10000,
            .denominator = 600000,
        },
        .exp_def = 0x0100,
        .hts_def = 0xB40,
        .vts_def = 0x5d0,
        .xvclk = 24000000,
        .link_freq = 162000000,
        .reg_list = g_gc4653_1280x720_60fps_reg_table,
        .reg_list_size = ARRAY_SIZE(g_gc4653_1280x720_60fps_reg_table),
        .stream_on_reg_list = NULL,
        .stream_on_reg_list_size = 0,
        .hdr_mode = NO_HDR,
    },
    {
        .bus_fmt = MEDIA_BUS_FMT_SGRBG10_1X10,
        .width = 2560,
        .height = 1440,
        .max_fps = {
            .numerator = 10000,
            .denominator = 300000,
        },
        .exp_def = 0x0100,
        .hts_def = 0x0AA0,
        .vts_def = 0x05DC,
        .xvclk = 24000000,
        .link_freq = 324000000,
        .reg_list = g_gc4653_2560x1440_30fps_reg_table,
        .reg_list_size = ARRAY_SIZE(g_gc4653_2560x1440_30fps_reg_table),
        .stream_on_reg_list = NULL,
        .stream_on_reg_list_size = 0,
        .hdr_mode = NO_HDR,
    },
};

const struct gc4653_mode *get_sensor_mode(uint32_t width, uint32_t height,
        uint32_t fmt, uint32_t maxfps, uint32_t hdr_mode)
{
    int i;
    const struct gc4653_mode *mode;

    for (i = 0; i < g_gc4653.modes_num; i++)
    {
        mode = &g_gc4653.supported_modes[i];
        if ((width == mode->width) &&
                (height == mode->height) &&
                (fmt == mode->bus_fmt) &&
                (hdr_mode == mode->hdr_mode) &&
                (maxfps == (mode->max_fps.denominator / mode->max_fps.numerator)))
        {
            gc4653_info("find sensor mode id = %d, w = %d, h = %d, fmt = %d, hdr_mode = %d, maxfps = %d\n",
                        i, width, height, fmt, hdr_mode, maxfps);
            return mode;
        }
    }
    gc4653_err("not find sensor mode w = %d, h = %d, fmt = %d, hdr_mode = %d, maxfps = %d\n",
               width, height, fmt, hdr_mode, maxfps);
    return NULL;
}

struct gc4653_ops
{
    ret_err_t (*init)(struct gc4653_dev *dev);
    ret_err_t (*open)(struct gc4653_dev *dev, uint16_t oflag);
    ret_err_t (*close)(struct gc4653_dev *dev);
    ret_err_t (*control)(struct gc4653_dev *dev, dt_cmd_t cmd, void *arg);
};

static ret_err_t gc4653_read_reg(struct gc4653_dev *dev,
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
            gc4653_err("write reg, retry:%d, reg [0x%x]-->0x%x\n", retry, reg, data);
            if (--retry)
                continue;
            else
                return RET_SYS_ERROR;
        }
    }
}

static ret_err_t gc4653_write_reg(struct gc4653_dev *dev,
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
            gc4653_err("write reg, retry:%d, reg [0x%04x]-->0x%02x\n", retry, reg, data);
            if (--retry)
                continue;
            else
            {
                gc4653_err("write reg, reg [0x%04x]-->0x%02x failed\n", retry, reg, data);
                return RET_SYS_ERROR;
            }
        }
    }
}

#ifndef REG_LIST_CONVERSION_DEBUG
static int gc4653_write_multiple_reg_continue(struct gc4653_dev *dev,
        const uint8_t *i2c_data, int len)
{
    uint16_t i;
    struct rt_i2c_bus_device *i2c_bus;
    struct rt_i2c_msg msg;
    int ret = 0;
    int offset = 0;
    int retry = 10;
    RT_ASSERT(dev != RT_NULL);
    RT_ASSERT(i2c_data != RT_NULL);
    i2c_bus = dev->i2c_bus;
    RT_ASSERT(i2c_bus != RT_NULL);
    for (i = 0; i < i2c_data[len - 1];)
    {
        msg.addr = dev->i2c_addr;
        msg.flags = RT_I2C_WR;
        msg.buf = (uint8_t *)&i2c_data[offset + 1];
        msg.len = i2c_data[offset];
        ret = rt_i2c_transfer(i2c_bus, &msg, 1);
        if (ret != 1)
        {
            gc4653_err("write multi-regs, retry=%d, addr=0x%02x%02x\n", retry, i2c_data[offset + 1], i2c_data[offset + 2]);
            if (--retry)
                continue;
            else
                return RET_SYS_ERROR;
        }
        offset += (i2c_data[offset] + 1);
        retry = 10;
        i++;
    }
    return RET_SYS_EOK;
}

#else

static ret_err_t gc4653_write_reg_discontinued(struct gc4653_dev *dev,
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
        ret = rt_i2c_transfer(dev->i2c_addr, &msg, 1);
        if (ret == 1)
        {
            return RET_SYS_EOK;
        }
        else
        {
            gc4653_err("write discontinued reg, retry:%d\n", retry);
            if (--retry)
                continue;
            else
                return RET_SYS_ERROR;
        }
    }
}

static void gc4653_write_multiple_reg(struct gc4653_dev *dev,
                                      const struct gc4653_sensor_reg *reg, int len)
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
                gc4653_write_reg_discontinued(dev, data, k + 2);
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
                gc4653_write_reg_discontinued(dev, data, k + 2);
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
                    gc4653_write_reg_discontinued(dev, data, k + 2);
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

static void rk_continuous_reg_dump(struct gc4653_dev *dev)
{
    int id = 0;
    for (id = 0; id < sizeof(supported_modes) / sizeof(supported_modes[0]); id++)
    {
        gc4653_info("id: %d, width: %d, height: %d\n",
                    id, supported_modes[id].width, supported_modes[id].height);
        gc4653_write_multiple_reg((struct gc4653_dev *)dev,
                                  supported_modes[id].reg_list,
                                  supported_modes[id].reg_list_size);
    }
}
#endif

static void gc4653_get_gain_reg(int *line, uint32_t *tol_dig_gain, uint32_t gain)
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
    *tol_dig_gain = (gain * 64 / gain_level_table[*line]);
    if (*line >= total)
        *line = total - 1;
}

static ret_err_t rk_gc4653_set_expval(struct gc4653_dev *dev, struct rk_camera_exp_val *exp)
{
    ret_err_t ret = RET_SYS_EOK;
    uint32_t l_exp_time, gain, tol_dig_gain = 0;
    int line;
    RT_ASSERT(dev != RT_NULL);
    rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
    if (!dev->has_init_exp && !dev->streaming)
    {
        dev->init_exp = *exp;
        dev->has_init_exp = true;
        gc4653_dbg("gc4653 don't stream, record exp for hdr!\n");
        rt_mutex_release(&dev->mutex_lock);
        return ret;
    }
    l_exp_time = exp->reg_time[0];
    gain = exp->reg_gain[0];
    if (l_exp_time < GC4653_EXP_MIN)
        l_exp_time = GC4653_EXP_MIN;
    gc4653_dbg("gc4653: exp req: L_exp: 0x%x, 0x%x\n",
               l_exp_time, gain);
    ret = gc4653_write_reg(dev, GC4653_REG_EXPOSURE_H,
                           (uint8_t)(l_exp_time >> 8));
    ret |= gc4653_write_reg(dev, GC4653_REG_EXPOSURE_L,
                            (uint8_t)(l_exp_time & 0xff));
    gc4653_get_gain_reg(&line, &tol_dig_gain, gain);
    gc4653_dbg("gain: %d, line: %d tol_dig_gain: %d\n",  gain, line, tol_dig_gain);
    ret |= gc4653_write_reg(dev, 0x00d1, reg_val_table_liner[line][0]);
    ret |= gc4653_write_reg(dev, 0x00d0, reg_val_table_liner[line][1]);
    ret |= gc4653_write_reg(dev, 0x031d, 0x2e);
    ret |= gc4653_write_reg(dev, 0x0dc1, reg_val_table_liner[line][2]);
    ret |= gc4653_write_reg(dev, 0x031d, 0x28);
    ret |= gc4653_write_reg(dev, 0x00b8, reg_val_table_liner[line][3]);
    ret |= gc4653_write_reg(dev, 0x00b9, reg_val_table_liner[line][4]);
    ret |= gc4653_write_reg(dev, 0x0155, reg_val_table_liner[line][5]);
    ret |= gc4653_write_reg(dev, 0x00b1, (tol_dig_gain >> 6));
    ret |= gc4653_write_reg(dev, 0x00b2, ((tol_dig_gain & 0x3f) << 2));
    rt_mutex_release(&dev->mutex_lock);
    return ret;
}

static ret_err_t rk_gc4653_set_vts(struct gc4653_dev *dev, uint32_t dst_vts)
{
    ret_err_t ret = RET_SYS_ENOSYS;
    RT_ASSERT(dev != RT_NULL);
    gc4653_dbg("(%s) set vts: 0x%x \n", __FUNCTION__, dst_vts);
    dev->dst_mode.vts_def = dst_vts;

    ret = gc4653_write_reg(dev, GC4653_REG_VTS_L,
                           (uint8_t)(dst_vts & 0xff));
    ret |= gc4653_write_reg(dev, GC4653_REG_VTS_H,
                            (uint8_t)(dst_vts >> 8));
    return ret;
}

static ret_err_t rk_gc4653_set_flip_mirror(struct gc4653_dev *dev, uint32_t flip)
{
    ret_err_t ret = RET_SYS_ENOSYS;
    uint8_t val = 0, val_1 = 0;
    RT_ASSERT(dev != RT_NULL);
    ret = gc4653_read_reg(dev, GC4653_FLIP_MIRROR_REG, &val);
    ret = gc4653_read_reg(dev, GC4653_FLIP_MIRROR_REG_1, &val_1);
    switch (flip)
    {
    case 0 ... 3:
        val = GC4653_FETCH_MIRROR(val, flip & 0x01);
        val = GC4653_FETCH_FLIP(val, (flip >> 1) & 0x01);
        val_1 = GC4653_FETCH_MIRROR(val, flip & 0x01);
        val_1 = GC4653_FETCH_FLIP(val, (flip >> 1) & 0x01);
        break;
    default:
        val = GC4653_FETCH_MIRROR(val, false);
        val = GC4653_FETCH_FLIP(val, false);
        val_1 = GC4653_FETCH_MIRROR(val, false);
        val_1 = GC4653_FETCH_FLIP(val, false);
        break;
    };
    gc4653_dbg("flip 0x%x, reg val 0x%x\n", flip, val);
    ret = gc4653_write_reg(dev, GC4653_FLIP_MIRROR_REG, val);
    ret = gc4653_write_reg(dev, GC4653_FLIP_MIRROR_REG_1, val_1);
    return ret;
}

static void gc4653_stream_on(struct gc4653_dev *dev)
{
    gc4653_dbg("stream_on enter tick:%u\n", rt_tick_get());
    RT_ASSERT(dev != RT_NULL);
    rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
#ifndef REG_LIST_CONVERSION_DEBUG
    gc4653_write_multiple_reg_continue((struct gc4653_dev *)dev, dev->cur_mode->reg_list, dev->cur_mode->reg_list_size);
#endif
#ifndef RT_USING_CAM_STREAM_ON_LATE
    if (dev->has_init_exp)
    {
        rt_mutex_release(&dev->mutex_lock);
        rk_gc4653_set_expval(dev, &dev->init_exp);
        rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
    }
    rk_gc4653_set_flip_mirror(dev, dev->flip);
    gc4653_write_reg(dev, GC4653_REG_CTRL_MODE, GC4653_MODE_STREAMING);
    /* gc4653_write_multiple_reg_continue((struct gc4653_dev *)dev, dev->cur_mode->stream_on_reg_list, dev->cur_mode->stream_on_reg_list_size); */
    dev->streaming = true;
#endif
    rt_mutex_release(&dev->mutex_lock);
    gc4653_dbg("stream_on exit tick:%u\n", rt_tick_get());
}

static void gc4653_stream_on_late(struct gc4653_dev *dev)
{
    gc4653_dbg("stream_on_late enter tick:%u\n", rt_tick_get());
    RT_ASSERT(dev != RT_NULL);
    rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
    if (dev->has_init_exp)
    {
        rt_mutex_release(&dev->mutex_lock);
        rk_gc4653_set_expval(dev, &dev->init_exp);
        rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
    }
    rk_gc4653_set_flip_mirror(dev, dev->flip);
    gc4653_write_reg(dev, GC4653_REG_CTRL_MODE, GC4653_MODE_STREAMING);
#ifndef REG_LIST_CONVERSION_DEBUG
    gc4653_write_multiple_reg_continue((struct gc4653_dev *)dev, g_gc4653_otp_regs,
                                       ARRAY_SIZE(g_gc4653_otp_regs));
#endif
    rt_mutex_release(&dev->mutex_lock);
    dev->streaming = true;
    gc4653_dbg("stream_on_late exit tick:%u\n", rt_tick_get());
}

static void gc4653_stream_off(struct gc4653_dev *dev)
{
    struct  rt_i2c_bus_device *i2c_bus;
    gc4653_dbg("stream off\n");
    RT_ASSERT(dev != RT_NULL);
    i2c_bus = dev->i2c_bus;
    if (i2c_bus)
    {
        rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
        gc4653_write_reg(dev, GC4653_REG_CTRL_MODE, GC4653_MODE_SW_STANDBY);
        rt_mutex_release(&dev->mutex_lock);
    }
    else
    {
        gc4653_err("not find out i2c bus!\n");
    }
    dev->streaming = false;
}

ret_err_t rk_gc4653_init(struct rk_camera_device *dev)
{
    ret_err_t ret = RET_SYS_EOK;
    struct gc4653_dev *gc4653;
    gc4653 = (struct gc4653_dev *)dev;
    struct rk_camera_device *camera = (struct rk_camera_device *)&gc4653->parent;
#ifdef REG_LIST_CONVERSION_DEBUG
    rk_continuous_reg_dump(gc4653);
#endif
    if (gc4653)
    {
        camera->info.mbus_fmt.width = 1280;
        camera->info.mbus_fmt.height = 720;
        camera->info.mbus_fmt.pixelcode = MEDIA_BUS_FMT_SBGGR10_1X10; // 0x0c uyvy;0x08 vyuy;0x04 yvyu;0x00 yuyv
        camera->info.mbus_fmt.field = 0;
        camera->info.mbus_fmt.colorspace = 0;
        camera->info.mbus_config.linked_freq = 164000000;
        camera->info.mbus_config.mbus_type = CAMERA_MBUS_CSI2_DPHY;
        camera->info.mbus_config.flags = MEDIA_BUS_FLAGS_CSI2_LVDS_LANES_2 |
                                         MEDIA_BUS_FLAGS_CSI2_LVDS_CLOCK_MODE_CONTIN;
        camera->info.hdr_mode = 0;
        gc4653->i2c_bus = (struct rt_i2c_bus_device *)rt_device_find(gc4653->i2c_name);
        if (!gc4653->i2c_bus)
        {
            gc4653_dbg("not find i2c source 2:%s !!!\n",
                       gc4653->i2c_name);
            return RET_SYS_ENOSYS;
        }
        else
        {
            gc4653_dbg("s0 find i2c_bus:%s\n", gc4653->i2c_name);
        }
    }
    else
    {
        gc4653_err("not gc4653 init\n");
        ret = RET_SYS_ENOSYS;
    }
    return ret;
}

static ret_err_t rk_gc4653_open(struct rk_camera_device *dev, rt_uint16_t oflag)
{
    ret_err_t ret = RET_SYS_EOK;
    RT_ASSERT(dev != RT_NULL);
    return ret;
}

ret_err_t rk_GC4653_close(struct rk_camera_device *dev)
{
    ret_err_t ret = RET_SYS_EOK;
    RT_ASSERT(dev != RT_NULL);
    return ret;
}

static ret_err_t rk_gc4653_get_expinf(struct gc4653_dev *dev, struct rk_camera_exp_info *exp)
{
    ret_err_t ret = RET_SYS_EOK;
    const struct gc4653_mode *mode;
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
    exp->dst_width = dev->dst_mode.width;
    exp->dst_height = dev->dst_mode.height;
    exp->dst_hts = dev->dst_mode.hts_def;
    exp->dst_vts = dev->dst_mode.vts_def;
    exp->dst_pix_clk = (uint64_t)exp->dst_hts * (uint64_t)exp->dst_vts *
                       (uint64_t)dev->dst_mode.max_fps.denominator /
                       (uint64_t)dev->dst_mode.max_fps.numerator;
    return ret;
}

static ret_err_t rk_gc4653_get_intput_fmt(struct gc4653_dev *dev, struct rk_camera_mbus_framefmt *mbus_fmt)
{
    ret_err_t ret = RET_SYS_EOK;
    const struct gc4653_mode *mode;
    RT_ASSERT(dev != RT_NULL);
    mode = dev->cur_mode;
    mbus_fmt->width = mode->width;
    mbus_fmt->height = mode->height;
    mbus_fmt->field = 0;
    mbus_fmt->pixelcode = MEDIA_BUS_FMT_SBGGR10_1X10;
    return ret;
}

static ret_err_t rk_gc4653_set_intput_fmt(struct gc4653_dev *dev, struct rk_camera_mbus_framefmt *mbus_fmt)
{
    ret_err_t ret = RET_SYS_EOK;
    const struct gc4653_mode *mode;
    struct rk_camera_device *camera = NULL;

    const struct camera_board_desc *gc4653_desc = (struct camera_board_desc *)&camera_gc4653;;
    RT_ASSERT(dev != RT_NULL);
    camera = (struct rk_camera_device *)&dev->parent;

    gc4653_info("dst resulotion, width %d, height %d max_fps = %d\n",
                dev->pdst_mode->width, dev->pdst_mode->height,
                dev->pdst_mode->max_fps.denominator / dev->pdst_mode->max_fps.numerator);

    if ((mbus_fmt->width == dev->pdst_mode->width) &&
            (mbus_fmt->height == dev->pdst_mode->height) &&
            (mbus_fmt->maxfps == (dev->pdst_mode->max_fps.denominator / dev->pdst_mode->max_fps.numerator)))
    {
        mode = dev->pdst_mode;
    }
    else
    {
        mode = get_sensor_mode(mbus_fmt->width, mbus_fmt->height, dev->pdst_mode->bus_fmt, mbus_fmt->maxfps,
                               camera->info.hdr_mode);
        if (mode == NULL)
            mode = &g_gc4653.supported_modes[1];
    }

    dev->cur_mode = mode;
    gc4653_info("switch to dst fmt, dst_width %d, dst_height %d dst_fps %d, hdr: %d, dst_vts: 0x%x\n",
                dev->cur_mode->width, dev->cur_mode->height,
                dev->cur_mode->max_fps.denominator / dev->cur_mode->max_fps.numerator,
                dev->cur_mode->hdr_mode, dev->cur_mode->vts_def);
    rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);

    gc4653_dbg("%s, set reset low, wait 1 ms\n", dev->i2c_name);
    HAL_GPIO_SetPinLevel((struct GPIO_REG *)gc4653_desc->rst_gpio.gpio_group, gc4653_desc->rst_gpio.gpio_pin,
                         !gc4653_desc->rst_active);
    HAL_DelayUs(1 * 1000);
    gc4653_dbg("%s, set reset high\n", dev->i2c_name);
    HAL_GPIO_SetPinLevel((struct GPIO_REG *)gc4653_desc->rst_gpio.gpio_group, gc4653_desc->rst_gpio.gpio_pin,
                         gc4653_desc->rst_active);
    HAL_DelayUs(500);

#ifndef REG_LIST_CONVERSION_DEBUG
    gc4653_write_multiple_reg_continue((struct gc4653_dev *)dev, dev->cur_mode->reg_list,
                                       dev->cur_mode->reg_list_size);
#endif
    ret = rk_gc4653_set_flip_mirror(dev, dev->flip);
    rt_mutex_release(&dev->mutex_lock);

    return ret;
}

static rt_err_t rk_gc4653_match_dst_config(struct gc4653_dev *dev, struct rk_camera_dst_config *dst_config)
{
    ret_err_t ret = RET_SYS_ENOSYS;
    const struct gc4653_mode *mode;
    int cur_fps, dst_fps, cur_vts, dst_vts;
    RT_ASSERT(dev != RT_NULL);

    dst_fps = dst_config->cam_fps_denominator / dst_config->cam_fps_numerator;
    dev->flip = dst_config->cam_mirror_flip;

    gc4653_info("%s, cur resulotion, width %d, height %d, fps %d!\n", dev->i2c_name,
                dev->cur_mode->width, dev->cur_mode->height,
                dev->cur_mode->max_fps.denominator / dev->cur_mode->max_fps.numerator);
    //match current resolution config
    mode = get_sensor_mode(dst_config->width, dst_config->height, dev->pdst_mode->bus_fmt,
                           dst_config->maxfps, dst_config->cam_hdr);
    if (!mode)
    {
        mode = &g_gc4653.supported_modes[1];
    }
    memcpy(&dev->dst_mode, mode, sizeof(const struct gc4653_mode));
    cur_fps = dev->dst_mode.max_fps.denominator / dev->dst_mode.max_fps.numerator;
    cur_vts = dev->dst_mode.vts_def;
    //match fps config
    if (cur_fps == dst_fps)
        return 0;
    if (dst_fps > cur_fps)
    {
        gc4653_err("dst fps is larger than cur fps\n");
        return RET_SYS_EINVAL;
    }

    dst_vts = cur_fps * cur_vts / dst_fps;
    dev->dst_mode.max_fps.denominator = dst_config->cam_fps_denominator;
    dev->dst_mode.max_fps.numerator = dst_config->cam_fps_numerator;
    dev->dst_mode.vts_def = dst_vts;

    return ret;
}

static void gc4653_quick_stream(struct gc4653_dev *dev, int on)
{
    gc4653_dbg("quick stream enter tick:%u\n", rt_tick_get());

    rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);

    if (on)
    {
        gc4653_write_reg(dev, GC4653_REG_CTRL_MODE, GC4653_MODE_STREAMING);
    }
    else
    {
        gc4653_write_reg(dev, GC4653_REG_CTRL_MODE, GC4653_MODE_SW_STANDBY);
    }
    rt_mutex_release(&dev->mutex_lock);
    dev->streaming = true;
    gc4653_dbg("quick stream exit tick:%u\n", rt_tick_get());
}

ret_err_t rk_gc4653_control(struct rk_camera_device *dev,
                            int cmd,
                            void *args)
{
    ret_err_t ret = RET_SYS_EOK;
    struct gc4653_dev *gc4653;
    RT_ASSERT(dev != RT_NULL);
    gc4653 = (struct gc4653_dev *)dev;
    // gc4653_info("tag2\n");
    switch (cmd)
    {
    case RK_DEVICE_CTRL_DEVICE_INIT:
    {
        // gc4653_info("tag3\n");
        ret = rk_gc4653_init(dev);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_STREAM_ON:
    {
        // gc4653_info("tag4\n");
        gc4653_stream_on(gc4653);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_STREAM_OFF:
    {
        // gc4653_info("tag5\n");
        gc4653_stream_off(gc4653);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_GET_EXP_INF:
    {
        ret = rk_gc4653_get_expinf(gc4653, (struct rk_camera_exp_info *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_SET_EXP_VAL:
    {
        ret = rk_gc4653_set_expval(gc4653, (struct rk_camera_exp_val *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_SET_VTS_VAL:
    {
        ret = rk_gc4653_set_vts(gc4653, *(uint32_t *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_GET_FORMAT:
    {
        ret = rk_gc4653_get_intput_fmt(gc4653, (struct rk_camera_mbus_framefmt *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_SET_FORMAT:
    {
        // gc4653_info("tag6\n");
        ret = rk_gc4653_set_intput_fmt(gc4653, (struct rk_camera_mbus_framefmt *)args);
    }
    break;
    case RK_DEVICE_CTRL_CID_MATCH_CAM_CONFIG:
    {
        // gc4653_info("tag7\n");
        ret = rk_gc4653_match_dst_config(gc4653, (struct rk_camera_dst_config *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_SET_FLIPMIRROR:
    {
        ret = rk_gc4653_set_flip_mirror(gc4653, *(uint32_t *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_STREAM_ON_LATE:
    {
        // gc4653_info("tag8\n");
        gc4653_stream_on_late(gc4653);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_QUICK_STREAM:
    {
        gc4653_quick_stream(gc4653, *(int *)args);
    }
    break;
    default:
        gc4653_dbg("(%s) exit CMD %d\n", __FUNCTION__, cmd);
        break;
    }
    return ret;
}

struct rk_camera_ops rk_gc4653_ops =
{
    rk_gc4653_init,
    rk_gc4653_open,
    NULL,
    rk_gc4653_control
};

static int rk_gc4653_check_sensor_id(struct gc4653_dev *dev)
{
    ret_err_t ret = RT_EOK;
    uint16_t id = 0;
    uint8_t reg_h = 0, reg_l = 0;

    ret  = gc4653_read_reg(dev, GC4653_REG_CHIP_ID_H, &reg_h);
    ret |= gc4653_read_reg(dev, GC4653_REG_CHIP_ID_L, &reg_l);

    id = (((reg_h << 8) & 0xff00) | (reg_l & 0xff));
    if (id != CHIP_ID)
    {
        gc4653_err("Unexpected sensor id(0x%02x), ret(%d)\n", id, ret);
        return RT_EINVAL;
    }
    gc4653_info("Detected GC4653(0x%04x) sensor\n", CHIP_ID);
    return ret;
}

int rk_camera_gc4653_init(void)
{
    ret_err_t ret = RET_SYS_EOK;
    struct camera_board_desc *gc4653_desc;
    struct gc4653_dev *instance = &g_gc4653;
    struct rk_camera_device *camera = &instance->parent;

    gc4653_desc = (struct camera_board_desc *)&camera_gc4653;
    camera->ops = &rk_gc4653_ops;

    rt_strncpy(instance->name, gc4653_desc->isp_subdev_name, rt_strlen(gc4653_desc->isp_subdev_name));
    rt_strncpy(instance->i2c_name, gc4653_desc->i2c_bus, rt_strlen(gc4653_desc->i2c_bus));

    instance->i2c_bus = (struct rt_i2c_bus_device *)rt_device_find(instance->i2c_name);
    if (instance->i2c_bus == RT_NULL)
    {
        gc4653_err("can't find i2c bus:%s\n", instance->i2c_name);
        return RET_SYS_ERROR;
    }

    instance->supported_modes = supported_modes;
    instance->modes_num = ARRAY_SIZE(supported_modes);

    instance->cur_mode = get_sensor_mode(gc4653_desc->width, gc4653_desc->height,
                                         gc4653_desc->pixelcode, gc4653_desc->maxfps,
                                         gc4653_desc->hdr_mode);
    if (instance->cur_mode == NULL)
        instance->cur_mode = &instance->supported_modes[0];
    instance->pdst_mode = get_sensor_mode(gc4653_desc->dst_width, gc4653_desc->dst_height,
                                          gc4653_desc->dst_pixelcode, gc4653_desc->dst_maxfps,
                                          gc4653_desc->dst_hdr_mode);
    if (instance->pdst_mode == NULL)
        instance->pdst_mode = &instance->supported_modes[1];
    memcpy(&instance->dst_mode, instance->pdst_mode, sizeof(const struct gc4653_mode));
    instance->time_valid_delay = gc4653_desc->time_valid_delay;
    instance->gain_valid_delay = gc4653_desc->gain_valid_delay;
    instance->i2c_addr = gc4653_desc->i2c_addr;
    instance->flip = 0;

    if (gc4653_desc->rst_gpio.gpio_group)
    {
        HAL_GPIO_SetPinDirection((struct GPIO_REG *)gc4653_desc->rst_gpio.gpio_group,
                                 gc4653_desc->rst_gpio.gpio_pin,
                                 GPIO_OUT);
        HAL_GPIO_SetPinLevel((struct GPIO_REG *)gc4653_desc->rst_gpio.gpio_group,
                             gc4653_desc->rst_gpio.gpio_pin,
                             gc4653_desc->rst_active);
    }

    if (gc4653_desc->pwdn_gpio.gpio_group)
    {
        HAL_GPIO_SetPinDirection((struct GPIO_REG *)gc4653_desc->pwdn_gpio.gpio_group,
                                 gc4653_desc->pwdn_gpio.gpio_pin,
                                 GPIO_OUT);
        HAL_GPIO_SetPinLevel((struct GPIO_REG *)gc4653_desc->pwdn_gpio.gpio_group,
                             gc4653_desc->pwdn_gpio.gpio_pin,
                             gc4653_desc->pwdn_active);
    }

    if (gc4653_desc->mclk_out_gate_id && gc4653_desc->mclk_id)
    {
        clk_set_rate(gc4653_desc->mclk_id, instance->cur_mode->xvclk);
        HAL_CRU_ClkEnable(gc4653_desc->mclk_out_gate_id);
    }

    rt_mutex_init(&instance->mutex_lock, "GC4653_mutex", RT_IPC_FLAG_FIFO);
    RT_ASSERT(rt_object_get_type(&instance->mutex_lock.parent.parent) == RT_Object_Class_Mutex);
    camera->i2c_bus = instance->i2c_bus;
    rt_strncpy(camera->name, gc4653_desc->isp_subdev_name, rt_strlen(gc4653_desc->isp_subdev_name));
    ret = rk_camera_register(camera, camera->name, instance);
    if (ret)
    {
        gc4653_err("regster failed\n");
    }

    rk_gc4653_check_sensor_id(instance);

    return ret;
}

void gc4653_detect(void)
{
    const struct camera_board_desc *gc4653_desc = (struct camera_board_desc *)&camera_gc4653;
    struct rt_i2c_bus_device *i2c_bus;
    gc4653_dbg("start to detect gc4653 for testing \n");
    gc4653_dbg("dev name:%s\n", gc4653_desc->isp_subdev_name);
    gc4653_dbg("dev i2c_bus:%s\n", gc4653_desc->i2c_bus);
    i2c_bus = (struct rt_i2c_bus_device *)rt_device_find(gc4653_desc->i2c_bus);
    if (i2c_bus)
    {
        gc4653_err("Warning:not find i2c source 1:%s !!!\n", gc4653_desc->i2c_bus);
        return;
    }
    else
    {
        gc4653_dbg("find i2c_bus:%s\n", gc4653_desc->i2c_bus);
    }
}

#if defined(__RT_THREAD__)
INIT_DEVICE_EXPORT(rk_camera_gc4653_init);
#ifdef RT_USING_FINSH
#include <finsh.h>
MSH_CMD_EXPORT(gc4653_detect, check GC4653 is available or not);
#endif
#endif
#endif
