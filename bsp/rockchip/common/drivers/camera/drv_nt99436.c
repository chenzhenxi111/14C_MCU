/**
  * Copyright (c) 2024 Rockchip Electronic Co.,Ltd
  *
  * SPDX-License-Identifier: Apache-2.0
  ******************************************************************************
  * @file    drv_nt99436.c
  * @version V0.0.1
  *
  * Change Logs:
  * 2024-10-22     Su Yuefu      first implementation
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
#include "board.h"
#include "isp3/drv_isp3.h"

#ifdef RT_USING_NT99436

RT_WEAK const struct camera_board_desc camera_nt99436[] = {0};

#define NT99436_DEBUG_PRT      0

#define nt99436_info(dev, fmt, ...)          rt_kprintf("nt99436-%s "fmt"", dev->name, ##__VA_ARGS__)
#define nt99436_err(dev, fmt, ...)           rt_kprintf("nt99436-%s error "fmt"", dev->name, ##__VA_ARGS__)
#if NT99436_DEBUG_PRT
#include <stdio.h>
#define nt99436_dbg(dev, fmt, ...)           rt_kprintf("nt99436-%s "fmt"", dev->name, ##__VA_ARGS__)
#else
#define nt99436_dbg(dev, fmt, ...)
#endif

#define NT99436_REG_EXP_LONG_H                   0x0202 //[15:8]
#define NT99436_REG_EXP_LONG_L                   0x0203 //[7:0]
#define NT99436_REG_GAIN_IDX                   0x0207
#define NT99436_EXP_MIN                          1
#define NT99436_GAIN_MIN                         0
#define NT99436_GAIN_MAX                         63
#define NT99436_GAIN_STEP                        1
#define NT99436_GAIN_DEFAULT                     0x0026
#define NT99436_LGAIN                            0
#define NT99436_SGAIN                            1
#define NT99436_FLIP_MIRROR_REG                  0x0101
#define NT99436_PIXEL_ORDER                      0x0006
#define NT99436_REG_VTS_H                        0x0340 //[15:8]
#define NT99436_REG_VTS_L                        0x0341 //[7:0]
#define NT99436_FETCH_MIRROR(VAL, ENABLE)        (ENABLE ? VAL | 0x01 : VAL & 0xfe)
#define NT99436_FETCH_FLIP(VAL, ENABLE)          (ENABLE ? VAL | 0x02 : VAL & 0xfd)

#define NT99436_FETCH_EXP_H(VAL)                 (((VAL) >> 8) & 0xFF)
#define NT99436_FETCH_EXP_L(VAL)                 ((VAL) & 0xFF)

#define NT99436_GROUP_HOLD_REG                   0x0104
#define NT99436_GROUP_HOLD_START                 0x01
#define NT99436_GROUP_HOLD_END                   0x00

#define NT99436_REG_STREAM_CTRL                  0x0100
#define NT99436_STREAM_ON                        0x01
#define NT99436_STREAM_OFF                       0x00

#define REG_END                                 (0x0)
#define REG_DELAY                               (0xff)

#define ARRAY_SIZE(x)                           (sizeof(x) / sizeof((x)[0]))

struct nt99436_sensor_reg
{
    uint16_t reg_addr;
    uint8_t val;
} __attribute__((__packed__));

struct nt99436_mode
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
    const uint8_t *reg_list;
    const int reg_list_size;
    uint8_t hdr_mode;
} __attribute__((__packed__));

#pragma pack(1)
struct nt99436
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
    const struct nt99436_mode *cur_mode;
    struct nt99436_mode *dst_mode;

    bool has_init_exp;
    bool streaming;
};
#pragma pack()

struct nt99436_ops
{
    ret_err_t (*init)(struct nt99436 *dev);
    ret_err_t (*open)(struct nt99436 *dev, uint16_t oflag);
    ret_err_t (*close)(struct nt99436 *dev);
    ret_err_t (*control)(struct nt99436 *dev, dt_cmd_t cmd, void *arg);
};

/*
 * Xclk 24Mhz
 * max_framerate 120fps
 * mipi_datarate per lane 1440Mbps, 2lane
 * only binning 2x2 to 1280x720
 */
static const uint8_t nt99436_1280x720_120fps_regs[] =
{
    0x3, 0x36, 0x44, 0x1f,
    0x3, 0x33, 0x98, 0x60,
    0x3, 0x32, 0x7c, 0x37,
    0x4, 0x32, 0x52, 0x21, 0x8b,
    0x3, 0x32, 0x5e, 0x14,
    0x3, 0x32, 0xe1, 0x03,
    0x3, 0x33, 0x26, 0x30,
    0x3, 0x33, 0x28, 0x8c,
    0x3, 0x33, 0x5d, 0x8c,
    0x3, 0x33, 0x99, 0x0a,
    0x3, 0x36, 0x0a, 0x5f,
    0x4, 0x36, 0x20, 0x18, 0x04,
    0x3, 0x33, 0x32, 0x1c,
    0x3, 0x33, 0x25, 0x1c,
    0x4, 0x33, 0x42, 0x1c, 0x18,
    0x4, 0x33, 0x5a, 0x1c, 0x26,
    0x4, 0x33, 0x6a, 0x1c, 0x18,
    0x3, 0x32, 0xcf, 0x30,
    0x4, 0x80, 0x4c, 0x01, 0x00,
    0x3, 0x3a, 0x0a, 0x07,
    0x3, 0x80, 0x3f, 0x27,
    0x3, 0x0b, 0x04, 0x01,
    0x3, 0x01, 0x38, 0x01,
    0x3, 0x83, 0x3f, 0x00,
    0x3, 0x0b, 0x06, 0x01,
    0x3, 0x03, 0x50, 0x01,
    0x3, 0x02, 0x0c, 0x03,
    0x4, 0x32, 0x4c, 0x03, 0x01,
    0x3, 0x80, 0x47, 0x3e,
    0x3, 0x80, 0x49, 0x3f,
    0x3, 0x32, 0x60, 0x07,
    0x3, 0x32, 0xf3, 0x02,
    0x4, 0x32, 0xca, 0x00, 0xc0,
    0x4, 0x33, 0x6c, 0x00, 0x7c,
    0x3, 0x32, 0xcf, 0x04,
    0x3, 0x32, 0x7c, 0x57,
    0x3, 0x32, 0xf4, 0x02,
    0x3, 0x80, 0x42, 0x4a,
    0x6, 0x80, 0x46, 0x3b, 0x3c, 0x3b, 0x3c,
    0x3, 0x01, 0x00, 0x00,
    0x4, 0x01, 0x36, 0x18, 0x00,
    0x3, 0x01, 0x14, 0x01,
    0x3, 0x03, 0x05, 0x04,
    0x3, 0x03, 0x07, 0x64,
    0x6, 0x03, 0x09, 0x68, 0x06, 0x01, 0x01,
    0x3, 0x03, 0x0f, 0xf0,
    0x4, 0x31, 0x31, 0x04, 0x64,
    0x3, 0x30, 0x2d, 0x00,
    0x4, 0x30, 0x28, 0x02, 0x02,
    0x4, 0x03, 0x42, 0x03, 0x0d,
    0x4, 0x03, 0x40, 0x03, 0x20,
    0xa, 0x03, 0x44, 0x00, 0x40, 0x00, 0x30, 0x0a, 0x3f, 0x05, 0xcf,
    0x3, 0x03, 0x81, 0x01,
    0x3, 0x03, 0x83, 0x01,
    0x3, 0x03, 0x85, 0x01,
    0x3, 0x03, 0x87, 0x03,
    0x4, 0x09, 0x00, 0x01, 0x21,
    0xa, 0x04, 0x08, 0x00, 0x00, 0x00, 0x00, 0x05, 0x00, 0x02, 0xd0,
    0x6, 0x03, 0x4c, 0x05, 0x00, 0x02, 0xd0,
    0x4, 0x03, 0x89, 0x00, 0x07,
    0x3, 0x02, 0x80, 0x02,
    0x3d,
};

/*
 * Xclk 24Mhz
 * max_framerate 30fps
 * mipi_datarate per lane 720Mbps, 2lane
 * resulution 2560x1440
 */
static const uint8_t nt99436_2560x1440_30fps_regs[] =
{
    0x3, 0x36, 0x44, 0x1f,
    0x3, 0x33, 0x98, 0x60,
    0x3, 0x32, 0x7c, 0x37,
    0x4, 0x32, 0x52, 0x21, 0x8b,
    0x3, 0x32, 0x5e, 0x14,
    0x3, 0x32, 0xe1, 0x03,
    0x3, 0x33, 0x26, 0x30,
    0x3, 0x33, 0x28, 0x8c,
    0x3, 0x33, 0x5d, 0x8c,
    0x3, 0x33, 0x99, 0x0a,
    0x3, 0x36, 0x0a, 0x5f,
    0x4, 0x36, 0x20, 0x18, 0x04,
    0x3, 0x33, 0x32, 0x1c,
    0x3, 0x33, 0x25, 0x1c,
    0x4, 0x33, 0x42, 0x1c, 0x18,
    0x4, 0x33, 0x5a, 0x1c, 0x26,
    0x4, 0x33, 0x6a, 0x1c, 0x18,
    0x3, 0x32, 0xcf, 0x30,
    0x4, 0x80, 0x4c, 0x01, 0x00,
    0x3, 0x3a, 0x0a, 0x07,
    0x3, 0x80, 0x3f, 0x27,
    0x3, 0x0b, 0x04, 0x01,
    0x3, 0x01, 0x38, 0x01,
    0x3, 0x83, 0x3f, 0x00,
    0x3, 0x0b, 0x06, 0x01,
    0x3, 0x03, 0x50, 0x01,
    0x3, 0x02, 0x0c, 0x03,
    0x4, 0x32, 0x4c, 0x03, 0x01,
    0x3, 0x80, 0x47, 0x3e,
    0x3, 0x80, 0x49, 0x3f,
    0x3, 0x01, 0x00, 0x00,
    0x4, 0x01, 0x36, 0x18, 0x00,
    0x3, 0x01, 0x14, 0x01,
    0x3, 0x03, 0x05, 0x06,
    0x3, 0x03, 0x07, 0x96,
    0x6, 0x03, 0x09, 0x68, 0x06, 0x01, 0x01,
    0x3, 0x03, 0x0f, 0xb4,
    0x4, 0x31, 0x31, 0x06, 0x96,
    0x3, 0x30, 0x2d, 0x00,
    0x4, 0x30, 0x28, 0x02, 0x02,
    0x4, 0x03, 0x42, 0x06, 0x1a,
    0x4, 0x03, 0x40, 0x06, 0x40,
    0xa, 0x03, 0x44, 0x00, 0x40, 0x00, 0x30, 0x0a, 0x3f, 0x05, 0xcf,
    0x3, 0x03, 0x81, 0x01,
    0x3, 0x03, 0x83, 0x01,
    0x3, 0x03, 0x85, 0x01,
    0x3, 0x03, 0x87, 0x01,
    0x4, 0x09, 0x00, 0x00, 0x11,
    0xa, 0x04, 0x08, 0x00, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x05, 0xa0,
    0x6, 0x03, 0x4c, 0x0a, 0x00, 0x05, 0xa0,
    0x4, 0x03, 0x89, 0x00, 0x07,
    0x3, 0x02, 0x80, 0x02,
    0x34,
};

static const struct nt99436_mode supported_modes[] =
{
    [NT99436_1280X720] = {
        .bus_fmt = MEDIA_BUS_FMT_SGRBG10_1X10,
        .width = 1280,
        .height = 720,
        .max_fps = {
            .numerator = 10000,
            .denominator = 1200000,
        },
        .exp_def = 0x46,
        .hts_def = 0x5dc * 2,
        .vts_def = 0x0320,
        .xvclk = 24000000,
        .link_freq = 720000000,
        .reg_list = nt99436_1280x720_120fps_regs,
        .reg_list_size = ARRAY_SIZE(nt99436_1280x720_120fps_regs),
        .hdr_mode = NO_HDR,
    },
    [NT99436_2560X1440] = {
        .bus_fmt = MEDIA_BUS_FMT_SGRBG10_1X10,
        .width = 2560,
        .height = 1440,
        .max_fps = {
            .numerator = 10000,
            .denominator = 300000,
        },
        .exp_def = 0x46,
        .hts_def = 0x5dc * 2,
        .vts_def = 0x0640,
        .xvclk = 24000000,
        .link_freq = 360000000,
        .reg_list = nt99436_2560x1440_30fps_regs,
        .reg_list_size = ARRAY_SIZE(nt99436_2560x1440_30fps_regs),
        .hdr_mode = NO_HDR,
    }
};

static ret_err_t nt99436_read_reg(struct nt99436 *dev, uint16_t reg, uint8_t *data)
{
    struct rt_i2c_msg msg[2];
    uint8_t send_buf[2];
    uint8_t recv_buf[1];
    int retry = 10;
    ret_err_t ret;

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
            return RT_EOK;
        }
        else
        {
            nt99436_err(dev, "read reg, retry=%d, reg [0x%x]\n", retry, reg);
            if (--retry)
                continue;
            else
                return RET_SYS_ERROR;
        }
    }
}

static ret_err_t nt99436_write_reg(struct nt99436 *dev, uint16_t reg, uint8_t data)
{
    uint8_t send_buf[3];
    struct rt_i2c_msg msg;
    int ret = 0;
    int retry = 10;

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
            return RT_EOK;
        }
        else
        {
            nt99436_err(dev, "write reg, retry:%d, reg [0x%x]-->0x%x\n", retry, reg, data);
            if (--retry)
                continue;
            else
                return RET_SYS_ERROR;
        }
    }
}

static int nt99436_write_multiple_reg_continue(struct nt99436 *dev, const uint8_t *i2c_data, int len)
{
    uint16_t i;
    struct rt_i2c_msg msg;
    int ret = 0;
    int offset = 0;
    int retry = 10;

    RT_ASSERT(i2c_data != RT_NULL);

    for (i = 0; i < i2c_data[len - 1];)
    {
        msg.addr = dev->i2c_addr;
        msg.flags = RT_I2C_WR;
        msg.buf = (uint8_t *)&i2c_data[offset + 1];
        msg.len = i2c_data[offset];
        ret = rt_i2c_transfer(dev->i2c_bus, &msg, 1);

        if (ret != 1)
        {
            nt99436_err(dev, "write multi-regs, retry=%d, addr=0x%02x%02x\n",
                        retry, i2c_data[offset + 1], i2c_data[offset + 2]);
            if (--retry)
                continue;
            else
                return RET_SYS_ERROR;
        }
        offset += (i2c_data[offset] + 1);
        retry = 10;
        i++;
    }

    return RT_EOK;
}

static ret_err_t rk_nt99436_set_expval(struct nt99436 *dev, struct rk_camera_exp_val *exp)
{
    ret_err_t ret = RT_EOK;
    uint32_t l_exp_time;
    uint32_t l_a_gain;
    uint8_t gain_idx_reg;
    uint8_t a_gain, d_gain, d_gain_fine;
    struct camera_board_desc *nt99436 = (struct camera_board_desc *)camera_nt99436;

    rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);

    if (!dev->has_init_exp && !dev->streaming && strcmp(nt99436->isp_subdev_name, RK_ISP_ASSIST_SUBDEV_NAME))
    {
        dev->init_exp = *exp;
        dev->has_init_exp = true;
        nt99436_dbg(dev, "don't stream, record exp\n");

        rt_mutex_release(&dev->mutex_lock);
        return ret;
    }

    l_exp_time = exp->reg_time[0];
    l_a_gain = exp->reg_gain[0];

    if (l_exp_time < NT99436_EXP_MIN)
        l_exp_time = NT99436_EXP_MIN;

    nt99436_dbg(dev, "total_time reg: 0x%x, total_gain reg 0x%x\n", l_exp_time, l_a_gain);

    gain_idx_reg = l_a_gain;
    ret = nt99436_write_reg(dev, NT99436_REG_EXP_LONG_H,
                            (uint8_t)NT99436_FETCH_EXP_H(l_exp_time));
    ret = nt99436_write_reg(dev, NT99436_REG_EXP_LONG_L,
                            (uint8_t)NT99436_FETCH_EXP_L(l_exp_time));
    ret = nt99436_write_reg(dev, NT99436_REG_GAIN_IDX, gain_idx_reg);

    rt_mutex_release(&dev->mutex_lock);

    return ret;
}

static ret_err_t rk_nt99436_set_vts(struct nt99436 *dev, uint32_t dst_vts)
{
    ret_err_t ret = RET_SYS_ENOSYS;

    nt99436_dbg(dev, "set vts: 0x%x \n", dst_vts);
    dev->dst_mode->vts_def = dst_vts;

    ret = nt99436_write_reg(dev, NT99436_REG_VTS_L,
                            (uint8_t)(dst_vts & 0xff));
    ret = nt99436_write_reg(dev, NT99436_REG_VTS_H,
                            (uint8_t)(dst_vts >> 8));

    return ret;
}

static ret_err_t rk_nt99436_set_flip_mirror(struct nt99436 *dev, uint32_t flip)
{
    ret_err_t ret = RET_SYS_ENOSYS;
    uint8_t flip_val = 0, pix_order_val = 0;

    nt99436_write_reg(dev, NT99436_GROUP_HOLD_REG, NT99436_GROUP_HOLD_START);
    ret = nt99436_read_reg(dev, NT99436_FLIP_MIRROR_REG, &flip_val);
    switch (flip)
    {
    case 0 ... 3:
        flip_val = NT99436_FETCH_MIRROR(flip_val, flip & 0x01);
        flip_val = NT99436_FETCH_FLIP(flip_val, (flip >> 1) & 0x01);
        break;
    default:
        flip_val = NT99436_FETCH_MIRROR(flip_val, false);
        flip_val = NT99436_FETCH_FLIP(flip_val, false);
        break;
    };
    nt99436_write_reg(dev, NT99436_GROUP_HOLD_REG, NT99436_GROUP_HOLD_END);
    nt99436_dbg(dev, "flip 0x%x, reg val 0x%x pixel order 0x%x\n", flip, flip_val, pix_order_val);

    return ret;
}

static void nt99436_stream_on(struct nt99436 *dev)
{
    nt99436_dbg(dev, "stream_on enter tick:%u\n", rt_tick_get());

    rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);

    nt99436_write_multiple_reg_continue(dev, dev->cur_mode->reg_list, dev->cur_mode->reg_list_size);

#ifndef RT_USING_CAM_STREAM_ON_LATE
    if (dev->has_init_exp)
    {
        rt_mutex_release(&dev->mutex_lock);
        rk_nt99436_set_expval(dev, &dev->init_exp);
        rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
    }
    rk_nt99436_set_flip_mirror(dev, dev->flip);

    nt99436_write_reg(dev, NT99436_REG_STREAM_CTRL, NT99436_STREAM_ON);
    dev->streaming = true;
#endif

    rt_mutex_release(&dev->mutex_lock);
    nt99436_dbg(dev, "stream_on exit tick:%u\n", rt_tick_get());
}

static void nt99436_stream_on_late(struct nt99436 *dev)
{
    nt99436_dbg(dev, "stream_on_late enter tick:%u\n", rt_tick_get());

    rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);

    if (dev->has_init_exp)
    {
        rt_mutex_release(&dev->mutex_lock);
        rk_nt99436_set_expval(dev, &dev->init_exp);
        rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
    }
    rk_nt99436_set_flip_mirror(dev, dev->flip);

    nt99436_write_reg(dev, NT99436_REG_STREAM_CTRL, NT99436_STREAM_ON);
    rt_mutex_release(&dev->mutex_lock);
    dev->streaming = true;

    nt99436_dbg(dev, "stream_on_late exit tick:%u\n", rt_tick_get());
}

static void nt99436_stream_off(struct nt99436 *dev)
{
    struct rt_i2c_bus_device *i2c_bus;

    i2c_bus = dev->i2c_bus;
    if (i2c_bus)
    {
        rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);

        nt99436_write_reg(dev, NT99436_REG_STREAM_CTRL, NT99436_STREAM_OFF);

        rt_mutex_release(&dev->mutex_lock);
    }
    dev->streaming = false;
}

ret_err_t rk_nt99436_init(struct rk_camera_device *dev)
{
    ret_err_t ret = RT_EOK;
    struct nt99436 *nt99436;

    RT_ASSERT(dev != RT_NULL);
    nt99436 = (struct nt99436 *)dev;
    struct rk_camera_device *camera = (struct rk_camera_device *)&nt99436->parent;

    if (nt99436)
    {
        camera->info.mbus_fmt.width = nt99436->cur_mode->width;
        camera->info.mbus_fmt.height = nt99436->cur_mode->height;
        camera->info.mbus_fmt.pixelcode = nt99436->cur_mode->bus_fmt;//0x0c uyvy;0x08 vyuy;0x04 yvyu;0x00 yuyv
        camera->info.mbus_fmt.field = 0;
        camera->info.mbus_fmt.colorspace = 0;
        camera->info.mbus_config.linked_freq = nt99436->cur_mode->link_freq;
        camera->info.mbus_config.mbus_type = CAMERA_MBUS_CSI2_DPHY;
        camera->info.mbus_config.flags = MEDIA_BUS_FLAGS_CSI2_LVDS_LANES_2 |
                                         MEDIA_BUS_FLAGS_CSI2_LVDS_CLOCK_MODE_CONTIN;
        camera->info.hdr_mode =  nt99436->cur_mode->hdr_mode;
    }
    else
    {
        ret = RET_SYS_ENOSYS;
    }

    return ret;
}

static ret_err_t rk_nt99436_open(struct rk_camera_device *dev, rt_uint16_t oflag)
{
    ret_err_t ret = RT_EOK;

    RT_ASSERT(dev != RT_NULL);

    return ret;
}

ret_err_t rk_nt99436_close(struct rk_camera_device *dev)
{
    uint8_t ret = RT_EOK;

    RT_ASSERT(dev != RT_NULL);

    return ret;
}

static ret_err_t rk_nt99436_get_expinf(struct nt99436 *dev, struct rk_camera_exp_info *exp)
{
    ret_err_t ret = RT_EOK;
    const struct nt99436_mode *mode;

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

static ret_err_t rk_nt99436_get_exp_init(struct nt99436 *dev, struct rk_camera_exp_val *exp_val)
{
    ret_err_t ret = RT_EOK;

    exp_val->reg_time[0] = dev->init_exp.reg_time[0];
    exp_val->reg_gain[0] = dev->init_exp.reg_gain[0];
    exp_val->reg_time[1] = dev->init_exp.reg_time[1];
    exp_val->reg_gain[1] = dev->init_exp.reg_gain[1];
    nt99436_info(dev, "get init exp_val reg_time 0x%08x reg_gain 0x%08x reg_s_time 0x%08x reg_s_gain 0x%08x\n",
                 dev->init_exp.reg_time[0], dev->init_exp.reg_gain[0], dev->init_exp.reg_time[1], dev->init_exp.reg_gain[1]);

    return ret;
}

static ret_err_t rk_nt99436_get_intput_fmt(struct nt99436 *dev, struct rk_camera_mbus_framefmt *mbus_fmt)
{
    ret_err_t ret = RT_EOK;
    const struct nt99436_mode *mode;

    mode = dev->cur_mode;
    mbus_fmt->width = mode->width;
    mbus_fmt->height = mode->height;
    mbus_fmt->field = 0;
    mbus_fmt->pixelcode = mode->bus_fmt;

    return ret;
}

static ret_err_t rk_nt99436_set_intput_fmt(struct nt99436 *dev, struct rk_camera_mbus_framefmt *mbus_fmt)
{
    ret_err_t ret = RT_EOK;
    const struct nt99436_mode *mode;
    int i;
    bool is_find_fmt = false;
    struct camera_board_desc *nt99436 = (struct camera_board_desc *)camera_nt99436;

    nt99436_info(dev, "dst resulotion, width %d, height %d\n",
                 mbus_fmt->width, mbus_fmt->height);
    if (mbus_fmt->width == dev->dst_mode->width &&
            mbus_fmt->height == dev->dst_mode->height)
    {
        mode = dev->dst_mode;
        is_find_fmt = true;
    }
    else
    {
        for (i = 0; i < ARRAY_SIZE(supported_modes); i++)
        {
            mode = &supported_modes[i];
            if (mbus_fmt->width == mode->width &&
                    mbus_fmt->height == mode->height)
            {
                is_find_fmt = true;
                break;
            }
        }
    }
    if (is_find_fmt)
    {
        if (mode->width != dev->cur_mode->width || !strcmp(dev->name, RK_ISP_ASSIST_SUBDEV_NAME))
        {
            dev->cur_mode = mode;
            rt_mutex_take(&dev->mutex_lock, RT_WAITING_FOREVER);
            HAL_GPIO_SetPinLevel((struct GPIO_REG *)nt99436->rst_gpio.gpio_group,
                                 nt99436->rst_gpio.gpio_pin,
                                 !nt99436->rst_active);
            HAL_DelayMs(1);
            HAL_GPIO_SetPinLevel((struct GPIO_REG *)nt99436->rst_gpio.gpio_group,
                                 nt99436->rst_gpio.gpio_pin,
                                 nt99436->rst_active);
            HAL_DelayMs(12);
            nt99436_write_multiple_reg_continue(dev, dev->cur_mode->reg_list, dev->cur_mode->reg_list_size);
            ret = rk_nt99436_set_flip_mirror(dev, dev->flip);
            rt_mutex_release(&dev->mutex_lock);
        }
    }

    return ret;
}

static ret_err_t rk_nt99436_match_dst_config(struct nt99436 *dev, struct rk_camera_dst_config *dst_config)
{
    ret_err_t ret = RET_SYS_ENOSYS;
    const struct nt99436_mode *mode;
    int i, cur_fps, dst_fps, cur_vts, dst_vts;

    dst_fps = dst_config->cam_fps_denominator / dst_config->cam_fps_numerator;
    dev->flip = dst_config->cam_mirror_flip;

    nt99436_info(dev, "cur resulotion, width %d, height %d, fps %d!\n",
                 dev->cur_mode->width, dev->cur_mode->height,
                 dev->cur_mode->max_fps.denominator / dev->cur_mode->max_fps.numerator);
    //match current resolution config
    for (i = 0; i < ARRAY_SIZE(supported_modes); i++)
    {
        mode = &supported_modes[i];
        if (dst_config->width == mode->width &&
                dst_config->height == mode->height)
        {
            dev->dst_mode = (struct nt99436_mode *)mode;
            ret = RT_EOK;
            nt99436_info(dev, "find dst resulotion, width %d, height %d, fps %d!\n",
                         dst_config->width, dst_config->height, dst_fps);
            break;
        }
    }
    if (i == ARRAY_SIZE(supported_modes))
    {
        nt99436_err(dev, "not find match resulotion\n");
        return -RT_EINVAL;
    }

    cur_fps = dev->dst_mode->max_fps.denominator / dev->dst_mode->max_fps.numerator;
    cur_vts = dev->dst_mode->vts_def;

    //match fps config
    if (cur_fps == dst_fps)
        return RT_EOK;

    if (dst_fps > cur_fps)
    {
        nt99436_err(dev, "dst fps is larger than cur fps\n");
        return -RT_EINVAL;
    }

    dst_vts = cur_fps * cur_vts / dst_fps;

    dev->dst_mode->max_fps.denominator = dst_config->cam_fps_denominator;
    dev->dst_mode->max_fps.numerator = dst_config->cam_fps_numerator;
    dev->dst_mode->vts_def = dst_vts;

    return ret;
}

ret_err_t rk_nt99436_control(struct rk_camera_device *dev,
                             dt_cmd_t cmd,
                             void *args)
{
    ret_err_t ret = RT_EOK;
    struct nt99436 *nt99436;

    RT_ASSERT(dev != RT_NULL);
    nt99436 = (struct nt99436 *)dev;

    switch (cmd)
    {

    case RK_DEVICE_CTRL_DEVICE_INIT:
    {
        ret = rk_nt99436_init(dev);
    }
    break;

    case RK_DEVICE_CTRL_CAMERA_STREAM_ON:
    {
        nt99436_stream_on(nt99436);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_STREAM_OFF:
    {
        nt99436_stream_off(nt99436);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_GET_EXP_INF:
    {
        ret = rk_nt99436_get_expinf(nt99436, (struct rk_camera_exp_info *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_GET_EXP_INIT:
    {
        ret = rk_nt99436_get_exp_init(nt99436, (struct rk_camera_exp_val *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_SET_EXP_VAL:
    {
        ret = rk_nt99436_set_expval(nt99436, (struct rk_camera_exp_val *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_SET_VTS_VAL:
    {
        ret = rk_nt99436_set_vts(nt99436, *(uint32_t *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_GET_FORMAT:
    {
        ret = rk_nt99436_get_intput_fmt(nt99436, (struct rk_camera_mbus_framefmt *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_SET_FORMAT:
    {
        ret = rk_nt99436_set_intput_fmt(nt99436, (struct rk_camera_mbus_framefmt *)args);
    }
    break;
    case RK_DEVICE_CTRL_CID_MATCH_CAM_CONFIG:
    {
        ret = rk_nt99436_match_dst_config(nt99436, (struct rk_camera_dst_config *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_SET_FLIPMIRROR:
    {
        ret = rk_nt99436_set_flip_mirror(nt99436, *(uint32_t *)args);
    }
    break;
    case RK_DEVICE_CTRL_CAMERA_STREAM_ON_LATE:
    {
        nt99436_stream_on_late(nt99436);
    }
    break;
    default:
        nt99436_dbg(nt99436, "exit CMD %d\n", cmd);
        break;
    }

    return ret;
}

struct rk_camera_ops rk_nt99436_ops =
{
    .init       = rk_nt99436_init,
    .open       = rk_nt99436_open,
    .control    = rk_nt99436_control,
};

int rk_camera_nt99436_init(void)
{
    ret_err_t ret = RT_EOK;
    const struct camera_board_desc *nt99436_desc;
    uint8_t gain_idx_h, gain_idx_l, exp_reg_h, exp_reg_l;
    uint32_t gain_idx = 0, exp_reg = 0;

    for (nt99436_desc = camera_nt99436; nt99436_desc->i2c_addr != 0; nt99436_desc++)
    {
        struct nt99436 *nt99436;
        struct clk_gate *clkgate;
        struct rk_camera_device *camera;

        nt99436 = rt_malloc(sizeof(struct nt99436));
        if (!nt99436)
        {
            rt_kprintf("malloc nt99436 failed\n");
            return -RT_ENOMEM;
        }

        rt_memset(nt99436, 0x0, sizeof(struct nt99436));

        camera = &nt99436->parent;
        camera->ops = &rk_nt99436_ops;

        rt_memcpy(nt99436->name, nt99436_desc->isp_subdev_name, RK_CAMERA_DEVICE_NAME_SIZE);
        rt_memcpy(nt99436->i2c_name, nt99436_desc->i2c_bus, RK_CAMERA_I2C_NAME_SIZE);

        nt99436->i2c_bus = (struct rt_i2c_bus_device *)rt_device_find(nt99436->i2c_name);
        if (nt99436->i2c_bus == RT_NULL)
        {
            nt99436_err(nt99436, "can't find i2c bus:%s\n", nt99436->i2c_name);
            rt_free(nt99436);
            continue;
        }

        if (nt99436_desc->mode_id <= NT99436_MODE_ID_MAX)
        {
            nt99436_dbg(nt99436, "mode_id: %d\n", nt99436_desc->mode_id);
            nt99436->cur_mode = &supported_modes[nt99436_desc->mode_id];
        }
        else
        {
            nt99436_info(nt99436, "mode id is over range, default use mode_id: 0\n");
            nt99436->cur_mode = &supported_modes[0];
        }

        nt99436->time_valid_delay = nt99436_desc->time_valid_delay;
        nt99436->gain_valid_delay = nt99436_desc->gain_valid_delay;
        nt99436->i2c_addr = nt99436_desc->i2c_addr;

        nt99436->i2c_bus->timeout = 10;

        if (nt99436_desc->mclk_out_gate_id && nt99436_desc->mclk_id)
        {
            clk_set_rate(nt99436_desc->mclk_id, nt99436->cur_mode->xvclk);
            HAL_CRU_ClkEnable(nt99436_desc->mclk_out_gate_id);
        }

        rt_mutex_init(&nt99436->mutex_lock, "nt99436_mutex", RT_IPC_FLAG_FIFO);
        RT_ASSERT(rt_object_get_type(&nt99436->mutex_lock.parent.parent) == RT_Object_Class_Mutex);
        camera->i2c_bus = nt99436->i2c_bus;
        rt_memcpy(camera->name, nt99436->name, RK_CAMERA_DEVICE_NAME_SIZE);
        ret = rk_camera_register(camera, camera->name, nt99436);

        ///* preroll mode gain idx reg is 0x14b_l 0x14c_h*/
        //nt99436_read_reg(nt99436, 0x0a8e, &gain_idx_l);
        //nt99436_read_reg(nt99436, 0x0a8f, &gain_idx_h);
        //gain_idx = gain_idx_h << 8 | gain_idx_l;
        ///* preroll mode time idx reg is 0x149_l 0x14a_h*/
        //nt99436_read_reg(nt99436, 0x0a8a, &exp_reg_l);
        //nt99436_read_reg(nt99436, 0x0a8b, &exp_reg_h);
        //exp_reg = exp_reg_h << 8 | exp_reg_l;
        //nt99436_info(nt99436, "Pre-Record gain_idx %x %x %x, exp %x %x %x\n", gain_idx_l, gain_idx_h, gain_idx, exp_reg_l, exp_reg_h, exp_reg);
        nt99436->init_exp.reg_time[0] = exp_reg;
        nt99436->init_exp.reg_gain[0] = gain_idx;

        if (nt99436_desc->rst_gpio.gpio_group)
        {
            HAL_GPIO_SetPinDirection((struct GPIO_REG *)nt99436_desc->rst_gpio.gpio_group,
                                     nt99436_desc->rst_gpio.gpio_pin,
                                     GPIO_OUT);
            HAL_GPIO_SetPinLevel((struct GPIO_REG *)nt99436_desc->rst_gpio.gpio_group,
                                 nt99436_desc->rst_gpio.gpio_pin,
                                 !nt99436_desc->rst_active);
            HAL_DelayMs(1);//todo
            HAL_GPIO_SetPinLevel((struct GPIO_REG *)nt99436_desc->rst_gpio.gpio_group,
                                 nt99436_desc->rst_gpio.gpio_pin,
                                 nt99436_desc->rst_active);
        }
        if (nt99436_desc->pwdn_gpio.gpio_group)
        {
            HAL_GPIO_SetPinDirection((struct GPIO_REG *)nt99436_desc->pwdn_gpio.gpio_group,
                                     nt99436_desc->pwdn_gpio.gpio_pin,
                                     GPIO_OUT);
            HAL_GPIO_SetPinLevel((struct GPIO_REG *)nt99436_desc->pwdn_gpio.gpio_group,
                                 nt99436_desc->pwdn_gpio.gpio_pin,
                                 nt99436_desc->pwdn_active);
        }
        HAL_DelayMs(12);

        if (ret)
        {
            nt99436_err(nt99436, "regster failed\n");
            rt_free(nt99436);
        }
    }

    return ret;
}

#if defined(__RT_THREAD__)
INIT_DEVICE_EXPORT(rk_camera_nt99436_init);
#endif
#endif
