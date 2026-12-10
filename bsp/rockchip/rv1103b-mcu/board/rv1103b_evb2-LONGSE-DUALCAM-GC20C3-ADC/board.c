/*
 * Copyright (c) 2026 Rockchip Electronics Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-09-03     first implementation for longse dual gc20c3
 */

#include <rthw.h>
#include <rtthread.h>

#ifdef RT_USING_ISP3
#include "drv_isp3.h"
#endif

#ifdef RT_USING_GC20C3
#include "board.h"
#include "camera.h"

const struct camera_board_desc camera_gc20c3[] =
{
    {
        /* main camera: gc20c3@31, dphy2(MIPI0), MCLK0 */
        .i2c_addr = 0x31,
        .rst_gpio =
        {
            .gpio_pin = GPIO_PIN_B4,
            .gpio_group = GPIO2,
        },
        .time_valid_delay = 2,
        .gain_valid_delay = 2,
        .width = 960,
        .height = 540,
        .maxfps = 90,
        .lanes = 2,
        .pixelcode = MEDIA_BUS_FMT_SGRBG10_1X10,
        .hdr_mode = NO_HDR,
        .dst_width = 1920,
        .dst_height = 1080,
        .dst_maxfps = 30,
        .dst_pixelcode = MEDIA_BUS_FMT_SGRBG10_1X10,
        .dst_hdr_mode = NO_HDR,
        .isp_subdev_name = RK_ISP_MAIN_SUBDEV_NAME,
        .i2c_bus = "i2c4",
        .rst_active = 1,
        .mclk_id = CLK_MIPI0_OUT2IO,
        .mclk_out_gate_id = CLK_MIPI0_OUT2IO_GATE,
    },
    {
        /* assist camera: gc20c3_1@10, dphy1(MIPI1), MCLK1 */
        .i2c_addr = 0x10,
        .rst_gpio =
        {
            .gpio_pin = GPIO_PIN_B4,
            .gpio_group = GPIO2,
        },
        .time_valid_delay = 2,
        .gain_valid_delay = 2,
        .width = 960,
        .height = 540,
        .maxfps = 90,
        .lanes = 2,
        .pixelcode = MEDIA_BUS_FMT_SGRBG10_1X10,
        .hdr_mode = NO_HDR,
        .dst_width = 1920,
        .dst_height = 1080,
        .dst_maxfps = 30,
        .dst_pixelcode = MEDIA_BUS_FMT_SGRBG10_1X10,
        .dst_hdr_mode = NO_HDR,
        .isp_subdev_name = RK_ISP_ASSIST_SUBDEV_NAME,
        .i2c_bus = "i2c4",
        .rst_active = 1,
        .mclk_id = CLK_MIPI1_OUT2IO,
        .mclk_out_gate_id = CLK_MIPI1_OUT2IO_GATE,
    },
    { /* sentinel */ }
};
#endif

#ifdef RT_USING_ISP3
void cif_hw_config(void)
{
    struct dphy_board_desc *csi2_dphy = (struct dphy_board_desc *)&csi2_dphy_board;
    struct csi2_board_desc *csi_host_0 = (struct csi2_board_desc *)&csi2_host0_board;
    struct csi2_board_desc *csi_host_1 = (struct csi2_board_desc *)&csi2_host1_board;
    struct vicap_board_desc *vicap = (struct vicap_board_desc *)&vicap_board;

    csi2_dphy->enable = true;
    csi2_dphy->csi2_dphy1.enable = true;
    csi2_dphy->csi2_dphy1.csi_host_idx = 0;
    csi2_dphy->csi2_dphy1.data_lanes = 2;
    csi2_dphy->csi2_dphy1.isp_subdev_name = RK_ISP_MAIN_SUBDEV_NAME;

    csi2_dphy->csi2_dphy2.enable = true;
    csi2_dphy->csi2_dphy2.csi_host_idx = 1;
    csi2_dphy->csi2_dphy2.data_lanes = 2;
    csi2_dphy->csi2_dphy2.isp_subdev_name = RK_ISP_ASSIST_SUBDEV_NAME;

    csi_host_0->enable = true;
    csi_host_1->enable = true;

    vicap->enable = true;
}
#endif
