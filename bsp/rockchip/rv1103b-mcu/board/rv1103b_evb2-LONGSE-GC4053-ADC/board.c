/*
 * Copyright (c) 2026 Rockchip Electronics Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-09-21     Rockchip     first implementation for gc4053 thunderboot
 */

#include <rthw.h>
#include <rtthread.h>

#ifdef RT_USING_GC4053
#include "board.h"
#include "camera.h"

const struct camera_board_desc camera_gc4053 =
{
    /* gc4053@0x31, dphy2(mipi1_csi2 -> cif1), MCLK0
     * lane 物理接在 lane2-3 焊盘, 链路必须走 dphy2 (gerrit 305707 接线)
     * GPIO 按客户常电 dts: reset GPIO2_B4 active-high, 无 pwdn */
    .i2c_addr = 0x31,
    .rst_gpio =
    {
        .gpio_pin = GPIO_PIN_B4,
        .gpio_group = GPIO2,
    },
    .time_valid_delay = 2,
    .gain_valid_delay = 2,
    .width = 1280,
    .height = 720,
    .maxfps = 60,
    .lanes = 2,
    .pixelcode = MEDIA_BUS_FMT_SGRBG10_1X10,
    .hdr_mode = NO_HDR,
    .dst_width = 2560,
    .dst_height = 1440,
    .dst_maxfps = 10,
    .dst_pixelcode = MEDIA_BUS_FMT_SGRBG10_1X10,
    .dst_hdr_mode = NO_HDR,
    .isp_subdev_name = RK_ISP_MAIN_SUBDEV_NAME,
    .i2c_bus = "i2c4",
    .rst_active = 1,
    .mclk_id = CLK_MIPI0_OUT2IO,
    .mclk_out_gate_id = CLK_MIPI0_OUT2IO_GATE,
};
#endif

#ifdef RT_USING_ISP3
void cif_hw_config(void)
{
    struct dphy_board_desc *csi2_dphy = (struct dphy_board_desc *)&csi2_dphy_board;
    struct csi2_board_desc *csi_host_0 = (struct csi2_board_desc *)&csi2_host0_board;
    struct csi2_board_desc *csi_host_1 = (struct csi2_board_desc *)&csi2_host1_board;
    struct vicap_board_desc *vicap = (struct vicap_board_desc *)&vicap_board;

    /* 本板 gc4053 lane 接 lane2-3 焊盘 → 仅 dphy2 + csi_host1.
     * 不要使能 dphy1: 双 dphy 分支会按 dphy1 的 subdev/idx 选 host0 时钟组,
     * 导致 host1 的 CLK_RXBYTECLKHS_1 被门控(fail45 实验已验证) */
    csi2_dphy->enable = true;
    csi2_dphy->csi2_dphy1.enable = true;
    csi2_dphy->csi2_dphy1.csi_host_idx = 0;
    csi2_dphy->csi2_dphy1.data_lanes = 2;
    csi2_dphy->csi2_dphy1.isp_subdev_name = RK_ISP_ASSIST_SUBDEV_NAME;

    csi2_dphy->csi2_dphy2.enable = true;
    csi2_dphy->csi2_dphy2.csi_host_idx = 1;
    csi2_dphy->csi2_dphy2.data_lanes = 2;
    csi2_dphy->csi2_dphy2.isp_subdev_name = RK_ISP_MAIN_SUBDEV_NAME;

    csi_host_0->enable = false;
    csi_host_1->enable = true;

    vicap->enable = true;
}
#endif
