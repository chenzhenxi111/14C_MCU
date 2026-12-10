/**
  * Copyright (c) 2022 Rockchip Electronic Co.,Ltd
  *
  * SPDX-License-Identifier: Apache-2.0
  ******************************************************************************
  * @version V0.0.1
  *
  * Change Logs:
  * Date           Author          Notes
  * 2024-11-13     Su Yuefu      first implementation
  *
  ******************************************************************************
  */

#ifndef _PRE_RECORD_COMMON_H_
#define _PRE_RECORD_COMMON_H_

#include "../drivers/isp3/drv_isp3.h"

#include "rkisp32-config.h"
#include "rkisp33-config.h"

#include "rk_meta.h"
#include "sensor_init_info.h"
#include "sensor_iq_info.h"
#include "sensor_2a_common.h"
#include "rk_meta_app_param.h"

#define EXP_VAL_LOG_NUM 8

#define FIXED_FLT_EPSILON 1           // minimum precision limit
#define FIXEDPREC         16          // Fixed Point Number, 16 decimal places
#define FIXED_INT_PART    0xFFFF0000  // integer part
#define FIXED_FRA_PART    0x0000FFFF  // fractional part

#define INT2FIX(i)     (((int32_t)(i)) << FIXEDPREC)
#define FLOAT2FIX(i)   (int32_t)((i) * (1 << FIXEDPREC))
#define FLOAT2LFIX(i)  (int64_t)((i) * (1 << FIXEDPREC))
#define FIX2INT(i)     (int32_t)((i) >> FIXEDPREC)
#define FIX_ADD(a, b)  ((a) + (b))
#define FIX_DIF(a, b)  ((a) - (b))
#define FIX_NEG(a)     (-(a))
#define FIX_ONE        INT2FIX(1)
#define FIX_MUL(a, b)  ((FIXED)(((LFIXED)(a)) * ((LFIXED)(b)) >> FIXEDPREC))
#define FIX_LMUL(a, b) ((LFIXED)(((LFIXED)(a)) * ((LFIXED)(b)) >> FIXEDPREC))
#define FIX_RMUL(a, b) ((FIXED)((((LFIXED)(a)) * ((LFIXED)(b)) + (FIX_ONE >> 1)) >> FIXEDPREC))
#define FIX_DIV(a, b)  ((FIXED)((((LFIXED)(a)) << FIXEDPREC) / (LFIXED)(MAX(b, FIXED_FLT_EPSILON))))
#define FIX_LDIV(a, b) ((LFIXED)((((LFIXED)(a)) << FIXEDPREC) / (LFIXED)(MAX(b, FIXED_FLT_EPSILON))))
#define FIX_POW(a, b)  (b == INT2FIX(-1) ? FIX_DIV(FIX_ONE, a) : a)
#define FIX_ABS(a, b)  (a > b ? (a - b) : (b - a))

typedef uint32_t AE_RESULT;
typedef int32_t FIXED;
typedef int64_t LFIXED;

struct expval_log
{
    uint32_t set_to_sensor;
    uint32_t frame_id;
    FIXED exposure;
    struct rk_camera_exp_val exp;
};

struct iq_config
{
    rt_thread_t stat_tid;
    rt_thread_t exp_tid;
    uint32_t stat_exit;
    uint32_t exp_exit;
    rt_sem_t stat_exitsem;
    rt_sem_t exp_exitsem;
    rt_device_t isp;
    rt_device_t sensor;
    rt_sem_t exp_sem;
    rt_mutex_t exp_mutex;
    struct expval_log expval;

    struct expval_log explog[EXP_VAL_LOG_NUM];
    uint32_t explog_wid;
    uint32_t frame_id;

    uint32_t skip_stat_num;
    uint32_t skip_stat_idx;
    uint32_t exp_dly;
    uint32_t is_match;
    uint32_t is_over_range;
    uint32_t conv_num;
};

#define MAX_PRE_BUF_NUM 4

struct shared_data
{
    uint16_t enable;
    uint16_t complete;
    uint16_t frame_num;
    uint16_t hdr_mode;
    uint16_t rtt_mode;  // 0: normal, 1: multi-frame, 2: single-frame
    uint16_t width;     // arm resolution, used by setting ISP config
    uint16_t height;    // arm resolution, used by setting ISP config
    uint16_t camera_num;
    uint16_t camera_index;
    uint16_t md_flag;  // 0: no move, 1: move

    uint32_t exp_time[3];
    uint32_t exp_gain[3];
    uint32_t exp_time_reg[3];
    uint32_t exp_gain_reg[3];
    uint32_t exp_isp_dgain[3];
    uint32_t dcg_mode[3]; // 0: normal, 1: low-dcg, 2: high-dcg
    uint32_t nr_buf_size;
    uint32_t share_mem_size;

    uint32_t pre_buf_num;
    uint32_t pre_buf_addr[MAX_PRE_BUF_NUM];
#ifdef ISP_HW_V32
    struct isp32_isp_params_cfg cfg;
#elif ISP_HW_V33
    struct isp33_isp_params_cfg cfg;
#endif
} __attribute__((packed));

struct __packed _raw_data
{
    uint16_t flag;
    uint32_t size;
    uint32_t ddr_haddr;
    uint32_t ddr_laddr;
    uint32_t raw_size;
};

struct __packed _raw_format
{
    uint16_t flag;
    uint32_t size;
    uint16_t vesrion;
    char sensor[32];
    char scene[32];
    uint32_t frame_no;
    uint16_t width;
    uint16_t height;
    uint8_t bitw;
    uint8_t bayer;
    uint8_t hdr_frame_cnt;
    uint8_t frame_type;
    uint8_t buf_type;
    uint16_t row_len;
    uint16_t valid_row_len;
    char remark[32];
};

struct __packed _frame_inf
{
    uint16_t flag;
    uint32_t size;
    uint16_t vesrion;
    float normal_exp;
    float normal_gain;
    float hdr_exp_l;
    float hdr_exp_m;
    float hdr_exp_s;
    float hdr_gain_l;
    float hdr_gain_m;
    float hdr_gain_s;
    float awg_rgain;
    float awg_bgain;
    char awg_ill[16];
};

struct __packed _isp_reg
{
    uint16_t flag;
    uint32_t size;
};

struct __packed _ispp_reg
{
    uint16_t flag;
    uint32_t size;
};

struct __packed _isp_platform
{
    uint16_t flag;
    uint32_t size;
    char   chip[32];
    char   isp[32];
    char   aiq[32];
    char   kernel[32];
    char   driver[32];
};

union __packed rkisp_raw_data
{
    uint16_t file_start;
    struct __packed _raw_data raw_data;
    struct __packed _raw_format raw_format;
    struct __packed _frame_inf frame_inf;
    struct __packed _isp_reg isp_reg;
    struct __packed _ispp_reg  ispp_reg;
    struct __packed _isp_platform isp_platform;
    uint16_t file_end;
};

#endif
