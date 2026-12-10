#include "stddef.h"
#include "stdint.h"
#include "stdio.h"
#include "stdlib.h"
#include "string.h"

#include "rkaiq_calib.h"

//iq parse need!!
#ifdef ISP_HW_V32
int g_rkaiq_isp_hw_ver = 32;
#elif ISP_HW_V33
int g_rkaiq_isp_hw_ver = 33;
#endif

#define RTT_IQ_BIN_TYPE 0xFFFFFF01

typedef struct __map_index
{
    void *dst_offset;
    void *ptr_offset;
    size_t len;
} map_index_t;

int rkaiq_parse_bin_map(uint8_t *data, size_t len)
{
    size_t map_len = *(size_t *)(data + (len - sizeof(size_t)));
    size_t map_offset = *(size_t *)(data + (len - sizeof(size_t) * 2));
    size_t map_index = 0;
    map_index_t *map_addr = NULL;

    map_addr = (map_index_t *)(data + map_offset);

    for (map_index = 0; map_index < map_len; map_index++)
    {
        map_index_t tmap = (map_addr[map_index]);
        void **dst_obj_addr = (void **)(data + (size_t)tmap.dst_offset);
        *dst_obj_addr = data + (uintptr_t)tmap.ptr_offset;
    }

    return 0;
}

CamCalibDbProj_t *rkaiq_calib_load(void *offset, size_t len)
{
    CamCalibDbProj_t *calibproj = NULL;

    if (!offset || len <= 0)
    {
        return NULL;
    }

    rkaiq_parse_bin_map((uint8_t *)offset, len);

    calibproj = (CamCalibDbProj_t *)offset;

    return calibproj;
}

int rkaiq_calib_write
(
    CamCalibDbProj_t *calibproj,
    CamCalibDbV2Context_t *def_calib,
    int app_flip,
    int app_fps
)
{
    if (!def_calib || !calibproj || !calibproj->main_scene ||
            !calibproj->main_scene[0].sub_scene)
    {
        rt_kprintf("%s input invalid!\n", __func__);
        return -1;
    }

    //sync mirror/flip value in IQ sensor_calib
    calibproj->sensor_calib.CISFlip = app_flip;

    //sync fps value in all IQ calib_scene
    for (int i = 0; i < calibproj->main_scene_len; i++)
    {
        for (int j = 0; j < calibproj->main_scene[i].sub_scene_len; j++)
        {
            def_calib->calib_scene = (char *)(calibdbv2_get_scene_ptr(&calibproj->main_scene[i].sub_scene[j]));

#ifdef ISP_HW_V32
            CalibDb_Aec_ParaV2_t *aec_calib = (CalibDb_Aec_ParaV2_t *)(CALIBDBV2_GET_MODULE_PTR((void *)(def_calib), ae_calib));
            if (!aec_calib)
            {
                rt_kprintf("%s get aec_calib ptr failed!\n", __func__);
                return -1;
            }
            if (aec_calib->CommCtrl.AecFrameRateMode.isFpsFix == false && aec_calib->CommCtrl.AecFrameRateMode.FpsValue > 0)
            {
                rt_kprintf("scene(%s) frmRate: mode=%d, val=%d, keep fps\n", calibproj->main_scene[i].sub_scene[j].name,
                           aec_calib->CommCtrl.AecFrameRateMode.isFpsFix, (int)aec_calib->CommCtrl.AecFrameRateMode.FpsValue);
            }
            else
            {
                rt_kprintf("scene(%s) frmRate: mode=%d, val=%d, update fps=%d\n", calibproj->main_scene[i].sub_scene[j].name,
                           aec_calib->CommCtrl.AecFrameRateMode.isFpsFix, (int)aec_calib->CommCtrl.AecFrameRateMode.FpsValue, app_fps);
                aec_calib->CommCtrl.AecFrameRateMode.FpsValue = app_fps;
            }

#elif ISP_HW_V33
            ae_param_t *aec_calib = (ae_param_t *)(CALIBDBV2_GET_MODULE_PTR((void *)(def_calib), ae_calib));
            if (!aec_calib)
            {
                rt_kprintf("%s get aec_calib ptr failed!\n", __func__);
                return -1;
            }
            if (aec_calib->commCtrl.frmRate.sw_aeT_frmRate_mode == ae_frmRate_auto_mode && aec_calib->commCtrl.frmRate.sw_aeT_frmRate_val > 0)
            {
                rt_kprintf("scene(%s) frmRate: mode=%d, val=%d, keep fps\n", calibproj->main_scene[i].sub_scene[j].name,
                           aec_calib->commCtrl.frmRate.sw_aeT_frmRate_mode, (int)aec_calib->commCtrl.frmRate.sw_aeT_frmRate_val);
            }
            else
            {
                rt_kprintf("scene(%s) frmRate: mode=%d, val=%d, update fps=%d\n", calibproj->main_scene[i].sub_scene[j].name,
                           aec_calib->commCtrl.frmRate.sw_aeT_frmRate_mode, (int)aec_calib->commCtrl.frmRate.sw_aeT_frmRate_val, app_fps);
                aec_calib->commCtrl.frmRate.sw_aeT_frmRate_val = app_fps;
            }
#endif

        }
    }

    return 0;
}

int rkaiq_get_calib
(
    CamCalibDbProj_t *calibproj,
    CamCalibDbV2Context_t *def_calib,
    int mode,
    char *sub_scene
)
{
    if (!def_calib || !calibproj || !calibproj->main_scene || !calibproj->main_scene[0].sub_scene)
    {
        rt_kprintf("%s input invalid!\n", __func__);
        return -1;
    }

    def_calib->sensor_info = &calibproj->sensor_calib;
    def_calib->module_info = &calibproj->module_calib;
    def_calib->sys_cfg = &calibproj->sys_static_cfg;
    def_calib->calib_scene = (char *)(calibdbv2_get_scene_ptr(&calibproj->main_scene[0].sub_scene[0]));

    char *main_scene_name;
    if (mode == 0/*NO_HDR*/)
        main_scene_name = "normal";
    else
        main_scene_name = "hdr";

    for (int i = 0; i < calibproj->main_scene_len; i++)
    {
        if (!strcmp(calibproj->main_scene[i].name, main_scene_name))
        {
            for (int j = 0; j < calibproj->main_scene[i].sub_scene_len; j++)
            {
                if (!strcmp(calibproj->main_scene[i].sub_scene[j].name, sub_scene))
                {
                    def_calib->calib_scene = (char *)(calibdbv2_get_scene_ptr(&calibproj->main_scene[i].sub_scene[j]));
                    if (!def_calib->calib_scene)
                    {
                        rt_kprintf("load iq bin file failed [%p]\n", def_calib->calib_scene);
                        return -1;
                    }
                    else
                    {
                        rt_kprintf("load iq bin file finished!\n");
                        return 0;
                    }
                }
            }
        }
    }

    rt_kprintf("can not find scene(%s, %s)!\n", main_scene_name, sub_scene);
    return -1;
}

int rkaiq_check_bin(void *iq_offset, rk_aiq_iq_bin_mode_t *iq_bin_mode)
{
    *iq_bin_mode = FULL_IQ_BIN_MODE;

#ifdef ISP_HW_V33
    simplified_calibproj_t *iq_bin = (simplified_calibproj_t *)(iq_offset);
    if (iq_bin->bin_type == RTT_IQ_BIN_TYPE)
    {
        *iq_bin_mode = RTT_IQ_BIN_MODE;
        rt_kprintf("load all scene(%s,%s,%s)\n", iq_bin->sub_scene[0].name, iq_bin->sub_scene[1].name, iq_bin->sub_scene[2].name);
    }
    else
    {
        *iq_bin_mode = FULL_IQ_BIN_MODE;
    }
    rt_kprintf("iq_bin_mode=%d\n", *iq_bin_mode);

#endif

    return 0;
}

int rkaiq_get_rttbin(void *iq_offset, CamCalibDbV2Context_t *def_calib, int mode, char *sub_scene)
{

#ifdef ISP_HW_V33
    int ret = -1;
    int scene_num = 3;
    def_calib->scene_id = 0;
    def_calib->rtt_iq_calib = (simplified_calibproj_t *)iq_offset;

    char *main_scene;
    if (mode == 0/*NO_HDR*/)
        main_scene = "normal-";
    else
        main_scene = "hdr-";
    char *scene_name = (char *)rt_calloc(1, (strlen(main_scene) + strlen(sub_scene)));
    sprintf(scene_name, "%s%s", main_scene, sub_scene);

    for (int i = 0; i < scene_num; i++)
    {
        if (!strcmp(def_calib->rtt_iq_calib->sub_scene[i].name, scene_name))
        {
            def_calib->scene_id = i;
            ret =  0;
            break;
        }
    }

    if (ret == 0)
        rt_kprintf("load scene(%s) iq bin finished!\n", scene_name);
    else
        rt_kprintf("can not find scene(%s)\n", scene_name);
    rt_free(scene_name);

    return ret;
#endif

    return 0;
}
