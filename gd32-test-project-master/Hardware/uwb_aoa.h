/*!
 *  \file    uwb_aoa.h
 *  \brief   AOA定位 — 双DWM3000 Anchor对MK8000 Tag测距+测角+三角定位
 *
 *  原理:
 *    两个DWM3000(Anchor)分别与MK8000(Tag)做SS-TWR测距,
 *    同时利用DW3000 PDOA Mode 1 (Ipatov vs STS POA差值)
 *    估算到达角(Angle of Arrival), 再通过三角定位计算Tag坐标。
 *
 *  硬件:
 *    UWB1 (Anchor A) — 固定位置           (x0, y0)
 *    UWB2 (Anchor B) — 固定位置 (x1, y1)
 *    MK8000 (Tag)    — 被定位目标
 */

#ifndef UWB_AOA_H_
#define UWB_AOA_H_

#include <stdint.h>
#include "deca_device_api.h"   /* DWT_PLEN_128, DWT_STS_MODE_1, etc. */

#ifdef __cplusplus
extern "C" {
#endif

/* ====================================================================
 *  AOA PHY配置 — CH5, PDOA Mode 1 (需要STS)
 * ====================================================================*/
#define AOA_CHANNEL             5
#define AOA_PLEN                DWT_PLEN_128
#define AOA_PAC                 DWT_PAC8
#define AOA_SFD                 DWT_SFD_IEEE_4Z
#define AOA_PRF_CODE            9       /* 64 MHz PRF, code 9 */
#define AOA_DR                  DWT_BR_6M8
#define AOA_STS_MODE            DWT_STS_MODE_1
#define AOA_STS_LEN             DWT_STS_LEN_64
#define AOA_PDOA_MODE           DWT_PDOA_M1

#define AOA_SFD_TIMEOUT         (128 + 1 + 8 - 8)   /* 129 */

/* ====================================================================
 *  Anchor几何配置 (单位: 米)
 *  根据实际安装位置修改
 * ====================================================================*/
#define AOA_ANCHOR_A_X          0.0f    /* UWB1 位置 X */
#define AOA_ANCHOR_A_Y          0.0f    /* UWB1 位置 Y */
#define AOA_ANCHOR_B_X          1.0f    /* UWB2 位置 X (两模块间距) */
#define AOA_ANCHOR_B_Y          0.0f    /* UWB2 位置 Y */

/* ====================================================================
 *  AOA测距参数
 * ====================================================================*/
#define AOA_TX_ANT_DLY          16385
#define AOA_RX_ANT_DLY          16385
#define AOA_SPEED_OF_LIGHT      299702547.0
#define AOA_UUS_TO_DWT_TIME     63898

#define AOA_RESP_DLY_UUS        3000    /* Tag响应延迟 (us) */
#define AOA_RX_TIMEOUT_UUS      5000    /* 接收超时 (us) */

/* ====================================================================
 *  AOA定位结果
 * ====================================================================*/
typedef struct {
    float    dist_a;         /* Anchor A 到 Tag 距离 (m) */
    float    dist_b;         /* Anchor B 到 Tag 距离 (m) */
    float    angle_a;        /* Anchor A 测得的AOA角度 (度, 0=正前方) */
    float    angle_b;        /* Anchor B 测得的AOA角度 (度, 0=正前方) */
    float    pos_x;          /* Tag 估计 X 坐标 (m) */
    float    pos_y;          /* Tag 估计 Y 坐标 (m) */
    int      valid;          /* 0=无效, 1=仅测距, 2=完整AOA定位 */
    uint32_t timestamp_ms;   /* 时间戳 */
} aoa_result_t;

/* ====================================================================
 *  API
 * ====================================================================*/

/* 初始化双Anchor模块 (PDOA Mode 1配置) */
int  uwb_aoa_init(void);

/* 单次AOA定位: Anchor A测距+测角, Anchor B测距+测角, 三角定位 */
int  uwb_aoa_locate(aoa_result_t *result);

/* 仅Anchor A测距+测角 (单模块) */
int  uwb_aoa_anchor_a(float *dist, float *angle);

/* 仅Anchor B测距+测角 (单模块) */
int  uwb_aoa_anchor_b(float *dist, float *angle);

/* PDOA原始值转角度 (度) */
float aoa_pdoa_to_angle(int16_t pdoa_raw);

/* 三角定位: 已知两Anchor坐标+距离, 计算Tag坐标 */
void aoa_trilaterate(float da, float db,
                     float ax, float ay,
                     float bx, float by,
                     float *out_x, float *out_y);

#ifdef __cplusplus
}
#endif

#endif /* UWB_AOA_H_ */
