/*!
 *  \file    uwb_aoa.c
 *  \brief   AOA定位 — 双DWM3000 Anchor对MK8000 Tag测距+测角+三角定位
 *
 *  流程:
 *    1. UWB1(Anchor A) 发Poll → MK8000(Tag) 回Resp → SS-TWR测距 + 读PDOA测角
 *    2. UWB2(Anchor B) 发Poll → MK8000(Tag) 回Resp → SS-TWR测距 + 读PDOA测角
 *    3. 三角定位: 已知两Anchor坐标+距离, 计算Tag (x, y)
 *
 *  PDOA Mode 1:
 *    DW3000配置STS Mode 1 + PDOA Mode 1
 *    接收后读取 dwt_readpdoa() → Ipatov与STS的POA差值
 *    转换: angle_deg = (pdoa_raw / 2048.0) * 180.0 / PI
 *
 *  注意:
 *    MK8000需要配置为SS-TWR Responder, 收到Poll后回Resp
 *    MK8000的STS配置必须与Anchor匹配 (STS Mode 1, STS_LEN_64)
 */

#include "uwb_aoa.h"
#include "uwb_port.h"
#include "deca_device_api.h"
#include "deca_regs.h"
#include "systick.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ====================================================================
 *  AOA PHY配置 — CH5 + PDOA Mode 1 + STS Mode 1
 * ====================================================================*/
static dwt_config_t aoa_config = {
    AOA_CHANNEL,            /* chan */
    AOA_PLEN,               /* txPreamLength */
    AOA_PAC,                /* rxPAC */
    AOA_PRF_CODE,           /* txCode */
    AOA_PRF_CODE,           /* rxCode */
    AOA_SFD,                /* sfdType */
    AOA_DR,                 /* dataRate */
    DWT_PHRMODE_STD,        /* phrMode */
    DWT_PHRRATE_STD,        /* phrRate */
    AOA_SFD_TIMEOUT,        /* sfdTimeout */
    AOA_STS_MODE,           /* stsMode — STS Mode 1 (PDOA需要) */
    AOA_STS_LEN,            /* stsLength */
    AOA_PDOA_MODE           /* pdoaMode — PDOA Mode 1 */
};

static dwt_txconfig_t aoa_tx_power = { 0x34, 0xfdfdfdfd, 0x0 };

/* ====================================================================
 *  SS-TWR帧定义
 *  Poll: Anchor→Tag,  Resp: Tag→Anchor
 * ====================================================================*/
/* Anchor A 的Poll帧 */
static uint8_t aoa_poll_a[12] = {
    0x41, 0x88, 0,                    /* FC + Seq */
    0xCA, 0xDE, 'A', 'O', 'A', 'A',  /* 特征码: AOAA */
    0xE0, 0, 0                        /* 功能码 + 保留 */
};

/* Anchor B 的Poll帧 */
static uint8_t aoa_poll_b[12] = {
    0x41, 0x88, 0,
    0xCA, 0xDE, 'A', 'O', 'A', 'B',  /* 特征码: AOAB */
    0xE0, 0, 0
};

/* Tag的Resp帧 (MK8000回) */
static uint8_t aoa_resp[20] = {
    0x41, 0x88, 0,
    0xCA, 0xDE, 'A', 'O', 'A', 'R',  /* 特征码: AOAR */
    0xE1, 0, 0,                       /* 功能码 + 保留 */
    0, 0, 0, 0,                       /* RX timestamp (4 bytes) */
    0, 0, 0, 0                        /* TX timestamp (4 bytes) */
};

#define AOA_RESP_TS_IDX         10
#define AOA_RESP_TX_TS_IDX      14

static uint8_t  aoa_rx_buf[24];
static uint8_t  aoa_frame_seq;

/* ====================================================================
 *  内部辅助函数
 * ====================================================================*/

/* 读RX timestamp为uint64 */
static uint64_t aoa_get_rx_ts(void)
{
    uint8_t ts[5];
    uint64_t t = 0;
    dwt_readrxtimestamp(ts);
    for (int i = 4; i >= 0; i--) { t <<= 8; t |= ts[i]; }
    return t;
}

/* 读TX timestamp为uint64 */
static uint64_t aoa_get_tx_ts(void)
{
    uint8_t ts[5];
    uint64_t t = 0;
    dwt_readtxtimestamp(ts);
    for (int i = 4; i >= 0; i--) { t <<= 8; t |= ts[i]; }
    return t;
}

/* uint32写入字节缓冲 (little-endian) */
static void ts_to_buf(uint8_t *d, uint32_t t)
{
    for (int i = 0; i < 4; i++) d[i] = (uint8_t)(t >> (i * 8));
}

/* 字节缓冲读uint32 (little-endian) */
static void ts_from_buf(const uint8_t *s, uint32_t *t)
{
    *t = 0;
    for (int i = 0; i < 4; i++) *t |= ((uint32_t)s[i]) << (i * 8);
}

/* 初始化一个UWB模块为AOA Anchor */
static uint32_t aoa_init_anchor(uint8_t idx)
{
    Active_UWB = idx;
    reset_DWIC();
    delay_1ms(15);
    port_set_dw_ic_spi_slowrate();

    uint32_t id = dwt_readdevid();
    if (id == 0xFFFFFFFF || id == 0) return 0;
    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) return 0;

    port_set_dw_ic_spi_fastrate();
    dwt_configure(&aoa_config);
    dwt_configuretxrf(&aoa_tx_power);
    dwt_setrxantennadelay(AOA_RX_ANT_DLY);
    dwt_settxantennadelay(AOA_TX_ANT_DLY);
    dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);

    /* 启用CIA诊断日志 (PDOA需要) */
    dwt_configciadiag(DW_CIA_DIAG_LOG_ALL);

    return id;
}

/* ====================================================================
 *  单Anchor SS-TWR测距 + PDOA测角
 *
 *  流程:
 *    Anchor TX Poll → 等待Tag Resp → 计算距离 + 读取PDOA角度
 *
 *  参数:
 *    anchor_idx: 1=UWB1(Anchor A), 2=UWB2(Anchor B)
 *    poll_msg:   该Anchor的Poll帧
 *    dist_out:   输出距离 (m)
 *    angle_out:  输出角度 (度)
 * ====================================================================*/
static int aoa_single_anchor(uint8_t anchor_idx, uint8_t *poll_msg,
                             float *dist_out, float *angle_out)
{
    uint32_t status, timeout;
    uint64_t tx_ts, rx_ts;
    int16_t  pdoa_raw;

    /* ── 1. Anchor发送Poll ── */
    Active_UWB = anchor_idx;

    poll_msg[2] = aoa_frame_seq;
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    dwt_writetxdata(sizeof(aoa_poll_a), poll_msg, 0);
    dwt_writetxfctrl(sizeof(aoa_poll_a), 0, 1);

    /* 发送Poll后开启RX等待Resp */
    dwt_setrxaftertxdelay(AOA_RESP_DLY_UUS);
    dwt_setrxtimeout(AOA_RX_TIMEOUT_UUS);

    if (dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED) == DWT_ERROR) {
        return UWB_ERR_TX_FAIL;
    }

    /* ── 2. 等待Tag的Resp ── */
    timeout = 0;
    while (1) {
        status = dwt_read32bitreg(SYS_STATUS_ID);
        if (status & (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO))
            break;
        if (++timeout > 500000) break;
    }

    if (!(status & SYS_STATUS_RXFCG_BIT_MASK)) {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO);
        return UWB_ERR_TIMEOUT;
    }

    /* ── 3. 读取时间戳 ── */
    tx_ts = aoa_get_tx_ts();
    rx_ts = aoa_get_rx_ts();

    /* ── 4. 读取PDOA (AOA角度) ── */
    pdoa_raw = dwt_readpdoa();

    /* ── 5. 计算距离 (SS-TWR) ── */
    {
        /* 简化SS-TWR: 只用Anchor侧时间戳估算
         * 假设Tag回复延迟固定 (AOA_RESP_DLY_UUS)
         * 更精确的做法: Tag在Resp中携带其RX/TX时间戳
         *
         * 这里使用Tag在Resp中嵌入时间戳的方式:
         */
        uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & 0x3FF;
        if (frame_len <= sizeof(aoa_rx_buf))
            dwt_readrxdata(aoa_rx_buf, frame_len, 0);

        /* 检查Resp帧特征码 */
        if (aoa_rx_buf[4] == 0xCA && aoa_rx_buf[5] == 0xDE &&
            aoa_rx_buf[6] == 'A'  && aoa_rx_buf[7] == 'O'  &&
            aoa_rx_buf[8] == 'A'  && aoa_rx_buf[9] == 'R') {

            uint32_t tag_rx_ts, tag_tx_ts;
            ts_from_buf(&aoa_rx_buf[AOA_RESP_TS_IDX], &tag_rx_ts);
            ts_from_buf(&aoa_rx_buf[AOA_RESP_TX_TS_IDX], &tag_tx_ts);

            /* DS-TWR风格计算 (更精确) */
            int64_t round_trip = (int64_t)((uint32_t)rx_ts - (uint32_t)tx_ts);
            int64_t reply_time = (int64_t)(tag_tx_ts - tag_rx_ts);
            double tof = ((double)(round_trip - reply_time) / 2.0) * DWT_TIME_UNITS;
            *dist_out = (float)(tof * AOA_SPEED_OF_LIGHT);
        } else {
            /* Resp帧不匹配, 用简化估算 */
            int64_t round_trip = (int64_t)((uint32_t)rx_ts - (uint32_t)tx_ts);
            int64_t reply_dtu = (int64_t)AOA_RESP_DLY_UUS * AOA_UUS_TO_DWT_TIME;
            double tof = ((double)(round_trip - reply_dtu) / 2.0) * DWT_TIME_UNITS;
            *dist_out = (float)(tof * AOA_SPEED_OF_LIGHT);
        }
    }

    /* ── 6. 转换PDOA为角度 ── */
    *angle_out = aoa_pdoa_to_angle(pdoa_raw);

    /* ── 7. 清除状态 ── */
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_TXFRS_BIT_MASK);
    aoa_frame_seq++;

    return UWB_OK;
}

/* ====================================================================
 *  uwb_aoa_init()
 * ====================================================================*/
int uwb_aoa_init(void)
{
    UWB_SPI_Init();

    uint32_t id_a = aoa_init_anchor(1);  /* UWB1 = Anchor A */
    uint32_t id_b = aoa_init_anchor(2);  /* UWB2 = Anchor B */

    printf("[AOA] Anchor A(ID1)=0x%08lX  Anchor B(ID2)=0x%08lX\r\n",
           (unsigned long)id_a, (unsigned long)id_b);

    /* PDOA Mode 1 需要C0 PDOA版本芯片 (0xDECA0312) 或 C0 (0xDECA0302) */
    if ((id_a != 0xDECA0302 && id_a != 0xDECA0312) ||
        (id_b != 0xDECA0302 && id_b != 0xDECA0312))
        return UWB_ERR_NO_DEVICE;

    printf("[AOA] PDOA Mode 1 configured, waiting for MK8000 Tag...\r\n");
    return UWB_OK;
}

/* ====================================================================
 *  uwb_aoa_anchor_a() — Anchor A测距+测角
 * ====================================================================*/
int uwb_aoa_anchor_a(float *dist, float *angle)
{
    return aoa_single_anchor(1, aoa_poll_a, dist, angle);
}

/* ====================================================================
 *  uwb_aoa_anchor_b() — Anchor B测距+测角
 * ====================================================================*/
int uwb_aoa_anchor_b(float *dist, float *angle)
{
    return aoa_single_anchor(2, aoa_poll_b, dist, angle);
}

/* ====================================================================
 *  uwb_aoa_locate() — 双Anchor AOA定位
 * ====================================================================*/
int uwb_aoa_locate(aoa_result_t *result)
{
    memset(result, 0, sizeof(*result));
    result->timestamp_ms = uwb_tick_get();

    /* ── Step 1: Anchor A 测距+测角 ── */
    int ret_a = uwb_aoa_anchor_a(&result->dist_a, &result->angle_a);
    if (ret_a != UWB_OK) {
        printf("[AOA] Anchor A failed (%d)\r\n", ret_a);
        return ret_a;
    }

    /* ── Step 2: Anchor B 测距+测角 ── */
    int ret_b = uwb_aoa_anchor_b(&result->dist_b, &result->angle_b);
    if (ret_b != UWB_OK) {
        printf("[AOA] Anchor B failed (%d)\r\n", ret_b);
        result->valid = 1;  /* 至少有Anchor A的测距 */
        return ret_b;
    }

    /* ── Step 3: 三角定位 ── */
    aoa_trilaterate(result->dist_a, result->dist_b,
                    AOA_ANCHOR_A_X, AOA_ANCHOR_A_Y,
                    AOA_ANCHOR_B_X, AOA_ANCHOR_B_Y,
                    &result->pos_x, &result->pos_y);

    result->valid = 2;  /* 完整AOA定位 */

    printf("[AOA] dA=%.2fm dB=%.2fm aA=%.1f° aB=%.1f° → (%.2f, %.2f)m\r\n",
           result->dist_a, result->dist_b,
           result->angle_a, result->angle_b,
           result->pos_x, result->pos_y);

    return UWB_OK;
}

/* ====================================================================
 *  aoa_pdoa_to_angle() — PDOA原始值转角度
 *
 *  DW3000 PDOA Mode 1:
 *    pdoa_raw = Ipatov POA - STS POA (signed [1:-11] radian units)
 *    转换: angle_rad = pdoa_raw / 2048.0
 *    转换: angle_deg = angle_rad * 180.0 / PI
 *
 *  注意: 此角度为信号到达的相位差角度, 需要天线校准才能映射到
 *  物理空间角度。这里输出原始相位角度, 实际使用时需要校准。
 * ====================================================================*/
float aoa_pdoa_to_angle(int16_t pdoa_raw)
{
    /* pdoa_raw 是 signed [1:-11] radian units */
    double angle_rad = (double)pdoa_raw / 2048.0;
    float angle_deg = (float)(angle_rad * 180.0 / M_PI);

    /* 限制在 -180 ~ +180 度 */
    if (angle_deg > 180.0f)  angle_deg -= 360.0f;
    if (angle_deg < -180.0f) angle_deg += 360.0f;

    return angle_deg;
}

/* ====================================================================
 *  aoa_trilaterate() — 双Anchor三角定位
 *
 *  已知:
 *    Anchor A = (ax, ay), 到Tag距离 = da
 *    Anchor B = (bx, by), 到Tag距离 = db
 *
 *  求: Tag = (out_x, out_y)
 *
 *  方法: 两个圆的交点
 *    (x-ax)^2 + (y-ay)^2 = da^2   ... (1)
 *    (x-bx)^2 + (y-by)^2 = db^2   ... (2)
 *
 *  展开(1)-(2)得线性方程, 联合(1)求解
 * ====================================================================*/
void aoa_trilaterate(float da, float db,
                     float ax, float ay,
                     float bx, float by,
                     float *out_x, float *out_y)
{
    float d = sqrtf((bx - ax) * (bx - ax) + (by - ay) * (by - ay));

    /* 边界检查: 两Anchor不能重合 */
    if (d < 0.001f) {
        *out_x = ax;
        *out_y = ay;
        return;
    }

    /* 边界检查: 距离不合理 */
    if (da + db < d || fabsf(da - db) > d) {
        /* 无交点, 取中点近似 */
        *out_x = (ax + bx) / 2.0f;
        *out_y = (ay + by) / 2.0f;
        return;
    }

    /* 从Anchor A到Anchor B方向, 计算Tag在连线上的投影距离 */
    float a = (da * da - db * db + d * d) / (2.0f * d);

    /* 投影点到Tag的垂直距离 */
    float h_sq = da * da - a * a;
    if (h_sq < 0.0f) h_sq = 0.0f;
    float h = sqrtf(h_sq);

    /* 投影点坐标 */
    float px = ax + a * (bx - ax) / d;
    float py = ay + a * (by - ay) / d;

    /* 两个交点, 选择 y>0 的那个 (假设Tag在Anchor连线上方) */
    *out_x = px + h * (by - ay) / d;
    *out_y = py - h * (bx - ax) / d;
}
