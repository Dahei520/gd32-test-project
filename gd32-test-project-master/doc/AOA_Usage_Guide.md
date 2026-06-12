# AOA定位算法使用说明

## 1. 概述

AOA（Angle of Arrival，到达角）定位功能利用两个 DWM3000 模块作为 Anchor（锚点），对 MK8000 车钥匙（Tag）进行测距 + 测角，再通过三角定位算法计算 Tag 的二维坐标 (x, y)。

### 1.1 系统架构

```
┌──────────────┐         ┌──────────────┐
│  DWM3000 #1  │         │  DWM3000 #2  │
│  (Anchor A)  │         │  (Anchor B)  │
│  位置 (0, 0) │         │  位置 (1, 0) │
└──────┬───────┘         └──────┬───────┘
       │                        │
       │  SS-TWR + PDOA Mode 1  │
       │                        │
       └──────────┬─────────────┘
                  │
           ┌──────┴──────┐
           │   MK8000    │
           │   (Tag)     │
           │  被定位目标  │
           └─────────────┘
```

### 1.2 定位流程

1. **Anchor A** 发送 Poll → MK8000 回复 Resp → SS-TWR 测距 + PDOA 测角
2. **Anchor B** 发送 Poll → MK8000 回复 Resp → SS-TWR 测距 + PDOA 测角
3. **三角定位**：已知两 Anchor 坐标和到 Tag 的距离，计算 Tag 的 (x, y)

---

## 2. 硬件要求

| 组件 | 型号 | 角色 | 数量 |
|------|------|------|------|
| UWB 模块 1 | DWM3000 | Anchor A (测距+测角) | 1 |
| UWB 模块 2 | DWM3000 | Anchor B (测距+测角) | 1 |
| 车钥匙 | MK8000 | Tag (被定位目标) | 1 |
| 主控 MCU | GD32A7 | 运行定位算法 | 1 |

### 2.1 接线说明

- DWM3000 #1 连接 GD32A7 的 SPI1（UWB1 片选）
- DWM3000 #2 连接 GD32A7 的 SPI2（UWB2 片选）
- MK8000 独立供电，需配置为 SS-TWR Responder

### 2.2 Anchor 安装位置

两个 Anchor 的间距和安装位置直接影响定位精度。修改 `uwb_aoa.h` 中的宏定义来设置实际坐标：

```c
#define AOA_ANCHOR_A_X    0.0f    /* UWB1 位置 X (米) */
#define AOA_ANCHOR_A_Y    0.0f    /* UWB1 位置 Y (米) */
#define AOA_ANCHOR_B_X    1.0f    /* UWB2 位置 X (米) */
#define AOA_ANCHOR_B_Y    0.0f    /* UWB2 位置 Y (米) */
```

> **建议**：两 Anchor 间距 ≥ 0.5m，安装在同一水平线上（y 坐标相同），Tag 在连线上方活动。

---

## 3. PHY 配置

AOA 模式使用 **PDOA Mode 1**，需要 STS 支持。完整 PHY 参数：

| 参数 | 值 | 说明 |
|------|----|------|
| 信道 | 5 (CH5) | UWB 信道 5 |
| 前导码长度 | 128 symbols | DWT_PLEN_128 |
| PAC | 8 | DWT_PAC8 |
| SFD 类型 | IEEE 802.15.4z | DWT_SFD_IEEE_4Z |
| PRF 码 | 9 | 64 MHz PRF |
| 数据速率 | 6.8 Mbps | DWT_BR_6M8 |
| STS 模式 | Mode 1 (STS 在 SFD 后) | DWT_STS_MODE_1 |
| STS 长度 | 64 symbols | DWT_STS_LEN_64 |
| PDOA 模式 | Mode 1 | DWT_PDOA_M1 |

> **重要**：MK8000 Tag 端的 PHY 配置必须与 Anchor 完全一致，尤其是 STS Mode 1 和 STS_LEN_64。

---

## 4. API 接口说明

### 4.1 数据结构

```c
typedef struct {
    float    dist_a;         /* Anchor A 到 Tag 距离 (米) */
    float    dist_b;         /* Anchor B 到 Tag 距离 (米) */
    float    angle_a;        /* Anchor A 测得的 AOA 角度 (度) */
    float    angle_b;        /* Anchor B 测得的 AOA 角度 (度) */
    float    pos_x;          /* Tag 估计 X 坐标 (米) */
    float    pos_y;          /* Tag 估计 Y 坐标 (米) */
    int      valid;          /* 0=无效, 1=仅测距, 2=完整 AOA 定位 */
    uint32_t timestamp_ms;   /* 时间戳 (毫秒) */
} aoa_result_t;
```

`valid` 字段含义：
- `0`：定位失败，结果无效
- `1`：仅 Anchor A 测距成功，Anchor B 失败
- `2`：双 Anchor 均成功，三角定位完成

### 4.2 初始化

```c
int uwb_aoa_init(void);
```

- 初始化 SPI，配置两个 DWM3000 为 PDOA Mode 1
- 启用 CIA 诊断日志（PDOA 测角需要）
- 返回 `UWB_OK`（0）成功，`UWB_ERR_NO_DEVICE` 失败

### 4.3 单次定位

```c
int uwb_aoa_locate(aoa_result_t *result);
```

- 执行完整定位流程：Anchor A 测距+测角 → Anchor B 测距+测角 → 三角定位
- 结果写入 `result` 结构体
- 返回 `UWB_OK` 成功

### 4.4 单 Anchor 测距+测角

```c
int uwb_aoa_anchor_a(float *dist, float *angle);  /* 仅 Anchor A */
int uwb_aoa_anchor_b(float *dist, float *angle);  /* 仅 Anchor B */
```

- 适用于只需要单模块测距/测角的场景

### 4.5 PDOA 角度转换

```c
float aoa_pdoa_to_angle(int16_t pdoa_raw);
```

- 将 DW3000 的 PDOA 原始值转换为角度（度）
- 转换公式：`angle_deg = (pdoa_raw / 2048.0) * 180.0 / π`
- 输出范围：-180° ~ +180°

### 4.6 三角定位

```c
void aoa_trilaterate(float da, float db,
                     float ax, float ay,
                     float bx, float by,
                     float *out_x, float *out_y);
```

- 已知两 Anchor 坐标和到 Tag 的距离，计算 Tag 位置
- 使用两圆交点法求解
- 当两圆无交点时，取两 Anchor 中点作为近似

---

## 5. 通信协议

### 5.1 SS-TWR 帧格式

**Poll 帧（Anchor → Tag，12 字节）**：

| 偏移 | 长度 | 内容 |
|------|------|------|
| 0 | 2 | Frame Control (0x41, 0x88) |
| 2 | 1 | Sequence Number |
| 3 | 1 | 0xCA |
| 4 | 1 | 0xDE |
| 5 | 4 | 特征码 "AOAA" 或 "AOAB" |
| 9 | 1 | 功能码 0xE0 |
| 10 | 2 | 保留 |

**Resp 帧（Tag → Anchor，20 字节）**：

| 偏移 | 长度 | 内容 |
|------|------|------|
| 0 | 2 | Frame Control (0x41, 0x88) |
| 2 | 1 | Sequence Number |
| 3 | 1 | 0xCA |
| 4 | 1 | 0xDE |
| 5 | 4 | 特征码 "AOAR" |
| 9 | 1 | 功能码 0xE1 |
| 10 | 4 | Tag RX timestamp (little-endian) |
| 14 | 4 | Tag TX timestamp (little-endian) |
| 18 | 2 | 保留 |

### 5.2 CAN 帧格式

AOA 定位结果通过 CAN2 发送，ID = **0x106**，8 字节：

| 字节 | 内容 | 格式 |
|------|------|------|
| [0:1] | pos_x × 100 | int16, big-endian, 单位 cm |
| [2:3] | pos_y × 100 | int16, big-endian, 单位 cm |
| [4:5] | dist_a × 100 | uint16, big-endian, 单位 cm |
| [6:7] | dist_b × 100 | uint16, big-endian, 单位 cm |

**解析示例**（Python）：

```python
import struct

def parse_aoa_can(data):
    x_cm  = struct.unpack('>h', data[0:2])[0]
    y_cm  = struct.unpack('>h', data[2:4])[0]
    da_cm = struct.unpack('>H', data[4:6])[0]
    db_cm = struct.unpack('>H', data[6:8])[0]
    return x_cm / 100.0, y_cm / 100.0, da_cm / 100.0, db_cm / 100.0
```

---

## 6. 模式切换

系统支持三种工作模式，通过 **KEY2**（GPIOL.3）长按切换：

```
RANGING ──KEY2──→ RADAR ──KEY2──→ AOA ──KEY2──→ RANGING (循环)
```

| 模式 | 功能 | 说明 |
|------|------|------|
| MODE_RANGING | 单模块 DS-TWR 测距 | UWB2 与 STM32 配合 |
| MODE_RADAR | 双模块雷达检测 | UWB1(TX) + UWB2(RX) |
| MODE_AOA | 双 Anchor AOA 定位 | UWB1 + UWB2 对 MK8000 定位 |

串口输出示例（AOA 模式）：

```
[AOA] Anchor A(ID1)=0xDECA0302  Anchor B(ID2)=0xDECA0302
[AOA] PDOA Mode 1 configured, waiting for MK8000 Tag...
[AOA] Dual-anchor AOA positioning running...
[1] dA=2.35m dB=1.87m aA=12.3° aB=-8.5° pos=(0.45, 1.92)m
[2] dA=2.41m dB=1.92m aA=11.8° aB=-9.1° pos=(0.42, 1.95)m
```

---

## 7. 车钥匙联动逻辑

AOA 模式下，定位结果与车钥匙功能联动：

| 条件 | 动作 |
|------|------|
| 平均距离 < 2.5m | 自动开锁 |
| 手刹拉起 + 平均距离 > 5m | 发送熄灭命令 |

平均距离计算：`g_key_distance = (dist_a + dist_b) / 2`

---

## 8. MK8000 Tag 端配置要求

MK8000 需要配置为 **SS-TWR Responder** 模式，关键配置：

1. **PHY 配置**：与 Anchor 完全一致
   - CH5, 6.8 Mbps, PRF64, PLEN_128
   - **STS Mode 1, STS_LEN_64**（必须开启 STS）
   - **PDOA Mode 1**（必须开启）

2. **帧过滤**：识别特征码 `0xCADE` + `AOAA`/`AOAB` 的 Poll 帧

3. **响应流程**：
   - 收到 Poll → 记录 RX timestamp
   - 延迟 `AOA_RESP_DLY_UUS`（3000 μs）后发送 Resp
   - Resp 帧中嵌入 Tag 的 RX timestamp（4 字节）和 TX timestamp（4 字节）

4. **Resp 帧格式**：20 字节，特征码 `AOAR`，偏移 10~17 为时间戳

---

## 9. 三角定位算法

### 9.1 原理

已知 Anchor A = (ax, ay)、Anchor B = (bx, by)，以及到 Tag 的距离 da、db，求解 Tag 坐标 (x, y)：

```
(x - ax)² + (y - ay)² = da²    ... (1)
(x - bx)² + (y - by)² = db²    ... (2)
```

两式相减得线性方程，再代入 (1) 求解。

### 9.2 求解步骤

1. 计算 Anchor 间距 `d = √((bx-ax)² + (by-ay)²)`
2. 计算 Tag 在 AB 连线上的投影距离 `a = (da² - db² + d²) / (2d)`
3. 计算投影点到 Tag 的垂直距离 `h = √(da² - a²)`
4. 投影点坐标 `P = A + a/d × (B - A)`
5. Tag 坐标取 P 的垂直方向偏移 h

### 9.3 边界处理

| 情况 | 处理 |
|------|------|
| 两 Anchor 重合 (d ≈ 0) | 返回 Anchor A 坐标 |
| 两圆无交点 (da+db < d) | 取两 Anchor 中点近似 |
| 两圆内含 (\|da-db\| > d) | 取两 Anchor 中点近似 |

---

## 10. PDOA 角度校准

### 10.1 原始角度含义

`aoa_pdoa_to_angle()` 输出的是 Ipatov 与 STS 的 **相位差角度**，并非物理空间角度。实际使用时需要天线校准映射。

### 10.2 校准方法

1. 将 Tag 放置在 Anchor 正前方已知角度（如 0°, ±15°, ±30°, ±45°）
2. 记录每个位置的 PDOA 原始值
3. 建立查找表或拟合曲线：`physical_angle = f(pdoa_angle)`
4. 在 `aoa_pdoa_to_angle()` 中应用校准映射

### 10.3 影响因素

- 天线方向性和增益
- 模块 PCB 布局
- 外壳材质和安装角度
- 多径效应

> **建议**：在最终产品中，每个 Anchor 模块都需要单独校准。

---

## 11. 可调参数

以下参数定义在 `uwb_aoa.h` 中，可根据实际场景调整：

| 宏定义 | 默认值 | 说明 |
|--------|--------|------|
| `AOA_ANCHOR_A_X/Y` | (0, 0) | Anchor A 坐标 (米) |
| `AOA_ANCHOR_B_X/Y` | (1, 0) | Anchor B 坐标 (米) |
| `AOA_RESP_DLY_UUS` | 3000 | Tag 响应延迟 (μs) |
| `AOA_RX_TIMEOUT_UUS` | 5000 | 接收超时 (μs) |
| `AOA_TX_ANT_DLY` | 16385 | TX 天线延迟 (DW3000 时间单位) |
| `AOA_RX_ANT_DLY` | 16385 | RX 天线延迟 (DW3000 时间单位) |

---

## 12. 常见问题

### Q1: AOA 初始化失败

**现象**：串口输出 `[AOA] Init FAIL`

**排查**：
1. 检查 DWM3000 SPI 连接是否正常
2. 确认 DWM3000 芯片 ID 为 0xDECA0302 或 0xDECA0312（PDOA Mode 1 需要 C0 版本）
3. 检查 SPI 片选信号是否正确切换

### Q2: 定位超时

**现象**：串口输出 `[AOA] Anchor A failed (timeout)`

**排查**：
1. 确认 MK8000 已上电且配置为 Responder
2. 检查 MK8000 的 STS 配置是否与 Anchor 匹配
3. 增大 `AOA_RX_TIMEOUT_UUS` 超时时间
4. 检查无线信号是否被遮挡

### Q3: 定位结果跳变大

**排查**：
1. 检查天线延迟校准值 `AOA_TX_ANT_DLY` / `AOA_RX_ANT_DLY`
2. 增加多次测量取平均
3. 检查多径环境（金属反射面）
4. 确认 Anchor 位置参数设置正确

### Q4: 角度值异常

**现象**：角度值与物理方向不符

**排查**：
1. PDOA 角度需要天线校准，原始值不能直接当物理角度使用
2. 检查 CIA 诊断是否启用（`dwt_configciadiag(DW_CIA_DIAG_LOG_ALL)`）
3. 确认 STS Mode 1 已正确配置

---

## 13. 文件清单

| 文件 | 说明 |
|------|------|
| `Hardware/uwb_aoa.h` | AOA 定位头文件（数据结构、API、配置宏） |
| `Hardware/uwb_aoa.c` | AOA 定位核心实现（测距、测角、三角定位） |
| `Hardware/uwb.h` | UWB 总头文件（已添加 AOA include） |
| `Hardware/can_diag.h` | CAN 诊断头文件（已添加 0x106 帧定义） |
| `Hardware/can_diag.c` | CAN 诊断实现（已添加 AOA 发送函数） |
| `User/main.c` | 主程序（已添加 MODE_AOA 和 mode_aoa 函数） |

---

## 14. Keil 工程配置

需要在 Keil 工程中添加 `uwb_aoa.c`：

1. 打开 Keil 工程
2. 在 Hardware 分组中右键 → Add Existing Files
3. 选择 `Hardware/uwb_aoa.c`
4. 确认 Include Paths 中包含 `Hardware` 目录
5. 重新编译
