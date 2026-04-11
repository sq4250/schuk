# Car Comm 通信协议与接收方说明

`car_comm` 是飞控和车之间的一条点对点链路协议。
飞控侧当前实现见：

- [car_comm.h](car_comm.h)
- [car_comm.c](car_comm.c)
- [protocol/car_protocol.h](protocol/car_protocol.h)
- [protocol/car_protocol.c](protocol/car_protocol.c)
- [../initial/init_cm7_0.c](../initial/init_cm7_0.c)

当前飞控侧实际只使用两类业务数据：

- 飞控 / 上位机 -> 车：发送导航消息 `0x10`
- 车 -> 飞控 / 上位机：发送速度反馈 `0x20`

本文档只描述当前仓库内已经实现并实际使用的协议，以及接收方应该怎么做。

---

## 1. 协议概览

### 方向与命令

| cmd | 方向 | 含义 | payload 长度 |
|---|---|---|---:|
| `0x10` | 飞控 -> 车 | 导航消息 `car_msg_t` | `20 ~ 60` |
| `0x20` | 车 -> 飞控 | 速度反馈 `tuple_f_t vel` | `8` |

### 接收方需要遵守的规则

- 帧格式双向统一，都是 `0xAA 0x55 + cmd + len + payload + xor`
- 收到 `0x10` 时，长度必须满足 `len = 20 + 8 * point_n`，且 `point_n <= 5`
- 发送 `0x20` 时，长度必须是 `8`
- 收到校验错误、长度错误、未知命令时，直接丢弃即可
- 协议里不定义额外回包；正常收帧后不需要再发确认帧

---

## 2. 帧格式

帧格式定义见 [protocol/car_protocol.h](protocol/car_protocol.h)。

一帧字节布局如下：

```text
[0]      header0   = 0xAA
[1]      header1   = 0x55
[2]      cmd       = 命令字
[3]      len       = payload 长度，1 字节
[4..]    payload   = len 字节
[4+len]  checksum  = XOR(cmd, len, payload[0], payload[1], ...)
```

校验规则：

```c
checksum = cmd ^ len ^ payload[0] ^ payload[1] ^ ...
```

当前最大 payload 长度是 `64` 字节。

### 接收方解析步骤

推荐接收方按下面顺序实现：

1. 在字节流中寻找帧头 `0xAA 0x55`
2. 读出 `cmd` 和 `len`
3. 如果 `len > 64`，直接丢弃当前帧并重新同步
4. 等待完整 payload 和最后 1 字节 XOR 校验
5. 重新计算 `cmd ^ len ^ payload...`，与收到的 checksum 比较
6. 校验通过后再按 `cmd` 处理业务
7. 校验失败、长度不合法或命令不支持时，直接丢弃

---

## 3. `0x10`：飞控发给车的导航消息

飞控侧发送入口见 [car_comm.c](car_comm.c)。`0x10` payload 使用变长编码：

`payload_len = 20 + point_n * 8`，其中 `0 <= point_n <= 5`。

固定头部 20 字节后，仅发送 `point_n` 个点的数据。
结构体定义见 [car_comm.h](car_comm.h)：

```c
typedef struct
{
    tuple_f_t pos;
    tuple_f_t dir;
    uint8 point_n;
    tuple_f_t points[CAR_MSG_POINT_MAX];
} car_msg_t;
```

其中 `tuple_f_t` 为：

```c
typedef struct
{
    float x;
    float y;
} tuple_f_t;
```

### 当前实际 payload 布局

接收方不要直接做结构体强转，而应该按固定偏移解析。

`0x10` payload 头部固定为 `20` 字节：

| 偏移 | 长度 | 含义 |
|---|---:|---|
| `0`  | 4 | `pos.x` |
| `4`  | 4 | `pos.y` |
| `8`  | 4 | `dir.x` |
| `12` | 4 | `dir.y` |
| `16` | 1 | `point_n` |
| `17` | 3 | 保留 / 填充字节，忽略即可 |

后续点数据区从偏移 `20` 开始，每个点 `8` 字节：

| 偏移 | 长度 | 含义 |
|---|---:|---|
| `20 + i*8 + 0` | 4 | `points[i].x` |
| `20 + i*8 + 4` | 4 | `points[i].y` |

### 字段语义

- `pos`：当前位置
- `dir`：当前方向向量
- `point_n`：目标点个数，最大 `5`
- `points[i]`：目标点坐标

### 接收方收到 `0x10` 后应该怎么做

1. 先检查 `len` 最小为 `20`，最大为 `60`
2. 按固定偏移解出 `pos / dir / point_n`
3. 检查 `point_n <= 5`
4. 检查 `len == 20 + 8 * point_n`
5. 按 `point_n` 读取点，忽略不存在的数据
6. 如果长度不对或 `point_n` 越界，直接丢弃该帧

### 数据兼容性注意事项

- 当前默认 `float` 为 **32 位 IEEE754 小端**
- 如果接收方平台不是这个前提，不能直接按字节 `memcpy` 成 float
- 即使你在接收方也写了同名结构体，也**不要直接强转 payload 指针**

---

## 4. `0x20`：车回传给飞控的速度

飞控侧接收处理见 [car_comm.c](car_comm.c)，长度要求固定为 `sizeof(tuple_f_t)`，也就是 `8` 字节。

`0x20` payload 布局：

| 偏移 | 长度 | 含义 |
|---|---:|---|
| `0` | 4 | `vel.x` |
| `4` | 4 | `vel.y` |

### 字段语义

- `vel.x`：x 方向速度
- `vel.y`：y 方向速度

### 发送方发送 `0x20` 时应该怎么做

1. 准备 8 字节 payload
2. 把 `vel.x` 写到偏移 `0`
3. 把 `vel.y` 写到偏移 `4`
4. 用统一帧格式打包成 `0x20` 帧
5. 发出整帧数据

如果 `len != 8`，飞控侧不会接受这帧速度数据。

---

## 5. 接收方最小实现建议

如果你在车端实现这个协议，最少做这两件事就够了：

1. 能稳定接收并解析 `0x10` 的变长导航消息（20~60 字节）
2. 能按协议格式发送 `0x20` 的 8 字节速度消息

推荐实现方式：

- 写一个独立的“收一帧”状态机
- 统一做帧头检查、长度检查、XOR 校验
- `0x10` 先读 `point_n` 再校验 `len == 20 + 8 * point_n`
- `0x20` 按固定 8 字节组包发送
- 未知命令、错误长度、坏校验全部直接丢弃

---

## 6. 示例代码：公共打包函数

下面这个函数可以直接给发送方用来组协议帧：

```c
#include <stdint.h>
#include <string.h>

#define CAR_FRAME_HEADER_0  (0xAA)
#define CAR_FRAME_HEADER_1  (0x55)

static uint8_t car_proto_calc_xor(const uint8_t *data, uint16_t len)
{
    uint8_t xor_value = 0;
    uint16_t i;

    for (i = 0; i < len; i++)
    {
        xor_value ^= data[i];
    }

    return xor_value;
}

static uint16_t car_proto_pack_frame(uint8_t cmd,
                                     const uint8_t *payload,
                                     uint8_t len,
                                     uint8_t *out,
                                     uint16_t out_cap)
{
    uint16_t frame_len;

    if ((NULL == out) || ((len > 0) && (NULL == payload)))
    {
        return 0;
    }

    frame_len = (uint16_t)(2 + 1 + 1 + len + 1);
    if (out_cap < frame_len)
    {
        return 0;
    }

    out[0] = CAR_FRAME_HEADER_0;
    out[1] = CAR_FRAME_HEADER_1;
    out[2] = cmd;
    out[3] = len;

    if (len > 0)
    {
        memcpy(&out[4], payload, len);
    }

    out[4 + len] = car_proto_calc_xor(&out[2], (uint16_t)(2 + len));
    return frame_len;
}
```

---

## 7. 示例代码：解析收到的 `0x10`

下面这个示例按固定偏移解析导航消息：

```c
#include <stdint.h>
#include <string.h>

#define CAR_CMD_MSG         (0x10)
#define CAR_MSG_POINT_MAX   (5)
#define CAR_CMD_MSG_LEN_MIN (20)
#define CAR_CMD_MSG_LEN_MAX (60)

typedef struct
{
    float x;
    float y;
} tuple_f_t;

typedef struct
{
    tuple_f_t pos;
    tuple_f_t dir;
    uint8_t point_n;
    tuple_f_t points[CAR_MSG_POINT_MAX];
} car_nav_msg_t;

static float car_proto_read_f32(const uint8_t *src)
{
    float value;
    memcpy(&value, src, sizeof(value));
    return value;
}

static uint8_t car_proto_decode_msg(const uint8_t *payload, uint16_t len, car_nav_msg_t *out)
{
    uint8_t i;
    uint16_t point_offset;
    uint16_t expected_len;

    if ((NULL == payload) || (NULL == out) || (len < CAR_CMD_MSG_LEN_MIN) || (len > CAR_CMD_MSG_LEN_MAX))
    {
        return 0;
    }

    out->pos.x = car_proto_read_f32(&payload[0]);
    out->pos.y = car_proto_read_f32(&payload[4]);
    out->dir.x = car_proto_read_f32(&payload[8]);
    out->dir.y = car_proto_read_f32(&payload[12]);
    out->point_n = payload[16];

    if (out->point_n > CAR_MSG_POINT_MAX)
    {
        return 0;
    }

    expected_len = (uint16_t)(CAR_CMD_MSG_LEN_MIN + out->point_n * 8u);
    if (len != expected_len)
    {
        return 0;
    }

    for (i = 0; i < out->point_n; i++)
    {
        point_offset = (uint16_t)(20 + i * 8);
        out->points[i].x = car_proto_read_f32(&payload[point_offset + 0]);
        out->points[i].y = car_proto_read_f32(&payload[point_offset + 4]);
    }

    return 1;
}
```

使用方式：

```c
void on_frame(uint8_t cmd, const uint8_t *payload, uint16_t len)
{
    car_nav_msg_t msg;

    if (cmd != CAR_CMD_MSG)
    {
        return;
    }

    if (!car_proto_decode_msg(payload, len, &msg))
    {
        return;
    }

    // 使用 msg.pos / msg.dir / msg.point_n / msg.points
    // 只处理 msg.points[0 .. msg.point_n - 1]
}
```

---

## 8. 示例代码：发送 `0x20` 速度消息

```c
#include <stdint.h>
#include <string.h>

#define CAR_CMD_VEL (0x20)

static void car_proto_write_f32(uint8_t *dst, float value)
{
    memcpy(dst, &value, sizeof(value));
}

static uint16_t car_proto_pack_vel_frame(float vx, float vy, uint8_t *out, uint16_t out_cap)
{
    uint8_t payload[8];

    car_proto_write_f32(&payload[0], vx);
    car_proto_write_f32(&payload[4], vy);

    return car_proto_pack_frame(CAR_CMD_VEL, payload, sizeof(payload), out, out_cap);
}
```

发送示例：

```c
uint8_t frame[32];
uint16_t frame_len;

frame_len = car_proto_pack_vel_frame(0.12f, -0.08f, frame, sizeof(frame));
if (frame_len > 0)
{
    uart_send_buffer(frame, frame_len);
}
```

---

## 9. 参考实现位置

如果你要对照飞控侧当前实现，重点看这几个文件：

- [protocol/car_protocol.h](protocol/car_protocol.h)
- [protocol/car_protocol.c](protocol/car_protocol.c)
- [car_comm.h](car_comm.h)
- [car_comm.c](car_comm.c)
- [../initial/init_cm7_0.c](../initial/init_cm7_0.c)

当前飞控侧初始化时，会在 `CM7_0` 上把 `car_comm` 绑定到 UART2 对应的 `data_link_t`。

---

## 10. 接收方落地时的检查清单

接收方实现完后，至少确认下面几点：

1. 能从连续字节流中正确找出 `0xAA 0x55`
2. 能按 `len` 等待完整 payload
3. 能正确计算并校验 XOR
4. 收到 `0x10` 时检查 `20 <= len <= 60`
5. `point_n > 5` 时会丢弃该帧
6. 收到 `0x10` 时检查 `len == 20 + 8 * point_n`
7. 发送 `0x20` 时 payload 固定 8 字节
8. 对坏校验、坏长度、未知命令直接丢弃
