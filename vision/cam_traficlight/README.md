# light1.6 — MaixCAM 红绿灯识别

视觉组在 **MaixCAM** 上跑的红绿灯识别程序：YOLO 找灯牌 → HSV 二次判色 → 串口发给电控 STM32。

> **必须在 MaixCAM 上跑**（MaixPy + NPU）。PC 上执行会直接 `ImportError: No module named 'maix'`。
> 电控那边的 PC/OpenCV 版本是另一套，见 `Luobei-Cup-8/vision`，别混淆。

## 文件说明

| 文件 | 作用 |
|---|---|
| `main.py` | **唯一入口**。YOLO 检测 + 颜色二次判断 + 串口发送 |
| `main_maixhub_orig.py` | MaixHub 原版示例，仅作对照，不参与运行 |
| `model_333606.mud` | 模型描述文件（指向 cvimodel，别单独改） |
| `model_333606.cvimodel` | 量化后的模型本体（7 MB，NPU 用） |
| `report.json` | MaixHub 训练报告（epoch / val_acc / 样本，用于追溯版本） |
| `app.yaml` | MaixHub app 清单，用 App 列表启动时需要 |

## 模型信息

| 项 | 值 |
|---|---|
| 模型 ID | 333606（light1.6） |
| 类别 | `green`, `red`, `yellow`（**顺序是 0/1/2，见下方注意事项**） |
| 输入 | 224 × 224 RGB |
| 参数量 | 7,027,720（yolov5s 量级） |
| 训练 | 150 epoch，best val_acc = 1.0（验证集仅 9 张，别当泛化能力的证据） |

## 部署

```bash
# 1) 整个文件夹传到设备（路径随意，建议跟设备上现有一致）
scp -r light1.6 root@10.182.88.1:/root/detector_traficlight/

# 2) 跑
ssh root@10.182.88.1
cd /root/detector_traficlight/light1.6
python3 main.py
```

模型路径按 `main.py` 所在目录解析，`cd` 到哪都能找到；找不到才退回
`/root/models/maixhub/333606/model_333606.mud`。

## 串口协议（对应电控 `bsp/bsp_vision_uart.c`）

| 参数 | 值 |
|---|---|
| 设备 | `/dev/ttyS1`（`ttyS0` 被 MaixVision / comm 协议占用，**别用**） |
| 波特率 | 115200，8N1 |
| 帧格式 | `AA 55 LEN CMD DATA CRC8`（LEN 为数据字节数，灯色/心跳固定 6 字节） |
| 命令字 | `CMD = 0x24` 心跳、`CMD = 0x21` 电控 start、`CMD = 0x22` 灯色、`CMD = 0x23` 路线，各带 1 字节数据 |
| 校验 | CRC8：多项式 `0x07`、初值 `0x00`，覆盖 `LEN + CMD + DATA` |
| 频率 | 2 Hz（`SEND_INTERVAL_MS = 500`）；**没灯也照发 `00`，不能停发** |

| DATA | 含义 |
|---|---|
| `0x00` | 灭 / 无目标 |
| `0x01` | 红 |
| `0x02` | 绿 |
| `0x03` | 黄 |

> ⚠️ **绿灯是 `0x02`、黄灯是 `0x03`** —— 这是电控 2026-12 改版后的顺序，
> 跟老版本（黄 `0x02`、绿 `0x03`）正好相反，改代码时最容易踩。
> 帧例：灭 `AA 55 01 22 00 EF`／红 `AA 55 01 22 01 E8`／绿 `AA 55 01 22 02 E1`／黄 `AA 55 01 22 03 E6`。

丢目标后先保持 300 ms 再报 `0x00`，避免单帧漏检让颜色在「红 / 灭」之间乱跳。

### 心跳（`CMD = 0x24`）

`AA 55 01 24 <序号> <CRC>`，**2 Hz**（`HEARTBEAT_MS = 500`），序号 0~255 循环（seq=0 为 `AA 55 01 24 00 91`）。

> `0x21` 是电控发给视觉的 start（`AA 55 01 21 01 D7`）。心跳以前用 `0x21`，首帧序号 01 时与 start 帧完全相同，现在改用 `0x24`。

它要回答的问题跟灯色无关：「视觉程序还在跑吗」。所以它是**无条件的**——
镜头前没灯、判色被关掉、甚至某一帧 YOLO 跑慢了，心跳都照发。

心跳不动颜色、不动路线。当前固件只在 `Vision_Dispatch()` 里解析 `0x22` 灯色和 `0x23` 路线，`0x24` 心跳会被忽略（`Vision_GetHeartbeat()` 仅声明未实现）；`Vision_Get().alive` 靠 `Vision_GetFrameCount()`（`0x22/0x23` 帧）判断，窗口 `CFG_VISION_ALIVE_MS = 1500 ms`。

**注意：颜色是按名字查表映射的，不能拿 YOLO 的 `class_id` 直接发。**
本模型类别顺序是 `green=0 / red=1 / yellow=2`，而协议是 `红=1 / 黄=2 / 绿=3`，
直接用 class_id 会导致红绿互换。

## 调参

`main.py` 顶部配置区：

| 变量 | 默认 | 说明 |
|---|---|---|
| `ENABLE_COLOR_JUDGE` | True | 颜色二次判断总开关，关掉就只看 YOLO |
| `ENABLE_UART` | True | 串口开关，关掉程序照常跑 |
| `UART_DEV` / `UART_BAUD` | `/dev/ttyS1` / 115200 | 必须和电控一致 |
| `CONF_TH` / `IOU_TH` | 0.5 / 0.45 | 检测阈值 |
| `OFF_HOLD_MS` | 300 | 丢目标后多久报灭 |

HSV 阈值在 `ColorJudge.__init__` 里（`v_highlight` / `s_min` / `h_red` / `h_yellow` / `h_green`）。

## 已知限制

1. **没有数字识别**：本模型只输出颜色，不认灯牌上的数字（电控协议里的 `0x20+d` 尚未使用）。
2. **电控侧还缺超时**：`Vision_GetColor()` 返回的是「最后一次收到的值」，视觉掉线后电控会一直用旧值，
   需要在电控侧加 `HAL_GetTick() - last_rx > 300 → 置 0xFF`。
3. **验证集太小**（9 张）：val_acc = 1.0 说明不了现场泛化，换场地/光照前建议补样本重训。

## 与队里数字识别程序共存（同一台相机）

相机同一时间只能有一个进程用，切之前必须停干净，**别用 `kill -9`**（会让 VI 卡死，只能断电）。

设备上放两个入口：

| 谁 | 路径 | 协议 |
|---|---|---|
| 本程序（红绿灯） | `/root/mine_main.py` | `AA 55 LEN CMD DATA CRC8`（6 字节） |
| 队里数字识别 | `/root/web_test.py` | `AA <code> 55`（旧） |

用 `tools/vision_switch.sh` 切换：

```bash
scp tools/vision_switch.sh root@10.182.88.1:/root/
ssh root@10.182.88.1 "sh /root/vision_switch.sh mine"    # 起本程序
ssh root@10.182.88.1 "sh /root/vision_switch.sh web"     # 起数字识别
ssh root@10.182.88.1 "sh /root/vision_switch.sh status"  # 看谁在跑
```

开机自启的两项要先关掉，否则会抢相机：

```bash
mv /etc/init.d/S99web_test /etc/init.d/S99web_test.off      # 关掉数字识别自启
mv /etc/init.d/S98timelapse /etc/init.d/S98timelapse.off    # 关掉定时拍照
# 要恢复就把 .off 去掉
```

日志：`/tmp/mine.log`、`/tmp/web.log`。

## 版本记录

| 版本 | 模型 | 说明 |
|---|---|---|
| light1.5 | 333606 | 三类（红/黄/绿），并入原 `main_with_color.py` |
| light1.6 | 333606 | 串口升级为带命令字的新协议，与电控 2026-12 版 `bsp_vision_uart.c` 对齐；灯色改为绿 `02`／黄 `03` |
| light1.7 | 333606 | 帧压缩到 `AA 55 CMD DATA` 四字节（去 LEN 和 CRC），跟固件一起改 |
| light1.8 | 333606 | 判色算法优化：检测框缩到 12×12 小图后逐像素整数投票，判色 19.6ms → 2.4ms（不靠限帧率省电） |
| light1.9 | 333606 | 新增 `CMD=0x21` 心跳帧（5Hz、无条件发），电控据此判视觉存活；固件同步支持 |
| light2.0 | 333606 | 与队友远端合并：帧恢复为六字节（`LEN + CRC8`）与板上固件对齐，四字节改动撤销 |
| light2.1 | 333606 | 相机关闭 WiFi 降温（`vision/tools/camera_wifi.sh`）；灯色帧频率曾改 4Hz，见 light2.2 回退 |
| light2.2 | 333606 | 灯色帧频率恢复 2Hz（`SEND_INTERVAL_MS` 250 → 500） |
| light2.3 | 333606 | 心跳频率改为 2Hz（`HEARTBEAT_MS` 200 → 500） |
