# cam_digit — MaixCAM 数字牌（路线 1/2/3）+ 红绿灯识别

跑在 MaixCAM 上的数字识别程序：**锁牌 → 方形裁切 → NPU 分类 → 投票/迟滞 → 串口上行**，
同一路循环里顺带判红绿灯。和 `vision/cam_traficlight/`（kpyue 的红绿灯程序）是同一台相机上的
两套程序，**不能同时跑**，切换见 `vision/cam_traficlight/tools/vision_switch.sh`。

> 必须在相机上跑（MaixPy + NPU），PC 上会 `ImportError: No module named 'maix'`。
> 纯逻辑的帧拼装和投票已经抽出来，电脑上能跑单测，见文末。

## 文件

| 文件 | 作用 |
|---|---|
| `web_test.py` | 主程序：识别循环 + 网页服务(8080) + 串口发送 |
| `serial6.py` | 串口 6 字节帧拼装 + CRC8（纯逻辑，无 maix 依赖） |
| `decide.py` | 投票 / 迟滞 / 最小驻留 / 拒识（纯逻辑，无 maix 依赖） |
| `signlock.py` | 从整帧里锁出灯牌并给出方形裁切框 |
| `timelapse.py` | 每 10 分钟存一帧现场画面（长期采数据用，可停） |
| `models/335236/` | 分类模型（判 1/2/3，224×224 RGB）——默认用这个 |
| `models/335220/` | YOLO 检测模型（只找牌的位置，单类 sign，320×320） |
| `models/334921/` | 上一版分类模型（旧数据训的，留着对照，别部署） |
| `tools/` | 开机自启、启停、关自启、掉电排查脚本 |
| `tests/` | `serial6_test.py`（协议逐帧核对）、`test_decide.py`（投票逻辑） |

## 串口协议（与 `bsp/bsp_vision_uart.c`、`1.docx` 第五节一致）

```
帧：AA 55 | LEN=01 | CMD | DATA | CRC8      （固定 6 字节）

CMD 0x22 红绿灯：  00 无灯  01 红  02 绿  03 黄
CMD 0x23 路线牌：  01 = 1   02 = 2  03 = 3  （未识别时发 00）

CRC8：多项式 0x07，初值 0x00，覆盖 LEN + CMD + DATA，不含帧头。
发送：每 500ms 灯、路线各一帧；没灯也要发 00，停发会被电控判成掉线。
```

七帧逐字节（`python3 tests/serial6_test.py` 会核这七条）：

```
无灯   AA 55 01 22 00 EF        路线1  AA 55 01 23 01 FD
红     AA 55 01 22 01 E8        路线2  AA 55 01 23 02 F4
绿     AA 55 01 22 02 E1        路线3  AA 55 01 23 03 F3
黄     AA 55 01 22 03 E6
```

> ⚠ 灯色顺序和老协议相反：旧版 黄=02 绿=03，新版 **绿=02 黄=03**。
> 代码里一律按名字查表（`serial6.LIGHT_FRAME`），不要照抄数字。

串口设备默认 `/dev/serial0`（UART0，A16/A17）。如果相机接的是 A18/A19：

```bash
UART_DEV=/dev/ttyS1 python3 /root/web_test.py
```

> `ttyS0` 上同时挂着 MaixVision 的 Maix Comm Protocol，调试时一起开会把字节混进同一根线。
> 接线口径以电控为准，见 `vision/改动说明.md` 第 8 节的未决项。

## 识别链路

1. **锁牌**（`signlock.py`）：找 7×7 点阵的亮斑聚类；找不到就退回"亮红色面板"兜底。
2. **裁切 + 等比缩放**：正方形裁正方形，`FIT_CONTAIN` 喂入，牌面占满输入且不变形。
3. **分类**：TPU 分类模型，每帧推理一次。
4. **投票与迟滞**（`decide.py`）：最近 5 次投票、≥3 票一致才切换；新结果要驻留 0.5s；
   置信度 <0.55 直接拒识不参与投票；整帧/裁剪两路不一致时降权。
5. **空场景闸门**：亮点太少或大小不均匀判"没牌"，不更新路线结论（灯照常判）。
6. **大小闸门**：锁到牌但宽度 < `SIGN_MIN_W`（默认 60px）也判"没看清"，发 `00`。
   远距离下 1 和 2 只差几个像素的灰边，模型必然在两者间乱跳，瞎报比不报危险。

调参用的两个开关：

```bash
SIGN_MIN_W=80 python3 /root/web_test.py   # 要求牌更大才认（现场可往上调）
RELAX=1    python3 /root/web_test.py      # 放宽投票/拒识门槛，只用来分辨"没认出"还是"没过投票"
```

网页 `/` 上会显示 `牌宽 Npx`；`/decide` 返回投票窗口（`hist`、`rejected`、当前阈值），
`/serial` 返回 `small`、`min_w`、`scene.w`。

## 实测数据与已知限制

| 项目 | 数值 |
|---|---|
| 裁剪图离线准确率（450 张清洗后验证集） | **84.2%**：1 类 93.5% / 2 类 85.5% / 3 类 76.7% |
| 单次 `/capture` 耗时（抓图→锁牌→分类） | 234 ~ 250 ms |
| 常驻循环 | 约 5 Hz（没人看网页时降频省电降温） |
| 工作温度 | 空闲 65~67°C，负载 76~81°C（不触发降频，但烫手，建议加散热片） |

已知限制：

- **3 类最弱**（76.7%），补拍现场 3 的样本重训最见效。
- 旧数据集里混了大量糊片/墙面帧（约一半不可用），训练前必须过一遍清洗，
  否则模型会卡在 ~55%——清洗脚本思路见 `vision/改动说明.md` 引用之外的提交记录。
- **自动曝光还没关**：白墙或顶灯前红灯偏暗红、绿灯偏青，判色会飘（交接项）。
- 极近距离怼脸拍（牌占满整幅）时锁牌会退回整帧，仍可用但置信度偏低。

## 实现要点（这些坑都实测过）

- **`classify()` 慢一帧**：它返回的是上一次推理结果，第一张给全 0。所以每帧连调两次、取第二次
  （见 `top_of()`）。不知道这条时置信度会莫名其妙地抖。
- **`classify()` 不是线程安全的**，而且会改传入 Image 的格式，所以加全局锁、每次喂副本。
- **锁牌不用"找红块"**：场地红道具会骗人。用点阵亮斑聚类 + 点距阈值，失败才退回"最亮的红色区域"
  （LED 牌 meanL 60+，涂红道具 20 左右，亮度能分开）。
- **整帧 vs 裁剪**：牌只占几十像素时整帧判不准，锁定放大后牌面占满输入才稳；但怼脸拍反而整帧更好，
  所以锁不到牌就退回整帧。
- **空场景闸门**：真牌面 7~40 个亮斑、其中大小相近的 2~27 个；白墙/桌面是 0 个。凭这个发不发数字。
- **串口是心跳不是事件**：电控每 500ms 收一帧，停发会被判"没数据"，所以识别结果只更新待发值。
- **JPEG 直接编码 17ms，落盘再读回 115ms**；预览只在有人看网页时才编码，没人看就不编。
- **扫色用半分辨率**：640×480 扫三色 48ms，320×240 只要 13ms，面积再乘回全幅口径。

## 部署

```bash
# 相机 IP 以现场为准，下面按当前这台写（10.182.89.1）
scp web_test.py serial6.py decide.py signlock.py detbox.py timelapse.py root@10.182.89.1:/root/
scp -r models/335236 root@10.182.89.1:/root/models/
scp -r models/335220 root@10.182.89.1:/root/models/   # 想用 YOLO 找牌再传这个
ssh root@10.182.89.1 "sh /root/startvision.sh"
```

开机自启走 `/etc/init.d/S99web_test`（见 `tools/`）。**别用 `kill -9`**：硬杀会卡死相机 VI，
之后只能断电重启。

要临时关掉自启（把相机让给别的程序调试），用 `tools/disable_autostart.sh`：

```bash
sh /root/disable_autostart.sh off     # 关自启 + 停进程
sh /root/disable_autostart.sh status  # 看状态
sh /root/disable_autostart.sh on      # 恢复
```

> ⚠ 这台机器的 `/etc/init.d/rcS` 用 `S??*` 通配启动，**改成 `.off` 后缀照样会跑**
> （实测进程表里抓到过 `{S98timelapse.of} /bin/sh /etc/init.d/S98timelapse.off start`）。
> 所以脚本是把文件**移出** `/etc/init.d/` 到 `/root/boot_disabled/`，不是改名。

网页：`http://<相机IP>:8080/`，`/serial` 直接给当前的 `frame_light` / `frame_route` 十六进制，
跟上面那张表逐字节对照即可。

## 测试（电脑上跑，不需要相机）

```bash
python3 tests/serial6_test.py    # 七帧逐字节核对 1.docx
python3 tests/test_decide.py     # 投票/迟滞/拒识 11 个用例
```
