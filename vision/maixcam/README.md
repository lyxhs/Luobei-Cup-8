# MaixCAM 部署脚本（最终交付物）

硬件：SiPEED MaixCAM Lite（SG2002，MaixPy 4.12.5）
设备上的脚本目录：`/root/`，模型目录：`/root/models/332658/`

## 文件

| 文件 | 作用 |
|------|------|
| `vision_all.py` | 三合一：红绿灯 + 数字 + 串口（最终交付，含投票/距离自适应/FIT_FILL） |
| `web_cam.py` | 网页服务：实时画面 / 拍照识别 / 采数据 / 标定（开发工具） |
| `maix_digit.py` | 传统数字识别（双检测器 + 聚类 + 模板匹配，备用） |
| `traffic_light_temp.py` | 红绿灯识别（原版，带芯片温度显示） |
| `model/333104/` | **当前使用的数字分类模型**（MaixHub，标签顺序 1/2/3，527 张实测 98.7%） |
| `model/model_332658.*` | 旧模型（保留作对照） |

## 部署到相机

相机 USB 网卡地址 `10.182.89.1`，SSH `root/root`。

模型在仓库里叫 `model_333104.*`，但脚本里的路径是 `/root/models/332658/model_332658.mud`，
部署到设备时按这个路径改名即可（不用改脚本）：

```bash
scp maixcam/*.py root@10.182.89.1:/root/
ssh root@10.182.89.1 'mkdir -p /root/models/332658'
scp maixcam/model/333104/model_333104.cvimodel root@10.182.89.1:/root/models/332658/model_332658.cvimodel
scp maixcam/model/333104/model_333104.mud     root@10.182.89.1:/root/models/332658/model_332658.mud
```

注意 `.mud` 里的 `model` 行要指向 `model_332658.cvimodel`（改名前先确认，否则加载失败）。

## 运行

```bash
ssh root@10.182.89.1
python3 /root/vision_all.py          # 无界面，打印识别结果
python3 /root/vision_all.py --ui     # 带画面预览
python3 /root/web_test.py            # 网页测试，浏览器开 http://10.182.89.1:8080
```

## 串口协议（与电控一致）

```
帧：0xAA <数据> 0x55
颜色：0x01 红 / 0x02 黄 / 0x03 绿 / 0x00 灭
数字：0x20 + 数字（0x21/0x22/0x23）
```

设备端串口：`/dev/serial0` = `/dev/ttyS0`，115200 8N1。

## 识别逻辑要点

- 数字推理必须 `fit=FIT_FILL`（MaixHub 训练是整帧拉伸，默认 FIT_COVER 会中心裁剪导致标签错位）。
- 距离自适应：红板最大边 > 0.6×短边用整帧，否则裁红板 1.2 倍。
- 数字：最近 5 次分类投票，≥3 票一致且平均置信度 ≥0.65 才更新。
- 红绿灯：LAB 阈值，面积 ≥800，连续 3 帧一致才切换。

## 注意

- MaixCAM 不是 USB 摄像头，枚举成 RNDIS 网卡，不能用 `cv2.VideoCapture`。
- 摄像头被 `launcher_daemon` / `maixvision_server` 占用时，需在
  `/etc/init.d/S06maixapp` 里注释掉这两项（备份 `S06maixapp.bak`）。
- 普通 `reboot` 不生效，强制重启用 `sync; echo b > /proc/sysrq-trigger`。
- 同一时间只能跑一个用相机的进程（网页和评测不能同时跑，否则 NPU/相机冲突）。
- 训练数据集（527 张）不在仓库里，需要时从相机 `/root/dataset/` 导出。
