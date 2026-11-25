# MaixCAM 部署脚本（最终交付物）

硬件：SiPEED MaixCAM Lite（SG2002，MaixPy 4.12.5）
设备上的脚本目录：`/root/`，模型目录：`/root/models/332658/`

## 文件

| 文件 | 作用 |
|------|------|
| `vision_all.py` | 三合一：红绿灯 + 数字 + 串口（最终交付） |
| `web_cam.py` | 网页服务：实时画面 / 拍照识别 / 采数据 / 标定（开发工具） |
| `maix_digit.py` | 传统数字识别（双检测器 + 聚类 + 模板匹配，备用） |
| `traffic_light_temp.py` | 红绿灯识别（原版，带芯片温度显示） |
| `model/model_332658.*` | MaixHub 训练的数字分类模型（mobilenet_v2，标签 1/2/3） |

## 部署到相机

```bash
# 相机 USB 网卡地址 10.182.88.1，root/root
scp maixcam/*.py root@10.182.88.1:/root/
ssh root@10.182.88.1 'mkdir -p /root/models/332658'
scp maixcam/model/* root@10.182.88.1:/root/models/332658/
```

## 运行

```bash
ssh root@10.182.88.1
python3 /root/vision_all.py          # 无界面，打印识别结果
python3 /root/vision_all.py --ui     # 带画面预览
```

## 串口协议（与电控一致）

```
帧：0xAA <数据> 0x55
颜色：0x01 红 / 0x02 黄 / 0x03 绿 / 0x00 灭
数字：0x20 + 数字（0x21/0x22/0x23）
```

设备端串口：`/dev/serial0` = `/dev/ttyS0`，115200 8N1。

## 注意

- MaixCAM 不是 USB 摄像头，枚举成 RNDIS 网卡，不能用 `cv2.VideoCapture`。
- 摄像头被 `launcher_daemon` / `maixvision_server` 占用时，需在
  `/etc/init.d/S06maixapp` 里注释掉这两项（备份 `S06maixapp.bak`）。
- 普通 `reboot` 不生效，强制重启用 `sync; echo b > /proc/sysrq-trigger`。
- 训练数据集（每类 60 张增强图）没有进仓库，保留在迁移包的 `dataset_mh.zip`。
