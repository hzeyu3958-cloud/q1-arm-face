# qr_scan — 双目相机二维码识别与识别率测试

用 RDK X5 + GS130W 双目相机读手机/屏幕上的二维码，并统计识别率。
本分支只放识别这一块，不动 main。

> 只用演示码测试（内容须以 `DEMO-` 开头），不要用真实付款码或真实票码。

## 文件

| 文件 | 跑在哪 | 作用 |
|---|---|---|
| `bench_ros.py` | 板子 | 订阅相机 JPEG 话题，逐帧解码二维码，输出 JSON 结果 |
| `bench_pc.py` | 电脑 | 通过 SSH 驱动板端脚本，用提示音指挥举/放手机，结果写 `bench.csv` |
| `grab_frame.py` | 板子 | 抓一帧存成图片，确认相机此刻看到的画面 |
| `demo_qr.png` | — | 演示码，内容 `DEMO-TICKET:A001` |

## 板端准备

```bash
source /opt/tros/humble/setup.bash
ros2 launch mipi_cam mipi_cam_dual_channel_websocket_132gs_nocal+cal+r90.launch.py
```

- 这个 launch 才会发 `/image_combine_jpeg` 话题（基础 `mipi_cam_dual_channel.launch.py` 不发 JPEG）。
- 每只眼 1280×1088、旋转 90°、上下拼接，帧约 2176×1280，约 10fps。
- **插拔相机排线后必须重启板子**，否则报 `creat_isp_node failed, ret -10`。
- 板子无 RTC，重启后时钟回到 2000 年，需要重新对时。

## 运行

电脑端（会先把 `bench_ros.py` 传到板子 `/root/`）：

```bash
export QR_BOARD_HOST=192.168.128.10      # 可选，默认就是这个
export QR_BOARD_USER=root                # 可选
export QR_BOARD_PASSWORD=你的板子密码     # 必填，密码不写进代码
python bench_pc.py --label 20cm_室内 -n 20 --rest 4 --timeout 3
```

每一轮：低音 = 放下手机 → 等 `rest` 秒 → 两声高音 = 举起手机 → 读到或超时结束。
两声短高音 = 读到；一声长低音 = 没读到；三声中音 = 读错。

板端也可以单独跑，协议是从 stdin 读命令：`T <超时秒>` 开始一次尝试，`Q` 退出。

## 结果

`bench_v2.csv` 每行一轮（首行是表头），主要列：

| 列 | 含义 |
|---|---|
| label | 本组条件，如 `20cm_室内` |
| i | 第几次 |
| result | `ok` / `miss`（漏读）/ `wrong`（读错） |
| sec | 这次尝试耗时（秒） |
| sharp | 最后一帧的清晰度（Laplacian 方差） |
| eye | 是哪只眼读到的（上/下） |
| frames | 这次尝试里取到的帧数 |
| decodes | 调了多少次解码 |
| located | 定位到码的次数。漏读且为 0 多半是没拍到或没认出码；大于 0 是看到了但读不出 |
| first_loc | 第一次定位到码的时间（秒） |
| fail | 对应的失败画面文件名 |
| 末列 | 读错时记下实际读到的内容 |

失败时的相机画面存在 `bench_fail_<label>/`（板端在 `/root/bench_fail/`），用来分析失败原因。

## 当前实现（优化基线）

订阅 `/image_combine_jpeg` → 解成灰度图 → 按上下切成左右两只眼 →
每帧对两只眼各调一次 OpenCV `QRCodeDetectorAruco.detectAndDecode` → 读到即返回，超时结束并存失败帧。

**没有任何预处理**：没有曝光校正、没有多帧投票、没有透视校正、没有多尺度、没有 ROI 裁剪。

实测参考：电脑屏幕、约 30cm、静止、码约占画面五分之一宽时，0.82 秒读出。
相机约 10fps，Aruco 解码器双眼合计约每秒 6 轮；普通 `QRCodeDetector` 慢 3 倍以上。

## 可以做的优化方向

- **曝光与反光**：优先在 ISP 侧调曝光/增益；解码前加 CLAHE 或自适应阈值对付逆光；屏幕反光用偏振片等物理手段。
- **抖动与运动模糊**：传感器是全局快门，缩短曝光时间可减少拖影；多帧投票确认；先用便宜的检测拿四边形，只对最清晰的一帧解码（`sharp` 已在记录）。
- **刁钻角度**：检测到四角后 `warpPerspective` 展平再解码；多尺度、四个旋转方向各试；只裁 ROI 再放大。
- **换解码器**：ZXing-cpp、OpenCV contrib 的 `wechat_qrcode`、zbar 对模糊和倾斜更强。板子无外网，需要离线 arm64 包。
- **用上双目**：两眼独立解码取"或"；80mm 基线可估距离，太远太近时给提示。
- **上 BPU**：跑二维码检测模型做定位，再裁剪给解码器，既提速又解决角度问题。

改之前建议先跑一轮 20 次基线，拿到数字再逐项对比。

## 环境约束

- 板子只有 USB 直连电脑，没有外网，`apt` / `pip` 装不了包。
- SSH 密码认证必须用 paramiko；`printf | ssh` 传密码会失败。
- 板子上没有 `pyzbar` / `libzbar`，所以用 OpenCV 自带解码器。
