<p align="center">
  <img src="docs/banner.png" alt="Ground lock" width="920">
</p>

<p align="center">
  <a href="README.md">English</a>
  &nbsp;&nbsp;·&nbsp;&nbsp;
  <a href="README.ru.md">Русский</a>
  &nbsp;&nbsp;·&nbsp;&nbsp;
  <b>中文</b>
</p>

<p align="center">
  相机向下，记住地面上的一块。<br>
  Loiter 守住这一块。误差不随时间变大。
</p>

<br>

<table>
  <tr>
    <td align="center" width="33%"><b>不用卫星</b><br>位置来自飞机正下方的地面。</td>
    <td align="center" width="33%"><b>不会漂</b><br>每次都重新找到同一块。画面速度不累加。</td>
    <td align="center" width="33%"><b>一份配置</b><br>相同的飞机共用一个文件。罗盘和遥控器仍各自校准。</td>
  </tr>
</table>

## 想法

相机朝下。切到 Loiter 时，画面中心被记住一次。之后每一帧都寻找这一块。高度来自气压计，航向来自罗盘，位移换成向北和向东的米。

ArduPilot 的 EKF3 接收这个位置，Loiter 据此悬停。地面离开画面后，经过很短的等待，质量降为零。飞机不会靠猜测继续飞。

```mermaid
flowchart LR
  cam[向下相机] --> patch[同一块地面]
  compass[罗盘] --> patch
  baro[气压计] --> meters[北向与东向的米]
  patch --> meters
  meters --> ekf[EKF3]
  ekf --> loiter[Loiter]
```

这不是一帧接一帧的光流。光流在长时间悬停里会把点慢慢带走。记住的那一块不会被替换。

## 一小段程序

| | |
|---|---|
| `hold/tracker.py` | 记住中心方块，并再次找到它 |
| `hold/geometry.py` | 把像素、高度和倾斜换成米 |
| `hold/mavlink_io.py` | 发送 `ODOMETRY`，并读取飞控 |
| `hold/app.py` | 由 Loiter 开关锁定，并向 Mission Planner 发消息 |
| `probe.py` | 在地面检查相机，不进行悬停 |
| `watch.py` | 在浏览器里看画面。飞行时不要开 |

锁定之前，Mission Planner 会重复一行：`LOCK OK`、`LOCK NO ALT`、`LOCK NO TILT` 或 `LOCK NO TEX`。锁定之后是 `HOLD ON`。

## 四扇开着的门

悬停故意做得很严。好的改动保持这份严格，并让同一块地面更容易被认出来。

1. 在气压高度附近的窄范围内搜索，大约 ±15%。离地面近时，高度噪声会改变地块的大小，匹配就会掉下去。
2. 不要相信广角镜头的边缘。把画面拉直，或者只接受靠近中心的匹配。
3. 发送拍摄那一帧当时的横滚和俯仰，而不是搜索结束时的姿态。
4. 用整幅画面上的特征点作为第二票。只有这些点和方块一致时，才把位置送进滤波器。

飞行中仍然不要更新模板，也不要让特征点一帧一帧地追下去。

## 安装

```text
pip install -r requirements.txt
python -m hold --selftest
```

自检会自己画一张图。它不打开相机，也不连接飞控。

在 Raspberry Pi 上：

```text
sudo apt install python3-opencv python3-numpy python3-yaml python3-serial
python3 -m pip install --break-system-packages pymavlink
```

`pi/hold.service` 是开机启动单元。把里面的用户和目录改成你自己的。不要用飞控的 5 V 焊盘给 Pi 供电。

## 飞控

在 Mission Planner 里加载一次 `ardupilot/hold_external_nav.param`，然后重启飞控。

| | |
|---|---|
| `VISO_TYPE = 1` | 位置经 MAVLink 到来 |
| `EK3_SRC1_POSXY = 6` | 水平位置来自本程序 |
| `EK3_SRC1_VELXY = 0` | 不使用相机速度 |
| `EK3_SRC1_POSZ = 1` | 高度来自气压计 |
| `EK3_SRC1_YAW = 1` | 航向来自罗盘 |
| `VISO_QUAL_MIN = 10` | 锁定之前的消息不进入滤波器 |
| `VISO_DELAY_MS = 150` | 给迟到的 RTSP 画面留出时间 |
| `FS_EKF_ACTION = 2` | 画面丢失后回到 AltHold |
| `SERIAL2` | MAVLink2，921600，接在 TELEM2 |

程序启动时会读这些必要参数。数值不对，它就不开始工作。

相机朝下，画面上方是机头。安装转过一个角度时，只改 `camera.mount_yaw_deg`。`camera.hfov_deg` 是实际推流分辨率下的水平视场角。

## 在空中

1. 运行 `python -m hold --config config.yaml`
2. 在有真实纹理的地面上空，用 AltHold 爬升
3. 等到 `LOCK OK`，再把开关拨到 Loiter

没有位置时，飞控不会进入 Loiter。所以程序先锁定地面，再请求这个模式。开关离开 Loiter、回到 AltHold，这块地面就被忘掉。下一次在别处进入 Loiter，记住的是新的地面。

在台面上，`output.show: true` 会打开窗口。`L` 锁定和释放，`Q` 退出。`altitude.override_m` 用来代替气压计，飞行前必须改回 `0`。

安装方向只检查一次。不平移、只把机头抬高十度：北向和东向仍接近零。机头朝北，向前平移一米：北向大约增加一米。

400 米高度、60° 视场时，1280×720 画面里的一个像素大约是 0.4 米地面。大块、对比清楚的地面可以守住。空旷的田、水面、雪地和黑暗会放开锁定。

## 许可

MIT。挑一扇门，让那一块地面更不容易丢掉。
