# 相机与设备探测工具

插上相机却不知道系统到底认没认出来时用这些。

## `rs_info.py` — RealSense 设备与流能力查询

```bash
python rs_info.py
```

输出设备名、序列号、固件版本、USB 描述符、**以及每个传感器支持的全部流配置**（分辨率/帧率/格式）。判断相机有没有被 SDK 认到、支不支持你要的分辨率，看这个最快。

依赖：`pip install pyrealsense2`

## `probe.py` — OpenCV 多后端多索引探测

```bash
python probe.py
```

分别用 **DirectShow** 和 **MSMF** 两个后端，逐个索引尝试打开，报告「声明分辨率 / 实际帧尺寸 / 读帧成功与否」。

### 为什么需要它

Windows 上「能打开」和「能拿到真实图像」是两件事。实测遇到过：

- 某个索引 `isOpened()` 返回 `True`、`read()` 也返回 `True`
- 但抓出来的帧是**全黑**的，只有角落一行小字

那是虚拟摄像头（ToDesk / WebcastMate 之类）在冒充。**必须把帧存下来肉眼看一眼**，不能只信返回值。

## 排查思路（按顺序）

网络上常见的「相机不工作」教程基本都是乱猜。按这个顺序查，每一步都有确定的判据：

### 1. 系统层面认没认出来

```powershell
Get-PnpDevice -PresentOnly | Where-Object { $_.InstanceId -like 'USB\VID_*' } |
  Select-Object Status, FriendlyName, InstanceId
```

看 `Status`。如果设备状态是 `Unknown` + `Problem = CM_PROB_PHANTOM`，说明**驱动没绑上**，是「幽灵设备」——名字还在，但实际没工作。

### 2. USB 连接速度对不对

深度相机必须跑 USB 3.0。查父节点：

```powershell
$inst = 'USB\VID_8086&PID_0B3A\<序列号>'
(Get-PnpDeviceProperty -InstanceId $inst -KeyName 'DEVPKEY_Device_Parent').Data
```

返回值是 `USB\ROOT_HUB30\...` 才是走 USB3；如果是 `ROOT_HUB\`（没有 `30`）就是 USB2，深度流会不稳或直接不工作。

**最常见的元凶是线**：很多 USB-C 线是充电线，只有 USB 2.0 数据线芯。插上能识别，但深度流跑不动。

### 3. 应用层能不能看到

用 DirectShow 枚举（Windows 相机 App 用的就是这套）：

```python
from pygrabber.dshow_graph import FilterGraph
for i, n in enumerate(FilterGraph().get_input_devices()):
    print(i, n)
```

如果这里没有你的相机，**Windows 相机 App 就永远看不到它**，跟 App 怎么点无关。

### 4. SDK 层能不能看到

```python
import pyrealsense2 as rs
print(len(list(rs.context().query_devices())))
```

返回 0 说明 SDK 也看不到设备。

## 一个重要的概念纠正

**Windows 自带的「相机」App 永远看不到深度图。**

那个 App 只支持标准 UVC 彩色视频流。RealSense 的深度流不是 UVC 标准格式，必须用 RealSense SDK（`realsense-viewer` 或 `pyrealsense2`）才能读。

所以「在相机 App 里切换视角看深度」这个想法本身走不通——不是操作问题，是 App 的能力边界。

## 参考：Intel RealSense D435i 的接口划分

一个 D435i 在 USB 上会枚举成**多个**子接口（MI = Multiple Interface）：

| 接口 | 内容 |
|---|---|
| `MI_00` | 深度流（含红外） |
| `MI_03` | RGB 彩色流 |
| `MI_05` | HID（IMU 等） |

VID:PID 是 `8086:0B3A`。所以查设备时会同时在 `Camera` 类和 `HIDClass` 类里看到它的不同子接口，这是正常的，不是重复设备。
