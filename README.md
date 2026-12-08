# AMR Workshop — 自主移动机器人备赛工作区

第四届全国技能大赛上海市选拔赛「自主移动机器人」项目的技术积累。
硬件平台：VMX-Pi + Studica Titan，ROS 2 Humble，前后双 TminiPro 激光雷达，Orbbec / RealSense 深度相机。

> 这里放的是**可复用的方法论和工具**，不是某一台车的私有配置。所有路径使用 `${HOME}` / 环境变量，换台车也能用。

---

## 目录

| 目录 | 内容 | 解决什么问题 |
|---|---|---|
| [`01-chassis-safety`](01-chassis-safety/) | `cmd_vel` 超时自停安全层 | **底盘收到一次速度就永久保持**，进程一挂车就失控冲出 |
| [`02-robot-env`](02-robot-env/) | 环境固化 + root/pi 跨用户 DDS 互通 | 每次开终端都要手敲 `export`；root 和 pi 互相看不见节点 |
| [`03-field-map-navigation`](03-field-map-navigation/) | 官方场地模型 + A* 路径规划 | 从 PDF 图纸反推可用的点位与路径，并验证连通性 |
| [`04-vision-survey`](04-vision-survey/) | 公开模型/数据集调研 | 赛题要识别 3 形状 × 5 颜色工件，公开社区到底有没有现成的 |
| [`05-tools`](05-tools/) | 相机与设备探测脚本 | 插上相机却不知道系统认没认出来 |

---

## 一、底盘安全层（最要紧的一个）

### 问题

厂商底盘驱动的 `twist_subscriber` 是**「保持最后指令」型**：收到一次 `Twist` 就持续驱动电机，**没有任何超时保护**。程序崩溃、SSH 断线、发布进程被杀，车都会带着最后一个速度一直跑。

我们真实踩过：测试脚本用 `timeout` 包裹发布进程，超时只杀了发布者、没发停止指令，车直接冲出去撞墙，最后只能强行关机。

### 方案

```
/cmd_vel  --->  [cmd_vel_watchdog]  --->  /cmd_vel_safe  --->  底盘
```

底盘重映射为只订阅 `/cmd_vel_safe`。任何直接发到 `/cmd_vel` 的指令都必须经过安全层，安全层挂了车立刻停。

三个保护：

1. **超时归零**：0.4 s 没收到新指令就下发零速（实测延迟 0.46 s，含一个 20 Hz 周期）
2. **速度钳制**：线速度硬上限 0.5 m/s、角速度 1.0 rad/s，防误发大速度
3. **退出补发**：收到 `SIGINT`/`SIGTERM` 时先连发 8 帧零速再退出

### 一个不容易发现的坑（重点）

**原来的 `finally` 补发零速是假的，根本发不出去。**

rclpy 默认的信号处理会先 `try_shutdown()` 关掉通信上下文。等你进 `finally` 想 `publish`，`rcl_publish` 直接返回无效、静默失败。**这跟原始事故是同一个死法**：进程一被杀，残余速度留在底盘上。

修法：`rclpy.init()` 之后立刻用 `signal.signal()` 覆盖 rclpy 的默认处理，改成只置标志位；主循环轮询标志，在**上下文仍有效**时完成「发零 → 销毁 → 关闭」。

```python
rclpy.init(args=args)
node = CmdVelWatchdog()
for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, node.request_stop)   # 只置标志，不关上下文
while rclpy.ok() and not node.stop_requested:
    rclpy.spin_once(node, timeout_sec=0.05)
# finally 里再 graceful_stop()
```

### 验证结果

12 秒四阶段，Python 常驻订阅器累计 233 帧：

| 阶段 | 帧数 | `linear.x` 实际值 |
|---|---|---|
| 空闲 | 32 | 全 `0.0` |
| 跟随 0.15 m/s | 70 | 全 `0.15` |
| 停发 | 44 | 全 `0.0` |
| 再跟随 | 50 | 全 `0.15` |

**停发到归零实测 0.46 s**（设定 0.40 s + 一个 20 Hz 周期）。

> ⚠️ 这是**软件保险，不能替代硬件急停**。`SIGKILL` 或断电时任何软件兜底都失效。真机测试必须有人在场、手能摸到急停。

### 用

```bash
# 部署
scp cmd_vel_watchdog.py <robot>:~/lidar_bridge/

# 静态验证（车必须垫起或留足 1m 空间）
bash verify_watchdog2.sh
```

---

## 二、环境固化

### 问题一：每次都要手敲 export

厂商库路径只写在 `~/.bashrc` 里，而**非交互 shell（ssh 直接执行命令）会提前 return**，读不到。表现是一堆假的 `cannot open shared object file`——库明明在，就是找不到。

### 问题二：root 和 pi 互相看不见 ROS 节点

底盘节点硬编码检查 `euid == 0`，必须 root 跑；但 root 起的节点，pi 侧的 CLI `node list` 是空的。

**根因不是权限、不是 domain、不是 RMW 实现，而是 FastDDS 共享内存段 `/dev/shm/fastrtps_*` 权限 `0600` + 属主隔离**：root 建的段 pi 读不到，反之亦然，SHM 传输直接断掉。

解法：`FASTRTPS_DEFAULT_PROFILES_FILE` 指向只启用 `UDPv4`、`useBuiltinTransports=false` 的 profile，绕开 SHM。

实测双向通：root talker → pi listener 收 80/120 条；pi talker → root listener 收 65/120 条。

### 固化方案

`setup_robot_env.sh` 一次性配好四处，之后免维护：

| 位置 | 作用 |
|---|---|
| `/etc/ld.so.conf.d/95-robot-vendor.conf` | 厂商库进系统库路径，**任何用户、任何 shell 都能找到** |
| `/etc/robot/fastdds_udp_only.xml` | DDS 改走 UDP，跨用户互通 |
| `/etc/profile.d/robot_env.sh` | 系统级环境变量，所有用户生效 |
| `/usr/local/bin/roboten` | 统一入口：`roboten` 看自检，`roboten <命令>` 加载完整环境后执行 |

### 走过的弯路：capability 方案行不通

试过给 `controller_node` 加 `setcap cap_dac_override+ep`，想让 pi 免 sudo 跑，**两个问题都过不去**：

- 加了 capability 后动态链接器进入安全模式，**忽略 `LD_LIBRARY_PATH`**，反而报 `librclcpp_lifecycle.so not found`
- 该库硬编码检查 `euid == 0`，而 capability **不改变 euid**，照样拒绝

结论：`control_layer` 只能 root 跑。已用 `setcap -r` 撤销。

---

## 三、场地地图与路径规划

### 关键判读：场地上的线有两种，性质完全相反

| 平面图特征 | 实景图特征 | 性质 | 车能不能过 |
|---|---|---|---|
| 单线 2~3 px，灰度约 97 | 平贴地面、无厚度无投影 | 地面区域标线 | ✅ 能压过去 |
| 双线 5 px | 明显厚度 + 投影 | 实体挡板 | ❌ 不能过 |

**一开始把地面标线也当成墙，结果整块 4×4 m 场地被切成 6 个互不连通的隔间，最大连通区只剩 3.28 m²，车一步都走不出去**——和实景渲染图明显矛盾。分开处理后主连通区 5.38 m²，所有点位全部连通。

> 另一个易错点：图纸上 A/B/C/D/E/F 圆圈里写的 `300mm` `500mm` 是平台**高度**，不是直径。技术文件原文「直径 400mm，高度 100/300/500mm 范围的圆柱平台」，六个平台直径统一。

### 成果

- 6 个导航点（起点 + A/B/C/D + 终点）+ 24 个辅助点
- 5 段路径，总长 14.54 m，按车体半径 250 mm 膨胀校验全部连通
- `场地与路径_清晰版.png` —— 带完整图例的可视化（看图说明见 [`路径图怎么看.md`](03-field-map-navigation/路径图怎么看.md)）

### 比赛现场必须知道

技术文件原文：**「场地内随机设置障碍物封闭部分通行过道（唯一通行过道不设置障碍物）」**

所以只录固定物理挡板，**随机障碍留空**。现场抽签后在上位机里把被封通道勾成障碍再重新规划。**千万别把某一种障碍布置写死**。

---

## 四、视觉调研结论

赛题要识别 **3 种形状（圆柱/矩形/半球）× 5 种颜色 = 15 类**工件。

**结论：没有可以直接用的现成训练好模型。** 三个坑已经踩过（详见 [`公开模型调研结论.md`](04-vision-survey/公开模型调研结论.md)）：

1. Roboflow 上 `mobile-robotics/task-for-worldskils` 名字最像、mAP@50 99%，**但类别是苹果/橘子/香蕉/梨**——那是 2024 里昂世赛的水果识别示例任务
2. GitHub 上那批 `WorldSkills-*` 仓库**全是 Java/WPILib，只有传感器 SDK 示例，没有训练好的模型**
3. `workpiece-wfx34` 只有 `work-piece-1` / `work-piece-12` 两类工厂零件编号，不是形状分类

**真正能用的**：

- `shape-lib-v1`（2500 张 / 72 类，含 `cylinder_red` 等形状+颜色组合，合成渲染图）
- `primitive-shape-real`（298 张 / 7 类，含 `semisphere` `cuboid` `cylinder`，真实拍摄）

**推荐路线**：模块 C（20 分，官方给了 5 个固定的形状-颜色→导航点映射）走传统视觉 HSV + 轮廓几何就够，无训练成本、不怕现场随机换件、树莓派 30+ FPS；冲模块 B/D 抓取再用 YOLO 粗定位 + HSV 精定位混合。

---

## 环境依赖

| 用途 | 依赖 |
|---|---|
| 底盘安全层 | ROS 2 Humble（rclpy、geometry_msgs） |
| 场地地图与规划 | Python 3.8+、matplotlib（含中文字体）、标准库 heapq |
| 相机探测 | opencv-python、pygrabber、pyrealsense2 |
| 环境脚本 | Ubuntu 22.04 / Raspberry Pi OS（systemd、ldconfig） |

---

## 许可

MIT。欢迎 fork 改成自己车能用的版本。
