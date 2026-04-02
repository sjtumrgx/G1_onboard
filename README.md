# Instinct Onboard

`instinct_onboard` 是 Project Instinct / InstinctLab 训练产物在真机侧的部署层。它负责读取 InstinctLab 导出的 ONNX policy、解析训练期 `env.yaml` / `agent.yaml`、把仿真关节顺序映射到 Unitree G1 29DoF torso-base 低层接口、按需接入 RealSense 深度相机，并通过 ROS 2 发布 `LowCmd` 控制消息。[^instinctlab][^unitree_ros2]

当前代码库明确以 **Ubuntu 22.04 + ROS 2 Humble + Unitree G1 Jetson Orin NX（29DoF）** 为主测试环境，默认以 `dryrun` 模式启动，只有显式传入 `--nodryrun` 才会真正向机器人发布 `LowCmd`。[^ros-humble]

```mermaid
flowchart LR
    accTitle: Instinct Onboard Deployment Flow
    accDescr: Training and export in InstinctLab, copying artifacts to G1, validating dryrun, and finally running on the real robot.

    train["InstinctLab<br/>训练 task"]
    export["导出 ONNX / params"]
    copy["拷贝 logdir 与 motion_dir"]
    prep["配置 ROS2 / DDS / CRC / RealSense"]
    dryrun["dryrun 验证"]
    live["--nodryrun 真机运行"]

    train --> export --> copy --> prep --> dryrun --> live
```

## 🧭 这个仓库到底支持哪些 task

从 InstinctLab 的 G1 task 注册和本仓库入口脚本来看，真机部署可以整理成 **4 个实用策略家族**。上游实际 task ID 会更多，但在机上基本归并到下面四类。[^wholebody-task][^beyond-task][^locomotion-task][^perceptive-task][^perceptive-hoi-task][^parkour-task]

| 部署家族 | 对应 InstinctLab task ID | 本地入口 | 传感器 | 需要的关键文件 |
| --- | --- | --- | --- | --- |
| 非视觉动作跟踪 | `Instinct-Shadowing-WholeBody-Plane-G1(-Play)-v0`、`Instinct-BeyondMimic-Plane-G1(-Play)-v0` | `scripts/g1_track.py` | G1 本体状态 + 手柄 | `params/env.yaml`、`exported/actor.onnx`、`exported/policy_normalizer.npz`、`motion_dir/*.npz` |
| 平地行走 / walk fallback | `Instinct-Locomotion-Flat-G1(-Play)-v0` | `instinct_onboard.agents.walk_agent.WalkAgent`，当前主要通过 `scripts/g1_perceptive_track.py --walk_logdir ...` 间接使用 | G1 本体状态 + 手柄 | `params/env.yaml`、`exported/actor.onnx`，可选 `exported/policy_normalizer.npz` |
| 视觉动作跟踪 / HOI | `Instinct-Perceptive-Shadowing-G1(-Play)-v0`、`Instinct-Perceptive-HOI-Shadowing-G1(-Play)-v0` | `scripts/g1_perceptive_track.py` | G1 本体状态 + 手柄 + RealSense 深度 | `params/env.yaml`、`exported/actor.onnx`、`exported/0-depth_image.onnx`、`exported/policy_normalizer.npz`、`motion_dir/*.npz` |
| Parkour | `Instinct-Parkour-Target-Amp-G1(-Play)-v0` | `scripts/g1_parkour.py` | G1 本体状态 + 手柄 + RealSense 深度 | `logdir/params/{env,agent}.yaml`、`logdir/exported/{actor.onnx,0-depth_encoder.onnx}`、`standdir/...` |

说明：

- `g1_track.py` 直接从 `motion_dir` 读取 retarget 后的 `.npz` 动作文件，不依赖 ROS motion topic。
- `g1_perceptive_track.py` 在 `--walk_logdir` 存在时，会把 flat locomotion policy 作为 walk 模式，用于在 walk 和 tracking 之间切换。
- `g1_parkour.py` 需要两个模型目录：`--logdir` 是 parkour policy，`--standdir` 是 stand policy。
- 代码层面，`ParkourStandAgent` 也会走 `ParkourAgent._load_models()`，所以 `standdir` 实际上也要准备 `0-depth_encoder.onnx`，不能只放 `actor.onnx`。

## 🧱 仓库结构

| 路径 | 作用 |
| --- | --- |
| `instinct_onboard/agents/` | 各类 onboard agent，负责把观测拼好并调用 ONNX 模型 |
| `instinct_onboard/ros_nodes/unitree.py` | Unitree G1 低层 ROS 2 接口，订阅 `/lowstate`、`/secondary_imu`、`/wirelesscontroller`，发布 `/lowcmd` |
| `instinct_onboard/ros_nodes/realsense.py` | RealSense 深度相机封装，支持单独相机进程 + 共享内存 |
| `instinct_onboard/robot_cfgs.py` | G1 29DoF 关节顺序、sign、limit、torque limit、深度相机外参 |
| `scripts/g1_track.py` | 非视觉 tracking 真机入口 |
| `scripts/g1_perceptive_track.py` | 视觉 tracking 真机入口，可附带 walk 模式 |
| `scripts/g1_parkour.py` | parkour 真机入口 |
| `scripts/rs_cam_test.py` | RealSense 联通性与点云可视化测试 |
| `motion_target_msgs/` | 可选的 motion bridge ROS message 定义，主要给高级/遗留 `ShadowingAgent` 路径使用 |

## 🛠 部署前准备

### 1. 操作系统、ROS 2 和基础包

建议与当前仓库测试环境保持一致：`Ubuntu 22.04 + ROS 2 Humble`。[^ros-humble]

```bash
sudo apt update
sudo apt install -y \
  git cmake build-essential python3-pip python3-venv \
  libyaml-cpp-dev \
  ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
  ros-${ROS_DISTRO}-rosidl-generator-dds-idl \
  ros-${ROS_DISTRO}-rosbag2-storage-mcap
```

如果 `ROS_DISTRO` 还没设置，可以先：

```bash
export ROS_DISTRO=humble
source /opt/ros/${ROS_DISTRO}/setup.bash
```

### 2. Unitree ROS 2 / DDS 环境

本仓库直接依赖 `unitree_hg.msg` 和 `unitree_go.msg`，因此至少要让这两个 message package 在你的 ROS 2 环境中可见。官方 `unitree_ros2` README 推荐在 Ubuntu 22.04 上使用 `rmw_cyclonedds_cpp`，并把 CycloneDDS 绑定到与你机器人相连的网卡。[^unitree_ros2]

最小要求：

- 你的 shell 已经 `source` 了包含 `unitree_hg` 与 `unitree_go` 的 ROS 2 workspace。
- `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`。
- `CYCLONEDDS_URI` 指向连接 G1 的网卡。

官方示例使用的网络参数如下，可直接作为起点：[^unitree_ros2]

- G1 对接网卡静态 IP：`192.168.123.99/24`
- DDS 实现：`rmw_cyclonedds_cpp`
- `CYCLONEDDS_URI` 中 `NetworkInterface name=...` 指向真实网卡名

示例：

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="enp3s0" priority="default" multicast="default" /></Interfaces></General></Domain></CycloneDDS>'
```

如果你是在 G1 自带 Jetson 上直接跑，很多镜像已经带好了 message package 和网络环境；此时重点是确认下面这些 topic 已经能看到：

```bash
ros2 topic list | egrep 'lowstate|lowcmd|wirelesscontroller|secondary_imu'
```

### 3. Python 环境与本仓库安装

```bash
python3 -m venv instinct_venv
source instinct_venv/bin/activate
pip install --upgrade pip

# 不带 OpenCV
pip install -e .

# 带 OpenCV
pip install -e .[all]
```

代码里的 `setup.py` 会根据 CUDA 可见性自动在 `onnxruntime` 和 `onnxruntime-gpu` 间切换，也支持手动覆盖：

```bash
FORCE_CPU=1 pip install -e .
FORCE_GPU=1 pip install -e .
```

注意：

- `pip install -e .` **不会** 安装 `opencv-python`，因为 OpenCV 被放在 `extras_require["all"]` 里。
- 运行感知/parkour 路径前，请至少验证一次 `python -c "import cv2, pyrealsense2"`。
- `ros2_numpy` 在当前项目中属于硬依赖；如果你的环境没有预打包版本，通常需要按其上游仓库说明从源码安装。

### 4. CRC 模块

`instinct_onboard/ros_nodes/unitree.py` 会从 `crc_module` 导入 `get_crc`。当前 README 里原始链接是 `ZiwenZhuang/g1_crc`，上游也明确说明预编译的 `crc_module.so` 只保证匹配默认 G1 arm64 + Python 3.8 环境；换 Python ABI 或换 CPU 架构就需要自己编译。[^g1crc]

优先做法：

- 如果你就在 G1 默认 Python 环境里运行，直接复用匹配 ABI 的 `crc_module.so`。
- 如果你切换了 Python 版本、虚拟环境或开发机架构，自行重新编译。

最低验证方式：

```bash
export PYTHONPATH=/path/to/crc_module_parent:$PYTHONPATH
python -c "from crc_module import get_crc; print('crc_module ok')"
```

上游仓库给出的编译前提是：当前 Python 环境里可用 `pybind11`，并且系统已经有 Unitree SDK2 / CycloneDDS 相关头文件和库。一个更符合当前仓库布局的本地编译方式通常是：[^g1crc][^sdk2py]

```bash
source instinct_venv/bin/activate
pip install pybind11
git clone https://github.com/ZiwenZhuang/g1_crc.git
cd g1_crc
cmake -S . -B build
cmake --build build -j
export PYTHONPATH=$(pwd):$PYTHONPATH
```

### 5. RealSense 深度相机

感知 tracking 与 parkour 都默认按 **`480x270 @ 60 FPS`** 启动 RealSense，并且在本仓库里使用独立相机进程 + 共享内存来降低主控制线程压力。安装系统驱动与 Python 绑定时，建议按 Intel RealSense 官方 Linux 安装文档执行。[^realsense]

建议的真机检查顺序：

```bash
python -c "import pyrealsense2 as rs; print(rs.__version__)"
python scripts/rs_cam_test.py
```

如果 `rs_cam_test.py` 能稳定发布 `/realsense/depth_image` 与 `/realsense/pointcloud`，再去跑 `g1_perceptive_track.py` 或 `g1_parkour.py`。

### 6. 可选：`motion_target_msgs`

标准的 `g1_track.py` / `g1_perceptive_track.py` 直接读取 `motion_dir/*.npz`，**不需要** 先 build `motion_target_msgs`。  
只有当你想使用 `ShadowingAgent` 那条高级 / 遗留路径，通过 ROS topic 发送 `MotionSequence` 时，才需要把 `motion_target_msgs` 放进 ROS 2 workspace 里 `colcon build`。

## 📦 如何从 InstinctLab 准备部署产物

下面的命令和 task ID 直接来自 InstinctLab 的 task 注册文件、task README 和 play / train 脚本。训练与导出建议统一在 InstinctLab 仓库内完成，再把生成的 `logdir` 和动作数据拷到 G1。[^trainpy][^playpy][^shadowing-readme][^parkour-readme]

### 非视觉 tracking：WholeBody Shadowing / BeyondMimic

```bash
# 训练
python scripts/instinct_rl/train.py --headless --task=Instinct-Shadowing-WholeBody-Plane-G1-v0
python scripts/instinct_rl/train.py --headless --task=Instinct-BeyondMimic-Plane-G1-v0

# 导出
python scripts/instinct_rl/play.py \
  --task=Instinct-Shadowing-WholeBody-Plane-G1-Play-v0 \
  --load_run <run_name> \
  --num_envs 1 \
  --exportonnx

python scripts/instinct_rl/play.py \
  --task=Instinct-BeyondMimic-Plane-G1-Play-v0 \
  --load_run <run_name> \
  --num_envs 1 \
  --exportonnx
```

部署侧必须准备：

- 整个 `logdir/params/`
- `logdir/exported/actor.onnx`
- `logdir/exported/policy_normalizer.npz`
- 一个 `motion_dir/`，里面是 retarget 后的 `.npz`

`g1_track.py` 的动作文件读取逻辑要求 `.npz` 至少包含这些 key：

- `joint_names`
- `joint_pos`
- `base_pos_w`
- `base_quat_w`
- `framerate`

### 平地 locomotion / walk policy

```bash
# 训练
python scripts/instinct_rl/train.py --headless --task=Instinct-Locomotion-Flat-G1-v0

# 导出
python scripts/instinct_rl/play.py \
  --task=Instinct-Locomotion-Flat-G1-Play-v0 \
  --load_run <run_name> \
  --num_envs 1 \
  --exportonnx
```

walk policy 本身只需要 `actor.onnx`，并且 normalizer 是可选的；但为了避免遗漏，建议仍然把整个 `logdir` 原样拷过来。

### 视觉 tracking：Perceptive Shadowing / Perceptive HOI

感知 shadowing 的训练配置要求 `MOTION_FOLDER` 指向包含 `metadata.yaml` 的动作目录。部署到本仓库时，机上入口脚本不再读取 `metadata.yaml`，但 **训练导出阶段** 需要它。[^shadowing-readme]

```bash
# 训练
python scripts/instinct_rl/train.py --headless --task=Instinct-Perceptive-Shadowing-G1-v0
python scripts/instinct_rl/train.py --headless --task=Instinct-Perceptive-HOI-Shadowing-G1-v0

# 导出
python source/instinctlab/instinctlab/tasks/shadowing/play.py \
  --task=Instinct-Perceptive-Shadowing-G1-Play-v0 \
  --load_run <run_name> \
  --num_envs 1 \
  --exportonnx

python source/instinctlab/instinctlab/tasks/shadowing/play.py \
  --task=Instinct-Perceptive-HOI-Shadowing-G1-Play-v0 \
  --load_run <run_name> \
  --num_envs 1 \
  --exportonnx
```

部署侧必须准备：

- `logdir/params/env.yaml`
- `logdir/exported/actor.onnx`
- `logdir/exported/0-depth_image.onnx`
- `logdir/exported/policy_normalizer.npz`
- `motion_dir/*.npz`

### Parkour

```bash
# 训练
python scripts/instinct_rl/train.py --headless --task=Instinct-Parkour-Target-Amp-G1-v0

# 导出，并在仿真里验证 ONNX
python source/instinctlab/instinctlab/tasks/parkour/scripts/play.py \
  --task=Instinct-Parkour-Target-Amp-G1-Play-v0 \
  --load_run <run_name> \
  --num_envs 1 \
  --exportonnx \
  --useonnx
```

部署侧必须准备：

- `parkour_logdir/params/env.yaml`
- `parkour_logdir/params/agent.yaml`
- `parkour_logdir/exported/actor.onnx`
- `parkour_logdir/exported/0-depth_encoder.onnx`
- `standdir/params/env.yaml`
- `standdir/params/agent.yaml`
- `standdir/exported/actor.onnx`
- `standdir/exported/0-depth_encoder.onnx`

## 🚀 真机运行方式

### 统一的 pre-flight 检查

每次上机前，先把环境串起来：

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
source /path/to/unitree_ros2_or_vendor_ws/install/setup.bash
source instinct_venv/bin/activate
export PYTHONPATH=/path/to/crc_module_parent:$PYTHONPATH
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

然后至少确认一次：

```bash
ros2 topic list | egrep 'lowstate|lowcmd|wirelesscontroller|secondary_imu'
ros2 topic echo /wirelesscontroller --once
ros2 topic echo /lowstate --once
```

只有这些都通了，才建议进 `dryrun`。

### 非视觉 tracking

```bash
# dryrun
python scripts/g1_track.py \
  --logdir /path/to/shadowing_or_beyondmimic_logdir \
  --motion_dir /path/to/motions

# 真机
python scripts/g1_track.py \
  --logdir /path/to/shadowing_or_beyondmimic_logdir \
  --motion_dir /path/to/motions \
  --nodryrun
```

行为逻辑：

- 节点默认 50 Hz 主循环。
- 启动后先自动进入 `ColdStartAgent`。
- `L1`：冷启动完成后切到 tracking。
- `A`：把参考动作朝向重新对齐到当前机体 heading。
- 动作播完后自动关电机并退出。

### 视觉 tracking

先测相机，再上策略：

```bash
python scripts/rs_cam_test.py
```

```bash
# dryrun
python scripts/g1_perceptive_track.py \
  --logdir /path/to/perceptive_logdir \
  --motion_dir /path/to/motions \
  --walk_logdir /path/to/flat_locomotion_logdir \
  --motion_vis --depth_vis --pointcloud_vis

# 真机
python scripts/g1_perceptive_track.py \
  --logdir /path/to/perceptive_logdir \
  --motion_dir /path/to/motions \
  --walk_logdir /path/to/flat_locomotion_logdir \
  --nodryrun
```

行为逻辑：

- RealSense 默认独立进程、`480x270 @ 60 Hz`。
- 主控制循环默认 50 Hz。
- 没有 `--walk_logdir` 时：冷启动结束后直接切 tracking。
- 有 `--walk_logdir` 时：`L1` 可以先切到 walk，再由方向键切具体 tracking 动作。
- `A`：重新对齐参考动作 heading。
- `L1`：tracking / walk 间切换。

如果你启用了 `--walk_logdir`，当前代码里方向键会硬编码加载下面这些动作文件名，因此 `motion_dir` 里必须真的有这些文件：

- `diveroll4-ziwen-0-retargeted.npz`
- `kneelClimbStep1-x-0.1-ziwen-retargeted.npz`
- `rollVault11-ziwen-retargeted.npz`
- `jumpsit2-ziwen-retargeted.npz`
- `superheroLanding-retargeted.npz`

### Parkour

```bash
# dryrun
python scripts/g1_parkour.py \
  --standdir /path/to/stand_logdir \
  --logdir /path/to/parkour_logdir \
  --depth_vis --pointcloud_vis

# 真机
python scripts/g1_parkour.py \
  --standdir /path/to/stand_logdir \
  --logdir /path/to/parkour_logdir \
  --nodryrun
```

行为逻辑：

- `ColdStartAgent` 完成后，`R1` 进入 stand。
- 在 stand 模式下，`L1` 切到 parkour。
- 在 parkour 模式下，`R1` 切回 stand。
- 线速度 / 角速度来自手柄摇杆，死区和速度范围可以用 `--lin_vel_deadband`、`--lin_vel_range`、`--ang_vel_deadband`、`--ang_vel_range` 调整。

## 🧪 安全与调试建议

这部分主要来自本仓库当前代码行为，而不是理想化流程。

- 默认 `dryrun=True`，此时不会向真实 `/lowcmd` 发命令，而是发布到带随机后缀的 dryrun topic。
- 节点会一直等到 `lowstate` 和 `wirelesscontroller` 都收到了，才开始主循环。
- `R2` 或 `L2` 被按下时，代码会立即 `_turn_off_motors()` 并退出。
- `send_action()` 会先做 NaN 检查，再按 torque limit 反推 joint target clipping。
- `low_state_callback()` 会做 joint position protection，超范围时直接关电机退出。
- 开始真机控制前，先完整跑一遍 dryrun，再加 `--nodryrun`。
- 感知和 parkour 调试优先开 `--depth_vis` / `--pointcloud_vis`；动作跟踪调试优先开 `--motion_vis`。
- 需要 attach 调试器时，三个主脚本都支持 `--debug`，监听 `0.0.0.0:6789`。

## ⚠️ 当前代码里的已知部署坑

- `README` 旧版本对 OpenCV 安装描述不准确；真实行为以 `setup.py` 为准：`pip install -e .` 不带 OpenCV，`pip install -e .[all]` 才带。
- `ParkourStandAgent` 实际也会加载 `0-depth_encoder.onnx`，不是只加载 `actor.onnx`。
- `g1_perceptive_track.py` 的 walk-to-tracking 切换依赖硬编码动作文件名，不是目录里任意 `.npz` 都能被按键触发。
- `g1_track.py` 与 `g1_perceptive_track.py` 读取的是本地 `.npz` motion 文件，而不是 InstinctLab 里的 `metadata.yaml`；但感知 task 在训练时仍然要靠 `metadata.yaml` 配地形。
- 如果你计划使用 `instinct_onboard/agents/shadowing_agent.py` 这条高级路径，还需要额外准备 `exported/0-motion_ref.onnx`、`exported/forward_kinematics.onnx`，并 build `motion_target_msgs`。

## 📚 参考资料

[^instinctlab]: InstinctLab 仓库主页：<https://github.com/project-instinct/InstinctLab>
[^trainpy]: InstinctLab 训练入口：<https://github.com/project-instinct/InstinctLab/blob/main/scripts/instinct_rl/train.py>
[^playpy]: InstinctLab 通用播放 / 导出入口：<https://github.com/project-instinct/InstinctLab/blob/main/scripts/instinct_rl/play.py>
[^shadowing-readme]: InstinctLab shadowing task README：<https://github.com/project-instinct/InstinctLab/blob/main/source/instinctlab/instinctlab/tasks/shadowing/README.md>
[^parkour-readme]: InstinctLab parkour task README：<https://github.com/project-instinct/InstinctLab/blob/main/source/instinctlab/instinctlab/tasks/parkour/README.md>
[^wholebody-task]: WholeBody Shadowing G1 task 注册：<https://github.com/project-instinct/InstinctLab/blob/main/source/instinctlab/instinctlab/tasks/shadowing/whole_body/config/g1/__init__.py>
[^beyond-task]: BeyondMimic G1 task 注册：<https://github.com/project-instinct/InstinctLab/blob/main/source/instinctlab/instinctlab/tasks/shadowing/beyondmimic/config/g1/__init__.py>
[^locomotion-task]: Flat Locomotion G1 task 注册：<https://github.com/project-instinct/InstinctLab/blob/main/source/instinctlab/instinctlab/tasks/locomotion/config/g1/__init__.py>
[^perceptive-task]: Perceptive Shadowing G1 task 注册：<https://github.com/project-instinct/InstinctLab/blob/main/source/instinctlab/instinctlab/tasks/shadowing/perceptive/config/g1/__init__.py>
[^perceptive-hoi-task]: Perceptive HOI Shadowing G1 task 注册：<https://github.com/project-instinct/InstinctLab/blob/main/source/instinctlab/instinctlab/tasks/shadowing/perceptive_hoi/config/g1/__init__.py>
[^parkour-task]: Parkour G1 task 注册：<https://github.com/project-instinct/InstinctLab/blob/main/source/instinctlab/instinctlab/tasks/parkour/config/g1/__init__.py>
[^unitree_ros2]: Unitree ROS 2 官方仓库与网络 / CycloneDDS 配置说明：<https://github.com/unitreerobotics/unitree_ros2>
[^sdk2py]: Unitree SDK2 Python 官方仓库：<https://github.com/unitreerobotics/unitree_sdk2_python>
[^ros-humble]: ROS 2 Humble Ubuntu 安装文档：<https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html>
[^realsense]: Intel RealSense Linux 安装文档：<https://docs.ros.org/en/humble/p/librealsense2/doc/distribution_linux.html>
[^g1crc]: `g1_crc` 仓库：<https://github.com/ZiwenZhuang/g1_crc>
