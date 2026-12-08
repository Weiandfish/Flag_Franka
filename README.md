# Franka Studio

Franka Studio 让 Mac 或 Linux 上位机通过 SSH 控制 Franka Research 3（FR3）。Mac 提供三维控制台，Linux 推理机可以直接调用同一个 Python SDK。策略环境只需 Python 和 OpenSSH，实时控制、libfranka 和机器人专用网口都在 NUC 上。

## 给接手项目的 AI

先确定请求涉及哪个运行环境，再从对应入口阅读。下文命令默认在标明的机器、仓库根目录运行。示例中的 `franka-nuc` 是操作者配置的 SSH 别名。

| 任务 | 从哪里读 | 如何验收 |
|---|---|---|
| 在 Mac 查看模型或修改界面 | [启动脚本](打开Franka控制台.command)、[SwiftUI 布局](panel/Studio.swift) | 离线打开控制台，运行下文的视图测试 |
| 修改末端拖动或坐标计算 | [鼠标事件与拖动平面](panel/Viewport.swift) → [手势、授权与脉冲](panel/Panel.swift) → [目标跟随与松手停止](panel/franka_panel.py)；[运动学](panel/Kinematics.swift)负责模型预览 | 先验证 XY、XZ、YZ 拖动，再用 NUC 模拟器测试转向、松手和输入中断 |
| 在 4090 或 Mac 上接策略 | [Python SDK](franka_remote.py) 中的 `Franka` 类，以及下文的动作约定 | 用 `live=False` 核对动作方向、反馈变化和最终停止状态 |
| 编译 NUC 程序或排查控制故障 | [CMake 配置](CMakeLists.txt)、[NUC 会话与轨迹](nuc/session.cpp) 中的 `session`、`checked_goal` 和 `run_stream` | 在 NUC 构建并运行 `sim state`，再从上位机测试 SSH 会话 |

首次连接、现场验收和错误排查见[使用教程](使用教程.md)。需要给另一个 AI 分派具体任务时，可直接复制[操作提示词](操作提示词.md)中的对应段落。

## 运行模式与命令

| 目的 | 在哪里运行 | 命令 | 成功时看到什么 |
|---|---|---|---|
| 离线查看 FR3 | Mac，macOS 14+、Xcode Command Line Tools、Python 3.8+ | `./打开Franka控制台.command` | 控制台显示七轴模型，可旋转、缩放和预览末端 |
| 检查 NUC 程序 | NUC 本地 | `~/.local/bin/franka-remote sim state` | JSON 中 `simulated: true`、`status: "observation"` |
| 验证上位机的关节或位姿通道 | 已配置 SSH 的 Mac / Linux | `python3 franka_remote.py franka-nuc simulate-joint` 或 `python3 franka_remote.py franka-nuc simulate-pose` | 两条命令都应以 `simulated: true`、`status: "stopped"` 结束 |
| 读取一次真机状态 | 已配置 SSH 的 Mac / Linux，NUC 可访问控制柜 | `python3 franka_remote.py franka-nuc state` | `simulated: false`，以及实际关节角、末端位姿、接触和故障标志 |

**模拟在 NUC 上运行**，每个新会话从固定初始状态开始。它能验证通信、目标处理和停止流程；动力学、夹具和场地障碍物需要另外验证。真机状态读取也会申请会话锁，已有控制程序运行时，从它的 `observe()` 获取反馈。

## 首次配置

1. **NUC 软件。** 使用与控制柜固件匹配的 libfranka。本项目使用过 libfranka 0.21.3、Ruckig 0.15.3，构建还需 Eigen3、CMake 3.16+ 和 C++17 编译器。真机运动要求 PREEMPT_RT 和实时调度权限。NUC 经专用网口访问控制柜，当前目标地址由 `nuc/session.cpp` 的 `robot_ip` 指定，默认值为 `172.16.0.2`。
2. **编译并安装。** 在 NUC 的仓库根目录执行以下命令。依赖装在自定义目录时，配置阶段可传 `-DCMAKE_PREFIX_PATH`。

   ```sh
   cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$HOME/.local"
   cmake --build build -j2 && cmake --install build
   ~/.local/bin/franka-remote sim state
   ```

3. **上位机 SSH。** 在 NUC 本地运行 `ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub` 核对指纹，经可信渠道把这份公钥复制到上位机。在上位机仓库运行 `tools/pin-host-key.sh /path/to/ssh_host_ed25519_key.pub`，再用自己的 SSH 别名或 `user@host` 登录 NUC。`nuc_known_hosts` 和本机默认地址文件 `.franka-host` 已由 Git 忽略。

## Python 策略接口

上位机保持一条 SSH 会话，以 10–30 Hz 发送策略目标。NUC 接收目标，使用 Ruckig 生成轨迹，并通过 libfranka 执行。每个会话固定一种动作空间。

| SDK 调用 | 会话模式 | 输入约定 |
|---|---|---|
| `send_joints(q)` | `joint` | J1–J7 七个绝对关节角，单位 rad |
| `send_pose(pose)` | `pose` | 基座系绝对末端位姿 `[x, y, z, qx, qy, qz, qw]`，位置用 m，旋转用单位四元数，标量在最后 |
| `send_pose_delta(translation, rotvec)` | `pose` | 相对最新观测的增量，基座系平移用 m，三维旋转向量用 rad |

以下示例让模拟末端沿基座 X 轴移动 1 mm。目标从起点计算一次，每轮用最新观测检查到达误差。接入实际策略时，先完成模型预热。

```python
import time
from math import dist
from franka_remote import Franka

with Franka("franka-nuc", mode="pose", live=False) as arm:
    assert arm.state["simulated"]
    goal = arm.state["pose"].copy()
    goal[0] += 0.001
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        obs = arm.observe()
        if dist(obs["pose"][:3], goal[:3]) < 0.0002:
            break
        arm.send_pose(goal, observation=obs)
        time.sleep(0.05)
    final = arm.stop()
    print(final["status"], "目标误差 (mm)", 1000 * dist(final["pose"][:3], goal[:3]))
```

- `q`、`dq`、`pose` 分别是关节角（rad）、关节速度（rad/s）和基座系末端位姿。返回的 `mode` 是机器人状态（如 `idle`）；创建会话时的 `mode="pose"` 或 `"joint"` 选择动作空间。
- `observation=obs` 将动作绑定到最新观测。新的应答会替换旧令牌。NUC 检查 300 ms 有效期，单独调用 `observe()` 不会给运行中的运动续期。超时后基于新会话重新观测和计算。
- `status="streaming"` 表示指令已受理。判断是否移动要比较后续反馈，判断是否到达要比较反馈位姿与目标位姿。
- NUC 在 `checked_goal` 内校验每轴关节工作范围、相对当前反馈的目标距离和相对会话起点的位姿范围。Mac 面板另外限制鼠标拖动的速度与行程。

## Mac 三维控制

![Franka Studio 三维控制台](docs/studio.png)

在「末端」模式选 XY、XZ 或 YZ 平面。绿色点表示末端，橙色点表示鼠标目标。拖动空白区域旋转视角，滚轮缩放，右上角恢复取景。

- **预览目标。** 拖动绿色点或用 ± 每次微调 1 mm，查看保持起始朝向的逆运动学解。会话就绪、起点一致、逆解收敛且目标在 8 mm 内时，按住「前往目标」执行。较远目标可沿原方向缩短至 5 mm。
- **拖动控制。** 连接后选「拖动控制」，按住绿色点移动，保持按住可转向。模型显示反馈姿态。松手或移出视图会请求减速停止。指令最高 3 mm/s，单次累计指令行程最多 8 mm；继续移动需再次抓住末端。
- **真机操作。** 在 Desk 启用 FCI，确认机器人空闲、无故障、无接触，现场净空且操作者持急停。选「真机」连接，再打开「启用真机运动」。窗口失焦会撤销授权，Escape 或「停止并断开」结束会话。J1–J7 关节点动与 XYZ、Rx/Ry/Rz 末端点动使用对应的控制空间。

裸臂模型来自 Franka Robotics，网格、上游版本和许可证随仓库提供。模型姿态预览不包含现场碰撞检测。[模型来源及转换说明](assets/fr3/SOURCE.md)

## 验证改动

**改视图或运动学**时，在有图形登录会话的 Mac 上执行。测试会加载八个网格，在三个平面各拖动 5 mm，检查位置、姿态误差和离线拖动限制。

```sh
swiftc -parse-as-library -O -D STUDIO_TEST panel/*.swift tests/ViewportCheck.swift -o /tmp/franka-viewport-check
/tmp/franka-viewport-check
```

**改拖动、会话或停止逻辑**时，从已配置 SSH 的上位机运行以下回归。测试固定使用 NUC 软件模拟器，依次检查到达目标、提前松手、中途转向、丢失输入脉冲及单次行程上限。记录测试所在机器、运行模式和最终回报；真机运动需单独做现场验收。

```sh
python3 tests/check_sim_target.py franka-nuc
```

## Contributor

[@Weiandfish](https://github.com/Weiandfish)
