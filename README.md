# Franka Studio

一套面向 Franka Research 3 的桌面控制台。Mac 显示可旋转的七轴模型、实测关节姿态和末端反馈。末端支持拖动预览和按住直接跟随，两种方式都保持起始姿态。Mac 或 Linux 推理机通过 SSH 发目标，NUC 用 libfranka 和 Ruckig 执行实时控制。

![Franka Studio 三维工作台](docs/studio.png)

## 离线打开三维模型

在装有 Xcode Command Line Tools 和 Python 3.8+ 的 Mac（macOS 14+）上克隆仓库，双击 **打开Franka控制台.command**，或在仓库根目录运行：

```sh
./打开Franka控制台.command
```

仓库包含官方 FR3 的八个连杆网格，离线预览无需 ROS、NUC 或网络。绿色光点表示末端。选择 XY、XZ 或 YZ 平面，拖动光点，橙色目标和七轴模型随之更新。拖动空白处旋转视角，滚轮缩放，右上角取景框恢复视角。右栏的 ± 按钮可按基座轴每次微调 1 mm。模型显示裸臂，真实夹具形状和场地障碍物未建模；逆运动学预览仅检查关节限位内的几何解。

## 连接自己的设备

1. 在 NUC 的本地终端用 `ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub` 查看指纹，通过可信渠道把该 **.pub 公钥** 复制到上位机。
2. 在仓库根目录运行 `tools/pin-host-key.sh /path/to/ssh_host_ed25519_key.pub`，核对指纹。主机密钥固定文件 `nuc_known_hosts` 和本机默认地址文件 `.franka-host` 均由 Git 忽略。
3. 填写上位机可达的 NUC SSH 地址，例如在 `~/.ssh/config` 配好 `franka-nuc` 别名，再在控制台输入该别名。用户密码通过 OpenSSH 交互输入。已部署设备可直接使用已有 NUC 程序。
4. 新 NUC 安装与本机控制器固件匹配的 libfranka（本项目使用 0.21.3）、Eigen3、Ruckig（测试版本 0.15.3）、CMake 和 C++17 编译器，启用 PREEMPT_RT 和 realtime 用户权限。机器人直连网口需要能访问控制柜，程序默认使用 `172.16.0.2`（见 `nuc/session.cpp`）。

```sh
# 在 NUC 仓库根目录编译。自定义依赖安装前缀可用 -DCMAKE_PREFIX_PATH 指定。
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$HOME/.local"
cmake --build build -j2 && cmake --install build
~/.local/bin/franka-remote sim state
```

## 从预览到运动

从「读取真机」检查 FCI 状态、七轴关节角和 EE 位姿。演练时选择「模拟」「末端」后连接，拖动端点或用微调按钮设定目标。选「预览目标」时，拖动只更新预览。在连接状态、起点仍一致、逆解收敛且目标距离不超过 8 mm 时，「按住前往目标」可用。它以最高 3 mm/s 逐步发送笛卡尔目标，保持起始姿态，松手即请求减速。超过 8 mm 时，可点「沿原方向缩短预览至 5 mm」保留方向。缩短后仍需按住执行。真机运动开关会在切换到其他窗口时关闭。切换控制空间前先停止并断开。

**直接用鼠标控制**：连接末端模式后，在「末端目标」中选择「拖动控制」，选好 XY、XZ 或 YZ 平面，按住绿色末端光点拖动。模型显示反馈姿态，橙色点表示当前鼠标目标。保持按住时可改变方向，或等待末端靠近目标。松手或移出三维视图会请求减速停止。单次拖动累计指令行程最多 8 mm，最大速度 3 mm/s；继续移动可在就绪后重新抓住末端。真机还需打开「启用真机运动」。窗口失焦会撤销真机授权，停发输入也会触发停止。

现场真机操作须开启 Desk 的 FCI，机械臂空闲且无故障、无接触，现场人员确认净空并持急停。选择「真机」并连接，开启「启用真机运动」。J1–J7、XYZ 和 Rx/Ry/Rz 也可按住点动。Escape 或「停止并断开」会结束会话，窗口失焦会撤销真机授权。NUC 会在指令过期后减速，软件停止无法替代硬件急停。

模拟会话验证目标处理与停止流程，不模拟机械臂动力学。每次新会话从模拟初始状态开始。真机反馈的末端位置用于定位已配置的 EE，裸臂网格跟随实测关节角。视图中的逆解为预览，实际执行由 NUC 使用笛卡尔目标控制。

## Python 与 4090 推理机

```sh
python3 franka_remote.py franka-nuc state
python3 franka_remote.py franka-nuc simulate-joint
python3 franka_remote.py franka-nuc simulate-pose
```

SDK 仅使用 Python 标准库和 OpenSSH。按 10–30 Hz 串行调用 `observe()` 和 `send_joints`、`send_pose` 或 `send_pose_delta`。单个会话固定一种控制空间，300 ms 的目标有效期由 NUC 判断。详见[使用教程](使用教程.md)和[操作提示词](操作提示词.md)。

| 目录或文件 | 内容 |
|---|---|
| `panel/` | macOS 原生界面、SceneKit 视图、预览逆运动学和本地控制进程 |
| `assets/fr3/` | FR3 几何、原始第三方许可证、NOTICE 与来源 |
| `franka_remote.py` | 上位机 SSH 客户端 |
| `nuc/session.cpp`、`CMakeLists.txt` | NUC 实时服务和软件模拟器 |
| `tools/` | 主机公钥配置、官方模型转换 |

[FR3 模型来源及转换说明](assets/fr3/SOURCE.md)。程序的现场验收应区分真实 FCI 读数、模拟动作和实机运动。

## 验证与分享

在 Mac 的图形登录会话中，以下检查会加载仓库中的八个网格，在三个平面分别拖动末端 5 mm，再验证位置和姿态误差。

```sh
swiftc -parse-as-library -O -D STUDIO_TEST panel/*.swift tests/ViewportCheck.swift -o /tmp/franka-viewport-check
/tmp/franka-viewport-check
```

配置好 NUC 主机公钥后，可验证到达目标、中途松手、拖动转向、输入超时和单次行程限制。这个测试固定使用 NUC 的软件模拟器。

```sh
python3 tests/check_sim_target.py franka-nuc
```

上传到 GitHub 时，在 GitHub 上新建空仓库，然后从这个仓库根目录执行下列命令，将占位符换成自己的仓库地址。

```sh
git remote add origin <你的仓库地址>
git push -u origin main
```
