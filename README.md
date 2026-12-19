# RC2027 方向 B · 深度视觉工作空间

本项目在 ROS 2 Humble 与 Gazebo Classic 中使用 RGB-D 相机识别红色立方体，融合轮速里程计与 IMU 估计车体位姿，并控制小车正对方块停车。目标是让车头前缘与方块正面保持 20 cm 净距。

[工程报告与试验对比](REPORT.md) · [AI 使用记录与文件清单](AI_USAGE.md) · [现场截图](evidence/)

相机配置、感知、定位、控制等主要实现采用 AI 生成的代码。学生在虚拟机中完成部署、调试与仿真验证。下表为控制器自身估计结果。

| 场景种子 | 首次到达耗时（仿真） | 估算净距 | 朝向误差 | 追加修正 |
|---|---:|---:|---:|---:|
| 17 | 13.60 s | 20.49 cm | 0.57° | 1 |
| 43 | 9.00 s | 20.06 cm | 0.65° | 0 |

## 上机时从 GitHub 获取工程

仓库为私有，使用已有仓库读取权限的账号。在考核机上，先进入战队指定的 `rc2027_exam/` 目录。确认该目录下还没有同名文件夹，执行下面的命令。命令会在当前目录下创建独立工作空间。

```bash
git clone https://github.com/wangcharlie1211-dotcom/wangzirui_vision.git wangzirui_vision
cd wangzirui_vision
ls src/rc2027_exam/package.xml REPORT.md AI_USAGE.md
```

如果考核机没有 GitHub 登录环境，可以提前在个人电脑上登录 GitHub，用 **Code → Download ZIP** 下载并解压，将包含 `src/` 和 `REPORT.md` 的目录改名为 `wangzirui_vision`，再放入考核机的 `rc2027_exam/` 下。避免多嵌套一层目录，保留考核机原有的 src、scripts 和 docs。不要把个人访问令牌写入命令或仓库。

### 考核机已启动仿真平台

在新终端进入上述 `wangzirui_vision/`，只构建并启动学生任务。以下命令会允许仿真小车运动。若仅检查识别与定位，在最后一行末尾加 `drive:=false`。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select rc2027_exam
source install/local_setup.bash
ros2 launch rc2027_exam student_vision_task.launch.py
```

### 需要自行启动仿真平台

确认没有旧的 Gazebo、视觉、定位或控制进程，且未启用手动遥控。在工作空间根目录执行下面的命令，自动构建、启动随机场景和 RViz 并进行停靠。需要分两个终端启动时，参照 [工程报告第 1 节](REPORT.md)。

```bash
bash demo.sh drive
```

运行中观察调试图、深度图、点云、估计方块和轨迹。首次出现 `ARRIVED` 后记录复核结果，按 Ctrl+C 结束。若出现 `STOP`，先查明状态原因再重新运行。

## 在个人虚拟机中第一次启动

在装好 Humble 的 Ubuntu 22.04 新终端运行。下面的命令假定压缩包已复制到共享目录。解压选项 -n 会保留同名文件，若已有同名工程，请换一个空目录解压。

```bash
unzip -n /mnt/hgfs/UbuntuShare/wangzirui_vision_github.zip -d "$HOME"
cd ~/wangzirui_vision
bash demo.sh preview
```

脚本检查依赖、编译、加载工作空间并启动仿真。默认沿用这台 VMware 上验证过的软件渲染。要在其他机器使用默认图形驱动，可改用 REPORT.md 中的分终端启动命令。系统依赖见包内 package.xml，另需 gazebo、colcon、ros-humble-gazebo-ros-pkgs、ros-humble-gazebo-ros2-control、ros-humble-diff-drive-controller、ros-humble-joint-state-broadcaster。相机使用 python3-opencv、ros-humble-cv-bridge 和 NumPy。

看见 PREVIEW 且目标箭头合理后，先 Ctrl+C 退出预览，等待各进程关闭。重新运行默认会生成新的随机场景。需要同一场景时，预览和运动两次都传入同一个种子。

| 目的 | 在工作空间根目录执行 | 期望 |
|---|---|---|
| 只预览 | `bash demo.sh preview 17` | 出现 PREVIEW，无速度发布器 |
| 允许仿真运动 | `bash demo.sh drive 17` | 到达后停稳，输出 ARRIVED 和复核结果 |
| 变换场景 | `bash demo.sh drive 43` | 记录实际结果和是否重试 |
| 无红块 | `bash demo.sh absent` | WAIT，检测为 false，速度为零，不上报到达 |

种子只传给出题包的仿真器，控制器不接收种子。停止每一轮后再开下一轮。日志存放在 runs/。脚本不会自动终止其他程序。到达后显示的 elapsed 继续增长，比较耗时时取第一条 ARRIVED 的 elapsed。

## RViz 留存

把 Fixed Frame 设为 map，在 Displays 勾选 Exam robot、Robot Trajectory、Estimated Red Cube、Second Target Pose、RGB-D 3D Cloud 和 Robot Localization Pose。缩放到起点、完整轨迹和方块都可见。截图应能辨认左侧 RGB、深度及调试图，另存终端中的首条 ARRIVED。前次调试的原图和报告已放在 evidence/ 及 REPORT.md。

## 单独验证视觉断流

先退出已有仿真。在已运行过 demo.sh 的工作空间根目录执行 `bash check_stop.sh`。脚本只启动本机独立 ROS 域中的 Gazebo 仿真和学生节点，不打开 GUI。它在前进阶段暂停自己启动的 cube_check 进程，观察速度指令和里程计，再恢复视觉并检查 STOP 锁定。测试结束后自动退出。摘要、原始观测和节点输出保存在 runs/stop_* 文件中。遇到 CHECK 或超时，先检查对应的 .log，不把本次结果记为通过。

## 验证与提交前检查

在新终端执行 `source /opt/ros/humble/setup.bash` 后，可逐项查看。

```bash
ros2 topic info /exam/drive_controller/cmd_vel_unstamped
ros2 topic hz /exam/localization/pose
ros2 topic echo /exam/perception/status --once
ros2 topic echo /exam/vision/arrived --once --qos-durability transient_local
```

预览时速度发布者应为 0，运动模式应为 1。无目标时持续抽查 status 和速度，记录观察时长及误报次数。断流试验仅在独立的 Gazebo 仿真中做，可采用报告中的双终端方式，传感器与定位由任务入口启动时会一起退出，不能据此单独验证某一路断流。需要单独停止视觉时，可改用下列分开运行方式。

保持仿真启动，在三个加载了本工作空间的独立终端分别运行 `ros2 run rc2027_exam vision_localization`、`ros2 run rc2027_exam cube_check` 和 `ros2 run rc2027_exam student_vision_mission --drive`，不同时运行任务 launch。提前用另一终端记录 `ros2 bag record /clock /exam/perception/status /exam/drive_controller/cmd_vel_unstamped /exam/mission/status`。在 MOVE 阶段 Ctrl+C 单独退出 cube_check，检查控制器是否进入 STOP，核验从最后感知消息到持续锁零是否在 2.2 s 内。停止后整轮重新启动。没有实际测量前不要填写通过。

本地验证记录见 REPORT.md，包括五项单参数对比、两项排错、无目标采样和视觉输出中断测试。全部截图保存在 evidence/。测试结果只覆盖报告内描述的条件。

上机前核实报告中的工作分工与 AI 辅助说明。保留 evidence/ 内的全部图片和复现脚本。换路径后从源码重新构建。不要把本地 build/、install/、log/、runs/ 或缓存加入提交物。不要改动考核机已有的 src/、scripts/、docs/。
