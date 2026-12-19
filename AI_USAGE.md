# RC2027 方向 B · AI 使用记录

**项目**　wangzirui_vision　｜　**工具**　OpenAI ChatGPT / Codex　｜　**整理日期**　2026 年 12 月 19 日

本记录根据 12 月 16–17 日的开发对话、仿真截图、实际代码以及 12 月 19 日的仓库整理过程编写。下文按工作阶段归纳提问和处理结果，未逐字收录全部对话。模型的具体版本未核实。

## 工作分工

- **战队发题包**提供仿真世界、小车底盘、目标生成、ROS 2 接口约定、任务入口模板和 RViz 初始配置。
- **AI** 解释相关原理，提出算法和测试方案，生成了相机配置、视觉感知、定位、停靠控制等主要代码及测试脚本，协助修改启动与构建文件，解读用户提供的日志，整理工程报告和本记录。
- **学生**在 VMware 的 Ubuntu 虚拟机中配置环境，按步骤编辑或复制文件，执行构建与仿真，调整 RViz，核对坐标变换，执行参数对比和异常测试，提供截图和终端数据。核心程序采用了 AI 生成的实现。

## 交互与采用记录

| 时间 | 提问或任务摘要 | AI 提供的帮助 | 实际采用和核对方式 |
|---|---|---|---|
| 12 月 16 日 | Gazebo 窗口迟迟未出现，如何判断启动状态 | 解释服务端、客户端与控制器日志，建议检查进程并尝试软件渲染 | 学生在终端检查进程，随后看到场景。具体图形驱动原因未单独验证。[进程](evidence/processes.webp) · [场景](evidence/gazebo_view.webp) |
| 12 月 16 日 | 相机下倾 15° 时坐标轴如何变化，光学坐标以哪里为原点 | 讲解旋转顺序、光学轴方向和固定关节，生成 RGB-D 相机配置 | 学生挂载相机并检查图像，后续用 TF 核对光学系相对底盘的平移和旋转。[外参](evidence/tf.webp) |
| 12 月 16 日 | RViz 深度窗口全黑，如何判断是否有有效数据 | 提供检查 32FC1 编码和有效深度像素的命令，建议设置固定显示范围 | 实测 58,105 个有效像素。将显示范围设为 0.1–3.5 m 后可见灰度层次。[数值](evidence/depth_stats.webp) · [显示](evidence/depth_after.webp) |
| 12 月 16–17 日 | 如何从颜色和深度恢复红块位置与朝向 | 讲解 BGR、HSV、轮廓、相机内参和深度反投影，生成同步接收、RANSAC 拟合与 SVD 法向细化代码 | 学生检查掩膜和点云，记录 10 秒内 108 组同步数据。[掩膜](evidence/segmentation.webp) · [同步统计](evidence/sync.webp) · [点云](evidence/rviz_cloud.webp) |
| 12 月 17 日 | 如何确定停车点，如何用 atan2 调整车头 | 生成轮速与 IMU 定位、坐标转换和分阶段控制程序。正对停靠时，按半车长 0.305 m、净距 0.20 m 和半块长 0.10 m 计算中心间距 | 学生先预览目标，再启用仿真运动。种子 17 首次到达用时 13.60 s，估算净距 20.49 cm。[预览](evidence/seed17_preview.webp) · [首次到达](evidence/seed17_first_arrived.webp) |
| 12 月 17 日 | 如何记录耗时和比较控制参数 | 提供单变量试验命令。区分持续打印的 elapsed 与首次 ARRIVED 时的 elapsed | 学生固定种子 17，分别调整最大线速度、接近增益、对齐增益、起步转向增益和行驶方向修正增益。综合本轮耗时及误差后保留基线。[对比表及原图见报告第 4.2 节](REPORT.md) |
| 12 月 17 日 | 无目标时是否误报，视觉输出中断后是否锁零 | 生成逐帧统计代码和独立仿真测试脚本，协助解释检测窗口及两种时钟 | 学生实际运行。15 秒收到 181 条视觉状态，误报 0 次。最后一条视觉状态到连续零速度指令的墙钟耗时为 0.622 s，仿真耗时为 0.700 s。[空场](evidence/absent_stats.webp) · [断流](evidence/vision_stop.webp) |
| 12 月 17 日 | Gazebo 卡顿后如何更换场景复测 | 给出进程检查、关闭图形界面和按日志提取首次到达记录的命令 | 学生在种子 43 下运行，首次到达用时 9.00 s，估算净距 20.06 cm，追加修正 0 次。[首次到达](evidence/seed43_first_arrived.webp) |
| 12 月 17、19 日 | 整理提交目录、报告与 GitHub 版本 | 整理上机包，核对发题包差异，编写 README、报告、忽略规则及 AI 使用记录 | GitHub 版沿用已测试上机包的 ROS 2 源码和配置。报告链接指向学生提供的截图。 |

## 代码与文件范围

对照原始发题包 `rc2027_exam_student.zip`，下列路径均相对于 [src/rc2027_exam/](src/rc2027_exam/)。新增 5 个文件，修改 6 个文件。此清单按文件内容比对，不能据此计算个人编写代码的行数占比。

| 变更 | 路径 | AI 参与内容 |
|---|---|---|
| 新增 | [rc2027_exam/cube_check.py](src/rc2027_exam/rc2027_exam/cube_check.py) | 图像同步、颜色分割、反投影、红块表面拟合与调试输出 |
| 新增 | [rc2027_exam/vision_localization.py](src/rc2027_exam/rc2027_exam/vision_localization.py) | 里程计与 IMU 时间匹配、定位、轨迹和 TF |
| 新增 | [rc2027_exam/vision_dock.py](src/rc2027_exam/rc2027_exam/vision_dock.py) | 停靠目标、运动状态、复核和断流保护 |
| 新增 | [config/vision_dock.yaml](src/rc2027_exam/config/vision_dock.yaml) | 控制增益与限速配置 |
| 新增 | [launch/vision_demo.launch.py](src/rc2027_exam/launch/vision_demo.launch.py) | 本地联合启动仿真与任务 |
| 修改 | [urdf/modules/camera_module.urdf.xml](src/rc2027_exam/urdf/modules/camera_module.urdf.xml) | 相机挂载、光学坐标系及传感器插件 |
| 修改 | [config/exam_vision.rviz](src/rc2027_exam/config/exam_vision.rviz) | 地图参考系及深度显示设置 |
| 修改 | [launch/student_vision_task.launch.py](src/rc2027_exam/launch/student_vision_task.launch.py) | 启动感知、定位和控制节点并加载参数 |
| 修改 | [rc2027_exam/student_vision_mission.py](src/rc2027_exam/rc2027_exam/student_vision_mission.py) | 由战队入口调用停靠控制实现 |
| 修改 | [setup.py](src/rc2027_exam/setup.py) | 节点入口和包内资源安装 |
| 修改 | [package.xml](src/rc2027_exam/package.xml) | 声明运行依赖 |

工作空间根目录下的 [demo.sh](demo.sh)、[check_stop.sh](check_stop.sh) 由 AI 生成。[工程报告](REPORT.md) 由 AI 根据实际代码和学生提供的终端及仿真画面整理。AI 还提供了临时检查命令和测试片段，未全部单独保留。

## 结果适用范围

- 学生在虚拟机中运行 ROS 2 和 Gazebo。AI 进行的代码检查及模拟数据测试与这些仿真结果分开记录。这里未声称通过战队正式评测。
- 停靠误差来自学生节点自身估计。种子 17 和 43 的两次运行条件有差异，不能推算整个随机场景分布下的成功率。
- 无目标检测仅覆盖本次采样。断流测试暂停视觉处理节点，原始相机仍在工作。速度指令归零延迟与车体完全静止所需时间是两个不同指标。
