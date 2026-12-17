# 捡球小车能从传统机器人学里借用什么

2026 年 12 月 15 日按实车任务和现有观测接口核对。项目的运动能力差别很大。下列方法按可迁移的部分排列，没有跨机器人统一的最快榜单。链接指向论文、实验和源码。本目录里的 Rust 求解和仿真分析独立编写，没有下载外部权重，也没有移植第三方仓库代码。

## 先看哪里还有时间可省

在上次十球最终复验双方都完成的 102,439 局里，预测版平均 94.653 秒。启动 7.998，行驶 58.937，转向 15.346，静止观察和额外等待合计 2.682，机械臂 9.690。行进中拍照的时间已计入运动。把全部相机帧数乘以帧周期，会高估能省的时间。上一轮 0.1515 秒是十球一整局的差。参见[上一轮结果](../README.md)和[原始配对报告](../results/final-41414/out/paired.json)。

优先比较整条路径长度、左右轮运动、车臂重叠和未完成局。只比较一帧位置误差会漏掉两种代价。转得过少可能要在下一帧停下重找，靠得过近也可能增加抓取后掉头的距离。实车目前有一个球，初赛用单球单桶单独评价。

## 优先读的移动抓放工作

| 工作和可核对的材料 | 做了什么 | 在这台车上怎样用 |
| --- | --- | --- |
| [Burgess-Limerick 等，移动抓放，论文表一和表二](https://arxiv.org/pdf/2212.06991#page=5) · [真机视频仓库](https://github.com/BenBurgessLimerick/ManipulationOnTheMove) | 让底盘朝下一目标移动，机械臂响应相对运动。表一的静止物体实验中，分段反馈基线 18.32 秒，移动方案在 0.4 m/s 下 9.48 秒，均为 10/10。动态物体在同速下为 9/10。 | 视频仓库主要有图像和演示。可借用的是同时安排车和臂的时机。论文中的机械臂有更大的补偿空间。不能把论文的 48% 直接套到 SG2002 上。|
| [REMANI-Planner，ICRA 2024](https://github.com/Robotics-STAR-Lab/REMANI-Planner) · [左右轮速度和加速度检查](https://github.com/Robotics-STAR-Lab/REMANI-Planner/blob/master/remani_planner/traj_opt/src/poly_traj_optimizer.cpp#L350-L380) · [搜索](https://github.com/Robotics-STAR-Lab/REMANI-Planner/blob/master/remani_planner/path_searching/src/kino_astar.cpp) | 先找几何路径，再同时优化空间和时间，检查差速轮和机械臂约束。提供 ROS 示例，GPL-3.0。 | 用外侧轮的路程给转弯计价，比较不同绕行点和入弯角。把完整的离线搜索留在集群，板上只需求解少量候选。 |
| [NUS 可见性规划](https://github.com/AdaCompNUS/Visibility-Awared-Mobile-Grasping) · [选择观察位的实现](https://github.com/AdaCompNUS/Visibility-Awared-Mobile-Grasping/blob/main/grasp_anywhere/stage_planners/move_stage.py#L375-L443) · [实验说明](https://visibility-aware-mobile-grasping.github.io/) | 在物体附近选能看见、能接近、还能操作的位姿，项目公开仿真和实机入口，MIT。 | 固定单目前视相机只能靠车身取景。先预测下一次曝光的视角、轮廓和净空，再选转向余量和取景距离。 |
| [TRON2 网球抓取](https://github.com/limxdynamics/tron2_visual_grasp) · [视觉伺服](https://github.com/limxdynamics/tron2_visual_grasp/blob/main/utils/visual_servo.py#L98-L195) · [整套流程](https://github.com/limxdynamics/tron2_visual_grasp/blob/main/scripts/squat_grasp.py) | 接近时同时调前进速度与偏航速度，临近目标时记住已到达的证据，后续用腕部深度相机定位。 | 借用接近时持续纠偏、短暂丢帧时参考既往证据的思路。本车没有腕部深度相机，抓投仍要新画面和关节反馈。 |
| [Tennis-Bot](https://github.com/LeoWinter15/Tennis-Ball-Autonomous-Retrieval-System) · [Ballbot](https://github.com/atticusrussell/ballbot) | 前者接近中居中、准备夹爪，用测距触发。后者是差速车与机械臂捡球集成项目，作者标明 v2 仍在开发。 | 值得参考状态切换和观测接口。不能把麦克纳姆轮侧移、额外测距或宣传演示当成本车能力。 |

## 深度学习普及之前的实用办法

1. **先解路径，再按执行器能力分配时间。** [Bobrow 等 1985 年论文](https://journals.sagepub.com/doi/10.1177/027836498500400301)解决给定路径下的最小时间问题。[TOPP-RA](https://github.com/hungpham2511/toppra)给出有速度和加速度约束的开源实现。差速车平面运动中，两轮线速度分别为 v ± bω/2，b 为轮距。在两轮限速相同时，单个时刻较大的轮速绝对值为 |v| + b|ω|/2。因此同时转弯和前进仍会占用外轮速度。收益要靠缩短路程、减少反复转向、减少启停，或把动作与等待重叠。[差速车时间最优轨迹研究](https://publications.ri.cmu.edu/time-optimal-trajectories-for-bounded-velocity-differential-drive-robots)是理解运动原语的起点。这里另有惯性、相机延迟和机械臂时间，不能直接把理想结果当作整局下界。
2. **允许路过非操作点。** [LinuxCNC 的精确停与转角过渡](https://linuxcnc.org/docs/stable/html/user/user-concepts.html)把精度要求和保持进给速度放在一起考虑。[Ruckig 示例](https://github.com/pantor/ruckig/blob/main/examples/01_position.cpp#L18-L35)显式带入初末速度和加速度。我们只对没有抓投任务的中间点比较切角、转后等待和下一段航向。冻结接口在过渡点仍然会发停车命令，缩短等待不等于全程不停。
3. **沿途修正。** [Coulter 1992 年纯追踪](https://publications.ri.cmu.edu/implementation-of-the-pure-pursuit-path-tracking-algorithm)和 [Nav2 的实现](https://github.com/ros-navigation/navigation2/blob/main/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp)提供曲率和前视距离的计算依据。我们先按编码器速度推到预计静止位置，再在该位置向目标连线取前视点，按 κ = 2 sin(偏角) / 前视距离分配轮速。保持外轮最高指令，减慢内轮，刹车仍由剩余距离和实测速度决定。
4. **提前判断会停在哪里。** [RoboCup TIGERs Mannheim 的一维轨迹求解](https://github.com/TIGERs-Mannheim/Sumatra/blob/master/modules/common/src/main/java/edu/tigers/sumatra/trajectory/BangBangTrajectory1D.java#L176-L217)先算最大减速后的终点，再选三角或梯形速度曲线。对本车用编码器和标定的衰减时间估计余滑。若局部可转角足够，可省掉单独的小角度原地转动。同步记下臂的反馈时刻，根据实际抬升位置推算伸臂时间。
5. **搜索短时可执行轨迹。** [Fox 等的动态窗口法](https://publications.ri.cmu.edu/the-dynamic-window-approach-to-collision-avoidance)和 [PythonRobotics 示例](https://github.com/AtsushiSakai/PythonRobotics/blob/master/PathPlanning/DynamicWindowApproach/dynamic_window_approach.py)在可达速度里对轨迹评分。[Nav2 Graceful](https://github.com/ros-navigation/navigation2/tree/main/nav2_graceful_controller)也会前推并检查碰撞。这里采样转向余角并用圆弧接直线估计，代价包含轮行程、偏角、画面边缘和离其它球、桶、墙的距离。属于简化的短时预测搜索。最终接触由独立连续扫掠检查给出。
6. **下一次相似动作补偿上次偏差。** [Arimoto 等 1984 年的重复学习思路](https://onlinelibrary.wiley.com/doi/abs/10.1002/rob.4620010203)适合重复操作。本车每次进桶的角度、载荷和摩擦不同，不能逐时间点照搬。实验只在新鲜末端观测与先前目标一致时分别更新抓球和投桶的距离、角度偏差。每次启动都清零，累计项有遗忘。它是端点级的试验，未宣称具备完整轨迹迭代学习的收敛性。
7. **把传送带跟踪的相对运动倒过来。** [ABB 的输送带跟踪资料](https://library.e.abb.com/public/51c0fc4c87a036f6c1257b1300579b96/Data%20sheet%20Conveyor_tracking.pdf)通过编码器跟踪移动工件。车动、球静时也可以预测夹爪闭合时的相对位置。现有夹爪的水平行程和可靠接触范围尚无实车标定，仿真保留刹车后的新画面和抓投证据，不允许靠走完计时器直接计分。

8. **绕过挡路的桶。** [1992 年的切线图](https://journals.sagepub.com/doi/10.1177/027836499201100409)与 [1996 年的 TangentBug](https://csaws.cs.technion.ac.il/~ehudr/publications/pdf/KamonRR96i.pdf#page=1)都利用障碍物边界减少绕路。本项目的试验只处理单个圆桶。把桶按底盘转动半径和余量向外扩展，对左右切线和一至三个转角计入旋转、平移距离。只使用开局公布的桶位或在抓球画面测得的轮廓。单目相机不能提供论文所用的全向测距，检测不到挡路桶时仍可能接触。

9. **沿曲线跟踪目标位姿。** [Park 与 Kuipers，ICRA 2011](https://web.eecs.umich.edu/~kuipers/papers/Park-icra-11.pdf#page=3)把位置误差写成距离、目标姿态相对视线的角度 φ 和当前车头相对视线的角度 δ。[Nav2 的实现](https://github.com/ros-navigation/navigation2/blob/main/nav2_graceful_controller/src/smooth_control_law.cpp#L112-L121)明确区分转向项和反馈项。本次[绕桶控制](selected/core/src/bypass.rs)把视线指向切线路径上前方 22 cm 的位置，按所在路段的切线设定目标朝向。给定曲率 κ 和轮距 b，令外侧轮转速为上限，内外轮速比为 (1−b|κ|/2)/(1+b|κ|/2)。用实测轮速预测刹停位置，每 60 ms 重算一次。离散化、最小轮速和前视点的移动改变了动力学，论文的连续系统收敛结论不直接覆盖这个实现。
10. **分开评估路径平滑度和执行误差。** [Fraichard 与 Scheuer，2004](https://homepages.loria.fr/AScheuer/Old_W3/Articles/Fraichard_Scheuer_IEEETRA_04.pdf#page=3)用直线、圆弧和回旋线构造曲率及其变化都有界的汽车路径。差速底盘能原地转向，本次保留尖角处的可转空间，跟踪时按外轮余量弯过去。没有移植汽车转向几何。

11. **空画面也有信息。** [Shubina 与 Tsotsos 关于移动视觉搜索的论文，式 3 与式 4](https://www.eecs.yorku.ca/research/techreports/2008/CSE-2008-02.pdf#page=5)把下一次观察的收益与时间成本联系起来。一个视锥内没检测到目标，降低该区域的概率，保留漏检的可能。[ETH 的参考实现](https://github.com/ethz-asl/nbvplanner)和 [FKIE 的移动操作机器人项目](https://github.com/fkie/fkie-nbv-planner)展示了怎样选下一个视点。本次的[平面实现](active/core/src/search.rs)给地面每个格子保存同一只红桶可能出现的权重，按实际曝光位姿、俯角、边缘裁切和投影面积更新。候选视点按预计能新看到的权重与转向、行驶、曝光总耗时之比排序。只在需要换位置继续找桶时启用试验。最终定位仍依靠真实观测接口给的轮廓。
12. **用不同的几何证据互相校验。** [RoboCup ER-Force 的技术报告，第 6.2 节](https://ssl.robocup.org/wp-content/uploads/2019/01/2017_ETDP_ER-Force.pdf#page=12)讨论从球的可见面积和相机参数恢复距离。[B-Human 的相机坐标和几何工具](https://docs.b-human.de/master/perception/perception-infrastructure/)说明如何使用相机外参。本车存在俯角和画面截断，直接按框宽倒推球距会放大框的系统偏差。这里另外推导了从上下切线夹角和球心离地高度分别估计宽度比例的办法，和仓库原有四边重投影拟合做对照。见[框宽校准](calibrated/core/src/scale.rs)和[传感器试验](DETECTOR.md)。

13. **从抓取姿态倒推底盘停在哪。** [Seraji 1994 年的基座可达性分析](https://ntrs.nasa.gov/citations/20060042192)先求能触及目标的基座位置。[DLR 的能力图](https://www.csc.kth.se/~dani/RSS/rssAbstract.pdf#page=1)把机械臂工作空间中能用的位姿集合用于规划。这里没有全臂逆运动学数据，采用[平面近似](staging/core/src/pickup.rs)。给定夹爪方向，先从球心退回 21 cm 求轮轴终点，再检查车体与工具的扫过范围。把抓完到桶口的转弯和路程一起计价。这样即使球在扩大后的桶圆内，仍可能从外部够到它。角度、半径和工具余量是模拟参数，需用实车各关节姿态校核。

## Hugging Face 上实际能读到的实现

- [交互 MPC，固定版本 app.py](https://huggingface.co/spaces/misarb/mpc-interactive-demo/blob/ea20983928c5c1566e1adb46bfe6c83f537316f3/app.py)用 CVXPY 对状态误差、控制量和终端误差计价，执行第一步后重新求解。
- [乒乓平台的单轴 MPC，固定版本源码](https://huggingface.co/spaces/cetiennec/asimov-pingpong-mpc/blob/1c34b6a0c9fa32efc4c7f74b0f70531ed05a9197/app/embeds-src/_mpc1d.js)把若干步合并为控制块，再解带上下界的二次规划。适合研究如何减少板端求解量。
- [SO101 抓球数据](https://huggingface.co/datasets/Project-IRA/TPSoSe2026_Dataset_Fetch_Ball_LeRobot_SO101)可查看机械臂执行数据。缺少本车的双轮计数、同步曝光和入桶时间，不能直接给底盘做标定。

[终端控制器](core/src/terminal.rs)实现两段角速度的线性化预测。把当前角速度的自然衰减、两段命令的响应和刹车余滑积分到末端横向误差，再加入指令幅值和切换代价。先求无约束解，超界就检查矩形的四条边，每次只执行第一段的首个采样周期。比较时保持同一底盘、速度上限、地图和独立裁判。

## 实验怎样推翻或支持这些思路

- [41422](results/41422/slurm.log) 中每个处理各 24,576 局。维持相同的转向和取景策略，纯追踪前视 180 ms 完成 20,141 局，接触 500 局。两段预测控制正则时间 10 ms 完成 20,034 局，接触 639 局。固定前视太长同样会变坏。这里的证据只针对所实现的近似模型和参数。
- [41427](results/41427/slurm.log) 中每个处理各 32,768 局。取消预开爪平均慢 2.4006 秒，等完全抬升或张开平均慢 3.6385 秒，同时关闭两项平均慢 6.0539 秒。相反，继续提前预开爪与保持原时序的整局差不到 1 ms。预开和车臂重叠的主要收益在上一个版本已经实现。
- 同批把过渡点挪向两端连线的 50%，一起缩短过渡等待，较上轮预测版快 1.3097 秒，接触 589 局。完全拉直快 1.3513 秒，接触却有 1,277 局。二者的共同完成子集不同。过渡点的作用在于留出净空，全部跳过并不合算。
- 机械臂位置反馈从每 40 ms 一次改到每 10 ms 一次，模拟器允许此项单独做敏感性试验。[10 ms](results/41427/out/poll10-arc1200-view100-pp180.json) 这组总时间差为 −2.3322 秒，[40 ms](results/41427/out/arc1200-view100-pp180.json) 为 −1.1633 秒。此处同时影响读取时刻和连续两次确认的耗时。硬件总线、采样新鲜度与并发开销仍待量测，两数之差不能直接承诺给实车。
- [41770](results/41770/slurm.log) 和 [41796](results/41796/slurm.log) 至 [41800](results/41800/slurm.log) 集中看有遮挡的接近段。固定 29.5 cm 就转向绕行，在这批 19,200 局中有 70 局接触。改窄到 26.5 cm 或用横向不确定度的 1.4 倍做预算，仍有 67 局接触。把转向改为沿切线连续跟踪后，[41804](results/41804/slurm.log) 的固定组 4 次接触全消失，但 [41803](results/41803/slurm.log) 的全圆组仍有 12 次。较大的 [41814](results/41814/out/revision.json) 与 [41817](results/41817/out/revision.json) 保留了两种结果。纯追踪和位姿反馈收益取决于场景。
- [41801](results/41801/slurm.log) 把单侧桶边纳入抓后搜索。只按单边估方向会过冲。两次曝光各给一条切线，利用相机位姿把它们变换到同一坐标系后再交会，14,080 局完成 13,996 局，抓后固定步进预测版为 13,964 局。接近段能否提前拿到桶边，仍由后端提供的观测决定。
- [41802 的延迟试验](results/41802/slurm.log) 和 [41805 的完整矩阵](results/41805/out/timing.json) 显示，图像年龄跨过阈值会从快速确认转入多帧等待。改用预测误差后可恢复较多快局，部分触碰出现在本来会提前放弃的局。也有原来已成功却新增接触的局，两类必须分别统计。
- [观察半径试验](results/41827/slurm.log) 中，红桶未知的 18,432 局把观察半径从 29 cm 加到 38 cm 后多完成 383 局，接触均为 212 局。增至 67 cm 仅多完成 113 局，接触升到 454 局。[视点重排](results/41833/slurm.log) 的 38 cm、收益除以用时版本完成 16,488 局，与按顺序观察的 16,483 局接近。42 cm 时重排反而少完成 64 局。先固定小半径，找不到再走更远，在[二次扫描](results/41837/slurm.log)中有明显收益，换场后仍有额外接触。搜索花费要和碰撞风险同时考察。
- [开局边走边拍](results/41831/slurm.log) 的同一组 18,432 局里，第一帧就出发，接触从 212 局增至 258 局。先拿一帧，未发现红色迹象时再让第二帧与起步重叠，接触 213 局。后续[正前方复验](results/41848/out/v2pair.json)把这项和近景拍摄时机、第二圈观察合并，平均又快 0.100 秒，少完成 104 局。不能把合并差值全部归因于某一项改动。
- [基座位置的独立验证](evaluation/geometry-summary.json)中，换成能让夹爪够到球的停车位，393,216 局净多完成 11,841 局，双方都完成的局反而平均慢 0.92 ms。主要价值在于把原本没有球心切线的情况转成可执行的抓取。若只对原有成功局优化时间，就会错过这部分。
- [外圈补拍](evaluation/chord-tests.csv)把看向新的观察点、遇到裁切边再确认，以及在行进中途停车看一次分组比较。专项压力组 177,408 局中，快起步加近桶选角有 25 局接触，再利用桶边、途中观察后降至 3 局，配对省时由 0.110 变为 0.107 秒。但全场一米试验的 98,304 局里，同一改动的接触从 500 增至 507 局，不能只选专项压力组展示。
- [取最快的延迟细测](evaluation/LATENCY.md)说明，用额外信息节约对准时间时，还要扣除取景本身的代价。正前方附近 16 次取最快的模拟中，红桶识别多用 5 ms 时平均快 50.03 ms，多用 60 ms 时慢 4.97 ms。这个取舍取决于桶位、目标和成像时延。
