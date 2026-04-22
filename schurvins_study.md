# SchurVINS

代码与论文解读

## 代码框架
### 一、前端
- 视觉前端与基础里程计 (Front-end)这是系统“看”世界的部分，主要继承和改进自 SVO 2.0。
- svo/：核心中枢。包含了视觉前端的调度逻辑（Frame Handler），负责决定什么时候提取特征、什么时候初始化、调用重投影匹配（Reprojector）以及管理局部地图（Map）。
- svo_tracker/：特征跟踪模块。负责基于光流（Optical Flow）或 KLT 进行 2D 特征点的高速跨帧跟踪。
- svo_direct/：直接法与深度滤波。SVO 的看家本领，包含了基于图像块（Patch）的直接法特征对齐（Feature Alignment），以及用于深度估计的深度滤波器（Depth Filter）。
- svo_img_align/：图像对齐加速。包含了稀疏图像对齐的实现，并且里面有 .cu 文件，说明它支持 CUDA (GPU) 加速计算。

### 二、SchurVINS 核心后端 (Back-end) 
- svo_ceres_backend/：滑动窗口与状态估计器。虽然名字里带 ceres，但这里面包含了 SchurVINS 论文中最核心的数学推导代码。你在里面能找到 imu_error.cpp（IMU 预积分与状态转移矩阵 $\Phi$ 的推导）、marginalization_error.cpp（边缘化与 Schur 补的核心逻辑）、以及 estimator.cpp（整体 EKF/优化的状态机）。这是你后续研究论文公式对应代码的主战场。
### 三、回环检测与全局建图 (Mapping & Loop Closure)
消除累积漂移，让系统具备“大局观”。
- svo_online_loopclosing/：在线回环检测。基于词袋模型（BoW, 极大概率是 DBoW2/3）对历史关键帧进行特征检索，并执行几何验证（Geometric Verification）。
- svo_global_map/：全局地图管理。维护所有关键帧和 3D 路标点，底层可能会调用 GTSAM 进行图优化构建。
- svo_pgo/：位姿图优化 (Pose Graph Optimization)。利用 Ceres 求解器对回环检测提供的约束进行全局位姿图优化，修正历史轨迹。
### 四、ROS接口与交互(ROS Interface)
让算法能够在 ROS 系统中跑起来，与真实传感器或 Bag 包交互。
- svo_ros/：ROS 节点与启动入口。包含了订阅图像/IMU 话题的 Node 和 Nodelet 接口、参数读取逻辑，以及所有的 .launch 启动文件（比如 euroc_vio_stereo.launch）和 .yaml 配置文件。
- svo_msgs/：自定义 ROS 消息。定义了系统内部通信的专有数据结构。
- rqt_svo/：可视化调试插件。一个用 Python 写的 rqt 插件，可以在 ROS 的可视化界面中实时查看 SVO 的跟踪状态和特征点质量。
### 五、底层工具箱与评估测试 (Utils & Foundation)
为整个大厦提供砖块和测试平台
- vikit/ (Vision Toolkit)：视觉数学基础库。这是一个非常独立且经典的库，里面包含了各种相机模型（针孔、鱼眼、全向畸变）、李代数旋转（Rotation）、以及最基础的迷你非线性求解器。
- svo_common/ & svo_vio_common/ & rpg_common/：通用数据结构。定义了系统通用的类型（Type），如 Frame（帧）、Point（3D点）、Camera（相机），以及时间戳、多线程、矩阵操作等底层 C++ 工具。
- svo_benchmarking/：基准测试脚本。极其丰富的 Python 脚本库，用于处理 EuRoC 这种标准数据集、自动评估轨迹精度（如 ATE/RPE），以及生成各种对比图表。
- svo_test_utils/：单元测试工具。包含 IMU 仿真器（IMU Simulation）、点云生成器等，用于在没有真实数据时通过纯数学造假数据来验证后端的正确性。
- doc/：文档和校准指南。