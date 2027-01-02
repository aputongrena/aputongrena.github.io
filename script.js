/* ==========================================================================
   aputongrena // Robotics 交互脚本
   功能：
   1. 中英文 100% 完整双语切换（含持久化与 HTML lang/title 同步）
   2. Dark / Light 主题切换（含持久化）
   3. 移动端导航抽屉
   4. Isaac-Sweeper 演示动图 tab 切换
   5. 轻量无障碍 Lightbox 图片放大弹窗
   6. Hero 原生 Canvas 2D 占据栅格 + 激光雷达扫描扇区 + A* 动态路径演示
      （低功耗：支持离屏暂停、页面隐藏暂停、鼠标交互重规划、prefers-reduced-motion）
   ========================================================================== */

(function () {
  'use strict';

  /* ------------------------------------------------------------------------
     1. 完整中英双语字典（保持 zh / en 键集合 100% 一致）
     ------------------------------------------------------------------------ */
  var I18N = {
    zh: {
      'meta.title': 'Ruiqi Li (@aputongrena) — 机器人工程作品集',
      'skip.content': '跳转到正文',
      'nav.projects': '项目',
      'nav.research': '研究',
      'nav.notes': '复盘',
      'nav.stack': '技术栈',
      'nav.github': 'GitHub 主页',
      'aria.langToggle': '切换为英文',
      'aria.themeToggle': '切换暗色或亮色主题',
      'aria.menuToggle': '展开导航菜单',
      'aria.demoTabs': 'Isaac-Sweeper-ROS2 演示切换',
      'aria.zoomIsaac': '放大预览 Isaac-Sweeper-ROS2 演示动图',
      'aria.zoomRos2ws': '放大预览 ROS2-WS Nav2 导航图',
      'aria.zoomHomelite': '放大预览 HomeLite-YOLO 感知渲染动图',
      'aria.ciBadge': 'GitHub Actions CI 状态',
      'aria.closeLightbox': '关闭预览',

      'common.zoom': '点击放大',
      'common.viewRepo': '查看仓库',
      'common.openSource': '查看源仓库',

      'hero.eyebrow': 'PORTFOLIO // 机器人工程实践',
      'hero.tagline': '自主移动机器人导航 · ROS 2 · Isaac Sim · 边缘视觉感知',
      'hero.desc': '聚焦于高可靠移动机器人全栈工程：从 PhysX 物理仿真与跨进程 DDS 通信，到 Slam Toolbox / Nav2 自主导航、轻量化实时检测部署与实机调试闭环。',
      'hero.badge1': 'Isaac Sim 6.2 · PhysX 差速闭环',
      'hero.badge2': 'ROS 2 Jazzy / Humble · Nav2',
      'hero.badge3': '316.7 FPS TensorRT FP16 端到端',
      'hero.badge4': '1,023+ 公开测试（534/332/100/57 + CUDA 12）',
      'hero.ctaProjects': '查看精选项目',
      'hero.ctaGithub': 'GitHub 主页',
      'hero.hudGrid': '栅格 0.05m',
      'hero.hudLidar': '激光雷达 270°',
      'hero.hudHint': '点击背景空闲栅格可重规划 A* 路径',
      'hero.hudReplan': '已重规划 A* → ({x}, {y})',

      'projects.title': '精选项目',
      'projects.subtitle': '所有仿真指标、文档链接与演示动图均来自真实仓库记录，点击预览图可放大查看细节。',

      'isaac.badge': '开源旗舰 · main',
      'isaac.tabV3': 'v3.2 建图 + A*',
      'isaac.tabV2': 'v2 反应式避障',
      'isaac.capV3': 'v3.2 自主建图与手写 8 邻域 A* + Pure Pursuit 导航（30.00 s 实走 13.92 m，73.1% 覆盖，4/4 目标到达）。',
      'isaac.capV2': 'v2 跨进程 ROS 2 反应式闭环避障（20.00 s 实走 8.44 m，3 次近距绕障脱困）。',
      'isaac.title': 'Isaac-Sweeper-ROS2',
      'isaac.summary': '在 NVIDIA Isaac Sim 6.2 内以纯 USD 代码搭建 PhysX 差速轮扫地机，通过独立外部 ROS 2 Humble 进程经真实 FastDDS 闭环驱动：涵盖反应式避障（v2）、零真值在线建图与 A*（v3.2）、v3 GPU 批量 MPPI（碰撞 75%→25%、CUDA Graph 675.3M/s）、v4–v5 CAPS-PPO 与 2D CBF/TTC 护盾（平滑度 1.144→0.326 rad/s²、干净介入 2.17%、1,000 局扰动碰撞 22%→13%），以及 v6 32×32 CNN+激光多模态（186.5 KB、BF16 省显存 35.6%、90° 盲区 80.67% vs 75.00%）。',
      'isaac.mTime': '平滑度 rad/s² (v6)',
      'isaac.mDist': '实走里程',
      'isaac.mMap': '遮挡千局 (v6+护盾)',
      'isaac.mGoals': '目标到达',
      'isaac.mTests': '离线单测',
      'isaac.linkDemo': 'DWA 在线演示',
      'isaac.linkDwaGuide': 'DWA 指南',
      'isaac.linkReport': '验收报告',
      'isaac.linkReview': '审查报告',

      'ros2ws.badge': '开源工程 · master',
      'ros2ws.title': 'ROS2-WS (Jazzy + Nav2)',
      'ros2ws.summary': '基于 Ubuntu 24.04 WSL2、ROS 2 Jazzy 与 Gazebo Harmonic 的移动机器人 C++17 工作区（完成 Day 23–40 全栈，配 534 项真库与 ASan/UBSan 单测）：覆盖 Lifecycle/Action/BT 恢复、零堆分配 MPPI（P99 157–202 μs）、Hybrid A* 曲率约束、2D 位姿图回环优化（Cholesky LLᵀ）、shared_mutex 热更新插件工厂及 CycloneDDS 1400B 分片根治。',
      'ros2ws.cap': 'Day 20 Gazebo Harmonic + Nav2 自主路径规划、代价地图与激光点云联调实拍。',
      'ros2ws.stat1': 'A*+RPP P99 0.42–0.60 μs',
      'ros2ws.stat2': 'Hybrid+MPPI P99 157–202 μs',
      'ros2ws.stat3': 'Day 23–40 · 534 项真库/ASan 单测',
      'ros2ws.linkDemo': '规划实验室在线演示',
      'ros2ws.linkDoc': 'CycloneDDS 排障复盘',

      'homelite.badge': 'Research · 论文投稿中',
      'homelite.title': 'HomeLite-YOLO（边缘视觉感知）',
      'homelite.summary': '面向室内扫地机器人的轻量化实时障碍物检测与零推理开销知识蒸馏研究（v8 干净 nc=5 基准实测）：较 YOLOv8n 参数量降 14.55%、GFLOPs 降 11.01%、TensorRT FP16 引擎缩小 36.8%，端到端吞吐 316.7 FPS（P90 3.171 ms），mAP@0.5 提升 +2.87 pt（p=0.0012）。当前展示为独立感知渲染预览，暂不公开源码与权重。',
      'homelite.cap': '独立视觉感知渲染预览（HomeLite-YOLO 模型权重与训练代码不包含在公开仓库中）。',
      'homelite.mParams': '参数量 (-14.55%)',
      'homelite.mFlops': 'GFLOPs (-11.01%)',
      'homelite.mEngine': 'TRT 引擎 (-36.8%)',
      'homelite.mFps': 'FPS 端到端 (TRT)',
      'homelite.mMap': 'mAP@0.5 (p=0.0012)',
      'homelite.note': '论文投稿中 · 暂不提供公开代码链接',

      'lander.badge': '开源实机 · Jetson Nano',
      'lander.title': 'Hiwonder ROSLander（实机落地）',
      'lander.summary': '完成从仿真走向物理实车的部署链路：搭建静态以太网直连与自定义隔离 ROS 工作空间，集成 IMU 航向闭环、±π 激光雷达 Fail-Safe 急停、纯只读一键硬件自检与 FPV 2.1 赛博驾驶舱（含远程 AI 控制、5Hz 深度热力图、92/65 画质切换与白名单 eco/perf 电源切换），附 57 条离线单测 & CI。',
      'lander.stat1': 'eco(5W) / perf(10W) 切换',
      'lander.stat2': '57 条离线单测 · CI',
      'lander.stat3': 'FPV 2.1 驾驶舱 (:8889)',
      'lander.linkAudit': '安全审计',

      'slamlab.badge': '交互仿真实验室 · 零外链',
      'slamlab.title': '2D 激光 SLAM 定位与建图实验室',
      'slamlab.summary': '纯 Python（NumPy）+ 零外链中英双语 Canvas 交互实验室，覆盖室内定位与建图全链路：AMCL 粒子滤波（似然场 + 低方差重采样 + 一键绑架重定位恢复）、EKF 多传感器融合（实时 95% 置信椭圆）、2D Point-to-Point ICP 扫描配准（鲁棒核 + 闭式 SVD + 实时收敛曲线）以及 Log-Odds 在线占据栅格建图。三地图基准中 ICP-Map 达 1.0–1.7 cm、AMCL 达 1.6–2.8 cm 精度，配 100 条边界 pytest 单测。',
      'slamlab.stat1': 'ICP-Map 1.0–1.7 cm RMSE',
      'slamlab.stat2': '建图准确率 95.0–97.8%',
      'slamlab.stat3': '100 条 pytest 单测',
      'slamlab.linkDemo': '打开 SLAM 在线实验室',
      'slamlab.linkRepo': '源码',
      'slamlab.linkTry': '体验 ICP 迭代配准',

      'cudak.badge': '原生 CUDA C++ · sm_120',
      'cudak.title': 'cuda-nav-kernels（RTX 5090 原生算子）',
      'cudak.summary': '手写原生 CUDA C++（sm_120）核心导航算子与严格 C++17（-Werror）参考实现：Flash-MPPI 以 warp 并行与 Split-K 自复位归并实现 1.71 ms / 19.68B traj-steps/s（6,394× NumPy、41.9× Eager、0.00 MiB 额外显存、0 B 栈帧溢出）；精确 2D EDT+Nav2 膨胀 1024² 仅 434.2 μs（78.2× CPU、100% 位级一致）；PPO MLP TensorRT 11.5 FP16+Graph B=1 5.9 μs / B=256 13.5 μs（18.98M inf/s）。',
      'cudak.stat1': 'Flash-MPPI 19.68B steps/s',
      'cudak.stat2': 'EDT 1024² 434.2 μs (78.2×)',
      'cudak.stat3': '12 组测试 · CI 全绿',
      'cudak.linkBench': 'RTX 5090 实测 JSON',

      'notes.title': '工程技术复盘',
      'notes.subtitle': '从真实踩坑、定位根因到可回归验证的 3 个代表性系统排障与架构案例。',

      'note1.title': '根治 WSL2 回环 >1472B UDP 分片静默丢包',
      'note1.body': '<strong>现象：</strong><code>/clock</code>、<code>/tf</code>、<code>/odom</code>、<code>/cmd_vel</code> 全部正常，唯独 <code>BEST_EFFORT</code> 的 <code>/scan</code> 断流，导致 AMCL 与代价地图失效。<br><strong>根因：</strong>181 采样点激光帧序列化后约 1512B，超过 WSL2 <code>mirrored</code> 模式 <code>127.0.0.1</code> 的 1472B 单包阈值，而 CycloneDDS 默认 <code>MaxMessageSize=14720B</code> 不触发分片。<br><strong>修复：</strong>禁用组播改走回环单播，并显式注入 <code>MaxMessageSize=1400B</code> 与 <code>FragmentSize=1344B</code> 强制 RTPS 分片，全链路恢复稳定。',
      'note1.link': '阅读完整排障文档 →',

      'note2.title': '0.1× 离屏渲染下的仿真时钟同步纪律',
      'note2.body': '<strong>现象：</strong>早期版本（v1）机器人在开阔走廊里频繁“假卡死”倒车，20 s 仅走出 1.69 m。<br><strong>根因：</strong>Isaac Sim 光追离屏渲染约 0.1× 实时速率，墙钟超时在物理机器人几乎未移动时就提前触发。<br><strong>修复：</strong>所有 <code>/scan</code>、<code>/odom</code>、<code>/tf</code> 统一写入仿真时间戳（<code>frame / fps</code>），控制器超时与卡死历史队列（<code>deque(maxlen=256)</code>）全面切换至仿真时间基准，v3.2 稳定实走 13.92 m 并 4/4 打卡。',
      'note2.link': '查看实测验收报告 →',

      'note3.title': 'spin_once 回调饥饿与 332 条离线单测',
      'note3.body': '<strong>现象：</strong>v2（1 个订阅）收到 50.0% 的 <code>/cmd_vel</code>（300/600），v3 扩到 5 个订阅后骤降至 18.8%（169/900）。<br><strong>根因：</strong>每帧仅调用一次 <code>rclpy.spin_once(..., timeout_sec=0.0)</code>，高频 <code>/map</code> 与 <code>/nav_status</code> 抢占了控制回调。<br><strong>修复：</strong>落地有界排空 <code>drain_callbacks</code>（上限 64）与 <code>sanitize_cmd_vel</code> 限幅防 NaN/Inf；同时用 AST 加载器剥离重依赖并覆盖 DWA、膨胀层、平滑器、动态行人、MPPI、CAPS-PPO v4–v6（32×32 CNN+激光）与 2D CBF/TTC 安全护盾，332 条 <code>pytest</code> 用例无需 GPU / Isaac / ROS 2 即可秒级回归。',
      'note3.linkReview': 'CODE_REVIEW.md →',
      'note3.linkLoader': 'tests/_loader.py →',

      'stack.title': '技术栈矩阵',
      'stack.subtitle': '围绕移动机器人“感知 — 定位建图 — 规划控制 — 仿真与端侧落地”构建的工程能力结构。',
      'stack.g1': '导航与建图（Navigation & SLAM）',
      'stack.g2': '仿真与虚实迁移（Simulation & Sim2Real）',
      'stack.g3': 'ROS 2 与系统工程（ROS 2 & Systems）',
      'stack.g4': '边缘视觉与部署（Edge AI & Deployment）',

      'footer.note': '欢迎通过 GitHub Issues / Discussions 交流移动机器人导航、ROS 2 仿真与边缘部署实践。',
      'footer.top': '返回顶部 ↑',
      'footer.copy': '© 2026 Ruiqi Li (@aputongrena) · 纯静态零依赖构建 · GitHub Pages'
    },

    en: {
      'meta.title': 'Ruiqi Li (@aputongrena) — Robotics Engineering Portfolio',
      'skip.content': 'Skip to content',
      'nav.projects': 'Projects',
      'nav.research': 'Research',
      'nav.notes': 'Tech Notes',
      'nav.stack': 'Stack',
      'nav.github': 'GitHub',
      'aria.langToggle': 'Switch language to Chinese',
      'aria.themeToggle': 'Toggle dark or light theme',
      'aria.menuToggle': 'Toggle navigation menu',
      'aria.demoTabs': 'Isaac-Sweeper-ROS2 demo switcher',
      'aria.zoomIsaac': 'Zoom Isaac-Sweeper-ROS2 demo GIF',
      'aria.zoomRos2ws': 'Zoom ROS2-WS Nav2 screenshot',
      'aria.zoomHomelite': 'Zoom HomeLite-YOLO perception render GIF',
      'aria.ciBadge': 'GitHub Actions CI status',
      'aria.closeLightbox': 'Close preview',

      'common.zoom': 'Click to zoom',
      'common.viewRepo': 'View Repo',
      'common.openSource': 'Open Repository',

      'hero.eyebrow': 'PORTFOLIO // ROBOTICS ENGINEERING',
      'hero.tagline': 'Autonomous Mobile Robot Navigation · ROS 2 · Isaac Sim · Edge Vision',
      'hero.desc': 'Building reliable mobile-robot stacks end-to-end: from PhysX simulation and cross-process DDS transport to Slam Toolbox / Nav2 navigation, lightweight edge perception, and real-robot deployment.',
      'hero.badge1': 'Isaac Sim 6.2 · PhysX Diff-Drive',
      'hero.badge2': 'ROS 2 Jazzy / Humble · Nav2',
      'hero.badge3': '316.7 FPS TensorRT FP16 E2E',
      'hero.badge4': '1,023+ Public Tests (534/332/100/57 + CUDA 12)',
      'hero.ctaProjects': 'View Projects',
      'hero.ctaGithub': 'GitHub Profile',
      'hero.hudGrid': 'GRID 0.05m',
      'hero.hudLidar': 'LIDAR 270°',
      'hero.hudHint': 'Click any free grid cell to replan A*',
      'hero.hudReplan': 'A* Replanned → ({x}, {y})',

      'projects.title': 'Featured Projects',
      'projects.subtitle': 'Every metric, link, and demo GIF comes strictly from verified repository logs. Click any preview to inspect in full size.',

      'isaac.badge': 'Open Source · main',
      'isaac.tabV3': 'v3.2 Map + A*',
      'isaac.tabV2': 'v2 Avoidance',
      'isaac.capV3': 'v3.2 online occupancy mapping with hand-written 8-neighbour A* and Pure Pursuit tracking (30.00 s, 13.92 m, 73.1% mapped, 4/4 goals).',
      'isaac.capV2': 'v2 cross-process ROS 2 reactive obstacle avoidance (20.00 s, 8.44 m travel, 3 close-range avoidances).',
      'isaac.title': 'Isaac-Sweeper-ROS2',
      'isaac.summary': 'A differential-drive sweeper built procedurally in USD inside NVIDIA Isaac Sim 6.2 and driven over FastDDS: spans reactive avoidance (v2), online mapping with A* (v3.2), v3 GPU-batched MPPI (collisions 75%→25%, 675.3M/s CUDA Graph), v4–v5 CAPS-PPO + 2D CBF/TTC Shield (smoothness 1.144→0.326 rad/s², 2.17% clean intv, 1,000-ep hits 22%→13%), and v6 32×32 CNN+LiDAR multimodal (186.5 KB, BF16 −35.6% VRAM, 90° blind 80.67% vs 75.00%).',
      'isaac.mTime': 'Smooth rad/s² (v6)',
      'isaac.mDist': 'Travelled',
      'isaac.mMap': '1k Occluded (v6+Sh)',
      'isaac.mGoals': 'Goals Hit',
      'isaac.mTests': 'Offline Tests',
      'isaac.linkDemo': 'DWA Live Demo',
      'isaac.linkDwaGuide': 'DWA Guide',
      'isaac.linkReport': 'Nav Report',
      'isaac.linkReview': 'Code Review',

      'ros2ws.badge': 'Open Source · master',
      'ros2ws.title': 'ROS2-WS (Jazzy + Nav2)',
      'ros2ws.summary': 'C++17 mobile-robot workspace on Ubuntu 24.04 WSL2, ROS 2 Jazzy, and Gazebo Harmonic (Day 23–40 full stack with 534 real-lib & ASan/UBSan tests): covers Lifecycle/Action/BT recovery, zero-alloc MPPI (P99 157–202 μs), Hybrid A* curvature bounds, 2D pose graph (Cholesky LLᵀ), shared_mutex hot-reload plugin factory, and CycloneDDS 1400B fix.',
      'ros2ws.cap': 'Day 20 Gazebo Harmonic + Nav2 path planning, costmaps, and live LaserScan verification.',
      'ros2ws.stat1': 'A*+RPP P99 0.42–0.60 μs',
      'ros2ws.stat2': 'Hybrid+MPPI P99 157–202 μs',
      'ros2ws.stat3': 'Day 23–40 · 534 Real-Lib/ASan Tests',
      'ros2ws.linkDemo': 'Nav Lab Live Demo',
      'ros2ws.linkDoc': 'CycloneDDS Deep-Dive',

      'homelite.badge': 'Research · Under Submission',
      'homelite.title': 'HomeLite-YOLO (Edge Visual Perception)',
      'homelite.summary': 'Lightweight real-time obstacle detection and zero-inference-overhead knowledge distillation for indoor cleaning robots (v8 clean nc=5 benchmark): vs. YOLOv8n, -14.55% params, -11.01% GFLOPs, -36.8% TensorRT FP16 engine size, 316.7 FPS E2E (P90 3.171 ms), and +2.87 pt mAP@0.5 (p=0.0012). Preview GIF shown for reference; code and weights remain private.',
      'homelite.cap': 'Separate perception render preview (HomeLite-YOLO weights and training code are intentionally excluded from public repos).',
      'homelite.mParams': 'Params (-14.55%)',
      'homelite.mFlops': 'GFLOPs (-11.01%)',
      'homelite.mEngine': 'TRT Engine (-36.8%)',
      'homelite.mFps': 'FPS E2E (TRT)',
      'homelite.mMap': 'mAP@0.5 (p=0.0012)',
      'homelite.note': 'Under submission · No public code link yet',

      'lander.badge': 'Open Source · Jetson Nano',
      'lander.title': 'Hiwonder ROSLander (Real Robot)',
      'lander.summary': 'End-to-end upgrade suite on physical hardware: static Ethernet direct link and isolated ROS workspace featuring IMU heading hold, ±π LiDAR fail-safe stop, read-only self-check, and FPV 2.1 Cyber Cockpit (remote AI control, 5 Hz depth colormap, 92/65 quality, whitelisted eco/perf power toggle) + 57 offline unit tests & CI.',
      'lander.stat1': 'eco(5W) / perf(10W) Toggle',
      'lander.stat2': '57 Offline Tests · CI',
      'lander.stat3': 'FPV 2.1 Cockpit (:8889)',
      'lander.linkAudit': 'Safety Audit',

      'slamlab.badge': 'Interactive Lab · Zero-CDN',
      'slamlab.title': '2D LiDAR SLAM Localization & Mapping Lab',
      'slamlab.summary': 'Pure Python (NumPy) + bilingual zero-external-link Canvas simulator covering core indoor SLAM: AMCL particle filter (likelihood field, low-variance resampling, kidnapped-robot recovery), EKF sensor fusion (live 95% confidence ellipse), 2D Point-to-Point ICP scan matching (robust kernels, closed-form SVD, live convergence curve), and Log-Odds online occupancy mapping. On 3 benchmark maps ICP-Map achieves 1.0–1.7 cm and AMCL 1.6–2.8 cm RMSE, backed by 100 boundary pytest tests.',
      'slamlab.stat1': 'ICP-Map 1.0–1.7 cm RMSE',
      'slamlab.stat2': 'Map Acc 95.0–97.8%',
      'slamlab.stat3': '100 pytest Tests',
      'slamlab.linkDemo': 'Open SLAM Live Lab',
      'slamlab.linkRepo': 'GitHub Repo',
      'slamlab.linkTry': 'Try ICP Registration',

      'cudak.badge': 'Native CUDA C++ · sm_120',
      'cudak.title': 'cuda-nav-kernels (RTX 5090 Native Ops)',
      'cudak.summary': 'Hand-written native CUDA C++ (sm_120) navigation kernels & strict C++17 (-Werror) references: Flash-MPPI uses warp-parallel scans & Split-K self-resetting merges for 1.71 ms / 19.68B traj-steps/s (6,394× NumPy, 41.9× Eager, 0.00 MiB extra VRAM, 0 B spill); exact 2D EDT + Nav2 inflation runs 1024² in 434.2 μs (78.2× CPU, 100% bit-exact); TRT 11.5 FP16 + CUDA Graph PPO MLP hits 5.9 μs (B=1) / 13.5 μs (B=256, 18.98M inf/s).',
      'cudak.stat1': 'Flash-MPPI 19.68B steps/s',
      'cudak.stat2': 'EDT 1024² 434.2 μs (78.2×)',
      'cudak.stat3': '12 Test Suites · CI Green',
      'cudak.linkBench': 'RTX 5090 JSON',

      'notes.title': 'Engineering Deep-Dives',
      'notes.subtitle': 'Three high-signal debugging and architecture cases traced from symptom to verified regression fix.',

      'note1.title': 'Fixing Silent >1472B UDP Drops in WSL2 Loopback',
      'note1.body': '<strong>Symptom:</strong> <code>/clock</code>, <code>/tf</code>, <code>/odom</code>, and <code>/cmd_vel</code> flowed fine while <code>BEST_EFFORT</code> <code>/scan</code> dropped silently, starving AMCL and costmaps.<br><strong>Root Cause:</strong> A 181-beam LaserScan serializes to ~1512B, exceeding WSL2 <code>mirrored</code> loopback’s 1472B single-UDP limit while CycloneDDS defaults to <code>MaxMessageSize=14720B</code>.<br><strong>Fix:</strong> Disabled multicast in favor of unicast loopback and enforced <code>MaxMessageSize=1400B</code> with <code>FragmentSize=1344B</code> so RTPS fragments every scan cleanly.',
      'note1.link': 'Read Troubleshooting Doc →',

      'note2.title': 'Simulation-Clock Sync Under 0.1× Offscreen Rendering',
      'note2.body': '<strong>Symptom:</strong> Early v1 runs triggered phantom stuck reversals in open corridors, moving only 1.69 m in 20 s.<br><strong>Root Cause:</strong> Ray-traced offscreen rendering runs at ~0.1× real time, so wall-clock timeouts fired before the chassis barely moved.<br><strong>Fix:</strong> Stamped all <code>/scan</code>, <code>/odom</code>, and <code>/tf</code> headers with simulation time (<code>frame / fps</code>) and moved controller timeouts plus <code>deque(maxlen=256)</code> history onto sim-time, reaching 13.92 m and 4/4 goals.',
      'note2.link': 'Read Measured Report →',

      'note3.title': 'spin_once Starvation & 332 Offline Tests',
      'note3.body': '<strong>Symptom:</strong> <code>/cmd_vel</code> reception fell from 50.0% in v2 (1 sub, 300/600) to 18.8% in v3 (5 subs, 169/900).<br><strong>Root Cause:</strong> A single <code>rclpy.spin_once(..., timeout_sec=0.0)</code> per frame let high-rate <code>/map</code> and <code>/nav_status</code> starve control callbacks.<br><strong>Fix:</strong> Added bounded <code>drain_callbacks</code> (cap 64) and <code>sanitize_cmd_vel</code> clamping against NaN/Inf, plus an AST loader covering DWA, inflation, smoother, dynamic pedestrians, MPPI, CAPS-PPO v4–v6 (32×32 CNN+LiDAR), and 2D CBF/TTC Shield — 332 <code>pytest</code> checks in CI without GPU or ROS 2.',
      'note3.linkReview': 'CODE_REVIEW.md →',
      'note3.linkLoader': 'tests/_loader.py →',

      'stack.title': 'Tech Stack Matrix',
      'stack.subtitle': 'Organized across perception, SLAM, planning & control, simulation, and real-world deployment.',
      'stack.g1': 'Navigation & SLAM',
      'stack.g2': 'Simulation & Sim2Real',
      'stack.g3': 'ROS 2 & Systems',
      'stack.g4': 'Edge AI & Deployment',

      'footer.note': 'Open to technical discussions on mobile-robot navigation, ROS 2 simulation, and edge deployment via GitHub Issues / Discussions.',
      'footer.top': 'Back to top ↑',
      'footer.copy': '© 2026 Ruiqi Li (@aputongrena) · Zero-dependency static build · GitHub Pages'
    }
  };

  /* ------------------------------------------------------------------------
     2. 工具函数：安全读取/写入 localStorage
     ------------------------------------------------------------------------ */
  function readStorage(key, fallback) {
    try {
      var val = window.localStorage.getItem(key);
      return val !== null ? val : fallback;
    } catch (e) {
      return fallback;
    }
  }

  function writeStorage(key, val) {
    try {
      window.localStorage.setItem(key, val);
    } catch (e) {}
  }

  /* ------------------------------------------------------------------------
     3. 双语切换引擎
     ------------------------------------------------------------------------ */
  var currentLang = readStorage('apg_lang', 'zh');
  if (currentLang !== 'zh' && currentLang !== 'en') currentLang = 'zh';

  function t(key) {
    var dict = I18N[currentLang] || I18N.zh;
    return Object.prototype.hasOwnProperty.call(dict, key) ? dict[key] : key;
  }

  function applyLanguage(lang) {
    currentLang = lang === 'en' ? 'en' : 'zh';
    writeStorage('apg_lang', currentLang);
    document.documentElement.lang = currentLang === 'zh' ? 'zh-CN' : 'en';
    document.title = t('meta.title');

    // 普通文本与含简单内联标签的复盘文案
    var nodes = document.querySelectorAll('[data-i18n]');
    for (var i = 0; i < nodes.length; i++) {
      var el = nodes[i];
      var key = el.getAttribute('data-i18n');
      var text = t(key);
      if (text.indexOf('<') !== -1) {
        el.innerHTML = text;
      } else {
        el.textContent = text;
      }
    }

    // aria-label 国际化
    var ariaNodes = document.querySelectorAll('[data-i18n-aria]');
    for (var j = 0; j < ariaNodes.length; j++) {
      var aEl = ariaNodes[j];
      aEl.setAttribute('aria-label', t(aEl.getAttribute('data-i18n-aria')));
    }

    // 同步当前激活的 Isaac 动图说明文字
    var isaacImg = document.getElementById('isaac-preview');
    var isaacCap = document.getElementById('isaac-caption');
    if (isaacImg && isaacCap) {
      var capKey = isaacImg.getAttribute('data-caption-key');
      if (capKey) isaacCap.textContent = t(capKey);
    }

    // 更新切换按钮上显示的目标语言标识
    var langLabel = document.getElementById('lang-label');
    if (langLabel) {
      langLabel.textContent = currentLang === 'zh' ? 'EN' : '中文';
    }

    // 若 Lightbox 已打开，同步刷新标题与说明
    if (lightbox && !lightbox.hidden && activeLightboxMeta) {
      if (activeLightboxMeta.titleKey) {
        lightboxTitle.textContent = t(activeLightboxMeta.titleKey);
      }
      if (activeLightboxMeta.capKey) {
        lightboxCaption.textContent = t(activeLightboxMeta.capKey);
      }
    }
  }

  /* ------------------------------------------------------------------------
     4. Dark / Light 主题切换
     ------------------------------------------------------------------------ */
  var themeToggle = document.getElementById('theme-toggle');
  var metaTheme = document.querySelector('meta[name="theme-color"]');

  function applyTheme(theme) {
    var next = theme === 'light' ? 'light' : 'dark';
    document.documentElement.setAttribute('data-theme', next);
    writeStorage('apg_theme', next);
    if (metaTheme) {
      metaTheme.setAttribute('content', next === 'light' ? '#f3f6fa' : '#080d14');
    }
    if (typeof window.__redrawLidar === 'function') {
      window.__redrawLidar();
    }
  }

  if (themeToggle) {
    themeToggle.addEventListener('click', function () {
      var cur = document.documentElement.getAttribute('data-theme') === 'light' ? 'light' : 'dark';
      applyTheme(cur === 'dark' ? 'light' : 'dark');
    });
  }

  var langToggle = document.getElementById('lang-toggle');
  if (langToggle) {
    langToggle.addEventListener('click', function () {
      applyLanguage(currentLang === 'zh' ? 'en' : 'zh');
    });
  }

  /* ------------------------------------------------------------------------
     5. 移动端导航抽屉
     ------------------------------------------------------------------------ */
  var menuToggle = document.getElementById('menu-toggle');
  var mobileMenu = document.getElementById('mobile-menu');
  if (menuToggle && mobileMenu) {
    menuToggle.addEventListener('click', function () {
      var expanded = menuToggle.getAttribute('aria-expanded') === 'true';
      menuToggle.setAttribute('aria-expanded', String(!expanded));
      mobileMenu.hidden = expanded;
    });

    var mLinks = mobileMenu.querySelectorAll('a');
    for (var m = 0; m < mLinks.length; m++) {
      mLinks[m].addEventListener('click', function () {
        menuToggle.setAttribute('aria-expanded', 'false');
        mobileMenu.hidden = true;
      });
    }
  }

  /* ------------------------------------------------------------------------
     6. Isaac-Sweeper 演示动图 tab 切换 & 断图优雅占位
     ------------------------------------------------------------------------ */
  var demoTabs = document.querySelectorAll('[data-demo-target]');
  for (var d = 0; d < demoTabs.length; d++) {
    demoTabs[d].addEventListener('click', function () {
      var targetId = this.getAttribute('data-demo-target');
      var src = this.getAttribute('data-src');
      var capKey = this.getAttribute('data-caption-key');
      var img = document.getElementById(targetId);
      if (!img || !src) return;

      var siblings = this.parentElement.querySelectorAll('.tab-btn');
      for (var s = 0; s < siblings.length; s++) {
        siblings[s].classList.remove('is-active');
        siblings[s].setAttribute('aria-selected', 'false');
      }
      this.classList.add('is-active');
      this.setAttribute('aria-selected', 'true');

      if (img.parentElement) img.parentElement.classList.remove('is-broken');
      img.setAttribute('src', src);
      img.setAttribute('data-caption-key', capKey);

      var capEl = document.getElementById('isaac-caption');
      if (capEl && capKey) {
        capEl.textContent = t(capKey);
      }
    });
  }

  var allImgs = document.querySelectorAll('.media-frame img');
  for (var im = 0; im < allImgs.length; im++) {
    allImgs[im].addEventListener('error', function () {
      if (this.parentElement) this.parentElement.classList.add('is-broken');
    });
    allImgs[im].addEventListener('load', function () {
      if (this.parentElement) this.parentElement.classList.remove('is-broken');
    });
  }

  /* ------------------------------------------------------------------------
     7. 轻量 Lightbox 弹窗
     ------------------------------------------------------------------------ */
  var lightbox = document.getElementById('lightbox');
  var lightboxImg = document.getElementById('lightbox-img');
  var lightboxTitle = document.getElementById('lightbox-title');
  var lightboxCaption = document.getElementById('lightbox-caption');
  var lightboxLink = document.getElementById('lightbox-link');
  var lightboxClose = document.getElementById('lightbox-close');
  var lastFocused = null;
  var activeLightboxMeta = null;

  function openLightbox(trigger) {
    var img = trigger.querySelector('img');
    if (!img || !lightbox) return;

    var titleKey = trigger.getAttribute('data-lightbox-title-key') || '';
    var capKey = img.getAttribute('data-caption-key') || '';
    var linkUrl = trigger.getAttribute('data-lightbox-link') || '';

    activeLightboxMeta = { titleKey: titleKey, capKey: capKey };
    lastFocused = document.activeElement;

    lightboxImg.src = img.getAttribute('src') || '';
    lightboxImg.alt = img.getAttribute('alt') || '';
    lightboxTitle.textContent = titleKey ? t(titleKey) : '';
    lightboxCaption.textContent = capKey ? t(capKey) : '';

    if (linkUrl) {
      lightboxLink.href = linkUrl;
      lightboxLink.hidden = false;
    } else {
      lightboxLink.hidden = true;
    }

    lightbox.hidden = false;
    document.body.style.overflow = 'hidden';
    if (lightboxClose) lightboxClose.focus();
  }

  function closeLightbox() {
    if (!lightbox || lightbox.hidden) return;
    lightbox.hidden = true;
    document.body.style.overflow = '';
    lightboxImg.src = '';
    activeLightboxMeta = null;
    if (lastFocused && typeof lastFocused.focus === 'function') {
      lastFocused.focus();
    }
  }

  var triggers = document.querySelectorAll('.lightbox-trigger');
  for (var tr = 0; tr < triggers.length; tr++) {
    triggers[tr].addEventListener('click', function () {
      openLightbox(this);
    });
  }

  var closeEls = document.querySelectorAll('[data-close-lightbox]');
  for (var c = 0; c < closeEls.length; c++) {
    closeEls[c].addEventListener('click', closeLightbox);
  }
  if (lightboxClose) lightboxClose.addEventListener('click', closeLightbox);

  document.addEventListener('keydown', function (e) {
    if (e.key === 'Escape' && lightbox && !lightbox.hidden) {
      closeLightbox();
    }
  });

  // 应用初始主题与语言
  applyTheme(document.documentElement.getAttribute('data-theme') || 'dark');
  applyLanguage(currentLang);

  /* ------------------------------------------------------------------------
     8. Hero 原生 Canvas：极简 2D 占据栅格 + 激光雷达扫描 + A* 路径动态演示
     ------------------------------------------------------------------------ */
  var canvas = document.getElementById('lidar-canvas');
  var heroSection = document.querySelector('.hero');
  if (!canvas || !heroSection || !canvas.getContext) return;

  var ctx = canvas.getContext('2d');
  var reducedMotion = window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches;

  // 逻辑地图参数（32 × 18 室内房间栅格，适配宽屏背景）
  var COLS = 32;
  var ROWS = 18;
  var grid = new Uint8Array(COLS * ROWS);

  function idx(gx, gy) {
    return gy * COLS + gx;
  }

  function setWallRect(x0, y0, x1, y1) {
    for (var y = y0; y <= y1; y++) {
      for (var x = x0; x <= x1; x++) {
        if (x >= 0 && x < COLS && y >= 0 && y < ROWS) {
          grid[idx(x, y)] = 1;
        }
      }
    }
  }

  // 构建四面外墙与若干典型室内障碍物（偏右侧分布，避开左侧文字核心区）
  setWallRect(0, 0, COLS - 1, 0);
  setWallRect(0, ROWS - 1, COLS - 1, ROWS - 1);
  setWallRect(0, 0, 0, ROWS - 1);
  setWallRect(COLS - 1, 0, COLS - 1, ROWS - 1);
  // 室内家具障碍块
  setWallRect(18, 4, 21, 6);
  setWallRect(24, 9, 27, 11);
  setWallRect(14, 11, 16, 13);
  setWallRect(26, 3, 28, 4);
  setWallRect(8, 2, 10, 3);

  function isBlocked(gx, gy) {
    if (gx < 0 || gy < 0 || gx >= COLS || gy >= ROWS) return true;
    return grid[idx(gx, gy)] === 1;
  }

  // 轻量 8 邻域 A* 路径规划（禁止切角穿墙）
  function planAStar(sx, sy, gx, gy) {
    if (isBlocked(gx, gy)) return null;
    var total = COLS * ROWS;
    var gScore = new Float32Array(total);
    var cameFrom = new Int32Array(total);
    var closed = new Uint8Array(total);
    var inOpen = new Uint8Array(total);
    for (var i = 0; i < total; i++) {
      gScore[i] = 1e9;
      cameFrom[i] = -1;
    }

    var startI = idx(sx, sy);
    var goalI = idx(gx, gy);
    gScore[startI] = 0;
    var open = [{ i: startI, f: Math.hypot(gx - sx, gy - sy) }];
    inOpen[startI] = 1;

    var dirs = [
      [1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1],
      [1, 1, 1.414], [1, -1, 1.414], [-1, 1, 1.414], [-1, -1, 1.414]
    ];

    while (open.length > 0) {
      var bestK = 0;
      for (var k = 1; k < open.length; k++) {
        if (open[k].f < open[bestK].f) bestK = k;
      }
      var cur = open.splice(bestK, 1)[0].i;
      if (cur === goalI) {
        var path = [];
        var p = cur;
        while (p !== -1) {
          path.push({ x: (p % COLS) + 0.5, y: Math.floor(p / COLS) + 0.5 });
          p = cameFrom[p];
        }
        path.reverse();
        return path;
      }
      closed[cur] = 1;
      var cx = cur % COLS;
      var cy = Math.floor(cur / COLS);

      for (var dIdx = 0; dIdx < dirs.length; dIdx++) {
        var dx = dirs[dIdx][0];
        var dy = dirs[dIdx][1];
        var nx = cx + dx;
        var ny = cy + dy;
        if (isBlocked(nx, ny)) continue;
        // 禁止斜向切墙角
        if (dx !== 0 && dy !== 0 && (isBlocked(cx + dx, cy) || isBlocked(cx, cy + dy))) continue;
        var ni = idx(nx, ny);
        if (closed[ni]) continue;
        var tentativeG = gScore[cur] + dirs[dIdx][2];
        if (tentativeG < gScore[ni]) {
          cameFrom[ni] = cur;
          gScore[ni] = tentativeG;
          var fVal = tentativeG + Math.hypot(gx - nx, gy - ny);
          if (!inOpen[ni]) {
            open.push({ i: ni, f: fVal });
            inOpen[ni] = 1;
          } else {
            for (var o = 0; o < open.length; o++) {
              if (open[o].i === ni) {
                open[o].f = fVal;
                break;
              }
            }
          }
        }
      }
    }
    return null;
  }

  // 解析式 2D 射线投射（模拟 270° 激光雷达）
  function castRay(ox, oy, angle, maxDist) {
    var step = 0.08;
    var dx = Math.cos(angle);
    var dy = Math.sin(angle);
    var dist = 0.1;
    while (dist < maxDist) {
      var rx = ox + dx * dist;
      var ry = oy + dy * dist;
      if (isBlocked(Math.floor(rx), Math.floor(ry))) {
        return { x: rx, y: ry, d: dist, hit: true };
      }
      dist += step;
    }
    return { x: ox + dx * maxDist, y: oy + dy * maxDist, d: maxDist, hit: false };
  }

  // 巡航目标序列（主要落在中右开阔区域，视觉构图均衡）
  var waypoints = [
    { x: 24, y: 5 },
    { x: 29, y: 14 },
    { x: 18, y: 15 },
    { x: 15, y: 7 }
  ];
  var wpIdx = 0;

  var robot = {
    x: 15.5,
    y: 7.5,
    yaw: -0.25,
    speed: 2.35 // 栅格单元 / 秒
  };
  var trail = [];
  var path = planAStar(Math.floor(robot.x), Math.floor(robot.y), waypoints[0].x, waypoints[0].y) || [];
  var pathStep = 0;
  var hoverCell = null;
  var scanPhase = 0;
  var dpr = 1;
  var width = 0;
  var height = 0;
  var cellSize = 40;
  var offsetX = 0;
  var offsetY = 0;
  var isVisible = true;
  var rafId = null;
  var lastTime = 0;

  function resize() {
    var rect = heroSection.getBoundingClientRect();
    width = Math.max(1, Math.floor(rect.width));
    height = Math.max(1, Math.floor(rect.height));
    dpr = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = Math.floor(width * dpr);
    canvas.height = Math.floor(height * dpr);
    canvas.style.width = width + 'px';
    canvas.style.height = height + 'px';
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    // cover 模式填充 Hero 背景，确保无白边
    cellSize = Math.max(width / COLS, height / ROWS);
    offsetX = (width - COLS * cellSize) * 0.5;
    offsetY = (height - ROWS * cellSize) * 0.5;
    draw();
  }

  function toScreenX(gx) { return offsetX + gx * cellSize; }
  function toScreenY(gy) { return offsetY + gy * cellSize; }

  function pickNextWaypoint() {
    wpIdx = (wpIdx + 1) % waypoints.length;
    var wp = waypoints[wpIdx];
    var p = planAStar(Math.floor(robot.x), Math.floor(robot.y), wp.x, wp.y);
    if (p && p.length > 1) {
      path = p;
      pathStep = 1;
    }
  }

  function update(dt) {
    scanPhase += dt * 1.4;
    if (!path || pathStep >= path.length) {
      pickNextWaypoint();
      return;
    }
    var tgt = path[pathStep];
    var dx = tgt.x - robot.x;
    var dy = tgt.y - robot.y;
    var dist = Math.hypot(dx, dy);
    if (dist < 0.08) {
      pathStep++;
      if (pathStep >= path.length) {
        pickNextWaypoint();
      }
      return;
    }
    var targetYaw = Math.atan2(dy, dx);
    var diff = targetYaw - robot.yaw;
    while (diff > Math.PI) diff -= Math.PI * 2;
    while (diff < -Math.PI) diff += Math.PI * 2;
    robot.yaw += diff * Math.min(1, dt * 6.5);

    var move = Math.min(dist, robot.speed * dt);
    robot.x += (dx / dist) * move;
    robot.y += (dy / dist) * move;

    if (trail.length === 0 || Math.hypot(robot.x - trail[trail.length - 1].x, robot.y - trail[trail.length - 1].y) > 0.16) {
      trail.push({ x: robot.x, y: robot.y });
      if (trail.length > 52) trail.shift();
    }
  }

  function draw() {
    if (!width || !height) return;
    var isLight = document.documentElement.getAttribute('data-theme') === 'light';
    ctx.clearRect(0, 0, width, height);

    var colGrid = isLight ? 'rgba(15, 39, 68, 0.065)' : 'rgba(148, 184, 218, 0.06)';
    var colWall = isLight ? 'rgba(15, 39, 68, 0.12)' : 'rgba(30, 52, 78, 0.52)';
    var colWallEdge = isLight ? 'rgba(4, 120, 87, 0.22)' : 'rgba(16, 185, 129, 0.2)';
    var colPath = isLight ? 'rgba(4, 120, 87, 0.58)' : 'rgba(52, 211, 153, 0.62)';
    var colScanFill = isLight ? 'rgba(14, 116, 144, 0.09)' : 'rgba(34, 211, 238, 0.09)';
    var colScanRay = isLight ? 'rgba(14, 116, 144, 0.22)' : 'rgba(34, 211, 238, 0.24)';
    var colHit = isLight ? 'rgba(4, 120, 87, 0.78)' : 'rgba(52, 211, 153, 0.85)';
    var colTrail = isLight ? 'rgba(14, 116, 144, 0.28)' : 'rgba(34, 211, 238, 0.34)';

    // 1. 占据栅格背景网格与障碍块
    ctx.strokeStyle = colGrid;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (var gx = 0; gx <= COLS; gx++) {
      var sx = Math.round(toScreenX(gx)) + 0.5;
      ctx.moveTo(sx, 0);
      ctx.lineTo(sx, height);
    }
    for (var gy = 0; gy <= ROWS; gy++) {
      var sy = Math.round(toScreenY(gy)) + 0.5;
      ctx.moveTo(0, sy);
      ctx.lineTo(width, sy);
    }
    ctx.stroke();

    for (var y = 0; y < ROWS; y++) {
      for (var x = 0; x < COLS; x++) {
        if (grid[idx(x, y)] === 1) {
          var rx = toScreenX(x);
          var ry = toScreenY(y);
          ctx.fillStyle = colWall;
          ctx.fillRect(rx + 1, ry + 1, cellSize - 2, cellSize - 2);
          ctx.strokeStyle = colWallEdge;
          ctx.strokeRect(rx + 1.5, ry + 1.5, cellSize - 3, cellSize - 3);
        }
      }
    }

    // 2. 鼠标悬停目标栅格高亮
    if (hoverCell && !isBlocked(hoverCell.x, hoverCell.y)) {
      ctx.fillStyle = isLight ? 'rgba(4, 120, 87, 0.14)' : 'rgba(16, 185, 129, 0.16)';
      ctx.strokeStyle = isLight ? 'rgba(4, 120, 87, 0.55)' : 'rgba(52, 211, 153, 0.65)';
      ctx.lineWidth = 1.5;
      ctx.fillRect(toScreenX(hoverCell.x) + 2, toScreenY(hoverCell.y) + 2, cellSize - 4, cellSize - 4);
      ctx.strokeRect(toScreenX(hoverCell.x) + 2, toScreenY(hoverCell.y) + 2, cellSize - 4, cellSize - 4);
    }

    // 3. 历史运动尾迹
    if (trail.length > 1) {
      ctx.strokeStyle = colTrail;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(toScreenX(trail[0].x), toScreenY(trail[0].y));
      for (var tIdx = 1; tIdx < trail.length; tIdx++) {
        ctx.lineTo(toScreenX(trail[tIdx].x), toScreenY(trail[tIdx].y));
      }
      ctx.stroke();
    }

    // 4. A* 规划路径与目标环
    if (path && path.length > 1) {
      ctx.strokeStyle = colPath;
      ctx.lineWidth = 2.2;
      ctx.setLineDash([7, 6]);
      ctx.beginPath();
      ctx.moveTo(toScreenX(robot.x), toScreenY(robot.y));
      for (var pIdx = Math.max(0, pathStep); pIdx < path.length; pIdx++) {
        ctx.lineTo(toScreenX(path[pIdx].x), toScreenY(path[pIdx].y));
      }
      ctx.stroke();
      ctx.setLineDash([]);

      var endPt = path[path.length - 1];
      var ex = toScreenX(endPt.x);
      var ey = toScreenY(endPt.y);
      var pulse = 1 + 0.25 * Math.sin(scanPhase * 2.4);
      ctx.strokeStyle = colPath;
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      ctx.arc(ex, ey, cellSize * 0.28 * pulse, 0, Math.PI * 2);
      ctx.stroke();
      ctx.fillStyle = colHit;
      ctx.beginPath();
      ctx.arc(ex, ey, 3.5, 0, Math.PI * 2);
      ctx.fill();
    }

    // 5. 激光雷达 270° 扫描扇区与命中点
    var rScreenX = toScreenX(robot.x);
    var rScreenY = toScreenY(robot.y);
    var nRays = 46;
    var fov = Math.PI * 1.5; // 270 deg
    var maxRange = 6.8;
    var hits = [];

    ctx.fillStyle = colScanFill;
    ctx.beginPath();
    ctx.moveTo(rScreenX, rScreenY);
    for (var r = 0; r <= nRays; r++) {
      var ang = robot.yaw - fov * 0.5 + (fov * r) / nRays;
      var h = castRay(robot.x, robot.y, ang, maxRange);
      var hx = toScreenX(h.x);
      var hy = toScreenY(h.y);
      ctx.lineTo(hx, hy);
      if (h.hit) hits.push({ x: hx, y: hy });
    }
    ctx.closePath();
    ctx.fill();

    // 稀疏扫描射线线条
    ctx.strokeStyle = colScanRay;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (var rr = 0; rr <= nRays; rr += 3) {
      var rAng = robot.yaw - fov * 0.5 + (fov * rr) / nRays;
      var rh = castRay(robot.x, robot.y, rAng, maxRange);
      ctx.moveTo(rScreenX, rScreenY);
      ctx.lineTo(toScreenX(rh.x), toScreenY(rh.y));
    }
    ctx.stroke();

    // 命中点高亮
    ctx.fillStyle = colHit;
    for (var hi = 0; hi < hits.length; hi++) {
      ctx.fillRect(hits[hi].x - 2, hits[hi].y - 2, 4, 4);
    }

    // 6. 移动机器人底盘图标
    ctx.save();
    ctx.translate(rScreenX, rScreenY);
    ctx.rotate(robot.yaw);
    var rRad = Math.max(9, cellSize * 0.28);
    ctx.fillStyle = isLight ? '#ffffff' : '#0e1622';
    ctx.strokeStyle = isLight ? '#047857' : '#34d399';
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    ctx.arc(0, 0, rRad, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    // 车头朝向指示箭头
    ctx.fillStyle = isLight ? '#0e7490' : '#22d3ee';
    ctx.beginPath();
    ctx.moveTo(rRad * 0.85, 0);
    ctx.lineTo(-rRad * 0.25, -rRad * 0.42);
    ctx.lineTo(-rRad * 0.25, rRad * 0.42);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function loop(ts) {
    if (!isVisible || document.hidden || reducedMotion) {
      rafId = null;
      return;
    }
    if (!lastTime) lastTime = ts;
    var dt = Math.min(0.05, (ts - lastTime) / 1000);
    lastTime = ts;
    update(dt);
    draw();
    rafId = window.requestAnimationFrame(loop);
  }

  function startLoop() {
    if (reducedMotion || !isVisible || document.hidden || rafId !== null) return;
    lastTime = 0;
    rafId = window.requestAnimationFrame(loop);
  }

  // 供主题切换重绘静态帧
  window.__redrawLidar = draw;

  // 鼠标轻量交互：悬停高亮栅格，点击任意空闲格触发 A* 重规划
  var hudGoal = document.getElementById('hud-goal');
  var hudResetTimer = null;

  function getCellFromEvent(e) {
    var rect = canvas.getBoundingClientRect();
    var gx = Math.floor((e.clientX - rect.left - offsetX) / cellSize);
    var gy = Math.floor((e.clientY - rect.top - offsetY) / cellSize);
    if (gx < 0 || gy < 0 || gx >= COLS || gy >= ROWS) return null;
    return { x: gx, y: gy };
  }

  canvas.addEventListener('mousemove', function (e) {
    hoverCell = getCellFromEvent(e);
    if (reducedMotion) draw();
  });

  canvas.addEventListener('mouseleave', function () {
    hoverCell = null;
    if (reducedMotion) draw();
  });

  canvas.addEventListener('click', function (e) {
    var cell = getCellFromEvent(e);
    if (!cell || isBlocked(cell.x, cell.y)) return;
    var newPath = planAStar(Math.floor(robot.x), Math.floor(robot.y), cell.x, cell.y);
    if (newPath && newPath.length > 1) {
      path = newPath;
      pathStep = 1;
      if (hudGoal) {
        var msg = t('hero.hudReplan').replace('{x}', String(cell.x)).replace('{y}', String(cell.y));
        hudGoal.textContent = msg;
        if (hudResetTimer) window.clearTimeout(hudResetTimer);
        hudResetTimer = window.setTimeout(function () {
          hudGoal.textContent = t('hero.hudHint');
        }, 2600);
      }
      draw();
    }
  });

  // 离屏暂停 & 标签页隐藏省电
  if (typeof window.IntersectionObserver === 'function') {
    var observer = new IntersectionObserver(function (entries) {
      isVisible = entries[0] && entries[0].isIntersecting;
      if (isVisible) startLoop();
    }, { threshold: 0.05 });
    observer.observe(heroSection);
  }

  document.addEventListener('visibilitychange', function () {
    if (!document.hidden && isVisible) startLoop();
  });

  var resizeTimer = null;
  window.addEventListener('resize', function () {
    if (resizeTimer) window.clearTimeout(resizeTimer);
    resizeTimer = window.setTimeout(resize, 90);
  });

  resize();
  if (!reducedMotion) {
    startLoop();
  }
})();
