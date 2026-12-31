/* ==========================================================================
   2D 激光定位与建图交互实验室 · 核心仿真与可视化引擎（纯原生 JS，零外链）
   模块：
   1. 中英双语 i18n 切换（zh / en，键集合严格对齐并持久化）
   2. 三张室内栅格地图 + 欧氏距离场预计算（与 Python 核心库几何一致）
   3. 差速机器人运动学、里程计漂移、IMU 航向与 360° 激光射线投射
   4. AMCL 粒子滤波（似然场 + 低方差重采样 + 自适应随机粒子注入绑架恢复）
   5. EKF 传感器融合（雅可比传播 + Joseph 更新 + 95% 置信椭圆）
   6. Log-Odds 激光在线占据栅格建图（Bresenham 光线投射 + 饱和钳位）
   7. 2D Point-to-Point ICP 扫描配准（最近邻 + 鲁棒核 + 闭式 SVD + 迭代收敛曲线）
   ========================================================================== */

(function () {
  'use strict';

  /* ------------------------------------------------------------------------
     0. 完整中英双语字典（zh / en 键集合 100% 一致）
     ------------------------------------------------------------------------ */
  var I18N = {
    zh: {
      'meta.title': '2D 激光定位与建图交互实验室 — AMCL · EKF · Log-Odds · ICP',
      'brand.title': '2D 激光定位与建图交互实验室',
      'brand.sub': '纯静态零外链仿真 · AMCL 粒子滤波 · EKF 融合 · Log-Odds 建图 · ICP 扫描配准',
      'nav.backHome': '← 返回主页',
      'aria.backHome': '返回个人主页',
      'aria.modeTabs': '仿真模式切换',
      'aria.langToggle': '切换为英文',
      'aria.themeToggle': '切换深浅主题',
      'aria.mapSwitcher': '选择室内地图',
      'aria.simCanvas': '2D 激光定位与建图主仿真画布',
      'aria.legendBar': '图例说明',
      'aria.chartCard': '实时指标曲线',
      'aria.chartCanvas': '实时指标曲线画布',
      'aria.icpChartCard': 'ICP 迭代收敛曲线',
      'aria.icpChartCanvas': 'ICP 迭代收敛曲线画布',
      'aria.controlCol': '仿真参数与控制',
      'aria.dpad': '屏幕方向键',
      'aria.dirUp': '前进',
      'aria.dirLeft': '左转',
      'aria.dirDown': '后退',
      'aria.dirRight': '右转',

      'tab.amcl': 'AMCL 定位',
      'tab.ekf': 'EKF 融合',
      'tab.mapping': '在线建图',
      'tab.icp': 'ICP 配准',

      'map.living_room': '客厅家具',
      'map.corridor': '长走廊退化',
      'map.maze': '多房间迷宫',

      'hint.canvas': 'Space 播放/暂停 · R 重置 · K 绑架 · 1/2/3/4 切模式 · I 开关 ICP 叠加',

      'panel.runControls': '运行控制',
      'panel.telemetry': '实时遥测指标',
      'panel.icpControls': 'ICP 扫描配准参数',
      'panel.mappingControls': '建图驾驶控制',
      'panel.params': '实时参数调节',
      'panel.help': '快捷键与原理提示',

      'btn.pause': '暂停',
      'btn.resume': '继续',
      'btn.step': '单步',
      'btn.reset': '重置',
      'btn.kidnap': '⚡ 一键绑架机器人 (K)',
      'btn.autoCruise': '自动巡航',
      'btn.manualDrive': '手动遥控',

      'chk.truthWall': '叠加淡色真值墙轮廓对比',

      'param.odomNoise': '里程计漂移噪声',
      'param.imuNoise': 'IMU 航向噪声',
      'param.lidarNoise': '激光测距噪声',
      'param.particles': 'AMCL 粒子数量',
      'param.speed': '仿真速度倍率',

      'note.teleop': '支持键盘 <code>WASD</code> 或 <code>↑↓←→</code> 直接接管遥控',
      'note.kbd': '<span><kbd>Space</kbd> 播放/暂停</span><span><kbd>R</kbd> 重置</span><span><kbd>K</kbd> 绑架</span><span><kbd>I</kbd> ICP 开关</span><span><kbd>1</kbd><kbd>2</kbd><kbd>3</kbd><kbd>4</kbd> 模式</span><span><kbd>WASD</kbd> / <kbd>↑↓←→</kbd> 遥控</span>',

      'status.running': '运行中',
      'status.paused': '已暂停',
      'status.relocalizing': '重定位恢复中',
      'status.recovered': '已恢复收敛',
      'status.manual': '手动遥控',
      'status.auto': '自动巡航',
      'status.icpConverged': 'ICP 已收敛',
      'status.icpIterating': 'ICP 迭代中',
      'status.icpMaxIter': '达上限',
      'status.icpFew': '内点不足',

      'desc.amcl': '实时渲染粒子云、激光射线与估计位姿；点击「一键绑架机器人」观察自适应重定位恢复',
      'desc.ekf': '同屏对比真值（绿）、纯里程计漂移（灰虚线）、EKF 融合轨迹（蓝）与 95% 置信椭圆',
      'desc.mapping': '激光射线实时将未知灰图扫出清晰黑白占据栅格，支持自动巡航与 WASD/方向键/屏幕按键遥控',
      'desc.icp': '直观演示 2D Point-to-Point ICP：源点云（橙）经最近邻 + 鲁棒核 + SVD 闭式求解逐步对齐目标点云（绿）',

      'chart.amclTitle': '实时位置误差（蓝）与归一化有效粒子数 N_eff/N（橙虚线）',
      'chart.ekfTitle': '纯里程计漂移误差（灰虚线） vs EKF 融合误差（蓝）',
      'chart.mappingTitle': '建图覆盖率（绿）与已知区占据 IoU（蓝虚线）',
      'chart.icpTitle': 'ICP 迭代收敛曲线（内点 RMSE vs 迭代步数）',

      'tip.amcl': '<strong>AMCL</strong> 使用欧氏距离场给粒子打分；绑架后命中率骤降时，自动保留 5% 精英粒子并注入全局随机粒子，经低方差重采样快速锁定新位置。',
      'tip.ekf': '<strong>EKF</strong> 按差速运动学预测并传播 3×3 协方差，再融合 IMU 航向与已知路标观测；拖动噪声滑块可实时观察置信椭圆缩放与漂移抑制效果。',
      'tip.mapping': '<strong>Log-Odds 建图</strong> 使用整数 Bresenham 光线投射：射线沿途扣减空闲对数几率，命中墙体累加占据对数几率，并钳位在 [-5, +5] 防止数值饱和。',
      'tip.icp': '<strong>2D Point-to-Point ICP</strong> 每步寻找最近邻对应点，经距离阈值与鲁棒核（Huber/Cauchy）抑制外点后，用闭式 SVD 求最优刚体旋转平移，直至 RMSE 与位姿增量收敛。',

      'leg.truthPose': '真值位姿',
      'leg.amclEst': 'AMCL 估计',
      'leg.odomDrift': '纯里程计漂移',
      'leg.trackParticles': '跟踪粒子',
      'leg.injectParticles': '绑架注入探索粒子',
      'leg.posErr': '位置误差 (m)',
      'leg.neffRatio': 'N_eff / N',
      'leg.truthTrail': '真值轨迹',
      'leg.ekfEllipse': 'EKF 融合 + 95% 置信椭圆',
      'leg.landmarks': '已知路标信标',
      'leg.odomErr': '里程计误差',
      'leg.ekfErr': 'EKF 误差',
      'leg.unknownCell': '未知栅格 (P=0.5)',
      'leg.freeCell': '空闲区域',
      'leg.occCell': '占据墙体',
      'leg.robotTrail': '机器人与轨迹',
      'leg.coverage': '覆盖率 (%)',
      'leg.iou': '占据 IoU (%)',
      'leg.icpTarget': '目标点云 (Target)',
      'leg.icpSource': '源点云 (初始)',
      'leg.icpAligned': '配准后点云 (ICP)',
      'leg.icpLinks': '最近邻对应线',
      'leg.icpOutlier': '局部外点噪声',
      'leg.icpRmse': '内点 RMSE (m)',
      'leg.icpInitRef': '初始 RMSE 参考',

      'kpi.amclErr': 'AMCL 误差',
      'kpi.yawErr': '航向误差',
      'kpi.neff': '有效粒子 N_eff',
      'kpi.locState': '定位状态',
      'kpi.converged': '已收敛',
      'kpi.converging': '收敛中',
      'kpi.relocalizing': '重定位中…',
      'kpi.recoveredSteps': '{n} 步恢复',
      'kpi.odomErr': '里程计漂移',
      'kpi.ekfErr': 'EKF 误差',
      'kpi.ellipseAxes': '95% 椭圆长短半轴',
      'kpi.driftGain': '漂移抑制率',
      'kpi.mapCov': '建图覆盖率',
      'kpi.mapIou': '占据格 IoU',
      'kpi.mapAcc': '已知区准确率',
      'kpi.mapFrames': '累计扫描帧',
      'kpi.icpRmse': '当前 RMSE',
      'kpi.icpIter': '当前 / 总迭代',
      'kpi.icpInliers': '内点 / 总点数',
      'kpi.icpStatus': '收敛状态',

      'icp.toggleTitle': 'ICP 迭代配准可视化',
      'icp.toggleDesc': '叠加源/目标点云、配准曲线与 RMSE (I)',
      'icp.overlayChartTitle': 'ICP 实时帧间迭代收敛曲线（RMSE vs 迭代次数）',
      'icp.overlayMeta': 'RMSE {rmse} m · 初始 {init} m · {iters} 步 · 内点 {inl}/{tot}',
      'icp.lblYaw': '初值偏航误差',
      'icp.lblTrans': '初值平移偏移',
      'icp.lblOutlier': '局部外点噪声比例',
      'icp.lblDist': '对应点距离阈值',
      'icp.lblKernel': '鲁棒核外点剔除',
      'icp.kernelHuber': 'Huber 鲁棒核',
      'icp.kernelCauchy': 'Cauchy 鲁棒核',
      'icp.kernelNone': '无鲁棒核（最小二乘）',
      'icp.chkLinks': '显示最近邻对应点连线',
      'icp.btnRerun': '重新配准',
      'icp.btnStepIter': '单步迭代',
      'icp.statusConverged': '已收敛',
      'icp.statusMaxIter': '达上限',
      'icp.statusInsufficient': '内点不足'
    },
    en: {
      'meta.title': '2D LiDAR SLAM Lab — AMCL · EKF · Log-Odds · ICP',
      'brand.title': '2D LiDAR SLAM Interactive Lab',
      'brand.sub': 'Zero-External-Link Static Sim · AMCL · EKF Fusion · Log-Odds Mapping · ICP Registration',
      'nav.backHome': '← Portfolio',
      'aria.backHome': 'Back to portfolio home',
      'aria.modeTabs': 'Simulation mode switcher',
      'aria.langToggle': 'Switch language to Chinese',
      'aria.themeToggle': 'Toggle light or dark theme',
      'aria.mapSwitcher': 'Select indoor map',
      'aria.simCanvas': '2D LiDAR SLAM simulation canvas',
      'aria.legendBar': 'Legend',
      'aria.chartCard': 'Live telemetry chart',
      'aria.chartCanvas': 'Live telemetry chart canvas',
      'aria.icpChartCard': 'ICP iteration convergence curve',
      'aria.icpChartCanvas': 'ICP iteration convergence curve canvas',
      'aria.controlCol': 'Simulation controls',
      'aria.dpad': 'On-screen direction pad',
      'aria.dirUp': 'Forward',
      'aria.dirLeft': 'Turn left',
      'aria.dirDown': 'Backward',
      'aria.dirRight': 'Turn right',

      'tab.amcl': 'AMCL',
      'tab.ekf': 'EKF Fusion',
      'tab.mapping': 'Mapping',
      'tab.icp': 'ICP Match',

      'map.living_room': 'Living Room',
      'map.corridor': 'Long Corridor',
      'map.maze': 'Multi-Room Maze',

      'hint.canvas': 'Space Play/Pause · R Reset · K Kidnap · 1/2/3/4 Mode · I ICP Overlay',

      'panel.runControls': 'Run Controls',
      'panel.telemetry': 'Live Telemetry',
      'panel.icpControls': 'ICP Registration Controls',
      'panel.mappingControls': 'Mapping Drive Controls',
      'panel.params': 'Sensor & Filter Params',
      'panel.help': 'Shortcuts & Notes',

      'btn.pause': 'Pause',
      'btn.resume': 'Resume',
      'btn.step': 'Step',
      'btn.reset': 'Reset',
      'btn.kidnap': '⚡ Kidnap Robot (K)',
      'btn.autoCruise': 'Auto Cruise',
      'btn.manualDrive': 'Manual Drive',

      'chk.truthWall': 'Overlay ground-truth wall outline',

      'param.odomNoise': 'Odometry Drift Noise',
      'param.imuNoise': 'IMU Yaw Noise',
      'param.lidarNoise': 'LiDAR Range Noise',
      'param.particles': 'AMCL Particle Count',
      'param.speed': 'Simulation Speed',

      'note.teleop': 'Use keyboard <code>WASD</code> or <code>↑↓←→</code> for direct teleop',
      'note.kbd': '<span><kbd>Space</kbd> Play/Pause</span><span><kbd>R</kbd> Reset</span><span><kbd>K</kbd> Kidnap</span><span><kbd>I</kbd> ICP Toggle</span><span><kbd>1</kbd><kbd>2</kbd><kbd>3</kbd><kbd>4</kbd> Mode</span><span><kbd>WASD</kbd> / <kbd>↑↓←→</kbd> Drive</span>',

      'status.running': 'Running',
      'status.paused': 'Paused',
      'status.relocalizing': 'Relocalizing',
      'status.recovered': 'Recovered',
      'status.manual': 'Manual Drive',
      'status.auto': 'Auto Cruise',
      'status.icpConverged': 'ICP Converged',
      'status.icpIterating': 'ICP Iterating',
      'status.icpMaxIter': 'Max Iters',
      'status.icpFew': 'Low Inliers',

      'desc.amcl': 'Live particle cloud, LiDAR rays, and pose estimate; press Kidnap to observe adaptive relocalization',
      'desc.ekf': 'Side-by-side ground truth (green), odometry drift (gray dash), EKF fusion (blue), and 95% ellipse',
      'desc.mapping': 'Rays carve an unknown grid into a crisp occupancy map in real time (auto cruise or WASD teleop)',
      'desc.icp': '2D Point-to-Point ICP: source cloud (amber) aligns onto target cloud (green) via NN, robust kernel & SVD',

      'chart.amclTitle': 'Position Error (blue) & Normalized N_eff/N (amber dash)',
      'chart.ekfTitle': 'Odometry Drift (gray dash) vs EKF Fusion Error (blue)',
      'chart.mappingTitle': 'Map Coverage (green) & Known-Cell IoU (blue dash)',
      'chart.icpTitle': 'ICP Convergence Curve (Inlier RMSE vs Iteration)',

      'tip.amcl': '<strong>AMCL</strong> scores particles with a likelihood field. On kidnapping, it preserves top 5% elites while injecting global random particles to recover swiftly.',
      'tip.ekf': '<strong>EKF</strong> propagates a 3×3 covariance via differential-drive Jacobians and fuses IMU yaw plus landmark observations with Joseph-form updates.',
      'tip.mapping': '<strong>Log-Odds Mapping</strong> casts integer Bresenham rays, decrementing free cells and incrementing hits while clamping values to [-5, +5] to prevent saturation.',
      'tip.icp': '<strong>2D Point-to-Point ICP</strong> pairs nearest neighbors, rejects/downweights outliers with Huber/Cauchy kernels, and solves exact closed-form 2D SVD until convergence.',

      'leg.truthPose': 'Ground Truth',
      'leg.amclEst': 'AMCL Estimate',
      'leg.odomDrift': 'Odom Drift',
      'leg.trackParticles': 'Particles',
      'leg.injectParticles': 'Injected Recovery',
      'leg.posErr': 'Pos Error (m)',
      'leg.neffRatio': 'N_eff / N',
      'leg.truthTrail': 'True Trail',
      'leg.ekfEllipse': 'EKF + 95% Ellipse',
      'leg.landmarks': 'Landmarks',
      'leg.odomErr': 'Odom Error',
      'leg.ekfErr': 'EKF Error',
      'leg.unknownCell': 'Unknown (P=0.5)',
      'leg.freeCell': 'Free Space',
      'leg.occCell': 'Occupied Wall',
      'leg.robotTrail': 'Robot & Trail',
      'leg.coverage': 'Coverage (%)',
      'leg.iou': 'Occ IoU (%)',
      'leg.icpTarget': 'Target Cloud',
      'leg.icpSource': 'Source (Initial)',
      'leg.icpAligned': 'Aligned Cloud (ICP)',
      'leg.icpLinks': 'NN Correspondences',
      'leg.icpOutlier': 'Local Outliers',
      'leg.icpRmse': 'Inlier RMSE (m)',
      'leg.icpInitRef': 'Initial RMSE Ref',

      'kpi.amclErr': 'AMCL Error',
      'kpi.yawErr': 'Yaw Error',
      'kpi.neff': 'Eff. Particles',
      'kpi.locState': 'Status',
      'kpi.converged': 'Converged',
      'kpi.converging': 'Tracking',
      'kpi.relocalizing': 'Recovering…',
      'kpi.recoveredSteps': '{n} steps',
      'kpi.odomErr': 'Odom Drift',
      'kpi.ekfErr': 'EKF Error',
      'kpi.ellipseAxes': '95% Semi-Axes',
      'kpi.driftGain': 'Drift Reduction',
      'kpi.mapCov': 'Coverage',
      'kpi.mapIou': 'Occ IoU',
      'kpi.mapAcc': 'Known Acc',
      'kpi.mapFrames': 'Scan Frames',
      'kpi.icpRmse': 'Current RMSE',
      'kpi.icpIter': 'Iter / Total',
      'kpi.icpInliers': 'Inliers / Total',
      'kpi.icpStatus': 'Convergence',

      'icp.toggleTitle': 'ICP Registration Overlay',
      'icp.toggleDesc': 'Show source/target clouds, curve & RMSE (I)',
      'icp.overlayChartTitle': 'Live Scan-to-Scan ICP Convergence (RMSE vs Iteration)',
      'icp.overlayMeta': 'RMSE {rmse} m · Init {init} m · {iters} iters · Inliers {inl}/{tot}',
      'icp.lblYaw': 'Initial Yaw Offset',
      'icp.lblTrans': 'Initial Trans Offset',
      'icp.lblOutlier': 'Local Outlier Ratio',
      'icp.lblDist': 'Max Corr. Distance',
      'icp.lblKernel': 'Robust Outlier Kernel',
      'icp.kernelHuber': 'Huber Kernel',
      'icp.kernelCauchy': 'Cauchy Kernel',
      'icp.kernelNone': 'None (Least Squares)',
      'icp.chkLinks': 'Show NN correspondence lines',
      'icp.btnRerun': 'Re-run ICP',
      'icp.btnStepIter': 'Step Iter',
      'icp.statusConverged': 'Converged',
      'icp.statusMaxIter': 'Max Iters',
      'icp.statusInsufficient': 'Low Inliers'
    }
  };

  var currentLang = 'zh';
  try {
    var savedLang = localStorage.getItem('slam_lab_lang');
    if (savedLang === 'en' || savedLang === 'zh') currentLang = savedLang;
  } catch (e) {}

  function t(key, vars) {
    var dict = I18N[currentLang] || I18N.zh;
    var out = Object.prototype.hasOwnProperty.call(dict, key) ? dict[key] : key;
    if (vars) {
      var ks = Object.keys(vars);
      for (var i = 0; i < ks.length; i++) {
        out = out.replace('{' + ks[i] + '}', String(vars[ks[i]]));
      }
    }
    return out;
  }

  /* ------------------------------------------------------------------------
     基础数学工具与确定性随机数（Mulberry32）
     ------------------------------------------------------------------------ */
  function wrapAngle(a) {
    if (!Number.isFinite(a)) return 0;
    var r = (a + Math.PI) % (2 * Math.PI);
    if (r < 0) r += 2 * Math.PI;
    var out = r - Math.PI;
    return out <= -Math.PI ? Math.PI : out;
  }

  function clamp(v, lo, hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  }

  function createRng(seed) {
    var s = seed >>> 0;
    return function () {
      s = (s + 0x6D2B79F5) >>> 0;
      var k = Math.imul(s ^ (s >>> 15), 1 | s);
      k = (k + Math.imul(k ^ (k >>> 7), 61 | k)) ^ k;
      return ((k ^ (k >>> 14)) >>> 0) / 4294967296;
    };
  }

  function randn(rng) {
    var u1 = Math.max(1e-12, rng());
    var u2 = rng();
    return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
  }

  function composePoses(a, b) {
    var c = Math.cos(a[2]), s = Math.sin(a[2]);
    return [a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrapAngle(a[2] + b[2])];
  }

  function inversePose(p) {
    var c = Math.cos(p[2]), s = Math.sin(p[2]);
    return [-(c * p[0] + s * p[1]), s * p[0] - c * p[1], wrapAngle(-p[2])];
  }

  function transformPoints(pts, pose) {
    var c = Math.cos(pose[2]), s = Math.sin(pose[2]);
    var tx = pose[0], ty = pose[1];
    var out = new Array(pts.length);
    for (var i = 0; i < pts.length; i++) {
      var px = pts[i][0], py = pts[i][1];
      out[i] = [c * px - s * py + tx, s * px + c * py + ty];
    }
    return out;
  }

  function fillRectM(grid, w, h, res, x0, y0, x1, y1, val) {
    var gx0 = Math.max(0, Math.round(x0 / res));
    var gy0 = Math.max(0, Math.round(y0 / res));
    var gx1 = Math.min(w, Math.round(x1 / res));
    var gy1 = Math.min(h, Math.round(y1 / res));
    for (var y = gy0; y < gy1; y++) {
      var row = y * w;
      for (var x = gx0; x < gx1; x++) {
        grid[row + x] = val;
      }
    }
  }

  function addOuterWalls(grid, w, h, th) {
    for (var y = 0; y < h; y++) {
      for (var x = 0; x < w; x++) {
        if (x < th || x >= w - th || y < th || y >= h - th) {
          grid[y * w + x] = 1;
        }
      }
    }
  }

  /* ------------------------------------------------------------------------
     1. 三张内置室内栅格地图（客厅家具 / 长走廊退化 / 多房间迷宫）
     ------------------------------------------------------------------------ */
  function buildMaps() {
    var res = 0.1;
    var maps = {};

    var lrW = 100, lrH = 70;
    var lr = new Uint8Array(lrW * lrH);
    addOuterWalls(lr, lrW, lrH, 2);
    fillRectM(lr, lrW, lrH, res, 1.4, 4.9, 4.0, 5.7, 1);
    fillRectM(lr, lrW, lrH, res, 2.1, 3.3, 3.6, 4.1, 1);
    fillRectM(lr, lrW, lrH, res, 2.0, 0.8, 3.8, 1.3, 1);
    fillRectM(lr, lrW, lrH, res, 5.2, 4.5, 5.45, 6.8, 1);
    fillRectM(lr, lrW, lrH, res, 6.7, 3.2, 8.2, 4.5, 1);
    fillRectM(lr, lrW, lrH, res, 7.6, 0.8, 9.0, 1.5, 1);
    fillRectM(lr, lrW, lrH, res, 5.0, 2.0, 5.5, 2.5, 1);
    maps.living_room = {
      name: 'living_room',
      w: lrW, h: lrH, res: res, grid: lr,
      landmarks: [[0.6, 0.6], [4.9, 0.6], [9.4, 0.6], [9.4, 6.4], [5.8, 6.4], [0.6, 6.4], [4.9, 2.7]],
      waypoints: [[1.0, 2.2], [4.3, 2.2], [4.5, 3.6], [6.0, 3.6], [6.1, 5.7], [8.9, 5.7], [8.9, 2.3], [6.3, 1.7], [4.2, 1.8]],
      start: [1.1, 2.2, 0.0],
      kidnap: [8.7, 5.5, Math.PI],
      icpPose: [4.2, 2.8, 0.2]
    };

    var coW = 120, coH = 60;
    var co = new Uint8Array(coW * coH);
    addOuterWalls(co, coW, coH, 2);
    fillRectM(co, coW, coH, res, 2.2, 4.0, 9.8, 4.25, 1);
    fillRectM(co, coW, coH, res, 2.2, 1.75, 9.8, 2.0, 1);
    fillRectM(co, coW, coH, res, 5.6, 4.0, 6.4, 4.25, 0);
    fillRectM(co, coW, coH, res, 3.6, 1.75, 4.2, 2.0, 0);
    fillRectM(co, coW, coH, res, 7.8, 1.75, 8.4, 2.0, 0);
    fillRectM(co, coW, coH, res, 4.4, 4.25, 4.65, 5.8, 1);
    fillRectM(co, coW, coH, res, 7.4, 4.25, 7.65, 5.8, 1);
    fillRectM(co, coW, coH, res, 5.9, 0.2, 6.15, 1.75, 1);
    fillRectM(co, coW, coH, res, 0.9, 2.75, 1.4, 3.25, 1);
    fillRectM(co, coW, coH, res, 10.6, 2.75, 11.1, 3.25, 1);
    fillRectM(co, coW, coH, res, 8.7, 4.75, 9.6, 5.45, 1);
    maps.corridor = {
      name: 'corridor',
      w: coW, h: coH, res: res, grid: co,
      landmarks: [[0.6, 0.8], [0.6, 5.2], [6.0, 5.4], [11.4, 5.2], [11.4, 0.8], [3.9, 0.8], [8.1, 0.8]],
      waypoints: [[1.8, 3.0], [5.5, 3.0], [10.0, 3.0], [10.2, 1.1], [10.2, 4.9], [10.0, 3.0], [4.0, 3.0], [1.8, 3.0], [1.8, 1.1]],
      start: [1.9, 3.0, 0.0],
      kidnap: [9.9, 4.8, Math.PI],
      icpPose: [5.9, 3.0, 0.0]
    };

    var mzW = 100, mzH = 80;
    var mz = new Uint8Array(mzW * mzH);
    addOuterWalls(mz, mzW, mzH, 2);
    fillRectM(mz, mzW, mzH, res, 3.2, 0.2, 3.45, 7.8, 1);
    fillRectM(mz, mzW, mzH, res, 6.55, 0.2, 6.8, 7.8, 1);
    fillRectM(mz, mzW, mzH, res, 0.2, 3.9, 9.8, 4.15, 1);
    fillRectM(mz, mzW, mzH, res, 3.2, 1.4, 3.45, 2.7, 0);
    fillRectM(mz, mzW, mzH, res, 3.2, 5.4, 3.45, 6.7, 0);
    fillRectM(mz, mzW, mzH, res, 6.55, 1.2, 6.8, 2.5, 0);
    fillRectM(mz, mzW, mzH, res, 6.55, 5.3, 6.8, 6.6, 0);
    fillRectM(mz, mzW, mzH, res, 1.2, 3.9, 2.5, 4.15, 0);
    fillRectM(mz, mzW, mzH, res, 4.4, 3.9, 5.7, 4.15, 0);
    fillRectM(mz, mzW, mzH, res, 7.6, 3.9, 8.9, 4.15, 0);
    fillRectM(mz, mzW, mzH, res, 0.8, 0.8, 1.4, 1.4, 1);
    fillRectM(mz, mzW, mzH, res, 4.7, 2.7, 5.2, 3.2, 1);
    fillRectM(mz, mzW, mzH, res, 8.7, 6.7, 9.3, 7.3, 1);
    fillRectM(mz, mzW, mzH, res, 0.9, 6.4, 1.6, 7.0, 1);
    maps.maze = {
      name: 'maze',
      w: mzW, h: mzH, res: res, grid: mz,
      landmarks: [[0.7, 0.7], [5.0, 0.7], [9.3, 0.7], [9.3, 7.3], [5.0, 7.3], [0.7, 7.3], [5.0, 4.9]],
      waypoints: [[2.4, 2.05], [4.1, 2.05], [5.0, 1.85], [6.0, 1.85], [8.2, 1.85], [8.2, 4.8], [8.2, 5.95], [5.9, 5.95], [4.1, 6.05], [1.85, 6.05], [1.85, 2.6]],
      start: [2.2, 2.05, 0.0],
      kidnap: [8.2, 5.8, Math.PI],
      icpPose: [5.0, 2.1, -0.15]
    };

    var keys = Object.keys(maps);
    for (var k = 0; k < keys.length; k++) {
      var m = maps[keys[k]];
      m.distField = computeDistanceField(m);
      m.freeCells = buildFreeCells(m, 0.22);
      m.logLikField = buildLogLikField(m, 0.16, 0.90, 0.10, 8.0);
    }
    return maps;
  }

  function computeDistanceField(m) {
    var w = m.w, h = m.h, n = w * h;
    var dist = new Float32Array(n);
    var INF = 1e6;
    for (var i = 0; i < n; i++) dist[i] = m.grid[i] === 1 ? 0 : INF;
    var orth = 1.0, diag = 1.41421356;
    for (var y = 0; y < h; y++) {
      for (var x = 0; x < w; x++) {
        var idx = y * w + x;
        var d = dist[idx];
        if (d === 0) continue;
        if (x > 0 && dist[idx - 1] + orth < d) d = dist[idx - 1] + orth;
        if (y > 0 && dist[idx - w] + orth < d) d = dist[idx - w] + orth;
        if (x > 0 && y > 0 && dist[idx - w - 1] + diag < d) d = dist[idx - w - 1] + diag;
        if (x < w - 1 && y > 0 && dist[idx - w + 1] + diag < d) d = dist[idx - w + 1] + diag;
        dist[idx] = d;
      }
    }
    for (var y2 = h - 1; y2 >= 0; y2--) {
      for (var x2 = w - 1; x2 >= 0; x2--) {
        var idx2 = y2 * w + x2;
        var d2 = dist[idx2];
        if (d2 === 0) continue;
        if (x2 < w - 1 && dist[idx2 + 1] + orth < d2) d2 = dist[idx2 + 1] + orth;
        if (y2 < h - 1 && dist[idx2 + w] + orth < d2) d2 = dist[idx2 + w] + orth;
        if (x2 < w - 1 && y2 < h - 1 && dist[idx2 + w + 1] + diag < d2) d2 = dist[idx2 + w + 1] + diag;
        if (x2 > 0 && y2 < h - 1 && dist[idx2 + w - 1] + diag < d2) d2 = dist[idx2 + w - 1] + diag;
        dist[idx2] = d2;
      }
    }
    for (var j = 0; j < n; j++) dist[j] = Math.min(8.0, dist[j] * m.res);
    return dist;
  }

  function buildFreeCells(m, minClear) {
    var list = [];
    for (var y = 0; y < m.h; y++) {
      for (var x = 0; x < m.w; x++) {
        var i = y * m.w + x;
        if (m.grid[i] === 0 && m.distField[i] >= minClear) {
          list.push([(x + 0.5) * m.res, (y + 0.5) * m.res]);
        }
      }
    }
    return list;
  }

  function buildLogLikField(m, sigma, zHit, zRand, maxR) {
    var n = m.w * m.h;
    var out = new Float32Array(n);
    var pRand = Math.max(1e-6, zRand / maxR);
    var normC = 1.0 / (Math.sqrt(2 * Math.PI) * sigma);
    for (var i = 0; i < n; i++) {
      var d = m.distField[i];
      var pHit = Math.exp(-0.5 * (d / sigma) * (d / sigma)) * normC;
      out[i] = Math.log(Math.max(1e-6, zHit * pHit + pRand));
    }
    return out;
  }

  function isOccupiedWorld(m, x, y) {
    var gx = Math.floor(x / m.res);
    var gy = Math.floor(y / m.res);
    if (gx < 0 || gy < 0 || gx >= m.w || gy >= m.h) return true;
    return m.grid[gy * m.w + gx] === 1;
  }

  function isPoseFree(m, x, y, r) {
    var gx0 = Math.floor((x - r) / m.res);
    var gy0 = Math.floor((y - r) / m.res);
    var gx1 = Math.floor((x + r) / m.res);
    var gy1 = Math.floor((y + r) / m.res);
    var rSq = r * r;
    for (var gy = gy0; gy <= gy1; gy++) {
      for (var gx = gx0; gx <= gx1; gx++) {
        if (gx < 0 || gy < 0 || gx >= m.w || gy >= m.h) return false;
        if (m.grid[gy * m.w + gx] !== 1) continue;
        var cx0 = gx * m.res, cx1 = cx0 + m.res;
        var cy0 = gy * m.res, cy1 = cy0 + m.res;
        var cx = Math.min(Math.max(x, cx0), cx1);
        var cy = Math.min(Math.max(y, cy0), cy1);
        if ((x - cx) * (x - cx) + (y - cy) * (y - cy) < rSq) return false;
      }
    }
    return true;
  }

  function hasLineOfSight(m, x0, y0, x1, y1) {
    var dist = Math.hypot(x1 - x0, y1 - y0);
    var steps = Math.max(2, Math.ceil(dist / (m.res * 0.5)));
    for (var i = 0; i < steps; i++) {
      var k = i / steps;
      if (isOccupiedWorld(m, x0 + (x1 - x0) * k, y0 + (y1 - y0) * k)) return false;
    }
    return true;
  }

  /* ------------------------------------------------------------------------
     2. 2D 激光射线投射与 Bresenham 直线光栅化
     ------------------------------------------------------------------------ */
  var NUM_BEAMS = 72;
  var MAX_RANGE = 8.0;
  var SCAN_ANGLES = new Float64Array(NUM_BEAMS);
  for (var bi = 0; bi < NUM_BEAMS; bi++) {
    SCAN_ANGLES[bi] = -Math.PI + (2 * Math.PI * bi) / NUM_BEAMS;
  }

  function castLidarScan(m, pose, rangeNoise, rng) {
    var ranges = new Float64Array(NUM_BEAMS);
    var x0 = pose[0], y0 = pose[1], yaw = pose[2];
    var step = 0.05;
    for (var i = 0; i < NUM_BEAMS; i++) {
      var ang = yaw + SCAN_ANGLES[i];
      var dx = Math.cos(ang), dy = Math.sin(ang);
      var hit = false;
      var d = 0.08;
      while (d < MAX_RANGE) {
        if (isOccupiedWorld(m, x0 + dx * d, y0 + dy * d)) { hit = true; break; }
        d += step;
      }
      var r = hit ? d : MAX_RANGE;
      if (hit && rangeNoise > 0) r += randn(rng) * rangeNoise;
      if (rng() < 0.02) r = MAX_RANGE;
      ranges[i] = clamp(r, 0.08, MAX_RANGE);
    }
    return ranges;
  }

  function scanToPoints(ranges, minR, maxR) {
    var pts = [];
    for (var i = 0; i < ranges.length; i++) {
      var r = ranges[i];
      if (!Number.isFinite(r) || r < minR || r >= maxR) continue;
      pts.push([r * Math.cos(SCAN_ANGLES[i]), r * Math.sin(SCAN_ANGLES[i])]);
    }
    return pts;
  }

  function bresenham(x0, y0, x1, y1, visit) {
    var dx = Math.abs(x1 - x0), dy = Math.abs(y1 - y0);
    var sx = x1 >= x0 ? 1 : -1, sy = y1 >= y0 ? 1 : -1;
    var err = dx - dy, x = x0, y = y0;
    while (true) {
      var isEnd = (x === x1 && y === y1);
      visit(x, y, isEnd);
      if (isEnd) break;
      var e2 = 2 * err;
      if (e2 > -dy) { err -= dy; x += sx; }
      if (e2 < dx) { err += dx; y += sy; }
    }
  }

  /* ------------------------------------------------------------------------
     3. 2D Point-to-Point ICP 扫描匹配引擎（纯原生 JS）
     ------------------------------------------------------------------------ */
  function robustWeight(d, kernel, delta) {
    var s = Math.max(1e-4, delta);
    if (kernel === 'none') return 1.0;
    if (kernel === 'cauchy') {
      var r = d / s;
      return 1.0 / (1.0 + r * r);
    }
    // 默认 Huber 鲁棒核
    return d <= s ? 1.0 : s / Math.max(d, 1e-12);
  }

  // 2D 加权闭式 Kabsch/SVD 求解（严格保证 proper SO(2)，det(R)=+1）
  function solveRigid2DSVD(src, tgt, weights) {
    var n = src.length;
    if (n === 0) return [0, 0, 0];
    var wSum = 0, mx = 0, my = 0, qx = 0, qy = 0;
    for (var i = 0; i < n; i++) {
      var w = weights[i];
      wSum += w;
      mx += w * src[i][0];
      my += w * src[i][1];
      qx += w * tgt[i][0];
      qy += w * tgt[i][1];
    }
    if (!Number.isFinite(wSum) || wSum <= 1e-12) return [0, 0, 0];
    mx /= wSum; my /= wSum; qx /= wSum; qy /= wSum;

    var sinAcc = 0, cosAcc = 0;
    for (var j = 0; j < n; j++) {
      var wj = weights[j];
      var px = src[j][0] - mx, py = src[j][1] - my;
      var rx = tgt[j][0] - qx, ry = tgt[j][1] - qy;
      sinAcc += wj * (px * ry - py * rx);
      cosAcc += wj * (px * rx + py * ry);
    }
    var theta = Math.atan2(sinAcc, cosAcc);
    var c = Math.cos(theta), s = Math.sin(theta);
    return [qx - (c * mx - s * my), qy - (s * mx + c * my), theta];
  }

  function runICP2D(sourcePts, targetPts, initPose, opts) {
    var maxIters = (opts && opts.maxIters) || 35;
    var maxDist = (opts && opts.maxDist) || 1.0;
    var kernel = (opts && opts.kernel) || 'huber';
    var delta = (opts && opts.delta) || 0.14;
    var tolT = 1e-4, tolR = 1e-4, tolE = 1e-5;

    var pose = [initPose[0], initPose[1], wrapAngle(initPose[2])];
    var residualHistory = [];
    var poseHistory = [pose.slice()];
    var linksHistory = [];
    var status = 'max_iterations';
    var converged = false;
    var inlierCount = 0;
    var outlierCount = sourcePts.length;
    var prevRmse = null;

    if (sourcePts.length < 4 || targetPts.length < 4) {
      return {
        pose: pose,
        rmse: Infinity,
        initRmse: Infinity,
        iterations: 0,
        converged: false,
        status: 'insufficient_correspondences',
        inlierCount: 0,
        outlierCount: sourcePts.length,
        residualHistory: [],
        poseHistory: poseHistory,
        linksHistory: [[]]
      };
    }

    for (var it = 0; it < maxIters; it++) {
      var curPts = transformPoints(sourcePts, pose);
      var srcIn = [], tgtIn = [], dists = [], links = [];
      for (var i = 0; i < curPts.length; i++) {
        var px = curPts[i][0], py = curPts[i][1];
        var bestD2 = Infinity, bestJ = -1;
        for (var j = 0; j < targetPts.length; j++) {
          var dx = px - targetPts[j][0], dy = py - targetPts[j][1];
          var d2 = dx * dx + dy * dy;
          if (d2 < bestD2) { bestD2 = d2; bestJ = j; }
        }
        var d = Math.sqrt(bestD2);
        if (bestJ >= 0 && d <= maxDist) {
          srcIn.push(curPts[i]);
          tgtIn.push(targetPts[bestJ]);
          dists.push(d);
          links.push([i, bestJ]);
        }
      }
      inlierCount = srcIn.length;
      outlierCount = sourcePts.length - inlierCount;
      if (inlierCount < 4) {
        status = 'insufficient_correspondences';
        linksHistory.push(links);
        break;
      }

      var sqAcc = 0;
      var weights = new Array(inlierCount);
      for (var k = 0; k < inlierCount; k++) {
        sqAcc += dists[k] * dists[k];
        weights[k] = robustWeight(dists[k], kernel, delta);
      }
      var currRmse = Math.sqrt(sqAcc / inlierCount);
      if (it === 0) {
        residualHistory.push(currRmse);
        linksHistory.push(links);
      }

      var deltaPose = solveRigid2DSVD(srcIn, tgtIn, weights);
      pose = composePoses(deltaPose, pose);
      poseHistory.push(pose.slice());

      // 重新计算当前内点对应残差
      var updSq = 0;
      var c = Math.cos(pose[2]), s = Math.sin(pose[2]);
      for (var u = 0; u < links.length; u++) {
        var sp = sourcePts[links[u][0]];
        var tp = targetPts[links[u][1]];
        var ux = c * sp[0] - s * sp[1] + pose[0];
        var uy = s * sp[0] + c * sp[1] + pose[1];
        var ex = ux - tp[0], ey = uy - tp[1];
        updSq += ex * ex + ey * ey;
      }
      var afterRmse = Math.sqrt(updSq / links.length);
      residualHistory.push(afterRmse);
      linksHistory.push(links);

      var dtVal = Math.hypot(deltaPose[0], deltaPose[1]);
      var drVal = Math.abs(wrapAngle(deltaPose[2]));
      var deVal = prevRmse === null ? Math.abs(currRmse - afterRmse) : Math.abs(prevRmse - afterRmse);
      prevRmse = afterRmse;

      if ((dtVal <= tolT && drVal <= tolR) || (deVal <= tolE && dtVal <= tolT * 10 && drVal <= tolR * 10)) {
        converged = true;
        status = 'converged';
        break;
      }
    }

    var finalRmse = residualHistory.length > 0 ? residualHistory[residualHistory.length - 1] : Infinity;
    var initRmse = residualHistory.length > 0 ? residualHistory[0] : Infinity;
    return {
      pose: pose,
      rmse: finalRmse,
      initRmse: initRmse,
      iterations: Math.max(0, poseHistory.length - 1),
      converged: converged,
      status: status,
      inlierCount: inlierCount,
      outlierCount: outlierCount,
      residualHistory: residualHistory,
      poseHistory: poseHistory,
      linksHistory: linksHistory
    };
  }

  /* ------------------------------------------------------------------------
     4. EKF 定位器（3×3 协方差、Joseph 稳定更新、95% 置信椭圆）
     ------------------------------------------------------------------------ */
  function matMul3(a, b) {
    var c = new Float64Array(9);
    for (var r = 0; r < 3; r++) {
      for (var k = 0; k < 3; k++) {
        var aik = a[r * 3 + k];
        c[r * 3] += aik * b[k * 3];
        c[r * 3 + 1] += aik * b[k * 3 + 1];
        c[r * 3 + 2] += aik * b[k * 3 + 2];
      }
    }
    return c;
  }

  function matT3(a) {
    return new Float64Array([a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]]);
  }

  function symCov3(p) {
    var out = new Float64Array(9);
    out[0] = Math.max(1e-7, p[0]);
    out[4] = Math.max(1e-7, p[4]);
    out[8] = Math.max(1e-7, p[8]);
    out[1] = out[3] = 0.5 * (p[1] + p[3]);
    out[2] = out[6] = 0.5 * (p[2] + p[6]);
    out[5] = out[7] = 0.5 * (p[5] + p[7]);
    return out;
  }

  function createEKF(initPose) {
    return {
      x: initPose[0], y: initPose[1], th: initPose[2],
      P: new Float64Array([0.04, 0, 0, 0, 0.04, 0, 0, 0, 0.03]),
      lastObs: []
    };
  }

  function ekfPredict(ekf, v, w, dt) {
    var ds = v * dt, dth = w * dt;
    var mid = ekf.th + 0.5 * dth;
    var c = Math.cos(mid), s = Math.sin(mid);
    ekf.x += ds * c; ekf.y += ds * s; ekf.th = wrapAngle(ekf.th + dth);

    var F = new Float64Array([1, 0, -ds * s, 0, 1, ds * c, 0, 0, 1]);
    var P = matMul3(matMul3(F, ekf.P), matT3(F));
    var mm = Math.abs(ds) + 0.04 * dt;
    var rm = Math.abs(dth) + 0.04 * dt;
    var qx = (0.16 * mm) * (0.16 * mm) + 1.5e-3 * Math.abs(ds) + 1e-4 * dt;
    var qt = (0.22 * rm + 0.06 * mm) * (0.22 * rm + 0.06 * mm) + 1e-3 * Math.abs(dth) + 1e-4 * dt;
    P[0] += qx; P[4] += qx; P[8] += qt;
    ekf.P = symCov3(P);
  }

  function ekfUpdateImu(ekf, imuYaw, imuStd) {
    var sigma = Math.max(0.004, imuStd);
    var R = sigma * sigma;
    var innov = wrapAngle(imuYaw - ekf.th);
    var S = ekf.P[8] + R;
    if (!Number.isFinite(S) || S <= 1e-12) return;
    var k0 = ekf.P[2] / S, k1 = ekf.P[5] / S, k2 = ekf.P[8] / S;
    ekf.x += k0 * innov; ekf.y += k1 * innov; ekf.th = wrapAngle(ekf.th + k2 * innov);
    var IKH = new Float64Array([1, 0, -k0, 0, 1, -k1, 0, 0, 1 - k2]);
    var Pnew = matMul3(matMul3(IKH, ekf.P), matT3(IKH));
    Pnew[0] += k0 * k0 * R; Pnew[1] += k0 * k1 * R; Pnew[2] += k0 * k2 * R;
    Pnew[3] += k1 * k0 * R; Pnew[4] += k1 * k1 * R; Pnew[5] += k1 * k2 * R;
    Pnew[6] += k2 * k0 * R; Pnew[7] += k2 * k1 * R; Pnew[8] += k2 * k2 * R;
    ekf.P = symCov3(Pnew);
  }

  function ekfUpdateLandmark(ekf, lx, ly, rMeas, bMeas, rStd, bStd) {
    var dx = lx - ekf.x, dy = ly - ekf.y;
    var q = dx * dx + dy * dy;
    if (q < 1e-6) return false;
    var sq = Math.sqrt(q);
    var i0 = rMeas - sq;
    var i1 = wrapAngle(bMeas - wrapAngle(Math.atan2(dy, dx) - ekf.th));
    var h00 = -dx / sq, h01 = -dy / sq;
    var h10 = dy / q, h11 = -dx / q, h12 = -1;
    var P = ekf.P;
    var pht00 = P[0] * h00 + P[1] * h01, pht01 = P[0] * h10 + P[1] * h11 + P[2] * h12;
    var pht10 = P[3] * h00 + P[4] * h01, pht11 = P[3] * h10 + P[4] * h11 + P[5] * h12;
    var pht20 = P[6] * h00 + P[7] * h01, pht21 = P[6] * h10 + P[7] * h11 + P[8] * h12;
    var s00 = h00 * pht00 + h01 * pht10 + rStd * rStd;
    var s01 = h00 * pht01 + h01 * pht11;
    var s11 = h10 * pht01 + h11 * pht11 + h12 * pht21 + bStd * bStd;
    var det = s00 * s11 - s01 * s01;
    if (!Number.isFinite(det) || det <= 1e-12) return false;
    var si00 = s11 / det, si01 = -s01 / det, si11 = s00 / det;
    var mahal = i0 * (si00 * i0 + si01 * i1) + i1 * (si01 * i0 + si11 * i1);
    if (!Number.isFinite(mahal) || mahal > 16.27) return false;
    var k00 = pht00 * si00 + pht01 * si01, k01 = pht00 * si01 + pht01 * si11;
    var k10 = pht10 * si00 + pht11 * si01, k11 = pht10 * si01 + pht11 * si11;
    var k20 = pht20 * si00 + pht21 * si01, k21 = pht20 * si01 + pht21 * si11;
    ekf.x += k00 * i0 + k01 * i1; ekf.y += k10 * i0 + k11 * i1; ekf.th = wrapAngle(ekf.th + k20 * i0 + k21 * i1);
    var IKH = new Float64Array([
      1 - (k00 * h00 + k01 * h10), -(k00 * h01 + k01 * h11), -(k01 * h12),
      -(k10 * h00 + k11 * h10), 1 - (k10 * h01 + k11 * h11), -(k11 * h12),
      -(k20 * h00 + k21 * h10), -(k20 * h01 + k21 * h11), 1 - (k21 * h12)
    ]);
    var Pn = matMul3(matMul3(IKH, P), matT3(IKH));
    var rr = rStd * rStd, rb = bStd * bStd;
    var ks = [[k00, k01], [k10, k11], [k20, k21]];
    for (var r = 0; r < 3; r++) {
      for (var c = 0; c < 3; c++) Pn[r * 3 + c] += ks[r][0] * rr * ks[c][0] + ks[r][1] * rb * ks[c][1];
    }
    ekf.P = symCov3(Pn);
    return true;
  }

  function getConfidenceEllipse(ekf) {
    var a = ekf.P[0], b = ekf.P[1], d = ekf.P[4];
    var tr = a + d, diff = a - d;
    var root = Math.sqrt(Math.max(0, diff * diff + 4 * b * b));
    var l1 = Math.max(1e-6, 0.5 * (tr + root));
    var l2 = Math.max(1e-6, 0.5 * (tr - root));
    var chi2 = 5.99146454710798;
    return {
      cx: ekf.x, cy: ekf.y,
      major: Math.sqrt(chi2 * l1),
      minor: Math.sqrt(chi2 * l2),
      angle: 0.5 * Math.atan2(2 * b, diff)
    };
  }

  /* ------------------------------------------------------------------------
     5. AMCL 粒子滤波器
     ------------------------------------------------------------------------ */
  function createAMCL(m, count, initPose, rng) {
    var n = Math.max(50, count);
    var amcl = {
      n: n, x: new Float64Array(n), y: new Float64Array(n), th: new Float64Array(n), w: new Float64Array(n),
      wSlow: 0, wFast: 0, neff: n, meanHitProb: 1.0, injected: 0,
      est: [initPose[0], initPose[1], initPose[2]]
    };
    for (var i = 0; i < n; i++) {
      amcl.x[i] = clamp(initPose[0] + randn(rng) * 0.22, 0.2, m.w * m.res - 0.2);
      amcl.y[i] = clamp(initPose[1] + randn(rng) * 0.22, 0.2, m.h * m.res - 0.2);
      amcl.th[i] = wrapAngle(initPose[2] + randn(rng) * 0.14);
      amcl.w[i] = 1 / n;
    }
    return amcl;
  }

  function amclPredict(amcl, v, w, dt, rng) {
    var ds = v * dt, dth = w * dt;
    if (Math.abs(ds) < 1e-8 && Math.abs(dth) < 1e-8) return;
    var r1 = 0.5 * dth, r2 = 0.5 * dth;
    var sR1 = Math.sqrt(Math.max(1e-7, 0.15 * r1 * r1 + 0.08 * ds * ds));
    var sTr = Math.sqrt(Math.max(1e-7, 0.15 * ds * ds + 0.08 * (r1 * r1 + r2 * r2)));
    var sR2 = Math.sqrt(Math.max(1e-7, 0.15 * r2 * r2 + 0.08 * ds * ds));
    for (var i = 0; i < amcl.n; i++) {
      var r1h = r1 + randn(rng) * sR1;
      var trh = ds + randn(rng) * sTr;
      var r2h = r2 + randn(rng) * sR2;
      var th = amcl.th[i];
      amcl.x[i] += trh * Math.cos(th + r1h);
      amcl.y[i] += trh * Math.sin(th + r1h);
      amcl.th[i] = wrapAngle(th + r1h + r2h);
    }
  }

  function amclUpdate(amcl, m, ranges, rng) {
    var n = amcl.n;
    var validIdx = [];
    for (var b = 0; b < NUM_BEAMS; b += 2) {
      if (ranges[b] >= 0.08 && ranges[b] < MAX_RANGE - 0.01) validIdx.push(b);
    }
    if (validIdx.length === 0) return;

    var logLik = new Float64Array(n);
    var meanLogP = new Float64Array(n);
    var scale = Math.min(1.0, 18.0 / validIdx.length);
    var logPRand = Math.log(Math.max(1e-6, 0.10 / MAX_RANGE));
    var bestMeanIdx = 0, bestMeanVal = -1e9;

    for (var i = 0; i < n; i++) {
      var px = amcl.x[i], py = amcl.y[i], pth = amcl.th[i], sum = 0;
      for (var k = 0; k < validIdx.length; k++) {
        var bi = validIdx[k], ang = pth + SCAN_ANGLES[bi], r = ranges[bi];
        var gx = Math.floor((px + r * Math.cos(ang)) / m.res);
        var gy = Math.floor((py + r * Math.sin(ang)) / m.res);
        sum += (gx < 0 || gy < 0 || gx >= m.w || gy >= m.h) ? logPRand : m.logLikField[gy * m.w + gx];
      }
      var mlp = sum / validIdx.length;
      meanLogP[i] = mlp;
      var ll = sum * scale;
      if (isOccupiedWorld(m, px, py)) ll -= 10.0;
      logLik[i] = ll;
      if (mlp > bestMeanVal) { bestMeanVal = mlp; bestMeanIdx = i; }
    }

    var bpx = amcl.x[bestMeanIdx], bpy = amcl.y[bestMeanIdx], bpth = amcl.th[bestMeanIdx], hitSum = 0;
    for (var k2 = 0; k2 < validIdx.length; k2++) {
      var bi2 = validIdx[k2], a2 = bpth + SCAN_ANGLES[bi2], r2 = ranges[bi2];
      var gx2 = Math.floor((bpx + r2 * Math.cos(a2)) / m.res);
      var gy2 = Math.floor((bpy + r2 * Math.sin(a2)) / m.res);
      var d = (gx2 < 0 || gy2 < 0 || gx2 >= m.w || gy2 >= m.h) ? MAX_RANGE : m.distField[gy2 * m.w + gx2];
      hitSum += Math.exp(-0.5 * (d / 0.16) * (d / 0.16));
    }
    var mhp = hitSum / validIdx.length;
    amcl.meanHitProb = mhp;

    var wAvg = 0;
    for (var i2 = 0; i2 < n; i2++) wAvg += Math.exp(clamp(meanLogP[i2], -20, 2));
    wAvg /= n;
    if (amcl.wSlow <= 1e-12) { amcl.wSlow = wAvg; amcl.wFast = wAvg; }
    else { amcl.wSlow += 0.005 * (wAvg - amcl.wSlow); amcl.wFast += 0.20 * (wAvg - amcl.wFast); }

    var maxLog = -1e9, logW = new Float64Array(n);
    for (var i3 = 0; i3 < n; i3++) {
      var prior = amcl.w[i3] > 0 && Number.isFinite(amcl.w[i3]) ? amcl.w[i3] : 1 / n;
      var lw = Math.log(Math.max(prior, 1e-300)) + logLik[i3];
      logW[i3] = lw;
      if (lw > maxLog) maxLog = lw;
    }
    var wSum = 0;
    for (var i4 = 0; i4 < n; i4++) {
      var nw = Math.exp(clamp(logW[i4] - maxLog, -700, 0));
      amcl.w[i4] = nw; wSum += nw;
    }
    if (!Number.isFinite(wSum) || wSum <= 0) {
      for (var i5 = 0; i5 < n; i5++) amcl.w[i5] = 1 / n;
    } else {
      for (var i6 = 0; i6 < n; i6++) amcl.w[i6] /= wSum;
    }
    var sqSum = 0;
    for (var i7 = 0; i7 < n; i7++) sqSum += amcl.w[i7] * amcl.w[i7];
    var neff = sqSum > 0 ? 1 / sqSum : 0;
    amcl.neff = neff;

    var pInj = 0;
    if (amcl.wSlow > 1e-9 && mhp < 0.78) {
      var drop = 1 - amcl.wFast / amcl.wSlow;
      if (drop > 0.35) pInj = Math.max(pInj, (drop - 0.10) * 0.65);
    }
    if (mhp < 0.68) pInj = Math.max(pInj, 0.20 + 0.35 * ((0.68 - mhp) / 0.68));
    pInj = clamp(pInj, 0, 0.50);

    var injected = 0;
    if (pInj > 0.01 || neff < 0.55 * n) {
      var eliteCount = Math.max(1, Math.floor(n * 0.05));
      var order = [];
      for (var idx = 0; idx < n; idx++) order.push(idx);
      order.sort(function (a, b) { return amcl.w[b] - amcl.w[a]; });
      var eliteX = [], eliteY = [], eliteT = [];
      for (var e = 0; e < eliteCount; e++) {
        eliteX.push(amcl.x[order[e]]); eliteY.push(amcl.y[order[e]]); eliteT.push(amcl.th[order[e]]);
      }
      var nx = new Float64Array(n), ny = new Float64Array(n), nt = new Float64Array(n);
      var cdf = new Float64Array(n), acc = 0;
      for (var c = 0; c < n; c++) { acc += amcl.w[c]; cdf[c] = acc; }
      cdf[n - 1] = 1.0;
      var step = 1 / n, r0 = rng() * step, ptr = 0;
      for (var j = 0; j < n; j++) {
        var u = r0 + j * step;
        while (ptr < n - 1 && u > cdf[ptr]) ptr++;
        nx[j] = amcl.x[ptr]; ny[j] = amcl.y[ptr]; nt[j] = amcl.th[ptr];
      }
      if (pInj > 0.01 && m.freeCells.length > 0) {
        injected = Math.min(n - eliteCount, Math.max(1, Math.round(n * pInj)));
        for (var e2 = 0; e2 < eliteCount; e2++) { nx[e2] = eliteX[e2]; ny[e2] = eliteY[e2]; nt[e2] = eliteT[e2]; }
        for (var q = n - injected; q < n; q++) {
          var fc = m.freeCells[Math.floor(rng() * m.freeCells.length)];
          nx[q] = fc[0] + (rng() - 0.5) * m.res;
          ny[q] = fc[1] + (rng() - 0.5) * m.res;
          nt[q] = (rng() * 2 - 1) * Math.PI;
        }
      }
      amcl.x = nx; amcl.y = ny; amcl.th = nt;
      for (var fw = 0; fw < n; fw++) amcl.w[fw] = step;
    }
    amcl.injected = injected;
    amcl.est = computeAmclEstimate(amcl);
  }

  function computeAmclEstimate(amcl) {
    var n = amcl.n, anchorIdx = 0, maxW = -1;
    for (var i = 0; i < n; i++) {
      if (amcl.w[i] > maxW) { maxW = amcl.w[i]; anchorIdx = i; }
    }
    var ax = amcl.x[anchorIdx], ay = amcl.y[anchorIdx];
    if (maxW <= 1.5 / n && n >= 20) {
      var bins = Object.create(null), bestKey = null, bestCnt = -1;
      for (var k = 0; k < n; k++) {
        var key = Math.floor(amcl.x[k] / 0.8) + ',' + Math.floor(amcl.y[k] / 0.8);
        var val = (bins[key] || 0) + 1;
        bins[key] = val;
        if (val > bestCnt) { bestCnt = val; bestKey = key; }
      }
      var sx = 0, sy = 0, cnt = 0;
      for (var k2 = 0; k2 < n; k2++) {
        if (Math.floor(amcl.x[k2] / 0.8) + ',' + Math.floor(amcl.y[k2] / 0.8) === bestKey) {
          sx += amcl.x[k2]; sy += amcl.y[k2]; cnt++;
        }
      }
      if (cnt > 0) { ax = sx / cnt; ay = sy / cnt; }
    }
    var wSum = 0, ex = 0, ey = 0, esin = 0, ecos = 0;
    for (var j = 0; j < n; j++) {
      var d2 = (amcl.x[j] - ax) * (amcl.x[j] - ax) + (amcl.y[j] - ay) * (amcl.y[j] - ay);
      if (d2 <= 1.44) {
        wSum += amcl.w[j]; ex += amcl.w[j] * amcl.x[j]; ey += amcl.w[j] * amcl.y[j];
        esin += amcl.w[j] * Math.sin(amcl.th[j]); ecos += amcl.w[j] * Math.cos(amcl.th[j]);
      }
    }
    if (wSum > 0.15) return [ex / wSum, ey / wSum, wrapAngle(Math.atan2(esin, ecos))];
    ex = 0; ey = 0; esin = 0; ecos = 0;
    for (var j2 = 0; j2 < n; j2++) {
      ex += amcl.w[j2] * amcl.x[j2]; ey += amcl.w[j2] * amcl.y[j2];
      esin += amcl.w[j2] * Math.sin(amcl.th[j2]); ecos += amcl.w[j2] * Math.cos(amcl.th[j2]);
    }
    return [ex, ey, wrapAngle(Math.atan2(esin, ecos))];
  }

  /* ------------------------------------------------------------------------
     6. Log-Odds 建图器
     ------------------------------------------------------------------------ */
  function createMapper(m) {
    return { w: m.w, h: m.h, res: m.res, lo: new Float32Array(m.w * m.h), frames: 0, coverage: 0, iou: 0, acc: 0 };
  }

  function updateMapper(mapper, pose, ranges) {
    var gx0 = Math.floor(pose[0] / mapper.res), gy0 = Math.floor(pose[1] / mapper.res);
    var w = mapper.w, h = mapper.h, lo = mapper.lo;
    for (var b = 0; b < NUM_BEAMS; b++) {
      var r = ranges[b];
      if (!Number.isFinite(r) || r < 0.05) continue;
      var isHit = r < MAX_RANGE - 0.01;
      var traceR = isHit ? r : MAX_RANGE;
      var ang = pose[2] + SCAN_ANGLES[b];
      var gx1 = Math.floor((pose[0] + traceR * Math.cos(ang)) / mapper.res);
      var gy1 = Math.floor((pose[1] + traceR * Math.sin(ang)) / mapper.res);
      bresenham(gx0, gy0, gx1, gy1, function (cx, cy, isEnd) {
        if (cx < 0 || cy < 0 || cx >= w || cy >= h) return;
        var idx = cy * w + cx;
        lo[idx] = clamp(lo[idx] + (isEnd && isHit ? 1.05 : -0.35), -5.0, 5.0);
      });
    }
    mapper.frames++;
  }

  function evalMapper(mapper, gtGrid) {
    var n = mapper.w * mapper.h, known = 0, tp = 0, fp = 0, fn = 0, correct = 0;
    for (var i = 0; i < n; i++) {
      var p = 1 / (1 + Math.exp(-clamp(mapper.lo[i], -20, 20)));
      var isOcc = p >= 0.62, isFree = p <= 0.38;
      if (!isOcc && !isFree) continue;
      known++;
      var gt = gtGrid[i] === 1;
      if (isOcc === gt) correct++;
      if (isOcc && gt) tp++;
      else if (isOcc && !gt) fp++;
      else if (!isOcc && gt) fn++;
    }
    mapper.coverage = known / n;
    mapper.acc = known > 0 ? correct / known : 0;
    mapper.iou = (tp + fp + fn) > 0 ? tp / (tp + fp + fn) : 0;
  }

  /* ------------------------------------------------------------------------
     7. 应用状态、DOM 引用与 ICP 场景构建
     ------------------------------------------------------------------------ */
  var MAPS = buildMaps();
  var state = {
    mode: 'amcl',       // amcl | ekf | mapping | icp
    mapName: 'living_room',
    running: true,
    manualDrive: false,
    showTruthWall: false,
    showIcpOverlay: false,
    odomNoiseScale: 1.0,
    imuNoise: 0.04,
    lidarNoise: 0.03,
    particleCount: 300,
    simSpeed: 1.0,
    stepCount: 0,
    kidnapAtStep: -1,
    kidnapRipple: 0,
    recoverySteps: null,
    recoveryStreak: 0,
    keys: { up: false, down: false, left: false, right: false },
    rng: createRng(42),
    // ICP 专属交互参数
    icpYawDeg: 28,
    icpTransM: 0.24,
    icpOutlierRatio: 0.15,
    icpMaxDist: 1.0,
    icpKernel: 'huber',
    icpShowLinks: true,
    icpAnimIter: 0,
    icpAnimTick: 0
  };

  var sim = null;
  var ekf = null;
  var amcl = null;
  var mapper = null;
  var liveIcp = null;      // 实时帧间 ICP 叠加结果
  var icpLab = null;       // 独立 ICP 模式数据
  var history = { amclErr: [], neffRatio: [], odomErr: [], ekfErr: [], cov: [], iou: [], kidnapMarks: [] };
  var MAX_HIST = 200;

  var simCanvas = document.getElementById('simCanvas');
  var chartCanvas = document.getElementById('chartCanvas');
  var icpChartCanvas = document.getElementById('icpChartCanvas');
  var icpChartCard = document.getElementById('icpChartCard');
  var icpOverlayMeta = document.getElementById('icpOverlayMeta');
  var statusBadge = document.getElementById('statusBadge');
  var modeDesc = document.getElementById('modeDesc');
  var legendBar = document.getElementById('legendBar');
  var chartTitle = document.getElementById('chartTitle');
  var chartLegend = document.getElementById('chartLegend');
  var mappingControls = document.getElementById('mappingControls');
  var icpControls = document.getElementById('icpControls');
  var paramSlidersCard = document.getElementById('paramSlidersCard');
  var groupParticles = document.getElementById('groupParticles');
  var btnKidnap = document.getElementById('btnKidnap');
  var btnPlayPause = document.getElementById('btnPlayPause');
  var algoTip = document.getElementById('algoTip');
  var chkIcpOverlay = document.getElementById('chkIcpOverlay');
  var icpSwitchWrap = document.getElementById('icpSwitchWrap');
  var langLabel = document.getElementById('langLabel');
  var themeIcon = document.getElementById('themeIcon');

  function rebuildIcpLab() {
    var m = MAPS[state.mapName];
    var rng = createRng(9017 + state.mapName.length * 97 + Math.round(state.icpYawDeg * 3));
    var centerPose = m.icpPose || m.start;
    var ranges = castLidarScan(m, centerPose, Math.max(0.005, state.lidarNoise * 0.35), rng);
    var tgtLocal = scanToPoints(ranges, 0.08, MAX_RANGE - 0.02);
    var yawRad = (state.icpYawDeg * Math.PI) / 180;
    var dx = state.icpTransM * 0.80;
    var dy = -state.icpTransM * 0.60;
    var misalign = [dx, dy, yawRad];
    var srcClean = transformPoints(tgtLocal, misalign);

    // 局部外点杂波噪声（模拟动态障碍/玻璃反光）
    var nOut = Math.round(srcClean.length * state.icpOutlierRatio);
    var srcPts = srcClean.slice();
    var outlierFlags = new Array(srcClean.length);
    for (var fi = 0; fi < srcClean.length; fi++) outlierFlags[fi] = false;
    for (var oi = 0; oi < nOut; oi++) {
      srcPts.push([1.8 + randn(rng) * 0.32, 1.3 + randn(rng) * 0.32]);
      outlierFlags.push(true);
    }

    var result = runICP2D(srcPts, tgtLocal, [0, 0, 0], {
      maxIters: 35,
      maxDist: state.icpMaxDist,
      kernel: state.icpKernel,
      delta: 0.14
    });

    icpLab = {
      map: m,
      centerPose: centerPose,
      targetLocal: tgtLocal,
      sourceLocal: srcPts,
      outlierFlags: outlierFlags,
      cleanCount: srcClean.length,
      result: result
    };
    state.icpAnimIter = 0;
    state.icpAnimTick = 0;
  }

  function updateLiveIcp(prevWorldPts, currLocalPts, prevWorldPose, relOdom) {
    if (!prevWorldPts || prevWorldPts.length < 6 || currLocalPts.length < 6) {
      liveIcp = null;
      return;
    }
    var initWorld = composePoses(prevWorldPose, relOdom);
    var res = runICP2D(currLocalPts, prevWorldPts, initWorld, {
      maxIters: 24,
      maxDist: state.icpMaxDist,
      kernel: state.icpKernel,
      delta: 0.14
    });
    liveIcp = {
      targetWorld: prevWorldPts,
      sourceLocal: currLocalPts,
      initWorld: initWorld,
      result: res
    };
  }

  function initSimulation(keepSeed) {
    var m = MAPS[state.mapName];
    state.rng = createRng(keepSeed ? 2026 : (Math.floor(Math.random() * 1e6) + 7));
    sim = {
      map: m,
      truePose: m.start.slice(),
      odomPose: m.start.slice(),
      prevPose: m.start.slice(),
      prevOdomPose: m.start.slice(),
      wpIdx: 0,
      lastRanges: new Float64Array(NUM_BEAMS),
      prevScanWorld: [],
      trueTrail: [[m.start[0], m.start[1]]],
      odomTrail: [[m.start[0], m.start[1]]],
      ekfTrail: [[m.start[0], m.start[1]]],
      amclTrail: [[m.start[0], m.start[1]]]
    };
    ekf = createEKF(m.start);
    amcl = createAMCL(m, state.particleCount, m.start, state.rng);
    mapper = createMapper(m);
    sim.lastRanges = castLidarScan(m, sim.truePose, state.lidarNoise, state.rng);
    sim.prevScanWorld = transformPoints(scanToPoints(sim.lastRanges, 0.08, MAX_RANGE - 0.02), sim.truePose);
    updateMapper(mapper, sim.truePose, sim.lastRanges);
    evalMapper(mapper, m.grid);
    liveIcp = null;
    rebuildIcpLab();

    state.stepCount = 0;
    state.kidnapAtStep = -1;
    state.kidnapRipple = 0;
    state.recoverySteps = null;
    state.recoveryStreak = 0;
    history = { amclErr: [], neffRatio: [], odomErr: [], ekfErr: [], cov: [], iou: [], kidnapMarks: [] };
    updateModeUI();
    updateTelemetry();
    render();
  }

  function triggerKidnap() {
    var m = sim.map;
    var distToPreset = Math.hypot(sim.truePose[0] - m.kidnap[0], sim.truePose[1] - m.kidnap[1]);
    var target = m.kidnap;
    if (distToPreset < 2.2 && m.freeCells.length > 0) {
      for (var tries = 0; tries < 40; tries++) {
        var c = m.freeCells[Math.floor(state.rng() * m.freeCells.length)];
        if (Math.hypot(c[0] - sim.truePose[0], c[1] - sim.truePose[1]) > 4.0) {
          target = [c[0], c[1], (state.rng() * 2 - 1) * Math.PI];
          break;
        }
      }
    }
    sim.truePose = target.slice();
    var bestWp = 0, bestD = 1e9;
    for (var i = 0; i < m.waypoints.length; i++) {
      var wp = m.waypoints[i];
      if (!hasLineOfSight(m, target[0], target[1], wp[0], wp[1])) continue;
      var d = Math.hypot(wp[0] - target[0], wp[1] - target[1]);
      if (d < bestD) { bestD = d; bestWp = i; }
    }
    sim.wpIdx = bestWp;
    sim.lastRanges = castLidarScan(m, sim.truePose, state.lidarNoise, state.rng);
    state.kidnapAtStep = state.stepCount;
    state.kidnapRipple = 1.0;
    state.recoverySteps = null;
    state.recoveryStreak = 0;
    history.kidnapMarks.push(history.amclErr.length);
    if (history.kidnapMarks.length > 6) history.kidnapMarks.shift();
    if (!state.running) render();
    updateTelemetry();
  }

  function computeControl() {
    if (state.mode === 'mapping' && state.manualDrive) {
      var v = 0, w = 0;
      if (state.keys.up) v += 0.95;
      if (state.keys.down) v -= 0.65;
      if (state.keys.left) w -= 1.85;
      if (state.keys.right) w += 1.85;
      return [v, w];
    }
    if (state.kidnapAtStep >= 0 && state.stepCount - state.kidnapAtStep < 12) return [0.25, 0.95];
    var m = sim.map;
    var wp = m.waypoints[sim.wpIdx];
    var dx = wp[0] - sim.truePose[0], dy = wp[1] - sim.truePose[1];
    if (Math.hypot(dx, dy) < 0.45) {
      sim.wpIdx = (sim.wpIdx + 1) % m.waypoints.length;
      wp = m.waypoints[sim.wpIdx];
      dx = wp[0] - sim.truePose[0]; dy = wp[1] - sim.truePose[1];
    }
    var err = wrapAngle(Math.atan2(dy, dx) - sim.truePose[2]);
    var omega = clamp(2.4 * err, -1.8, 1.8);
    var vCmd = Math.abs(err) < 1.1 ? 0.72 * Math.max(0.12, Math.cos(Math.min(Math.abs(err), Math.PI * 0.5))) : 0.08;
    return [vCmd, omega];
  }

  function pushHist(arr, val) {
    arr.push(val);
    if (arr.length > MAX_HIST) arr.shift();
  }

  function stepSimulation() {
    if (state.mode === 'icp') {
      if (icpLab && state.icpAnimIter < icpLab.result.iterations) {
        state.icpAnimTick++;
        if (state.icpAnimTick >= 2) {
          state.icpAnimIter++;
          state.icpAnimTick = 0;
        }
      }
      updateTelemetry();
      return;
    }

    var m = sim.map;
    var dt = 0.1;
    var cmd = computeControl();
    var v = cmd[0], w = cmd[1];

    var prevPose = sim.truePose.slice();
    var prevOdom = sim.odomPose.slice();
    var x = prevPose[0], y = prevPose[1], th = prevPose[2];
    var dth = (w + randn(state.rng) * 0.025) * dt;
    var mid = th + 0.5 * dth;
    var actualV = v + (Math.abs(v) > 1e-4 ? randn(state.rng) * 0.02 : 0);
    var nx = x + actualV * Math.cos(mid) * dt;
    var ny = y + actualV * Math.sin(mid) * dt;

    var r = 0.22;
    if (!isPoseFree(m, nx, ny, r)) {
      if (isPoseFree(m, nx, y, r)) ny = y;
      else if (isPoseFree(m, x, ny, r)) nx = x;
      else { nx = x; ny = y; }
    }
    var realDs = Math.hypot(nx - x, ny - y);
    if (v < 0) realDs = -realDs;
    sim.truePose = [nx, ny, wrapAngle(th + dth)];

    var ns = state.odomNoiseScale;
    var odomDs = realDs, odomDth = dth;
    if (Math.abs(realDs) > 1e-6 || Math.abs(dth) > 1e-6) {
      odomDs = realDs * (1 + 0.08 * ns) + randn(state.rng) * 0.025 * ns * Math.max(Math.abs(realDs), 0.02);
      odomDth = dth + 0.055 * ns * dt + randn(state.rng) * 0.035 * ns * Math.max(Math.abs(dth), 0.02);
    }
    var odomV = odomDs / dt, odomW = odomDth / dt;
    var oMid = prevOdom[2] + 0.5 * odomDth;
    sim.odomPose = [
      prevOdom[0] + odomDs * Math.cos(oMid),
      prevOdom[1] + odomDs * Math.sin(oMid),
      wrapAngle(prevOdom[2] + odomDth)
    ];
    var imuYaw = wrapAngle(sim.truePose[2] + randn(state.rng) * state.imuNoise);

    var ranges = castLidarScan(m, sim.truePose, state.lidarNoise, state.rng);
    var currLocalPts = scanToPoints(ranges, 0.08, MAX_RANGE - 0.02);
    if (state.showIcpOverlay) {
      var relOdom = composePoses(inversePose(prevOdom), sim.odomPose);
      updateLiveIcp(sim.prevScanWorld, currLocalPts, prevPose, relOdom);
    }
    sim.lastRanges = ranges;
    sim.prevScanWorld = transformPoints(currLocalPts, sim.truePose);
    sim.prevPose = prevPose;
    sim.prevOdomPose = prevOdom;

    ekfPredict(ekf, odomV, odomW, dt);
    ekfUpdateImu(ekf, imuYaw, state.imuNoise);
    ekf.lastObs = [];
    if (state.stepCount % 2 === 0) {
      for (var li = 0; li < m.landmarks.length; li++) {
        var lm = m.landmarks[li];
        var ldx = lm[0] - sim.truePose[0], ldy = lm[1] - sim.truePose[1];
        var ld = Math.hypot(ldx, ldy);
        if (ld > 6.5 || ld < 0.1) continue;
        var rm = Math.max(0.05, ld + randn(state.rng) * 0.06);
        var bm = wrapAngle(Math.atan2(ldy, ldx) - sim.truePose[2] + randn(state.rng) * 0.03);
        if (ekfUpdateLandmark(ekf, lm[0], lm[1], rm, bm, 0.06, 0.03)) ekf.lastObs.push(lm);
      }
    }

    amclPredict(amcl, odomV, odomW, dt, state.rng);
    amclUpdate(amcl, m, ranges, state.rng);

    updateMapper(mapper, sim.truePose, ranges);
    if (state.stepCount % 3 === 0) evalMapper(mapper, m.grid);

    var tlen = sim.trueTrail.length;
    if (Math.hypot(sim.truePose[0] - sim.trueTrail[tlen - 1][0], sim.truePose[1] - sim.trueTrail[tlen - 1][1]) > 0.08) {
      sim.trueTrail.push([sim.truePose[0], sim.truePose[1]]);
      sim.odomTrail.push([sim.odomPose[0], sim.odomPose[1]]);
      sim.ekfTrail.push([ekf.x, ekf.y]);
      sim.amclTrail.push([amcl.est[0], amcl.est[1]]);
      if (sim.trueTrail.length > 260) {
        sim.trueTrail.shift(); sim.odomTrail.shift(); sim.ekfTrail.shift(); sim.amclTrail.shift();
      }
    }

    pushHist(history.amclErr, Math.hypot(amcl.est[0] - sim.truePose[0], amcl.est[1] - sim.truePose[1]));
    pushHist(history.neffRatio, amcl.neff / amcl.n);
    pushHist(history.odomErr, Math.hypot(sim.odomPose[0] - sim.truePose[0], sim.odomPose[1] - sim.truePose[1]));
    pushHist(history.ekfErr, Math.hypot(ekf.x - sim.truePose[0], ekf.y - sim.truePose[1]));
    pushHist(history.cov, mapper.coverage);
    pushHist(history.iou, mapper.iou);

    if (state.kidnapAtStep >= 0 && state.recoverySteps === null) {
      var aErr = Math.hypot(amcl.est[0] - sim.truePose[0], amcl.est[1] - sim.truePose[1]);
      var yawErrDeg = Math.abs((wrapAngle(amcl.est[2] - sim.truePose[2]) * 180) / Math.PI);
      if (aErr <= 0.60 && yawErrDeg <= 30) {
        state.recoveryStreak++;
        if (state.recoveryStreak >= 3) state.recoverySteps = state.stepCount - state.kidnapAtStep;
      } else {
        state.recoveryStreak = 0;
      }
    }
    if (state.kidnapRipple > 0) state.kidnapRipple = Math.max(0, state.kidnapRipple - 0.05);
    state.stepCount++;
    updateTelemetry();
  }

  /* ------------------------------------------------------------------------
     8. Canvas 渲染引擎（主画布 + 实时双曲线 + ICP 收敛曲线）
     ------------------------------------------------------------------------ */
  function themeColors() {
    var light = document.documentElement.getAttribute('data-theme') === 'light';
    return light ? {
      bg: '#f8fafc', wall: '#1e293b', wallFade: 'rgba(30, 41, 59, 0.14)',
      grid: 'rgba(15, 39, 68, 0.06)', truth: '#059669', amcl: '#0284c7', ekf: '#2563eb',
      odom: '#64748b', ray: 'rgba(14, 116, 144, 0.20)', hit: '#0e7490',
      landmark: '#d97706', particle: 'rgba(2, 132, 199, 0.65)', particleLow: 'rgba(225, 29, 72, 0.72)',
      icpTarget: '#059669', icpSource: '#d97706', icpAligned: '#0284c7', icpOutlier: '#e11d48',
      icpLink: 'rgba(100, 116, 139, 0.35)', text: '#334155', axis: 'rgba(15, 39, 68, 0.14)'
    } : {
      bg: '#09101a', wall: '#2b3e55', wallFade: 'rgba(148, 163, 184, 0.16)',
      grid: 'rgba(148, 184, 218, 0.055)', truth: '#34d399', amcl: '#22d3ee', ekf: '#38bdf8',
      odom: '#94a3b8', ray: 'rgba(34, 211, 238, 0.16)', hit: '#34d399',
      landmark: '#fbbf24', particle: 'rgba(56, 189, 248, 0.68)', particleLow: 'rgba(244, 63, 94, 0.78)',
      icpTarget: '#34d399', icpSource: '#f59e0b', icpAligned: '#22d3ee', icpOutlier: '#f43f5e',
      icpLink: 'rgba(148, 163, 184, 0.32)', text: '#93a8bf', axis: 'rgba(148, 184, 218, 0.16)'
    };
  }

  function fitCanvas(canvas, aspectH) {
    var rect = canvas.getBoundingClientRect();
    var w = Math.max(240, Math.floor(rect.width));
    var h = aspectH ? aspectH : Math.max(180, Math.floor(rect.height || (w * 2) / 3));
    var dpr = Math.min(window.devicePixelRatio || 1, 2);
    if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {
      canvas.width = Math.floor(w * dpr);
      canvas.height = Math.floor(h * dpr);
    }
    var ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx: ctx, w: w, h: h };
  }

  function drawRobot(ctx, tx, ty, scale, pose, color, dashed) {
    var px = tx(pose[0]), py = ty(pose[1]);
    var rad = Math.max(6, 0.23 * scale);
    ctx.save();
    ctx.translate(px, py);
    ctx.rotate(pose[2]);
    ctx.beginPath(); ctx.arc(0, 0, rad, 0, Math.PI * 2);
    ctx.fillStyle = dashed ? 'transparent' : color;
    ctx.globalAlpha = dashed ? 0.85 : 0.22;
    ctx.fill();
    ctx.globalAlpha = 1;
    ctx.lineWidth = 2.1; ctx.strokeStyle = color;
    if (dashed) ctx.setLineDash([4, 3]);
    ctx.stroke(); ctx.setLineDash([]);
    ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(rad * 1.45, 0);
    ctx.lineWidth = 2.2; ctx.stroke();
    ctx.restore();
  }

  function drawTrail(ctx, tx, ty, trail, color, dashed, width) {
    if (trail.length < 2) return;
    ctx.save();
    ctx.strokeStyle = color; ctx.lineWidth = width || 2;
    if (dashed) ctx.setLineDash([6, 5]);
    ctx.beginPath();
    ctx.moveTo(tx(trail[0][0]), ty(trail[0][1]));
    for (var i = 1; i < trail.length; i++) ctx.lineTo(tx(trail[i][0]), ty(trail[i][1]));
    ctx.stroke();
    ctx.restore();
  }

  function drawIcpPointsOverlay(ctx, tx, ty, targetPts, initSrcPts, alignedPts, links, outlierFlags, c, showLinks) {
    // 最近邻对应连线
    if (showLinks && links && links.length > 0) {
      ctx.save();
      ctx.strokeStyle = c.icpLink;
      ctx.lineWidth = 1;
      for (var k = 0; k < links.length; k++) {
        var si = links[k][0], ti = links[k][1];
        if (!alignedPts[si] || !targetPts[ti]) continue;
        ctx.beginPath();
        ctx.moveTo(tx(alignedPts[si][0]), ty(alignedPts[si][1]));
        ctx.lineTo(tx(targetPts[ti][0]), ty(targetPts[ti][1]));
        ctx.stroke();
      }
      ctx.restore();
    }
    // 目标点云（翠绿圆环）
    ctx.fillStyle = c.icpTarget;
    for (var ti2 = 0; ti2 < targetPts.length; ti2++) {
      ctx.beginPath();
      ctx.arc(tx(targetPts[ti2][0]), ty(targetPts[ti2][1]), 3.1, 0, Math.PI * 2);
      ctx.fill();
    }
    // 初始源点云（淡琥珀）
    ctx.save();
    ctx.globalAlpha = 0.55;
    for (var si2 = 0; si2 < initSrcPts.length; si2++) {
      ctx.fillStyle = (outlierFlags && outlierFlags[si2]) ? c.icpOutlier : c.icpSource;
      ctx.beginPath();
      ctx.arc(tx(initSrcPts[si2][0]), ty(initSrcPts[si2][1]), 2.6, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();
    // 配准后点云（青色实心 / 外点玫红叉点）
    for (var ai = 0; ai < alignedPts.length; ai++) {
      var isOut = outlierFlags && outlierFlags[ai];
      ctx.fillStyle = isOut ? c.icpOutlier : c.icpAligned;
      ctx.beginPath();
      ctx.arc(tx(alignedPts[ai][0]), ty(alignedPts[ai][1]), isOut ? 3.2 : 2.9, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  function renderIcpCurveOnCanvas(canvas, res, activeIter, c) {
    var fit = fitCanvas(canvas, 134);
    var ctx = fit.ctx, W = fit.w, H = fit.h;
    ctx.clearRect(0, 0, W, H);
    var padL = 48, padR = 14, padT = 14, padB = 22;
    var pw = W - padL - padR, ph = H - padT - padB;

    ctx.strokeStyle = c.axis; ctx.lineWidth = 1;
    for (var g = 0; g <= 2; g++) {
      var gy = padT + (ph * g) / 2;
      ctx.beginPath(); ctx.moveTo(padL, gy); ctx.lineTo(W - padR, gy); ctx.stroke();
    }
    var hist = (res && res.residualHistory) ? res.residualHistory : [];
    if (hist.length === 0) return;
    var maxE = Math.max(0.08, hist[0] * 1.15);
    for (var i = 0; i < hist.length; i++) if (hist[i] * 1.1 > maxE) maxE = hist[i] * 1.1;

    ctx.font = '11px ui-monospace, Consolas, monospace';
    ctx.fillStyle = c.text;
    ctx.textAlign = 'right';
    ctx.fillText(maxE.toFixed(2) + 'm', padL - 6, padT + 9);
    ctx.fillText('0.00m', padL - 6, padT + ph + 3);
    ctx.textAlign = 'center';
    var maxX = Math.max(1, hist.length - 1);
    ctx.fillText('0', padL, H - 5);
    ctx.fillText('iter ' + maxX, padL + pw - 16, H - 5);

    // 初始 RMSE 参考虚线
    ctx.save();
    ctx.strokeStyle = 'rgba(245, 158, 11, 0.55)';
    ctx.setLineDash([4, 4]);
    var y0 = padT + ph - clamp(hist[0] / maxE, 0, 1) * ph;
    ctx.beginPath(); ctx.moveTo(padL, y0); ctx.lineTo(padL + pw, y0); ctx.stroke();
    ctx.restore();

    // 收敛曲线
    var drawEnd = Math.min(hist.length - 1, Math.max(0, activeIter));
    ctx.save();
    ctx.strokeStyle = c.icpAligned; ctx.lineWidth = 2.2;
    ctx.beginPath();
    for (var k = 0; k <= drawEnd; k++) {
      var px = padL + (pw * k) / maxX;
      var py = padT + ph - clamp(hist[k] / maxE, 0, 1) * ph;
      if (k === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }
    ctx.stroke();

    // 节点圆点
    for (var k2 = 0; k2 <= drawEnd; k2++) {
      var nx = padL + (pw * k2) / maxX;
      var ny = padT + ph - clamp(hist[k2] / maxE, 0, 1) * ph;
      ctx.fillStyle = k2 === drawEnd ? c.icpSource : c.icpAligned;
      ctx.beginPath(); ctx.arc(nx, ny, k2 === drawEnd ? 4 : 2.3, 0, Math.PI * 2); ctx.fill();
    }
    ctx.restore();
  }

  function render() {
    var m = sim.map;
    var c = themeColors();
    var fit = fitCanvas(simCanvas);
    var ctx = fit.ctx, W = fit.w, H = fit.h;
    ctx.fillStyle = c.bg;
    ctx.fillRect(0, 0, W, H);

    var mapW = m.w * m.res, mapH = m.h * m.res, pad = 16;
    var scale = Math.min((W - 2 * pad) / mapW, (H - 2 * pad) / mapH);
    var ox = (W - mapW * scale) * 0.5, oy = (H - mapH * scale) * 0.5;
    var tx = function (wx) { return ox + wx * scale; };
    var ty = function (wy) { return oy + wy * scale; };
    var cs = m.res * scale;

    if (state.mode === 'icp' && icpLab) {
      // 淡色地图背景墙体作为空间参照
      ctx.strokeStyle = c.grid; ctx.lineWidth = 1;
      for (var gx0 = 0; gx0 <= Math.ceil(mapW); gx0++) {
        ctx.beginPath(); ctx.moveTo(tx(gx0), ty(0)); ctx.lineTo(tx(gx0), ty(mapH)); ctx.stroke();
      }
      for (var gy0 = 0; gy0 <= Math.ceil(mapH); gy0++) {
        ctx.beginPath(); ctx.moveTo(tx(0), ty(gy0)); ctx.lineTo(tx(mapW), ty(gy0)); ctx.stroke();
      }
      ctx.fillStyle = c.wallFade;
      for (var iy = 0; iy < m.h; iy++) {
        for (var ix = 0; ix < m.w; ix++) {
          if (m.grid[iy * m.w + ix] === 1) ctx.fillRect(ox + ix * cs, oy + iy * cs, cs + 0.3, cs + 0.3);
        }
      }

      var cp = icpLab.centerPose;
      var res = icpLab.result;
      var iterIdx = clamp(state.icpAnimIter, 0, Math.max(0, res.poseHistory.length - 1));
      var curRelPose = res.poseHistory[iterIdx] || [0, 0, 0];
      var tgtWorld = transformPoints(icpLab.targetLocal, cp);
      var initSrcWorld = transformPoints(icpLab.sourceLocal, cp);
      var alignedWorld = transformPoints(icpLab.sourceLocal, composePoses(cp, curRelPose));
      var curLinks = res.linksHistory[Math.min(iterIdx, res.linksHistory.length - 1)] || [];

      drawIcpPointsOverlay(ctx, tx, ty, tgtWorld, initSrcWorld, alignedWorld, curLinks, icpLab.outlierFlags, c, state.icpShowLinks);
      drawRobot(ctx, tx, ty, scale, cp, c.icpTarget, false);
      drawRobot(ctx, tx, ty, scale, composePoses(cp, curRelPose), c.icpAligned, true);

      renderIcpCurveOnCanvas(chartCanvas, res, iterIdx, c);
      icpChartCard.hidden = true;
      return;
    }

    // 常规模式底图
    if (state.mode === 'mapping') {
      var light = document.documentElement.getAttribute('data-theme') === 'light';
      for (var y = 0; y < m.h; y++) {
        for (var x = 0; x < m.w; x++) {
          var lval = mapper.lo[y * m.w + x];
          if (Math.abs(lval) < 0.05) ctx.fillStyle = light ? '#cbd5e1' : '#334155';
          else {
            var p = 1 / (1 + Math.exp(-lval));
            if (light) {
              var g = Math.round(255 * (1 - p));
              ctx.fillStyle = 'rgb(' + g + ',' + g + ',' + Math.min(255, g + 8) + ')';
            } else {
              var gv = Math.round(18 + 220 * (1 - p));
              ctx.fillStyle = p >= 0.62 ? '#0b111a' : ('rgb(' + Math.round(gv * 0.85) + ',' + gv + ',' + Math.min(255, Math.round(gv * 1.06)) + ')');
            }
          }
          ctx.fillRect(ox + x * cs, oy + y * cs, cs + 0.5, cs + 0.5);
        }
      }
      if (state.showTruthWall) {
        ctx.fillStyle = 'rgba(245, 158, 11, 0.25)';
        for (var wy2 = 0; wy2 < m.h; wy2++) {
          for (var wx2 = 0; wx2 < m.w; wx2++) {
            if (m.grid[wy2 * m.w + wx2] === 1) ctx.fillRect(ox + wx2 * cs, oy + wy2 * cs, cs, cs);
          }
        }
      }
    } else {
      ctx.strokeStyle = c.grid; ctx.lineWidth = 1;
      for (var gx = 0; gx <= Math.ceil(mapW); gx++) {
        ctx.beginPath(); ctx.moveTo(tx(gx), ty(0)); ctx.lineTo(tx(gx), ty(mapH)); ctx.stroke();
      }
      for (var gy = 0; gy <= Math.ceil(mapH); gy++) {
        ctx.beginPath(); ctx.moveTo(tx(0), ty(gy)); ctx.lineTo(tx(mapW), ty(gy)); ctx.stroke();
      }
      ctx.fillStyle = c.wall;
      for (var y0 = 0; y0 < m.h; y0++) {
        for (var x0 = 0; x0 < m.w; x0++) {
          if (m.grid[y0 * m.w + x0] === 1) ctx.fillRect(ox + x0 * cs, oy + y0 * cs, cs + 0.4, cs + 0.4);
        }
      }
    }

    // 激光射线与命中点
    ctx.strokeStyle = c.ray; ctx.lineWidth = 1;
    var rx0 = tx(sim.truePose[0]), ry0 = ty(sim.truePose[1]);
    for (var b = 0; b < NUM_BEAMS; b += (state.mode === 'ekf' ? 3 : 2)) {
      var r = sim.lastRanges[b], ang = sim.truePose[2] + SCAN_ANGLES[b];
      var hx = tx(sim.truePose[0] + r * Math.cos(ang));
      var hy = ty(sim.truePose[1] + r * Math.sin(ang));
      ctx.beginPath(); ctx.moveTo(rx0, ry0); ctx.lineTo(hx, hy); ctx.stroke();
      if (r < MAX_RANGE - 0.05) {
        ctx.fillStyle = c.hit;
        ctx.beginPath(); ctx.arc(hx, hy, 2.2, 0, Math.PI * 2); ctx.fill();
      }
    }

    if (state.mode === 'amcl') {
      drawTrail(ctx, tx, ty, sim.odomTrail, c.odom, true, 1.5);
      drawTrail(ctx, tx, ty, sim.trueTrail, c.truth, false, 2.0);
      var isInjecting = amcl.injected > 0;
      for (var p2 = 0; p2 < amcl.n; p2++) {
        var px2 = tx(amcl.x[p2]), py2 = ty(amcl.y[p2]);
        ctx.fillStyle = isInjecting && p2 >= amcl.n - amcl.injected ? c.particleLow : c.particle;
        ctx.beginPath(); ctx.arc(px2, py2, 2.3, 0, Math.PI * 2); ctx.fill();
        ctx.strokeStyle = ctx.fillStyle; ctx.lineWidth = 1;
        ctx.beginPath(); ctx.moveTo(px2, py2); ctx.lineTo(px2 + Math.cos(amcl.th[p2]) * 6, py2 + Math.sin(amcl.th[p2]) * 6); ctx.stroke();
      }
      drawRobot(ctx, tx, ty, scale, sim.odomPose, c.odom, true);
      drawRobot(ctx, tx, ty, scale, amcl.est, c.amcl, false);
      drawRobot(ctx, tx, ty, scale, sim.truePose, c.truth, false);
    } else if (state.mode === 'ekf') {
      for (var li = 0; li < ekf.lastObs.length; li++) {
        var lo = ekf.lastObs[li];
        ctx.save(); ctx.strokeStyle = 'rgba(251, 191, 36, 0.36)'; ctx.setLineDash([4, 4]); ctx.lineWidth = 1.2;
        ctx.beginPath(); ctx.moveTo(tx(sim.truePose[0]), ty(sim.truePose[1])); ctx.lineTo(tx(lo[0]), ty(lo[1])); ctx.stroke();
        ctx.restore();
      }
      for (var lmIdx = 0; lmIdx < m.landmarks.length; lmIdx++) {
        var lm = m.landmarks[lmIdx];
        ctx.fillStyle = c.landmark;
        ctx.beginPath(); ctx.arc(tx(lm[0]), ty(lm[1]), 4.5, 0, Math.PI * 2); ctx.fill();
      }
      drawTrail(ctx, tx, ty, sim.odomTrail, c.odom, true, 1.9);
      drawTrail(ctx, tx, ty, sim.trueTrail, c.truth, false, 2.2);
      drawTrail(ctx, tx, ty, sim.ekfTrail, c.ekf, false, 2.4);
      var ell = getConfidenceEllipse(ekf);
      ctx.save(); ctx.translate(tx(ell.cx), ty(ell.cy)); ctx.rotate(ell.angle);
      ctx.beginPath(); ctx.ellipse(0, 0, Math.max(4, ell.major * scale), Math.max(4, ell.minor * scale), 0, 0, Math.PI * 2);
      ctx.fillStyle = 'rgba(56, 189, 248, 0.16)'; ctx.fill();
      ctx.strokeStyle = c.ekf; ctx.lineWidth = 1.8; ctx.stroke();
      ctx.restore();
      drawRobot(ctx, tx, ty, scale, sim.odomPose, c.odom, true);
      drawRobot(ctx, tx, ty, scale, [ekf.x, ekf.y, ekf.th], c.ekf, false);
      drawRobot(ctx, tx, ty, scale, sim.truePose, c.truth, false);
    } else {
      drawTrail(ctx, tx, ty, sim.trueTrail, c.truth, false, 2.0);
      drawRobot(ctx, tx, ty, scale, sim.truePose, c.truth, false);
    }

    // ICP 叠加开关开启时：同屏叠加源/目标/配准后点云及对应线，并展示独立收敛曲线
    if (state.showIcpOverlay && liveIcp) {
      var lRes = liveIcp.result;
      var lInit = transformPoints(liveIcp.sourceLocal, liveIcp.initWorld);
      var lAligned = transformPoints(liveIcp.sourceLocal, lRes.pose);
      var lLinks = lRes.linksHistory[lRes.linksHistory.length - 1] || [];
      drawIcpPointsOverlay(ctx, tx, ty, liveIcp.targetWorld, lInit, lAligned, lLinks, null, c, true);
      icpChartCard.hidden = false;
      icpOverlayMeta.textContent = t('icp.overlayMeta', {
        rmse: Number.isFinite(lRes.rmse) ? lRes.rmse.toFixed(3) : '--',
        init: Number.isFinite(lRes.initRmse) ? lRes.initRmse.toFixed(3) : '--',
        iters: lRes.iterations,
        inl: lRes.inlierCount,
        tot: liveIcp.sourceLocal.length
      });
      renderIcpCurveOnCanvas(icpChartCanvas, lRes, lRes.iterations, c);
    } else {
      icpChartCard.hidden = !state.showIcpOverlay;
    }

    if (state.kidnapRipple > 0) {
      ctx.save(); ctx.strokeStyle = 'rgba(244, 63, 94, ' + (state.kidnapRipple * 0.9) + ')'; ctx.lineWidth = 3;
      ctx.beginPath(); ctx.arc(rx0, ry0, (1.1 - state.kidnapRipple) * 90 + 10, 0, Math.PI * 2); ctx.stroke();
      ctx.restore();
    }

    renderChart(c);
  }

  function renderChart(c) {
    var fit = fitCanvas(chartCanvas, 138);
    var ctx = fit.ctx, W = fit.w, H = fit.h;
    ctx.clearRect(0, 0, W, H);
    var padL = 42, padR = 12, padT = 12, padB = 20;
    var pw = W - padL - padR, ph = H - padT - padB;
    ctx.strokeStyle = c.axis; ctx.lineWidth = 1;
    for (var g = 0; g <= 2; g++) {
      var gy = padT + (ph * g) / 2;
      ctx.beginPath(); ctx.moveTo(padL, gy); ctx.lineTo(W - padR, gy); ctx.stroke();
    }
    function drawSeries(arr, maxVal, color, dashed) {
      if (arr.length < 2) return;
      ctx.save(); ctx.strokeStyle = color; ctx.lineWidth = 2;
      if (dashed) ctx.setLineDash([5, 4]);
      ctx.beginPath();
      for (var i = 0; i < arr.length; i++) {
        var px = padL + (pw * i) / Math.max(1, MAX_HIST - 1);
        var py = padT + ph - clamp(arr[i] / maxVal, 0, 1) * ph;
        if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      }
      ctx.stroke(); ctx.restore();
    }
    ctx.font = '11px ui-monospace, Consolas, monospace'; ctx.fillStyle = c.text; ctx.textAlign = 'right';
    if (state.mode === 'amcl') {
      var maxE = 2.0;
      for (var i = 0; i < history.amclErr.length; i++) if (history.amclErr[i] > maxE) maxE = Math.min(10.0, history.amclErr[i] * 1.15);
      ctx.fillText(maxE.toFixed(1) + 'm', padL - 6, padT + 9); ctx.fillText('0.0m', padL - 6, padT + ph + 3);
      ctx.save(); ctx.strokeStyle = 'rgba(244, 63, 94, 0.55)'; ctx.setLineDash([3, 3]);
      for (var km = 0; km < history.kidnapMarks.length; km++) {
        var kx = padL + (pw * history.kidnapMarks[km]) / Math.max(1, MAX_HIST - 1);
        ctx.beginPath(); ctx.moveTo(kx, padT); ctx.lineTo(kx, padT + ph); ctx.stroke();
      }
      ctx.restore();
      drawSeries(history.neffRatio, 1.0, '#f59e0b', true);
      drawSeries(history.amclErr, maxE, c.amcl, false);
    } else if (state.mode === 'ekf') {
      var maxO = 1.5;
      for (var j = 0; j < history.odomErr.length; j++) if (history.odomErr[j] > maxO) maxO = Math.min(8.0, history.odomErr[j] * 1.15);
      ctx.fillText(maxO.toFixed(1) + 'm', padL - 6, padT + 9); ctx.fillText('0.0m', padL - 6, padT + ph + 3);
      drawSeries(history.odomErr, maxO, c.odom, true);
      drawSeries(history.ekfErr, maxO, c.ekf, false);
    } else {
      ctx.fillText('100%', padL - 6, padT + 9); ctx.fillText('0%', padL - 6, padT + ph + 3);
      drawSeries(history.cov, 1.0, c.truth, false);
      drawSeries(history.iou, 1.0, c.amcl, true);
    }
  }

  /* ------------------------------------------------------------------------
     9. 双语 UI 应用与遥测刷新
     ------------------------------------------------------------------------ */
  function setLegend(el, items) {
    while (el.firstChild) el.removeChild(el.firstChild);
    for (var i = 0; i < items.length; i++) {
      var wrap = document.createElement('span'); wrap.className = 'legend-item';
      var sw = document.createElement('span');
      sw.className = items[i].line ? 'swatch-line' : 'swatch';
      sw.style.background = items[i].color;
      wrap.appendChild(sw); wrap.appendChild(document.createTextNode(items[i].label));
      el.appendChild(wrap);
    }
  }

  function applyLanguage(lang) {
    currentLang = lang === 'en' ? 'en' : 'zh';
    try { localStorage.setItem('slam_lab_lang', currentLang); } catch (e) {}
    document.documentElement.lang = currentLang === 'zh' ? 'zh-CN' : 'en';
    document.title = t('meta.title');

    var nodes = document.querySelectorAll('[data-i18n]');
    for (var i = 0; i < nodes.length; i++) {
      var val = t(nodes[i].getAttribute('data-i18n'));
      if (val.indexOf('<') !== -1) nodes[i].innerHTML = val;
      else nodes[i].textContent = val;
    }
    var ariaNodes = document.querySelectorAll('[data-i18n-aria]');
    for (var j = 0; j < ariaNodes.length; j++) {
      ariaNodes[j].setAttribute('aria-label', t(ariaNodes[j].getAttribute('data-i18n-aria')));
    }
    if (langLabel) langLabel.textContent = currentLang === 'zh' ? 'EN' : '中文';
    btnPlayPause.textContent = state.running ? t('btn.pause') : t('btn.resume');
    if (sim) {
      updateModeUI();
      updateTelemetry();
      render();
    }
  }

  function updateModeUI() {
    var tabs = document.querySelectorAll('.mode-tab');
    for (var i = 0; i < tabs.length; i++) {
      var active = tabs[i].getAttribute('data-mode') === state.mode;
      tabs[i].classList.toggle('is-active', active);
      tabs[i].setAttribute('aria-selected', String(active));
    }

    mappingControls.hidden = state.mode !== 'mapping';
    icpControls.hidden = state.mode !== 'icp';
    paramSlidersCard.hidden = state.mode === 'icp';
    groupParticles.hidden = state.mode !== 'amcl';
    btnKidnap.hidden = state.mode !== 'amcl';
    icpSwitchWrap.hidden = state.mode === 'icp';
    icpSwitchWrap.classList.toggle('is-on', state.showIcpOverlay);
    if (chkIcpOverlay) chkIcpOverlay.checked = state.showIcpOverlay;
    if (state.mode === 'icp') icpChartCard.hidden = true;

    if (state.mode === 'amcl') {
      modeDesc.textContent = t('desc.amcl');
      chartTitle.textContent = t('chart.amclTitle');
      algoTip.innerHTML = t('tip.amcl');
      var aLeg = [
        { color: '#34d399', label: t('leg.truthPose') },
        { color: '#22d3ee', label: t('leg.amclEst') },
        { color: '#94a3b8', label: t('leg.odomDrift'), line: true },
        { color: '#38bdf8', label: t('leg.trackParticles') },
        { color: '#f43f5e', label: t('leg.injectParticles') }
      ];
      if (state.showIcpOverlay) {
        aLeg.push({ color: '#f59e0b', label: t('leg.icpSource') });
        aLeg.push({ color: '#22d3ee', label: t('leg.icpAligned') });
      }
      setLegend(legendBar, aLeg);
      setLegend(chartLegend, [
        { color: '#22d3ee', label: t('leg.posErr'), line: true },
        { color: '#f59e0b', label: t('leg.neffRatio'), line: true }
      ]);
    } else if (state.mode === 'ekf') {
      modeDesc.textContent = t('desc.ekf');
      chartTitle.textContent = t('chart.ekfTitle');
      algoTip.innerHTML = t('tip.ekf');
      var eLeg = [
        { color: '#34d399', label: t('leg.truthTrail'), line: true },
        { color: '#94a3b8', label: t('leg.odomDrift'), line: true },
        { color: '#38bdf8', label: t('leg.ekfEllipse'), line: true },
        { color: '#fbbf24', label: t('leg.landmarks') }
      ];
      if (state.showIcpOverlay) eLeg.push({ color: '#f59e0b', label: t('leg.icpSource') });
      setLegend(legendBar, eLeg);
      setLegend(chartLegend, [
        { color: '#94a3b8', label: t('leg.odomErr'), line: true },
        { color: '#38bdf8', label: t('leg.ekfErr'), line: true }
      ]);
    } else if (state.mode === 'mapping') {
      modeDesc.textContent = t('desc.mapping');
      chartTitle.textContent = t('chart.mappingTitle');
      algoTip.innerHTML = t('tip.mapping');
      setLegend(legendBar, [
        { color: '#334155', label: t('leg.unknownCell') },
        { color: '#d9ecee', label: t('leg.freeCell') },
        { color: '#0b111a', label: t('leg.occCell') },
        { color: '#34d399', label: t('leg.robotTrail') }
      ]);
      setLegend(chartLegend, [
        { color: '#34d399', label: t('leg.coverage'), line: true },
        { color: '#22d3ee', label: t('leg.iou'), line: true }
      ]);
    } else {
      modeDesc.textContent = t('desc.icp');
      chartTitle.textContent = t('chart.icpTitle');
      algoTip.innerHTML = t('tip.icp');
      setLegend(legendBar, [
        { color: '#34d399', label: t('leg.icpTarget') },
        { color: '#f59e0b', label: t('leg.icpSource') },
        { color: '#22d3ee', label: t('leg.icpAligned') },
        { color: '#f43f5e', label: t('leg.icpOutlier') },
        { color: '#94a3b8', label: t('leg.icpLinks'), line: true }
      ]);
      setLegend(chartLegend, [
        { color: '#22d3ee', label: t('leg.icpRmse'), line: true },
        { color: '#f59e0b', label: t('leg.icpInitRef'), line: true }
      ]);
    }
    updateTelemetry();
  }

  function updateTelemetry() {
    var l0 = document.getElementById('kpiLabel0'), v0 = document.getElementById('kpiVal0');
    var l1 = document.getElementById('kpiLabel1'), v1 = document.getElementById('kpiVal1');
    var l2 = document.getElementById('kpiLabel2'), v2 = document.getElementById('kpiVal2');
    var l3 = document.getElementById('kpiLabel3'), v3 = document.getElementById('kpiVal3');

    if (state.mode === 'amcl') {
      var err = Math.hypot(amcl.est[0] - sim.truePose[0], amcl.est[1] - sim.truePose[1]);
      var yawErr = Math.abs((wrapAngle(amcl.est[2] - sim.truePose[2]) * 180) / Math.PI);
      l0.textContent = t('kpi.amclErr'); v0.textContent = err.toFixed(2) + ' m';
      l1.textContent = t('kpi.yawErr'); v1.textContent = yawErr.toFixed(1) + '°';
      l2.textContent = t('kpi.neff'); v2.textContent = Math.round(amcl.neff) + ' / ' + amcl.n;
      l3.textContent = t('kpi.locState');
      if (state.kidnapAtStep >= 0 && state.recoverySteps === null) {
        v3.textContent = t('kpi.relocalizing');
        statusBadge.textContent = t('status.relocalizing');
        statusBadge.setAttribute('data-state', 'kidnapped');
      } else if (state.recoverySteps !== null) {
        v3.textContent = t('kpi.recoveredSteps', { n: state.recoverySteps });
        statusBadge.textContent = state.running ? t('status.recovered') : t('status.paused');
        statusBadge.setAttribute('data-state', state.running ? 'running' : 'paused');
      } else {
        v3.textContent = err < 0.35 ? t('kpi.converged') : t('kpi.converging');
        statusBadge.textContent = state.running ? t('status.running') : t('status.paused');
        statusBadge.setAttribute('data-state', state.running ? 'running' : 'paused');
      }
    } else if (state.mode === 'ekf') {
      var oErr = Math.hypot(sim.odomPose[0] - sim.truePose[0], sim.odomPose[1] - sim.truePose[1]);
      var eErr = Math.hypot(ekf.x - sim.truePose[0], ekf.y - sim.truePose[1]);
      var ell = getConfidenceEllipse(ekf);
      var gain = oErr > 0.05 ? clamp((1 - eErr / oErr) * 100, 0, 99.9) : 0;
      l0.textContent = t('kpi.odomErr'); v0.textContent = oErr.toFixed(2) + ' m';
      l1.textContent = t('kpi.ekfErr'); v1.textContent = eErr.toFixed(3) + ' m';
      l2.textContent = t('kpi.ellipseAxes'); v2.textContent = ell.major.toFixed(2) + ' / ' + ell.minor.toFixed(2);
      l3.textContent = t('kpi.driftGain'); v3.textContent = gain.toFixed(1) + '%';
      statusBadge.textContent = state.running ? t('status.running') : t('status.paused');
      statusBadge.setAttribute('data-state', state.running ? 'running' : 'paused');
    } else if (state.mode === 'mapping') {
      l0.textContent = t('kpi.mapCov'); v0.textContent = (mapper.coverage * 100).toFixed(1) + '%';
      l1.textContent = t('kpi.mapIou'); v1.textContent = mapper.iou.toFixed(3);
      l2.textContent = t('kpi.mapAcc'); v2.textContent = (mapper.acc * 100).toFixed(1) + '%';
      l3.textContent = t('kpi.mapFrames'); v3.textContent = String(mapper.frames);
      statusBadge.textContent = state.running ? (state.manualDrive ? t('status.manual') : t('status.auto')) : t('status.paused');
      statusBadge.setAttribute('data-state', state.running ? 'running' : 'paused');
    } else if (icpLab) {
      var ir = icpLab.result;
      var curIdx = clamp(state.icpAnimIter, 0, Math.max(0, ir.residualHistory.length - 1));
      var curRmse = ir.residualHistory.length > 0 ? ir.residualHistory[curIdx] : Infinity;
      l0.textContent = t('kpi.icpRmse'); v0.textContent = Number.isFinite(curRmse) ? curRmse.toFixed(3) + ' m' : '--';
      l1.textContent = t('kpi.icpIter'); v1.textContent = state.icpAnimIter + ' / ' + ir.iterations;
      l2.textContent = t('kpi.icpInliers'); v2.textContent = ir.inlierCount + ' / ' + icpLab.sourceLocal.length;
      l3.textContent = t('kpi.icpStatus');
      var stText = ir.status === 'converged' ? t('icp.statusConverged')
        : (ir.status === 'insufficient_correspondences' ? t('icp.statusInsufficient') : t('icp.statusMaxIter'));
      v3.textContent = stText;
      if (state.icpAnimIter < ir.iterations && state.running) {
        statusBadge.textContent = t('status.icpIterating');
        statusBadge.setAttribute('data-state', 'paused');
      } else if (ir.status === 'converged') {
        statusBadge.textContent = t('status.icpConverged');
        statusBadge.setAttribute('data-state', 'running');
      } else if (ir.status === 'insufficient_correspondences') {
        statusBadge.textContent = t('status.icpFew');
        statusBadge.setAttribute('data-state', 'kidnapped');
      } else {
        statusBadge.textContent = t('status.icpMaxIter');
        statusBadge.setAttribute('data-state', 'paused');
      }
    }
  }

  /* ------------------------------------------------------------------------
     10. 事件监听与动画主循环
     ------------------------------------------------------------------------ */
  function setRunning(next) {
    state.running = next;
    btnPlayPause.textContent = next ? t('btn.pause') : t('btn.resume');
    updateTelemetry();
  }

  function switchMode(nextMode) {
    if (nextMode !== 'amcl' && nextMode !== 'ekf' && nextMode !== 'mapping' && nextMode !== 'icp') return;
    state.mode = nextMode;
    if (nextMode === 'icp') {
      rebuildIcpLab();
      if (state.running) state.icpAnimIter = 0;
    }
    if (window.history && typeof window.history.replaceState === 'function') {
      window.history.replaceState(null, '', '#' + nextMode);
    }
    updateModeUI();
    render();
  }

  function toggleIcpOverlay(forceVal) {
    var next = typeof forceVal === 'boolean' ? forceVal : !state.showIcpOverlay;
    state.showIcpOverlay = next;
    if (next && sim && sim.prevScanWorld.length >= 6) {
      var rel = composePoses(inversePose(sim.prevOdomPose), sim.odomPose);
      updateLiveIcp(sim.prevScanWorld, scanToPoints(sim.lastRanges, 0.08, MAX_RANGE - 0.02), sim.prevPose, rel);
    }
    updateModeUI();
    render();
  }

  var modeTabs = document.querySelectorAll('.mode-tab');
  for (var mt = 0; mt < modeTabs.length; mt++) {
    modeTabs[mt].addEventListener('click', function () {
      switchMode(this.getAttribute('data-mode'));
    });
  }

  var mapChips = document.querySelectorAll('[data-map]');
  for (var mc = 0; mc < mapChips.length; mc++) {
    mapChips[mc].addEventListener('click', function () {
      state.mapName = this.getAttribute('data-map');
      for (var k = 0; k < mapChips.length; k++) mapChips[k].classList.toggle('is-active', mapChips[k] === this);
      initSimulation(true);
    });
  }

  btnPlayPause.addEventListener('click', function () { setRunning(!state.running); });
  document.getElementById('btnStep').addEventListener('click', function () {
    setRunning(false);
    if (state.mode === 'icp' && icpLab && state.icpAnimIter < icpLab.result.iterations) {
      state.icpAnimIter++;
      updateTelemetry();
    } else {
      stepSimulation();
    }
    render();
  });
  document.getElementById('btnReset').addEventListener('click', function () { initSimulation(true); });
  btnKidnap.addEventListener('click', triggerKidnap);

  if (chkIcpOverlay) {
    chkIcpOverlay.addEventListener('change', function () {
      toggleIcpOverlay(this.checked);
    });
  }

  document.getElementById('btnLang').addEventListener('click', function () {
    applyLanguage(currentLang === 'zh' ? 'en' : 'zh');
  });

  function syncThemeIcon() {
    var light = document.documentElement.getAttribute('data-theme') === 'light';
    themeIcon.textContent = light ? '☾' : '☀';
  }
  syncThemeIcon();
  document.getElementById('btnTheme').addEventListener('click', function () {
    var light = document.documentElement.getAttribute('data-theme') === 'light';
    var next = light ? 'dark' : 'light';
    document.documentElement.setAttribute('data-theme', next);
    try { localStorage.setItem('slam_lab_theme', next); } catch (e) {}
    syncThemeIcon();
    render();
  });

  // ICP 交互调参绑定
  document.getElementById('sliderIcpYaw').addEventListener('input', function () {
    state.icpYawDeg = parseInt(this.value, 10);
    document.getElementById('valIcpYaw').textContent = state.icpYawDeg + '°';
    rebuildIcpLab(); updateTelemetry(); render();
  });
  document.getElementById('sliderIcpTrans').addEventListener('input', function () {
    state.icpTransM = parseFloat(this.value);
    document.getElementById('valIcpTrans').textContent = state.icpTransM.toFixed(2) + ' m';
    rebuildIcpLab(); updateTelemetry(); render();
  });
  document.getElementById('sliderIcpOutlier').addEventListener('input', function () {
    state.icpOutlierRatio = parseInt(this.value, 10) / 100;
    document.getElementById('valIcpOutlier').textContent = Math.round(state.icpOutlierRatio * 100) + '%';
    rebuildIcpLab(); updateTelemetry(); render();
  });
  document.getElementById('sliderIcpDist').addEventListener('input', function () {
    state.icpMaxDist = parseFloat(this.value);
    document.getElementById('valIcpDist').textContent = state.icpMaxDist.toFixed(2) + ' m';
    rebuildIcpLab(); updateTelemetry(); render();
  });
  document.getElementById('selectIcpKernel').addEventListener('change', function () {
    state.icpKernel = this.value;
    rebuildIcpLab(); updateTelemetry(); render();
  });
  document.getElementById('chkIcpLinks').addEventListener('change', function () {
    state.icpShowLinks = this.checked;
    render();
  });
  document.getElementById('btnIcpRerun').addEventListener('click', function () {
    rebuildIcpLab(); setRunning(true); updateTelemetry(); render();
  });
  document.getElementById('btnIcpStepIter').addEventListener('click', function () {
    setRunning(false);
    if (icpLab && state.icpAnimIter < icpLab.result.iterations) state.icpAnimIter++;
    updateTelemetry(); render();
  });

  // 建图驾驶按钮
  var btnAuto = document.getElementById('btnAutoCruise');
  var btnManual = document.getElementById('btnManualDrive');
  function setManualDrive(isManual) {
    state.manualDrive = isManual;
    btnAuto.classList.toggle('is-active', !isManual);
    btnManual.classList.toggle('is-active', isManual);
    updateTelemetry();
  }
  btnAuto.addEventListener('click', function () { setManualDrive(false); });
  btnManual.addEventListener('click', function () { setManualDrive(true); });
  document.getElementById('chkShowTruthWall').addEventListener('change', function () {
    state.showTruthWall = this.checked; render();
  });

  var dpadBtns = document.querySelectorAll('.dpad-btn');
  for (var db = 0; db < dpadBtns.length; db++) {
    (function (btn) {
      var dir = btn.getAttribute('data-dir');
      function press(e) { e.preventDefault(); setManualDrive(true); state.keys[dir] = true; btn.classList.add('is-pressed'); }
      function release() { state.keys[dir] = false; btn.classList.remove('is-pressed'); }
      btn.addEventListener('pointerdown', press);
      btn.addEventListener('pointerup', release);
      btn.addEventListener('pointerleave', release);
      btn.addEventListener('pointercancel', release);
    })(dpadBtns[db]);
  }

  // 常规噪声滑块
  document.getElementById('sliderOdomNoise').addEventListener('input', function () {
    state.odomNoiseScale = parseFloat(this.value);
    document.getElementById('valOdomNoise').textContent = state.odomNoiseScale.toFixed(1) + '×';
  });
  document.getElementById('sliderImuNoise').addEventListener('input', function () {
    state.imuNoise = parseFloat(this.value);
    document.getElementById('valImuNoise').textContent = state.imuNoise.toFixed(3) + ' rad';
  });
  document.getElementById('sliderLidarNoise').addEventListener('input', function () {
    state.lidarNoise = parseFloat(this.value);
    document.getElementById('valLidarNoise').textContent = state.lidarNoise.toFixed(3) + ' m';
  });
  document.getElementById('sliderParticles').addEventListener('input', function () {
    state.particleCount = parseInt(this.value, 10);
    document.getElementById('valParticles').textContent = String(state.particleCount);
    amcl = createAMCL(sim.map, state.particleCount, sim.truePose, state.rng);
    updateTelemetry(); render();
  });
  document.getElementById('sliderSpeed').addEventListener('input', function () {
    state.simSpeed = parseFloat(this.value);
    document.getElementById('valSpeed').textContent = state.simSpeed.toFixed(1) + '×';
  });

  // 键盘快捷键
  var keyMap = {
    ArrowUp: 'up', KeyW: 'up',
    ArrowDown: 'down', KeyS: 'down',
    ArrowLeft: 'left', KeyA: 'left',
    ArrowRight: 'right', KeyD: 'right'
  };
  window.addEventListener('keydown', function (e) {
    if (e.target && (e.target.tagName === 'INPUT' || e.target.tagName === 'TEXTAREA' || e.target.tagName === 'SELECT')) return;
    if (e.code === 'Space') { e.preventDefault(); setRunning(!state.running); return; }
    if (e.code === 'KeyR') { initSimulation(true); return; }
    if (e.code === 'KeyK') {
      if (state.mode !== 'amcl') switchMode('amcl');
      triggerKidnap(); return;
    }
    if (e.code === 'KeyI') {
      if (state.mode !== 'icp') toggleIcpOverlay();
      return;
    }
    if (e.key === '1') { switchMode('amcl'); return; }
    if (e.key === '2') { switchMode('ekf'); return; }
    if (e.key === '3') { switchMode('mapping'); return; }
    if (e.key === '4') { switchMode('icp'); return; }
    if (keyMap[e.code]) {
      e.preventDefault();
      if (state.mode === 'mapping') setManualDrive(true);
      state.keys[keyMap[e.code]] = true;
    }
  });
  window.addEventListener('keyup', function (e) {
    if (keyMap[e.code]) state.keys[keyMap[e.code]] = false;
  });
  window.addEventListener('resize', render);

  // 主循环
  var lastTs = performance.now(), accum = 0;
  function loop(ts) {
    var dtReal = Math.min(0.1, (ts - lastTs) / 1000);
    lastTs = ts;
    if (state.running) {
      accum += dtReal * state.simSpeed;
      var stepInterval = state.mode === 'icp' ? 0.14 : 0.085;
      var subSteps = 0;
      while (accum >= stepInterval && subSteps < 3) {
        stepSimulation();
        accum -= stepInterval;
        subSteps++;
      }
      if (subSteps > 0) render();
    }
    window.requestAnimationFrame(loop);
  }

  var initialHash = (window.location && window.location.hash ? window.location.hash.replace('#', '') : '');
  if (initialHash === 'amcl' || initialHash === 'ekf' || initialHash === 'mapping' || initialHash === 'icp') {
    state.mode = initialHash;
  }
  applyLanguage(currentLang);
  initSimulation(true);
  window.requestAnimationFrame(loop);
})();
