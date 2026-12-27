/**
 * 路径规划算法实验室
 * 支持：A* / Dijkstra / JPS / RRT / RRT* / DWA
 * 特性：双层膨胀代价层（欧氏距离场）、动态障碍物与实时重规划、360° LiDAR、同地图对比 PK
 * 纯原生 HTML / CSS / JS，零外部依赖，可直接双击或本地 HTTP 打开
 */
(function () {
  "use strict";

  // 网格尺寸（3:2 比例）
  const COLS = 36;
  const ROWS = 24;
  const TOTAL = COLS * ROWS;

  // 8 方向移动向量与基础步长代价
  const DIRS = [
    { dx: 1, dy: 0, cost: 1 },
    { dx: -1, dy: 0, cost: 1 },
    { dx: 0, dy: 1, cost: 1 },
    { dx: 0, dy: -1, cost: 1 },
    { dx: 1, dy: 1, cost: Math.SQRT2 },
    { dx: 1, dy: -1, cost: Math.SQRT2 },
    { dx: -1, dy: 1, cost: Math.SQRT2 },
    { dx: -1, dy: -1, cost: Math.SQRT2 }
  ];

  // 激光雷达与代价层参数
  const LIDAR_RAYS = 72;
  const LIDAR_MAX_RANGE = 8.5;
  const LIDAR_STEP = 0.08;
  const SOFT_COST_MAX = 4.2; // 软代价黄区紧贴红区时的最大附加惩罚
  const ROBOT_RADIUS = 0.34; // DWA 碰撞半径（格）
  const DWA_FIXED_DT = 0.09; // DWA 控制步长（秒）

  // 6 大算法元信息与统一配色
  const ALGO_LIST = [
    {
      id: "astar",
      name: "A*",
      shortName: "A*",
      color: "#22d3ee",
      fillRgba: "rgba(34, 211, 238, 0.22)",
      wavePrefix: "rgba(56, 224, 255,",
      exploredLabel: "探索节点数",
      desc: "启发式图搜索：用 Octile 距离引导搜索方向，兼顾速度与全局最优，支持双层软代价绕行。"
    },
    {
      id: "dijkstra",
      name: "Dijkstra",
      shortName: "Dijkstra",
      color: "#a78bfa",
      fillRgba: "rgba(167, 139, 250, 0.22)",
      wavePrefix: "rgba(196, 181, 253,",
      exploredLabel: "探索节点数",
      desc: "经典无启发搜索（h=0）：波前向四周均匀扩散，保证最短路径，可直观对比 A* 剪枝优势。"
    },
    {
      id: "jps",
      name: "JPS",
      shortName: "JPS",
      color: "#34d399",
      fillRgba: "rgba(52, 211, 153, 0.14)",
      wavePrefix: "rgba(110, 231, 183,",
      exploredLabel: "展开跳点数",
      desc: "跳点搜索：沿直线跳过对称冗余点，仅在强迫邻居与软代价边缘停下，大幅减少堆操作。"
    },
    {
      id: "rrt",
      name: "RRT",
      shortName: "RRT",
      color: "#fb923c",
      fillRgba: "rgba(251, 146, 60, 0.16)",
      wavePrefix: "rgba(253, 186, 116,",
      exploredLabel: "采样树节点",
      desc: "快速随机扩展树：在连续空间随机采样并生长树枝，探索快，但路径通常带有明显锯齿。"
    },
    {
      id: "rrt_star",
      name: "RRT*",
      shortName: "RRT*",
      color: "#f472b6",
      fillRgba: "rgba(244, 114, 182, 0.16)",
      wavePrefix: "rgba(249, 168, 212,",
      exploredLabel: "采样树节点",
      desc: "渐近最优采样树：在 RRT 基础上执行邻居选父与局部重连（rewire），路径更短更直。"
    },
    {
      id: "dwa",
      name: "DWA",
      shortName: "DWA",
      color: "#a3e635",
      fillRgba: "rgba(163, 230, 53, 0.18)",
      wavePrefix: "rgba(190, 242, 100,",
      exploredLabel: "评估弧线数",
      desc: "动态窗口法：在速度空间 (v, ω) 采样多条前向预测弧线，综合朝向、避障距离与速度得分实时航行。"
    }
  ];

  const ALGO_MAP = Object.create(null);
  for (const item of ALGO_LIST) {
    ALGO_MAP[item.id] = item;
  }

  // 轻量最小堆（用于 A* / Dijkstra / JPS / 引导距离场）
  class MinHeap {
    constructor() {
      this.items = [];
    }

    get size() {
      return this.items.length;
    }

    push(node) {
      this.items.push(node);
      this._bubbleUp(this.items.length - 1);
    }

    pop() {
      if (this.items.length === 0) return null;
      const top = this.items[0];
      const last = this.items.pop();
      if (this.items.length > 0) {
        this.items[0] = last;
        this._sinkDown(0);
      }
      return top;
    }

    _compare(a, b) {
      if (a.f !== b.f) return a.f - b.f;
      return a.h - b.h;
    }

    _bubbleUp(index) {
      while (index > 0) {
        const parent = (index - 1) >> 1;
        if (this._compare(this.items[index], this.items[parent]) >= 0) break;
        const tmp = this.items[index];
        this.items[index] = this.items[parent];
        this.items[parent] = tmp;
        index = parent;
      }
    }

    _sinkDown(index) {
      const len = this.items.length;
      while (true) {
        const left = (index << 1) + 1;
        const right = left + 1;
        let smallest = index;
        if (left < len && this._compare(this.items[left], this.items[smallest]) < 0) {
          smallest = left;
        }
        if (right < len && this._compare(this.items[right], this.items[smallest]) < 0) {
          smallest = right;
        }
        if (smallest === index) break;
        const tmp = this.items[index];
        this.items[index] = this.items[smallest];
        this.items[smallest] = tmp;
        index = smallest;
      }
    }
  }

  // 代价层与速度默认安全范围
  const DEFAULT_LETHAL_RADIUS = 1.0;
  const DEFAULT_SOFT_RADIUS = 2.5;
  const COSTMAP_MAX_RADIUS = 3.8;
  const DEFAULT_SPEED = 6;
  const MIN_SPEED = 1;
  const MAX_SPEED = 18;

  // DOM 引用
  const canvasStage = document.getElementById("canvasStage");
  const canvas = document.getElementById("mapCanvas");
  const ctx = canvas && typeof canvas.getContext === "function" ? canvas.getContext("2d") : null;

  const statusPill = document.getElementById("statusPill");
  const statusText = document.getElementById("statusText");
  const hintBox = document.getElementById("hintBox");

  const btnPlan = document.getElementById("btnPlan");
  const btnResetRobot = document.getElementById("btnResetRobot");
  const btnClearMap = document.getElementById("btnClearMap");
  const btnRandomObstacles = document.getElementById("btnRandomObstacles");
  const btnRandomMaze = document.getElementById("btnRandomMaze");
  const btnAddDynamic = document.getElementById("btnAddDynamic");
  const toolButtons = Array.from(document.querySelectorAll(".tool-btn"));

  const algoButtons = Array.from(document.querySelectorAll(".algo-btn"));
  const algoDesc = document.getElementById("algoDesc");
  const dwaGuideToggle = document.getElementById("dwaGuideToggle");

  const speedSlider = document.getElementById("speedSlider");
  const speedValue = document.getElementById("speedValue");
  const lidarToggle = document.getElementById("lidarToggle");
  const inflateToggle = document.getElementById("inflateToggle");
  const costmapSliders = document.getElementById("costmapSliders");
  const lethalRadiusSlider = document.getElementById("lethalRadiusSlider");
  const lethalRadiusValue = document.getElementById("lethalRadiusValue");
  const softRadiusSlider = document.getElementById("softRadiusSlider");
  const softRadiusValue = document.getElementById("softRadiusValue");

  const metricLength = document.getElementById("metricLength");
  const metricSmooth = document.getElementById("metricSmooth");
  const metricExploredLabel = document.getElementById("metricExploredLabel");
  const metricExplored = document.getElementById("metricExplored");
  const metricTime = document.getElementById("metricTime");

  // PK 对比 DOM
  const btnRunPk = document.getElementById("btnRunPk");
  const btnPkOverlay = document.getElementById("btnPkOverlay");
  const btnPkSingle = document.getElementById("btnPkSingle");
  const btnPkClear = document.getElementById("btnPkClear");
  const pkMeta = document.getElementById("pkMeta");
  const pkTableBody = document.getElementById("pkTableBody");
  const pkAlgoCheckboxes = Array.from(document.querySelectorAll('#pkAlgoChecks input[type="checkbox"]'));

  // 地图与双层代价场数据
  const walls = new Uint8Array(TOTAL);
  const distField = new Float32Array(TOTAL); // 到最近静态墙的精确欧氏距离（格）
  const costLayer = new Uint8Array(TOTAL); // 0=自由, 1=软代价黄区, 2=致死红区, 3=墙
  const softCost = new Float32Array(TOTAL); // 黄区附加惩罚代价
  const dynamicBlocked = new Uint8Array(TOTAL);
  const dwaStaticClear = new Float32Array(TOTAL);
  let dwaClearDirty = true;
  let isPlanningBusy = false;
  let isPkBusy = false;

  function clampInit(val, min, max) {
    return Math.max(min, Math.min(max, val));
  }

  function parseFiniteOr(raw, fallback) {
    const num = typeof raw === "number" ? raw : parseFloat(String(raw));
    return Number.isFinite(num) ? num : fallback;
  }

  function getSafeDpr() {
    try {
      const raw = typeof window !== "undefined" && window ? Number(window.devicePixelRatio) : 1;
      if (Number.isFinite(raw) && raw > 0) {
        return clampInit(raw, 1, 2);
      }
    } catch (_err) {
      // 忽略异常并回退默认 DPR
    }
    return 1;
  }

  function safeNow() {
    try {
      if (typeof performance !== "undefined" && performance && typeof performance.now === "function") {
        const t = performance.now();
        if (Number.isFinite(t)) return t;
      }
    } catch (_err) {
      // 忽略异常并降级到 Date.now()
    }
    try {
      const t = Date.now();
      return Number.isFinite(t) ? t : 0;
    } catch (_err) {
      return 0;
    }
  }

  const state = {
    start: { x: 3, y: 12 },
    goal: { x: 32, y: 12 },
    tool: "draw",
    selectedAlgo: "astar",
    dwaGuided: dwaGuideToggle ? dwaGuideToggle.checked : true,
    lidarEnabled: lidarToggle ? lidarToggle.checked : true,
    inflateEnabled: false,
    lethalRadius: clampInit(
      parseFiniteOr(lethalRadiusSlider ? lethalRadiusSlider.value : DEFAULT_LETHAL_RADIUS, DEFAULT_LETHAL_RADIUS),
      0,
      COSTMAP_MAX_RADIUS
    ),
    softRadius: clampInit(
      parseFiniteOr(softRadiusSlider ? softRadiusSlider.value : DEFAULT_SOFT_RADIUS, DEFAULT_SOFT_RADIUS),
      0,
      COSTMAP_MAX_RADIUS
    ),
    speed: clampInit(
      parseFiniteOr(speedSlider ? speedSlider.value : DEFAULT_SPEED, DEFAULT_SPEED),
      MIN_SPEED,
      MAX_SPEED
    ),
    cellSize: 22,
    dpr: getSafeDpr(),
    hoverCell: null,

    // 指针绘制状态
    isPointerDown: false,
    activePointerTool: "draw",
    lastCell: null,

    // 主动画状态机
    phase: "idle", // idle | exploring | pathing | moving | dwa_moving | waiting | done | error
    rafId: null,
    lastFrameTime: 0,

    // 当前单算法运行结果与动画进度
    activeResult: null,
    exploredShown: 0,
    pathShown: 0,
    pathSegments: [],
    totalPathLength: 0,
    calcTimeMs: 0,

    // DWA 实时控制状态
    dwa: {
      v: 0,
      omega: 0,
      accum: 0,
      steps: 0,
      evalTotal: 0,
      trace: [],
      arcs: [],
      guidanceField: null,
      history: []
    },

    // 同图对比 PK 状态
    pkResults: [],
    pkViewMode: "overlay", // overlay | single
    pkSelectedAlgoId: null,

    // 动态障碍物与雷达状态
    dynamicObstacles: [],
    nextDynamicId: 1,
    replanCount: 0,
    replanCooldown: 0,
    replanFlash: 0,
    lidarHits: [],

    // 小车位姿（连续网格坐标，格中心为 x+0.5, y+0.5）
    robot: {
      x: 3.5,
      y: 12.5,
      angle: 0,
      distanceTraveled: 0
    }
  };

  // ==================== 基础工具函数 ====================

  function idxOf(x, y) {
    return y * COLS + x;
  }

  function inBounds(x, y) {
    return x >= 0 && x < COLS && y >= 0 && y < ROWS;
  }

  function isSameCell(a, b) {
    return a.x === b.x && a.y === b.y;
  }

  function clamp(val, min, max) {
    return Math.max(min, Math.min(max, val));
  }

  function normalizeAngle(rad) {
    let a = rad;
    while (a > Math.PI) a -= Math.PI * 2;
    while (a < -Math.PI) a += Math.PI * 2;
    return a;
  }

  function lerpAngle(current, target, factor) {
    return current + normalizeAngle(target - current) * factor;
  }

  function heuristic(ax, ay, bx, by) {
    const dx = Math.abs(ax - bx);
    const dy = Math.abs(ay - by);
    return dx + dy + (Math.SQRT2 - 2) * Math.min(dx, dy);
  }

  function escapeHtml(text) {
    return String(text)
      .replace(/&/g, "&amp;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;")
      .replace(/"/g, "&quot;");
  }

  function setAriaPressed(el, pressed) {
    if (el && typeof el.setAttribute === "function") {
      el.setAttribute("aria-pressed", pressed ? "true" : "false");
    }
  }

  function isSimulationRunning() {
    return (
      state.phase === "exploring" ||
      state.phase === "pathing" ||
      state.phase === "moving" ||
      state.phase === "dwa_moving" ||
      state.phase === "waiting"
    );
  }

  function setStatus(type, text, hint) {
    statusPill.dataset.state = type;
    statusText.textContent = text;
    if (hint) {
      hintBox.textContent = "当前提示：" + hint;
    }
  }

  function updateMetrics(lengthVal, smoothVal, exploredVal, timeVal, exploredUnit = "个") {
    const safeLen = Number.isFinite(lengthVal) ? Math.max(0, lengthVal) : null;
    const safeSmooth = Number.isFinite(smoothVal) ? Math.max(0, smoothVal) : null;
    const safeExplored = Number.isFinite(exploredVal) ? Math.max(0, Math.round(exploredVal)) : 0;
    const safeTime = Number.isFinite(timeVal) ? Math.max(0, timeVal) : 0;
    metricLength.innerHTML = safeLen === null ? '--<small>格</small>' : `${safeLen.toFixed(2)}<small>格</small>`;
    metricSmooth.innerHTML = safeSmooth === null ? '--<small>°</small>' : `${safeSmooth.toFixed(1)}<small>°</small>`;
    metricExplored.innerHTML = `${safeExplored}<small>${escapeHtml(exploredUnit)}</small>`;
    metricTime.innerHTML = `${safeTime.toFixed(2)}<small>ms</small>`;
  }

  function isValidPoint(pt) {
    return Boolean(pt && Number.isFinite(pt.x) && Number.isFinite(pt.y));
  }

  // 计算连续折线的长度、累计转向角（越小越平滑）、拐点数与平均曲率
  function computePathMetrics(points) {
    if (!Array.isArray(points) || points.length < 2) {
      return { length: 0, totalTurnDeg: 0, turnCount: 0, avgCurvature: 0 };
    }

    // 过滤非有限坐标点与极短重复点，避免 NaN 或数值噪声虚增转向角
    const clean = [];
    for (let i = 0; i < points.length; i++) {
      const pt = points[i];
      if (!isValidPoint(pt)) continue;
      if (clean.length === 0) {
        clean.push({ x: pt.x, y: pt.y });
      } else {
        const prev = clean[clean.length - 1];
        if (Math.hypot(pt.x - prev.x, pt.y - prev.y) > 1e-4) {
          clean.push({ x: pt.x, y: pt.y });
        }
      }
    }

    if (clean.length < 2) {
      return { length: 0, totalTurnDeg: 0, turnCount: 0, avgCurvature: 0 };
    }

    let length = 0;
    for (let i = 0; i < clean.length - 1; i++) {
      const segLen = Math.hypot(clean[i + 1].x - clean[i].x, clean[i + 1].y - clean[i].y);
      if (Number.isFinite(segLen)) length += segLen;
    }

    let totalTurnDeg = 0;
    let turnCount = 0;
    for (let i = 1; i < clean.length - 1; i++) {
      const v1x = clean[i].x - clean[i - 1].x;
      const v1y = clean[i].y - clean[i - 1].y;
      const v2x = clean[i + 1].x - clean[i].x;
      const v2y = clean[i + 1].y - clean[i].y;
      const n1 = Math.hypot(v1x, v1y);
      const n2 = Math.hypot(v2x, v2y);
      if (!Number.isFinite(n1) || !Number.isFinite(n2) || n1 < 1e-5 || n2 < 1e-5) continue;
      const cosA = clamp((v1x * v2x + v1y * v2y) / (n1 * n2), -1, 1);
      const deg = (Math.acos(cosA) * 180) / Math.PI;
      if (!Number.isFinite(deg)) continue;
      if (deg > 0.3) {
        totalTurnDeg += deg;
      }
      if (deg > 5.0) {
        turnCount += 1;
      }
    }

    const avgCurvature = length > 0.01 ? totalTurnDeg / length : 0;
    return {
      length: Number.isFinite(length) ? length : 0,
      totalTurnDeg: Number.isFinite(totalTurnDeg) ? totalTurnDeg : 0,
      turnCount: Number.isFinite(turnCount) ? turnCount : 0,
      avgCurvature: Number.isFinite(avgCurvature) ? avgCurvature : 0
    };
  }

  function buildPathSegmentsFromPoints(points) {
    const segments = [];
    let total = 0;
    if (!Array.isArray(points) || points.length < 2) {
      return { segments, total };
    }
    for (let i = 0; i < points.length - 1; i++) {
      const a = points[i];
      const b = points[i + 1];
      if (!isValidPoint(a) || !isValidPoint(b)) continue;
      const len = Math.hypot(b.x - a.x, b.y - a.y);
      if (!Number.isFinite(len) || len < 1e-6) continue;
      segments.push({
        ax: a.x,
        ay: a.y,
        bx: b.x,
        by: b.y,
        len,
        startDist: total,
        endDist: total + len,
        angle: Math.atan2(b.y - a.y, b.x - a.x)
      });
      total += len;
    }
    return { segments, total };
  }

  // 构建统一的算法结果对象，保证失败/重合/边界场景字段完整无 NaN
  function createEmptyAlgoResult(algoId, found, reason, note, exploredUnit, exploredSubText, elapsedMs, pathPoints = []) {
    const metrics = computePathMetrics(pathPoints);
    return {
      algoId,
      found: Boolean(found),
      reason: found ? "" : reason || "无可行路径",
      note: note || "",
      pathPoints,
      exploredCells: [],
      jumpPoints: [],
      jumpSegments: [],
      treeEdges: [],
      finalEdges: [],
      dwaArcs: [],
      exploredCount: found && pathPoints.length === 1 ? 1 : 0,
      exploredSubText: exploredSubText || "",
      exploredUnit: exploredUnit || "个",
      length: metrics.length,
      totalTurnDeg: metrics.totalTurnDeg,
      turnCount: metrics.turnCount,
      avgCurvature: metrics.avgCurvature,
      elapsedMs: Number.isFinite(elapsedMs) ? Math.max(0, elapsedMs) : 0,
      rewireCount: 0
    };
  }

  // 算法入口统一校验起点/终点合法性（静态墙、越界、致死红区、目标被动态障碍占据）
  function validateAlgorithmEndpoints(startCell, goalCell, useDynamic) {
    if (!startCell || !goalCell || !inBounds(startCell.x, startCell.y) || !inBounds(goalCell.x, goalCell.y)) {
      return { ok: false, reason: "起终点超出地图边界" };
    }
    const startIdx = idxOf(startCell.x, startCell.y);
    const goalIdx = idxOf(goalCell.x, goalCell.y);
    if (walls[startIdx] === 1) {
      return { ok: false, reason: "起点被障碍物占据" };
    }
    if (walls[goalIdx] === 1) {
      return { ok: false, reason: "终点被障碍物占据" };
    }
    if (state.inflateEnabled && costLayer[goalIdx] === 2) {
      return { ok: false, reason: "终点位于致死红区" };
    }
    if (state.inflateEnabled && !useDynamic && costLayer[startIdx] === 2) {
      return { ok: false, reason: "起点位于致死红区" };
    }
    if (useDynamic && startIdx !== goalIdx && dynamicBlocked[goalIdx] === 1) {
      return { ok: false, reason: "终点被动态障碍物覆盖" };
    }
    return { ok: true };
  }

  // ==================== 动画循环与状态清理 ====================

  function cancelAnimation() {
    if (state.rafId !== null) {
      cancelAnimationFrame(state.rafId);
      state.rafId = null;
    }
  }

  function ensureLoopRunning() {
    if (state.rafId === null) {
      state.lastFrameTime = safeNow();
      state.rafId = requestAnimationFrame(animationLoop);
    }
  }

  function needsLoop() {
    return (
      state.phase === "exploring" ||
      state.phase === "pathing" ||
      state.phase === "moving" ||
      state.phase === "dwa_moving" ||
      state.phase === "waiting" ||
      state.dynamicObstacles.length > 0 ||
      state.replanFlash > 0
    );
  }

  function resetRobotToStart() {
    state.robot.x = state.start.x + 0.5;
    state.robot.y = state.start.y + 0.5;
    state.robot.distanceTraveled = 0;
    if (state.activeResult && state.activeResult.pathPoints && state.activeResult.pathPoints.length >= 2) {
      const p0 = state.activeResult.pathPoints[0];
      const p1 = state.activeResult.pathPoints[1];
      state.robot.angle = Math.atan2(p1.y - p0.y, p1.x - p0.x);
    } else {
      state.robot.angle = Math.atan2(state.goal.y - state.start.y, state.goal.x - state.start.x);
    }
  }

  function resetDwaRuntime() {
    state.dwa.v = 0;
    state.dwa.omega = 0;
    state.dwa.accum = 0;
    state.dwa.steps = 0;
    state.dwa.evalTotal = 0;
    state.dwa.trace = [];
    state.dwa.arcs = [];
    state.dwa.guidanceField = null;
    state.dwa.history = [];
  }

  function clearPkResults(silent = false) {
    state.pkResults = [];
    state.pkSelectedAlgoId = null;
    state.pkViewMode = "overlay";
    syncPkModeButtons();
    if (!silent) {
      pkMeta.textContent = "地图或代价层已变化，请重新点击「一键同图 PK」获取最新实测数据";
    }
    renderPkTable();
  }

  function clearSearchResult(keepMetricsZero) {
    state.isPointerDown = false;
    state.lastCell = null;
    state.activeResult = null;
    state.exploredShown = 0;
    state.pathShown = 0;
    state.pathSegments = [];
    state.totalPathLength = 0;
    state.replanCount = 0;
    state.replanCooldown = 0;
    state.replanFlash = 0;
    state.phase = "idle";
    resetDwaRuntime();
    resetRobotToStart();
    if (keepMetricsZero) {
      state.calcTimeMs = 0;
      const meta = ALGO_MAP[state.selectedAlgo];
      metricExploredLabel.textContent = meta.exploredLabel;
      updateMetrics(null, null, 0, 0, state.selectedAlgo === "dwa" ? "条" : "个");
    }
    if (!needsLoop()) {
      cancelAnimation();
    } else {
      ensureLoopRunning();
    }
  }

  // ==================== 双层膨胀代价层（精确欧氏距离场） ====================

  function updateCostmapUi() {
    state.lethalRadius = clamp(parseFiniteOr(state.lethalRadius, DEFAULT_LETHAL_RADIUS), 0, COSTMAP_MAX_RADIUS);
    state.softRadius = clamp(parseFiniteOr(state.softRadius, DEFAULT_SOFT_RADIUS), 0, COSTMAP_MAX_RADIUS);
    if (state.softRadius < state.lethalRadius + 0.5) {
      state.softRadius = Math.min(COSTMAP_MAX_RADIUS, +(state.lethalRadius + 0.5).toFixed(1));
    }
    if (state.softRadius < state.lethalRadius) {
      state.softRadius = state.lethalRadius;
    }
    if (lethalRadiusSlider) lethalRadiusSlider.value = String(state.lethalRadius);
    if (softRadiusSlider) softRadiusSlider.value = String(state.softRadius);
    if (lethalRadiusValue) lethalRadiusValue.textContent = `${state.lethalRadius.toFixed(1)} 格`;
    if (softRadiusValue) softRadiusValue.textContent = `${state.softRadius.toFixed(1)} 格`;
    if (costmapSliders) costmapSliders.classList.toggle("disabled", !state.inflateEnabled);
  }

  function recomputeCostmap() {
    dwaClearDirty = true;
    distField.fill(Infinity);
    costLayer.fill(0);
    softCost.fill(0);

    // 标记墙体本身距离为 0
    const wallCoords = [];
    for (let y = 0; y < ROWS; y++) {
      for (let x = 0; x < COLS; x++) {
        const idx = idxOf(x, y);
        if (walls[idx] === 1) {
          distField[idx] = 0;
          costLayer[idx] = 3;
          wallCoords.push([x, y]);
        }
      }
    }

    if (!state.inflateEnabled || wallCoords.length === 0) return;

    const lethalR = clamp(parseFiniteOr(state.lethalRadius, DEFAULT_LETHAL_RADIUS), 0, COSTMAP_MAX_RADIUS);
    const softR = clamp(
      Math.max(lethalR, parseFiniteOr(state.softRadius, DEFAULT_SOFT_RADIUS)),
      0,
      COSTMAP_MAX_RADIUS
    );
    const pad = Math.ceil(softR);

    // 局部多源欧氏距离场扩散（在 36x24 网格上仅需 ~0.04ms，距离完全精确）
    for (const [wx, wy] of wallCoords) {
      const minY = Math.max(0, wy - pad);
      const maxY = Math.min(ROWS - 1, wy + pad);
      const minX = Math.max(0, wx - pad);
      const maxX = Math.min(COLS - 1, wx + pad);

      for (let y = minY; y <= maxY; y++) {
        const dy = y - wy;
        for (let x = minX; x <= maxX; x++) {
          const idx = idxOf(x, y);
          if (walls[idx] === 1) continue;
          const dx = x - wx;
          const d = Math.hypot(dx, dy);
          if (d < distField[idx]) {
            distField[idx] = d;
          }
        }
      }
    }

    // 根据距离划分为致死红区（禁止进入）和软代价黄区（距离反比惩罚）
    const invMin = 1 / Math.max(0.25, lethalR);
    const invMax = 1 / Math.max(0.3, softR);
    const invSpan = Math.max(0.01, invMin - invMax);

    for (let idx = 0; idx < TOTAL; idx++) {
      if (walls[idx] === 1) continue;
      const d = distField[idx];
      if (d <= lethalR + 1e-6) {
        costLayer[idx] = 2; // 红区：硬障碍/致死
        softCost[idx] = Infinity;
      } else if (d <= softR + 1e-6) {
        costLayer[idx] = 1; // 黄区：软代价
        const invD = 1 / Math.max(0.2, d);
        const norm = clamp((invD - invMax) / invSpan, 0, 1);
        softCost[idx] = SOFT_COST_MAX * norm;
      }
    }
  }

  function isCellBlocked(x, y, useDynamic, allowCell) {
    if (!inBounds(x, y)) return true;
    const idx = idxOf(x, y);
    if (walls[idx] === 1) return true;
    if (allowCell && x === allowCell.x && y === allowCell.y) return false;
    if (state.inflateEnabled && costLayer[idx] === 2) return true;
    if (useDynamic && dynamicBlocked[idx] === 1) return true;
    return false;
  }

  function getCellSoftPenalty(x, y) {
    if (!state.inflateEnabled || !inBounds(x, y)) return 0;
    const c = softCost[idxOf(x, y)];
    return Number.isFinite(c) ? c : 0;
  }

  // 连续空间点碰撞检测（用于 RRT / RRT*，附带圆体半径与严格对角墙角检测）
  function isSinglePointBlocked(px, py, useDynamic, allowPt) {
    if (!Number.isFinite(px) || !Number.isFinite(py)) return true;
    if (px < 0.1 || px > COLS - 0.1 || py < 0.1 || py > ROWS - 0.1) return true;
    const gx = Math.floor(px);
    const gy = Math.floor(py);
    if (!inBounds(gx, gy)) return true;
    const idx = idxOf(gx, gy);
    if (walls[idx] === 1) return true;

    const inAllowZone = allowPt && Math.hypot(px - allowPt.x, py - allowPt.y) < 0.52;
    if (!inAllowZone) {
      if (state.inflateEnabled && costLayer[idx] === 2) return true;
      if (useDynamic) {
        for (const obs of state.dynamicObstacles) {
          if (Math.abs(px - obs.x) <= obs.halfSize + 0.2 && Math.abs(py - obs.y) <= obs.halfSize + 0.2) {
            return true;
          }
        }
      }
    }
    return false;
  }

  function isPointHardBlocked(px, py, useDynamic, allowPt) {
    if (isSinglePointBlocked(px, py, useDynamic, allowPt)) return true;
    const r = 0.16;
    const d = r * Math.SQRT1_2;
    if (isSinglePointBlocked(px + r, py, useDynamic, allowPt)) return true;
    if (isSinglePointBlocked(px - r, py, useDynamic, allowPt)) return true;
    if (isSinglePointBlocked(px, py + r, useDynamic, allowPt)) return true;
    if (isSinglePointBlocked(px, py - r, useDynamic, allowPt)) return true;
    if (isSinglePointBlocked(px + d, py + d, useDynamic, allowPt)) return true;
    if (isSinglePointBlocked(px - d, py + d, useDynamic, allowPt)) return true;
    if (isSinglePointBlocked(px + d, py - d, useDynamic, allowPt)) return true;
    if (isSinglePointBlocked(px - d, py - d, useDynamic, allowPt)) return true;
    return false;
  }

  function isSegmentCollisionFree(ax, ay, bx, by, useDynamic, allowPt) {
    if (!Number.isFinite(ax) || !Number.isFinite(ay) || !Number.isFinite(bx) || !Number.isFinite(by)) {
      return false;
    }
    const dist = Math.hypot(bx - ax, by - ay);
    if (!Number.isFinite(dist)) return false;
    const allowCell =
      allowPt && isValidPoint(allowPt)
        ? { x: clamp(Math.floor(allowPt.x), 0, COLS - 1), y: clamp(Math.floor(allowPt.y), 0, ROWS - 1) }
        : null;
    const steps = Math.max(2, Math.ceil(dist / 0.1));
    let prevGx = clamp(Math.floor(ax), 0, COLS - 1);
    let prevGy = clamp(Math.floor(ay), 0, ROWS - 1);

    for (let i = 1; i <= steps; i++) {
      const t = i / steps;
      const px = ax + (bx - ax) * t;
      const py = ay + (by - ay) * t;
      if (isPointHardBlocked(px, py, useDynamic, allowPt)) return false;

      const curGx = clamp(Math.floor(px), 0, COLS - 1);
      const curGy = clamp(Math.floor(py), 0, ROWS - 1);
      // 严禁斜穿对角墙角或致死红区角点
      if (curGx !== prevGx && curGy !== prevGy) {
        if (
          isCellBlocked(prevGx, curGy, useDynamic, allowCell) ||
          isCellBlocked(curGx, prevGy, useDynamic, allowCell)
        ) {
          return false;
        }
      }
      prevGx = curGx;
      prevGy = curGy;
    }
    return true;
  }

  // 连续线段代价（几何长度 + 软代价黄区积分惩罚）
  function computeSegmentCost(ax, ay, bx, by) {
    const dist = Math.hypot(bx - ax, by - ay);
    if (!state.inflateEnabled || dist < 1e-6) return dist;
    const steps = Math.max(2, Math.ceil(dist / 0.24));
    const ds = dist / steps;
    let total = 0;
    for (let i = 1; i <= steps; i++) {
      const t = i / steps;
      const gx = clamp(Math.floor(ax + (bx - ax) * t), 0, COLS - 1);
      const gy = clamp(Math.floor(ay + (by - ay) * t), 0, ROWS - 1);
      total += ds * (1 + getCellSoftPenalty(gx, gy));
    }
    return total;
  }

  // ==================== 动态障碍物与激光雷达 ====================

  function recomputeDynamicBlocked() {
    dynamicBlocked.fill(0);
    for (const obs of state.dynamicObstacles) {
      const cx = Math.floor(obs.x);
      const cy = Math.floor(obs.y);
      if (inBounds(cx, cy)) dynamicBlocked[idxOf(cx, cy)] = 1;

      const minX = Math.max(0, Math.floor(obs.x - obs.halfSize));
      const maxX = Math.min(COLS - 1, Math.floor(obs.x + obs.halfSize));
      const minY = Math.max(0, Math.floor(obs.y - obs.halfSize));
      const maxY = Math.min(ROWS - 1, Math.floor(obs.y + obs.halfSize));
      for (let y = minY; y <= maxY; y++) {
        for (let x = minX; x <= maxX; x++) {
          dynamicBlocked[idxOf(x, y)] = 1;
        }
      }

      // 前方预测 1 格，提前触发平滑绕行
      const stepX = obs.vx > 0 ? 1 : obs.vx < 0 ? -1 : 0;
      const stepY = obs.vy > 0 ? 1 : obs.vy < 0 ? -1 : 0;
      const px = cx + stepX;
      const py = cy + stepY;
      if (inBounds(px, py) && walls[idxOf(px, py)] === 0) {
        if (!((px === state.start.x && py === state.start.y) || (px === state.goal.x && py === state.goal.y))) {
          dynamicBlocked[idxOf(px, py)] = 1;
        }
      }
    }
  }

  function addDynamicObstacle() {
    const isSpotClear = (gx, gy) => {
      if (!inBounds(gx, gy)) return false;
      if (walls[idxOf(gx, gy)] === 1) return false;
      if (isSameCell({ x: gx, y: gy }, state.start) || isSameCell({ x: gx, y: gy }, state.goal)) return false;
      const rx = Math.floor(state.robot.x);
      const ry = Math.floor(state.robot.y);
      if (Math.hypot(gx - rx, gy - ry) < 2.2) return false;
      for (const obs of state.dynamicObstacles) {
        if (Math.hypot(obs.x - (gx + 0.5), obs.y - (gy + 0.5)) < 1.8) return false;
      }
      return true;
    };

    const measureCorridor = (gx, gy, dx, dy) => {
      let count = 0;
      let nx = gx + dx;
      let ny = gy + dy;
      while (inBounds(nx, ny) && walls[idxOf(nx, ny)] === 0 && count < 12) {
        count++;
        nx += dx;
        ny += dy;
      }
      return count;
    };

    const pickDirection = (gx, gy) => {
      const horiz = measureCorridor(gx, gy, -1, 0) + measureCorridor(gx, gy, 1, 0);
      const vert = measureCorridor(gx, gy, 0, -1) + measureCorridor(gx, gy, 0, 1);
      if (horiz < 2 && vert < 2) return null;
      const speed = 2.0 + Math.random() * 1.1;
      if (vert >= horiz) {
        return { vx: 0, vy: Math.random() < 0.5 ? speed : -speed, speed };
      }
      return { vx: Math.random() < 0.5 ? speed : -speed, vy: 0, speed };
    };

    let chosen = null;

    // 如果当前已有路径，优先投放在路径附近的空旷走廊便于直观演示避障
    const refPts = state.activeResult && state.activeResult.pathPoints ? state.activeResult.pathPoints : [];
    if (refPts.length >= 4) {
      const pathCandidates = [];
      const startI = Math.floor(refPts.length * 0.25);
      const endI = Math.floor(refPts.length * 0.8);
      for (let i = startI; i <= endI; i++) {
        const gx = Math.floor(refPts[i].x);
        const gy = Math.floor(refPts[i].y);
        if (isSpotClear(gx, gy)) {
          const dir = pickDirection(gx, gy);
          if (dir) pathCandidates.push({ x: gx, y: gy, dir });
        }
      }
      if (pathCandidates.length > 0) {
        chosen = pathCandidates[Math.floor(Math.random() * pathCandidates.length)];
      }
    }

    if (!chosen) {
      const freeCandidates = [];
      for (let y = 1; y < ROWS - 1; y++) {
        for (let x = 1; x < COLS - 1; x++) {
          if (isSpotClear(x, y)) {
            const dir = pickDirection(x, y);
            if (dir) freeCandidates.push({ x, y, dir });
          }
        }
      }
      if (freeCandidates.length > 0) {
        chosen = freeCandidates[Math.floor(Math.random() * freeCandidates.length)];
      }
    }

    if (!chosen) {
      setStatus("error", "没有可用空地", "当前地图空地不足，请先擦除部分障碍物后再添加动态障碍物。");
      render();
      return;
    }

    state.dynamicObstacles.push({
      id: state.nextDynamicId++,
      x: chosen.x + 0.5,
      y: chosen.y + 0.5,
      vx: chosen.dir.vx,
      vy: chosen.dir.vy,
      speed: chosen.dir.speed,
      halfSize: 0.4
    });

    recomputeDynamicBlocked();
    computeLidarScan();
    const moving = state.phase === "moving" || state.phase === "dwa_moving";
    setStatus(
      moving ? "moving" : "idle",
      `已添加动态障碍物（共 ${state.dynamicObstacles.length} 个）`,
      moving
        ? "前方受阻时，全局规划器将自动触发重规划，DWA 将实时切换绕行弧线！"
        : "巡逻障碍物会沿直线撞墙掉头；点击「开始规划」体验激光雷达扫描与实时避障。"
    );
    ensureLoopRunning();
    render();
  }

  function updateDynamicObstacles(dt) {
    if (state.dynamicObstacles.length === 0) return;

    const hitsStatic = (nx, ny, half) => {
      if (nx - half <= 0.05 || nx + half >= COLS - 0.05 || ny - half <= 0.05 || ny + half >= ROWS - 0.05) {
        return true;
      }
      const corners = [
        [nx - half, ny - half],
        [nx + half, ny - half],
        [nx - half, ny + half],
        [nx + half, ny + half]
      ];
      for (const [cx, cy] of corners) {
        const gx = Math.floor(cx);
        const gy = Math.floor(cy);
        if (!inBounds(gx, gy) || walls[idxOf(gx, gy)] === 1) return true;
        if ((gx === state.start.x && gy === state.start.y) || (gx === state.goal.x && gy === state.goal.y)) {
          return true;
        }
      }
      return false;
    };

    for (const obs of state.dynamicObstacles) {
      const nextX = obs.x + obs.vx * dt;
      const nextY = obs.y + obs.vy * dt;
      if (hitsStatic(nextX, nextY, obs.halfSize)) {
        obs.vx = -obs.vx;
        obs.vy = -obs.vy;
      } else {
        obs.x = nextX;
        obs.y = nextY;
      }
    }
    recomputeDynamicBlocked();
  }

  function computeLidarScan() {
    state.lidarHits = [];
    if (!state.lidarEnabled) return;

    const ox = state.robot.x;
    const oy = state.robot.y;
    const hits = [];

    for (let i = 0; i < LIDAR_RAYS; i++) {
      const angle = (i / LIDAR_RAYS) * Math.PI * 2;
      const cos = Math.cos(angle);
      const sin = Math.sin(angle);

      let dist = 0.28;
      let hitX = ox + cos * LIDAR_MAX_RANGE;
      let hitY = oy + sin * LIDAR_MAX_RANGE;
      let hitType = "none";

      while (dist <= LIDAR_MAX_RANGE) {
        const px = ox + cos * dist;
        const py = oy + sin * dist;

        if (px <= 0.02 || px >= COLS - 0.02 || py <= 0.02 || py >= ROWS - 0.02) {
          hitX = clamp(px, 0.02, COLS - 0.02);
          hitY = clamp(py, 0.02, ROWS - 0.02);
          hitType = "bound";
          break;
        }

        let hitDyn = false;
        for (const obs of state.dynamicObstacles) {
          if (Math.abs(px - obs.x) <= obs.halfSize && Math.abs(py - obs.y) <= obs.halfSize) {
            hitX = px;
            hitY = py;
            hitType = "dynamic";
            hitDyn = true;
            break;
          }
        }
        if (hitDyn) break;

        const gx = Math.floor(px);
        const gy = Math.floor(py);
        if (inBounds(gx, gy) && walls[idxOf(gx, gy)] === 1) {
          hitX = px;
          hitY = py;
          hitType = "wall";
          break;
        }
        dist += LIDAR_STEP;
      }
      hits.push({ x: hitX, y: hitY, hitType, dist });
    }
    state.lidarHits = hits;
  }

  // ==================== 地图生成 ====================

  function loadDemoMap() {
    walls.fill(0);
    state.start = { x: 3, y: 12 };
    state.goal = { x: 32, y: 12 };

    // 左侧垂直挡板（上下留出通路）
    for (let y = 4; y <= 17; y++) walls[idxOf(10, y)] = 1;
    // 中部 U 型凹槽挡板（凸显全局规划 vs 纯局部 DWA 的差异）
    for (let x = 15; x <= 21; x++) {
      walls[idxOf(x, 6)] = 1;
      walls[idxOf(x, 18)] = 1;
    }
    for (let y = 6; y <= 18; y++) walls[idxOf(21, y)] = 1;
    // 右侧散落障碍柱
    for (let y = 2; y <= 9; y++) walls[idxOf(27, y)] = 1;
    for (let y = 14; y <= 21; y++) walls[idxOf(27, y)] = 1;
    // 左侧斜向干扰块
    walls[idxOf(6, 7)] = 1;
    walls[idxOf(6, 8)] = 1;
    walls[idxOf(7, 8)] = 1;
    walls[idxOf(6, 16)] = 1;
    walls[idxOf(7, 16)] = 1;

    walls[idxOf(state.start.x, state.start.y)] = 0;
    walls[idxOf(state.goal.x, state.goal.y)] = 0;

    state.dynamicObstacles = [];
    recomputeDynamicBlocked();
    recomputeCostmap();
    clearPkResults(true);
    clearSearchResult(true);
    computeLidarScan();
    setStatus(
      "idle",
      "就绪 · 可直接开始规划",
      "默认已生成示例障碍物，点击「开始规划」可演示当前算法，或点击「一键同图 PK」横向对比 6 大算法性能！"
    );
    render();
  }

  function generateRandomObstacles() {
    state.dynamicObstacles = [];
    recomputeDynamicBlocked();
    clearPkResults(false);
    clearSearchResult(true);
    walls.fill(0);

    if (Math.hypot(state.goal.x - state.start.x, state.goal.y - state.start.y) < 8) {
      state.start = { x: 3, y: 12 };
      state.goal = { x: 32, y: 12 };
    }

    const isProtected = (x, y) => {
      const ds = Math.max(Math.abs(x - state.start.x), Math.abs(y - state.start.y));
      const dg = Math.max(Math.abs(x - state.goal.x), Math.abs(y - state.goal.y));
      return ds <= 2 || dg <= 2;
    };

    for (let i = 0; i < 20; i++) {
      const horizontal = Math.random() < 0.5;
      const len = 2 + Math.floor(Math.random() * 5);
      const sx = 1 + Math.floor(Math.random() * (COLS - 2));
      const sy = 1 + Math.floor(Math.random() * (ROWS - 2));
      for (let k = 0; k < len; k++) {
        const x = horizontal ? sx + k : sx;
        const y = horizontal ? sy : sy + k;
        if (inBounds(x, y) && !isProtected(x, y)) {
          walls[idxOf(x, y)] = 1;
        }
      }
    }

    for (let y = 0; y < ROWS; y++) {
      for (let x = 0; x < COLS; x++) {
        if (!isProtected(x, y) && Math.random() < 0.08) {
          walls[idxOf(x, y)] = 1;
        }
      }
    }

    recomputeCostmap();
    resetRobotToStart();
    computeLidarScan();
    setStatus("idle", "已生成随机障碍物", "点击「开始规划」或「一键同图 PK」对比 6 大算法在该随机场景下的表现。");
    render();
  }

  function generateRandomMaze() {
    state.dynamicObstacles = [];
    recomputeDynamicBlocked();
    clearPkResults(false);
    clearSearchResult(true);
    walls.fill(1);

    const mazeMaxX = COLS % 2 === 0 ? COLS - 3 : COLS - 2;
    const mazeMaxY = ROWS % 2 === 0 ? ROWS - 3 : ROWS - 2;

    const visited = new Uint8Array(TOTAL);
    const stack = [{ x: 1, y: 1 }];
    walls[idxOf(1, 1)] = 0;
    visited[idxOf(1, 1)] = 1;

    const mazeDirs = [
      { dx: 2, dy: 0 },
      { dx: -2, dy: 0 },
      { dx: 0, dy: 2 },
      { dx: 0, dy: -2 }
    ];

    while (stack.length > 0) {
      const curr = stack[stack.length - 1];
      const candidates = [];
      for (const d of mazeDirs) {
        const nx = curr.x + d.dx;
        const ny = curr.y + d.dy;
        if (nx >= 1 && nx <= mazeMaxX && ny >= 1 && ny <= mazeMaxY && !visited[idxOf(nx, ny)]) {
          candidates.push({ nx, ny, wx: curr.x + d.dx / 2, wy: curr.y + d.dy / 2 });
        }
      }
      if (candidates.length === 0) {
        stack.pop();
      } else {
        const pick = candidates[Math.floor(Math.random() * candidates.length)];
        walls[idxOf(pick.wx, pick.wy)] = 0;
        walls[idxOf(pick.nx, pick.ny)] = 0;
        visited[idxOf(pick.nx, pick.ny)] = 1;
        stack.push({ x: pick.nx, y: pick.ny });
      }
    }

    // 适当打通少量内墙形成多条备选路径，便于对比不同算法的最优性
    for (let y = 2; y < mazeMaxY; y++) {
      for (let x = 2; x < mazeMaxX; x++) {
        if (walls[idxOf(x, y)] === 1 && Math.random() < 0.08) {
          const hOpen = walls[idxOf(x - 1, y)] === 0 && walls[idxOf(x + 1, y)] === 0;
          const vOpen = walls[idxOf(x, y - 1)] === 0 && walls[idxOf(x, y + 1)] === 0;
          if (hOpen || vOpen) walls[idxOf(x, y)] = 0;
        }
      }
    }

    state.start = { x: 1, y: 1 };
    state.goal = { x: mazeMaxX, y: mazeMaxY };

    if (state.inflateEnabled) {
      state.inflateEnabled = false;
      inflateToggle.checked = false;
      updateCostmapUi();
    }

    recomputeCostmap();
    resetRobotToStart();
    computeLidarScan();
    setStatus("idle", "已生成随机迷宫", "迷宫通道宽 1 格，已自动关闭双层膨胀代价层；点击「开始规划」或「一键同图 PK」观察算法求解差异！");
    render();
  }

  // ==================== 6 大规划算法核心实现 ====================

  // 1 & 2. 通用网格图搜索（A* / Dijkstra）
  function runGridSearch(algoId, startCell, goalCell, useDynamic) {
    const t0 = safeNow();
    const note = state.inflateEnabled ? "含软代价绕行" : algoId === "astar" ? "Octile 启发" : "波前扩散";
    const epCheck = validateAlgorithmEndpoints(startCell, goalCell, useDynamic);
    if (!epCheck.ok) {
      return createEmptyAlgoResult(algoId, false, epCheck.reason, note, "个", "", safeNow() - t0);
    }

    const useHeuristic = algoId === "astar";
    const startIdx = idxOf(startCell.x, startCell.y);
    const goalIdx = idxOf(goalCell.x, goalCell.y);

    const gScore = new Float64Array(TOTAL);
    gScore.fill(Infinity);
    const cameFrom = new Int32Array(TOTAL);
    cameFrom.fill(-1);
    const closed = new Uint8Array(TOTAL);

    const openHeap = new MinHeap();
    const exploredCells = [];

    gScore[startIdx] = 0;
    const h0 = useHeuristic ? heuristic(startCell.x, startCell.y, goalCell.x, goalCell.y) : 0;
    openHeap.push({ idx: startIdx, x: startCell.x, y: startCell.y, g: 0, h: h0, f: h0 });

    let found = false;
    while (openHeap.size > 0) {
      const current = openHeap.pop();
      if (closed[current.idx]) continue;

      closed[current.idx] = 1;
      exploredCells.push(current.idx);

      if (current.idx === goalIdx) {
        found = true;
        break;
      }

      for (const dir of DIRS) {
        const nx = current.x + dir.dx;
        const ny = current.y + dir.dy;
        if (isCellBlocked(nx, ny, useDynamic, startCell)) continue;

        // 严禁斜穿两个对角墙体之间的窄缝
        if (dir.dx !== 0 && dir.dy !== 0) {
          if (
            isCellBlocked(current.x + dir.dx, current.y, useDynamic, startCell) ||
            isCellBlocked(current.x, current.y + dir.dy, useDynamic, startCell)
          ) {
            continue;
          }
        }

        const nIdx = idxOf(nx, ny);
        if (closed[nIdx]) continue;

        const extra = nIdx === startIdx ? 0 : getCellSoftPenalty(nx, ny);
        const tentativeG = gScore[current.idx] + dir.cost + extra;
        if (tentativeG < gScore[nIdx]) {
          cameFrom[nIdx] = current.idx;
          gScore[nIdx] = tentativeG;
          const h = useHeuristic ? heuristic(nx, ny, goalCell.x, goalCell.y) : 0;
          openHeap.push({ idx: nIdx, x: nx, y: ny, g: tentativeG, h, f: tentativeG + h });
        }
      }
    }

    const elapsedMs = Math.max(0, safeNow() - t0);
    const pathPoints = [];
    if (found) {
      let cur = goalIdx;
      while (cur !== -1) {
        pathPoints.push({ x: (cur % COLS) + 0.5, y: Math.floor(cur / COLS) + 0.5 });
        cur = cameFrom[cur];
      }
      pathPoints.reverse();
    }

    const metrics = computePathMetrics(pathPoints);

    return {
      algoId,
      found,
      reason: found ? "" : "无可行路径",
      note,
      pathPoints,
      exploredCells,
      jumpPoints: [],
      jumpSegments: [],
      treeEdges: [],
      finalEdges: [],
      dwaArcs: [],
      exploredCount: exploredCells.length,
      exploredSubText: "",
      exploredUnit: "个",
      length: metrics.length,
      totalTurnDeg: metrics.totalTurnDeg,
      turnCount: metrics.turnCount,
      avgCurvature: metrics.avgCurvature,
      elapsedMs,
      rewireCount: 0
    };
  }

  // 3. JPS（跳点搜索 Jump Point Search，严格无斜穿墙角 + 软代价边缘校验 + 步数上限防死循环）
  function runJPS(startCell, goalCell, useDynamic) {
    const t0 = safeNow();
    const note = state.inflateEnabled ? "软区边缘逐格校验" : "纯二值跳点加速";
    const epCheck = validateAlgorithmEndpoints(startCell, goalCell, useDynamic);
    if (!epCheck.ok) {
      return createEmptyAlgoResult("jps", false, epCheck.reason, note, "跳点", "", safeNow() - t0);
    }

    const startIdx = idxOf(startCell.x, startCell.y);
    const goalIdx = idxOf(goalCell.x, goalCell.y);

    const gScore = new Float64Array(TOTAL);
    gScore.fill(Infinity);
    const cameFrom = new Int32Array(TOTAL);
    cameFrom.fill(-1);
    const closed = new Uint8Array(TOTAL);
    const sweptMask = new Uint8Array(TOTAL);

    const openHeap = new MinHeap();
    const exploredCells = []; // 视觉展示：扫过的所有格子
    const jumpPoints = []; // 实际展开的跳点集合
    const jumpSegments = []; // 相邻跳点连线
    let expandedCount = 0;
    let sweptCount = 0;
    let opCount = 0;
    const MAX_OPS = TOTAL * 28;

    const markSwept = (x, y) => {
      const idx = idxOf(x, y);
      if (sweptMask[idx] === 0) {
        sweptMask[idx] = 1;
        sweptCount += 1;
        exploredCells.push(idx);
      }
    };

    // 无斜穿墙角（no corner-cutting）规则下的强迫邻居判定
    const hasCardinalForcedNeighbor = (x, y, dx, dy) => {
      if (dx !== 0) {
        if (
          isCellBlocked(x - dx, y - 1, useDynamic, startCell) &&
          !isCellBlocked(x, y - 1, useDynamic, startCell)
        ) {
          return true;
        }
        if (
          isCellBlocked(x - dx, y + 1, useDynamic, startCell) &&
          !isCellBlocked(x, y + 1, useDynamic, startCell)
        ) {
          return true;
        }
      } else if (dy !== 0) {
        if (
          isCellBlocked(x - 1, y - dy, useDynamic, startCell) &&
          !isCellBlocked(x - 1, y, useDynamic, startCell)
        ) {
          return true;
        }
        if (
          isCellBlocked(x + 1, y - dy, useDynamic, startCell) &&
          !isCellBlocked(x + 1, y, useDynamic, startCell)
        ) {
          return true;
        }
      }
      return false;
    };

    // 当开启软代价黄区时，判定某格本身或紧邻 8 邻域是否存在软代价梯度
    // 在均匀自由区保持 JPS 跳点飞跃，贴近软代价区边界时逐格展开，保证与 A* 代价完全一致
    const isNearSoftCost = (x, y) => {
      if (!state.inflateEnabled) return false;
      if (getCellSoftPenalty(x, y) > 0) return true;
      for (let dy = -1; dy <= 1; dy++) {
        for (let dx = -1; dx <= 1; dx++) {
          if (dx === 0 && dy === 0) continue;
          if (getCellSoftPenalty(x + dx, y + dy) > 0) return true;
        }
      }
      return false;
    };

    // 迭代版正交跳跃（无递归栈溢出风险）
    const jumpCardinal = (sx, sy, dx, dy, isProbe) => {
      let cx = sx;
      let cy = sy;
      let cost = 0;

      while (++opCount <= MAX_OPS) {
        const nx = cx + dx;
        const ny = cy + dy;
        if (isCellBlocked(nx, ny, useDynamic, startCell)) return null;

        const nIdx = idxOf(nx, ny);
        const soft = nIdx === startIdx ? 0 : getCellSoftPenalty(nx, ny);
        cost += 1 + soft;
        if (!isProbe) markSwept(nx, ny);

        if (nIdx === goalIdx) return { x: nx, y: ny, cost };
        if (isNearSoftCost(nx, ny)) return { x: nx, y: ny, cost };
        if (hasCardinalForcedNeighbor(nx, ny, dx, dy)) return { x: nx, y: ny, cost };

        cx = nx;
        cy = ny;
      }
      return null;
    };

    // 迭代版对角跳跃
    const jumpDiagonal = (sx, sy, dx, dy) => {
      let cx = sx;
      let cy = sy;
      let cost = 0;

      while (++opCount <= MAX_OPS) {
        const nx = cx + dx;
        const ny = cy + dy;
        if (isCellBlocked(nx, ny, useDynamic, startCell)) return null;
        // 严格防斜穿墙角
        if (
          isCellBlocked(cx + dx, cy, useDynamic, startCell) ||
          isCellBlocked(cx, cy + dy, useDynamic, startCell)
        ) {
          return null;
        }

        const nIdx = idxOf(nx, ny);
        const soft = nIdx === startIdx ? 0 : getCellSoftPenalty(nx, ny);
        cost += Math.SQRT2 + soft;
        markSwept(nx, ny);

        if (nIdx === goalIdx) return { x: nx, y: ny, cost };
        if (isNearSoftCost(nx, ny)) return { x: nx, y: ny, cost };

        // 探测水平与垂直分量是否存在跳点（探测不重复计入路径代价）
        if (jumpCardinal(nx, ny, dx, 0, true) || jumpCardinal(nx, ny, 0, dy, true)) {
          return { x: nx, y: ny, cost };
        }

        cx = nx;
        cy = ny;
      }
      return null;
    };

    gScore[startIdx] = 0;
    const h0 = heuristic(startCell.x, startCell.y, goalCell.x, goalCell.y);
    openHeap.push({ idx: startIdx, x: startCell.x, y: startCell.y, g: 0, h: h0, f: h0 });
    markSwept(startCell.x, startCell.y);

    let found = false;
    while (openHeap.size > 0 && opCount <= MAX_OPS) {
      const current = openHeap.pop();
      if (closed[current.idx]) continue;

      closed[current.idx] = 1;
      expandedCount += 1;
      jumpPoints.push(current.idx);

      if (current.idx === goalIdx) {
        found = true;
        break;
      }

      for (const dir of DIRS) {
        const jp =
          dir.dx !== 0 && dir.dy !== 0
            ? jumpDiagonal(current.x, current.y, dir.dx, dir.dy)
            : jumpCardinal(current.x, current.y, dir.dx, dir.dy, false);
        if (!jp) continue;

        const jIdx = idxOf(jp.x, jp.y);
        if (closed[jIdx]) continue;

        const tentativeG = gScore[current.idx] + jp.cost;
        if (tentativeG < gScore[jIdx]) {
          cameFrom[jIdx] = current.idx;
          gScore[jIdx] = tentativeG;
          const h = heuristic(jp.x, jp.y, goalCell.x, goalCell.y);
          openHeap.push({ idx: jIdx, x: jp.x, y: jp.y, g: tentativeG, h, f: tentativeG + h });
        }
      }
    }

    const elapsedMs = Math.max(0, safeNow() - t0);
    const pathPoints = [];
    if (found) {
      const jpChain = [];
      let cur = goalIdx;
      while (cur !== -1) {
        jpChain.push({ x: cur % COLS, y: Math.floor(cur / COLS) });
        cur = cameFrom[cur];
      }
      jpChain.reverse();

      // 保存跳点骨架线段用于高亮展示
      for (let i = 0; i < jpChain.length - 1; i++) {
        jumpSegments.push({
          ax: jpChain[i].x + 0.5,
          ay: jpChain[i].y + 0.5,
          bx: jpChain[i + 1].x + 0.5,
          by: jpChain[i + 1].y + 0.5
        });
      }

      // 逐格补全相邻跳点，保证动态障碍物检测和小车航行平滑无跳变
      for (let i = 0; i < jpChain.length; i++) {
        const curr = jpChain[i];
        if (i === 0) {
          pathPoints.push({ x: curr.x + 0.5, y: curr.y + 0.5 });
          continue;
        }
        const prev = jpChain[i - 1];
        const sx = Math.sign(curr.x - prev.x);
        const sy = Math.sign(curr.y - prev.y);
        let px = prev.x;
        let py = prev.y;
        let guard = 0;
        while ((px !== curr.x || py !== curr.y) && guard++ < COLS + ROWS) {
          px += sx;
          py += sy;
          pathPoints.push({ x: px + 0.5, y: py + 0.5 });
        }
      }
    }

    const metrics = computePathMetrics(pathPoints);
    const hitLimit = !found && opCount > MAX_OPS;

    return {
      algoId: "jps",
      found,
      reason: found ? "" : hitLimit ? "达到步数上限" : "无可行路径",
      note,
      pathPoints,
      exploredCells,
      jumpPoints,
      jumpSegments,
      treeEdges: [],
      finalEdges: [],
      dwaArcs: [],
      exploredCount: expandedCount,
      exploredSubText: `扫过 ${sweptCount} 格`,
      exploredUnit: "跳点",
      length: metrics.length,
      totalTurnDeg: metrics.totalTurnDeg,
      turnCount: metrics.turnCount,
      avgCurvature: metrics.avgCurvature,
      elapsedMs,
      rewireCount: 0
    };
  }

  // 4. RRT（连续空间快速随机扩展树）
  function runRRT(startPt, goalPt, useDynamic, options) {
    const t0 = safeNow();
    if (!isValidPoint(startPt) || !isValidPoint(goalPt)) {
      return createEmptyAlgoResult("rrt", false, "起终点坐标无效", "", "点", "", safeNow() - t0);
    }
    const startCell = { x: Math.floor(startPt.x), y: Math.floor(startPt.y) };
    const goalCell = { x: Math.floor(goalPt.x), y: Math.floor(goalPt.y) };
    const epCheck = validateAlgorithmEndpoints(startCell, goalCell, useDynamic);
    if (!epCheck.ok) {
      return createEmptyAlgoResult("rrt", false, epCheck.reason, "", "点", "", safeNow() - t0);
    }

    const goalDist0 = Math.hypot(goalPt.x - startPt.x, goalPt.y - startPt.y);

    if (goalDist0 < 1e-4) {
      return createEmptyAlgoResult(
        "rrt",
        true,
        "",
        "起终点重合",
        "点",
        "",
        safeNow() - t0,
        [{ x: startPt.x, y: startPt.y }]
      );
    }
    if (goalDist0 < 0.5 && isSegmentCollisionFree(startPt.x, startPt.y, goalPt.x, goalPt.y, useDynamic, startPt)) {
      return createEmptyAlgoResult(
        "rrt",
        true,
        "",
        "起终点紧邻直连",
        "点",
        "",
        safeNow() - t0,
        [{ x: startPt.x, y: startPt.y }, { x: goalPt.x, y: goalPt.y }]
      );
    }

    const STEP_SIZE = 1.25;
    const GOAL_BIAS = 0.14;
    const GOAL_THRESH = 1.25;
    const rawMaxIter = options && options.maxIter !== undefined ? Number(options.maxIter) : 3200;
    const MAX_ITER = Number.isFinite(rawMaxIter) && rawMaxIter >= 0 ? Math.floor(rawMaxIter) : 3200;

    const nodes = [{ x: startPt.x, y: startPt.y, parent: -1 }];
    const treeEdges = [];
    let goalNodeIdx = -1;

    for (let iter = 0; iter < MAX_ITER; iter++) {
      const sampleGoal = Math.random() < GOAL_BIAS;
      const rx = sampleGoal ? goalPt.x : 0.25 + Math.random() * (COLS - 0.5);
      const ry = sampleGoal ? goalPt.y : 0.25 + Math.random() * (ROWS - 0.5);

      let nearestIdx = 0;
      let nearestDistSq = Infinity;
      for (let i = 0; i < nodes.length; i++) {
        const dx = rx - nodes[i].x;
        const dy = ry - nodes[i].y;
        const dSq = dx * dx + dy * dy;
        if (dSq < nearestDistSq) {
          nearestDistSq = dSq;
          nearestIdx = i;
        }
      }

      const nearest = nodes[nearestIdx];
      const dist = Math.sqrt(nearestDistSq);
      if (dist < 1e-4) continue;

      const step = Math.min(STEP_SIZE, dist);
      const nx = nearest.x + ((rx - nearest.x) / dist) * step;
      const ny = nearest.y + ((ry - nearest.y) / dist) * step;

      if (!isSegmentCollisionFree(nearest.x, nearest.y, nx, ny, useDynamic, startPt)) continue;

      const newIdx = nodes.length;
      nodes.push({ x: nx, y: ny, parent: nearestIdx });
      treeEdges.push({ ax: nearest.x, ay: nearest.y, bx: nx, by: ny });

      const dGoal = Math.hypot(goalPt.x - nx, goalPt.y - ny);
      if (dGoal <= GOAL_THRESH && isSegmentCollisionFree(nx, ny, goalPt.x, goalPt.y, useDynamic, startPt)) {
        goalNodeIdx = nodes.length;
        nodes.push({ x: goalPt.x, y: goalPt.y, parent: newIdx });
        treeEdges.push({ ax: nx, ay: ny, bx: goalPt.x, by: goalPt.y });
        break;
      }
    }

    const elapsedMs = Math.max(0, safeNow() - t0);
    const pathPoints = [];
    if (goalNodeIdx !== -1) {
      let cur = goalNodeIdx;
      while (cur !== -1) {
        pathPoints.push({ x: nodes[cur].x, y: nodes[cur].y });
        cur = nodes[cur].parent;
      }
      pathPoints.reverse();
    }

    const metrics = computePathMetrics(pathPoints);
    return {
      algoId: "rrt",
      found: goalNodeIdx !== -1,
      reason: goalNodeIdx !== -1 ? "" : "采样上限未连通",
      note: `步长 ${STEP_SIZE} / 偏置 14%`,
      pathPoints,
      exploredCells: [],
      jumpPoints: [],
      jumpSegments: [],
      treeEdges,
      finalEdges: treeEdges,
      dwaArcs: [],
      exploredCount: nodes.length,
      exploredSubText: "",
      exploredUnit: "点",
      length: metrics.length,
      totalTurnDeg: metrics.totalTurnDeg,
      turnCount: metrics.turnCount,
      avgCurvature: metrics.avgCurvature,
      elapsedMs,
      rewireCount: 0
    };
  }

  // 5. RRT*（带邻居选父 chooseParent + 局部重连 rewire + 软代价感知）
  function runRRTStar(startPt, goalPt, useDynamic, options) {
    const t0 = safeNow();
    if (!isValidPoint(startPt) || !isValidPoint(goalPt)) {
      return createEmptyAlgoResult("rrt_star", false, "起终点坐标无效", "", "点", "重连 0 次", safeNow() - t0);
    }
    const startCell = { x: Math.floor(startPt.x), y: Math.floor(startPt.y) };
    const goalCell = { x: Math.floor(goalPt.x), y: Math.floor(goalPt.y) };
    const epCheck = validateAlgorithmEndpoints(startCell, goalCell, useDynamic);
    if (!epCheck.ok) {
      return createEmptyAlgoResult("rrt_star", false, epCheck.reason, "", "点", "重连 0 次", safeNow() - t0);
    }

    const goalDist0 = Math.hypot(goalPt.x - startPt.x, goalPt.y - startPt.y);

    if (goalDist0 < 1e-4) {
      return createEmptyAlgoResult(
        "rrt_star",
        true,
        "",
        "起终点重合",
        "点",
        "重连 0 次",
        safeNow() - t0,
        [{ x: startPt.x, y: startPt.y }]
      );
    }
    if (goalDist0 < 0.5 && isSegmentCollisionFree(startPt.x, startPt.y, goalPt.x, goalPt.y, useDynamic, startPt)) {
      return createEmptyAlgoResult(
        "rrt_star",
        true,
        "",
        "起终点紧邻直连",
        "点",
        "重连 0 次",
        safeNow() - t0,
        [{ x: startPt.x, y: startPt.y }, { x: goalPt.x, y: goalPt.y }]
      );
    }

    const STEP_SIZE = 1.4;
    const NEIGHBOR_RADIUS = 3.5;
    const NEIGHBOR_RADIUS_SQ = NEIGHBOR_RADIUS * NEIGHBOR_RADIUS;
    const GOAL_BIAS = 0.12;
    const GOAL_THRESH = 1.5;
    const rawMaxIter = options && options.maxIter !== undefined ? Number(options.maxIter) : 1800;
    const MAX_ITER = Number.isFinite(rawMaxIter) && rawMaxIter >= 0 ? Math.floor(rawMaxIter) : 1800;
    const rawExtra = options && options.extraOptimizeIter !== undefined ? Number(options.extraOptimizeIter) : 420;
    const EXTRA_OPTIMIZE_ITER = Number.isFinite(rawExtra) && rawExtra >= 0 ? Math.floor(rawExtra) : 420; // 找到目标后继续采样重连，明显拉直缩短路径

    const nodes = [{ x: startPt.x, y: startPt.y, parent: -1, cost: 0, children: [] }];
    const treeEdges = [];
    let bestGoalParent = -1;
    let bestGoalCost = Infinity;
    let firstGoalIter = -1;
    let rewireCount = 0;

    // 迭代更新被重连节点的子树代价，防止递归爆栈
    const propagateCost = (rootIdx, delta) => {
      const stack = [rootIdx];
      while (stack.length > 0) {
        const curIdx = stack.pop();
        const children = nodes[curIdx].children;
        for (let i = 0; i < children.length; i++) {
          const chIdx = children[i];
          nodes[chIdx].cost += delta;
          stack.push(chIdx);
        }
      }
    };

    const removeChild = (parentIdx, childIdx) => {
      if (parentIdx < 0) return;
      const arr = nodes[parentIdx].children;
      const pos = arr.indexOf(childIdx);
      if (pos !== -1) arr.splice(pos, 1);
    };

    for (let iter = 0; iter < MAX_ITER; iter++) {
      if (firstGoalIter !== -1 && iter - firstGoalIter >= EXTRA_OPTIMIZE_ITER) break;

      const sampleGoal = firstGoalIter === -1 && Math.random() < GOAL_BIAS;
      const rx = sampleGoal ? goalPt.x : 0.25 + Math.random() * (COLS - 0.5);
      const ry = sampleGoal ? goalPt.y : 0.25 + Math.random() * (ROWS - 0.5);

      let nearestIdx = 0;
      let nearestDistSq = Infinity;
      for (let i = 0; i < nodes.length; i++) {
        const dx = rx - nodes[i].x;
        const dy = ry - nodes[i].y;
        const dSq = dx * dx + dy * dy;
        if (dSq < nearestDistSq) {
          nearestDistSq = dSq;
          nearestIdx = i;
        }
      }

      const nearest = nodes[nearestIdx];
      const dist = Math.sqrt(nearestDistSq);
      if (dist < 1e-4) continue;

      const step = Math.min(STEP_SIZE, dist);
      const nx = nearest.x + ((rx - nearest.x) / dist) * step;
      const ny = nearest.y + ((ry - nearest.y) / dist) * step;

      if (!isSegmentCollisionFree(nearest.x, nearest.y, nx, ny, useDynamic, startPt)) continue;

      // 收集邻居半径内候选点（附带欧氏距离，供精确剪枝加速）
      const neighbors = [];
      for (let i = 0; i < nodes.length; i++) {
        const dx = nx - nodes[i].x;
        const dy = ny - nodes[i].y;
        const dSq = dx * dx + dy * dy;
        if (dSq <= NEIGHBOR_RADIUS_SQ) {
          neighbors.push({ idx: i, dist: Math.sqrt(dSq) });
        }
      }

      // chooseParent：先用欧氏距离下界剪枝，仅对有希望更优的邻居做碰撞检测
      let bestParent = nearestIdx;
      let bestCost = nearest.cost + computeSegmentCost(nearest.x, nearest.y, nx, ny);
      for (let k = 0; k < neighbors.length; k++) {
        const { idx: nbIdx, dist: nbDist } = neighbors[k];
        if (nbIdx === nearestIdx) continue;
        const nb = nodes[nbIdx];
        if (nb.cost + nbDist >= bestCost - 1e-4) continue;
        if (!isSegmentCollisionFree(nb.x, nb.y, nx, ny, useDynamic, startPt)) continue;
        const segCost = computeSegmentCost(nb.x, nb.y, nx, ny);
        if (nb.cost + segCost < bestCost) {
          bestCost = nb.cost + segCost;
          bestParent = nbIdx;
        }
      }

      const newIdx = nodes.length;
      nodes.push({ x: nx, y: ny, parent: bestParent, cost: bestCost, children: [] });
      nodes[bestParent].children.push(newIdx);
      treeEdges.push({ ax: nodes[bestParent].x, ay: nodes[bestParent].y, bx: nx, by: ny });

      // rewire：同样先用欧氏下界剪枝，仅对能降低代价的邻居执行碰撞检测和子树传播
      for (let k = 0; k < neighbors.length; k++) {
        const { idx: nbIdx, dist: nbDist } = neighbors[k];
        if (nbIdx === bestParent || nbIdx === 0) continue;
        const nb = nodes[nbIdx];
        if (bestCost + nbDist >= nb.cost - 1e-4) continue;
        if (!isSegmentCollisionFree(nx, ny, nb.x, nb.y, useDynamic, startPt)) continue;
        const segCost = computeSegmentCost(nx, ny, nb.x, nb.y);
        const candCost = bestCost + segCost;
        if (candCost + 1e-4 < nb.cost) {
          const oldParent = nb.parent;
          const delta = candCost - nb.cost;
          removeChild(oldParent, nbIdx);
          nb.parent = newIdx;
          nb.cost = candCost;
          nodes[newIdx].children.push(nbIdx);
          propagateCost(nbIdx, delta);
          rewireCount += 1;
        }
      }

      // 尝试连接终点并更新全局最优目标父节点
      const dGoal = Math.hypot(goalPt.x - nx, goalPt.y - ny);
      if (dGoal <= GOAL_THRESH && isSegmentCollisionFree(nx, ny, goalPt.x, goalPt.y, useDynamic, startPt)) {
        const candGoalCost = nodes[newIdx].cost + computeSegmentCost(nx, ny, goalPt.x, goalPt.y);
        if (candGoalCost < bestGoalCost) {
          bestGoalCost = candGoalCost;
          bestGoalParent = newIdx;
          if (firstGoalIter === -1) firstGoalIter = iter;
        }
      }
    }

    // 额外检查一次：是否有重连后成本大幅下降且能直连终点的节点
    if (bestGoalParent !== -1) {
      for (let i = 0; i < nodes.length; i++) {
        const dGoal = Math.hypot(goalPt.x - nodes[i].x, goalPt.y - nodes[i].y);
        if (dGoal <= NEIGHBOR_RADIUS && nodes[i].cost + dGoal < bestGoalCost) {
          if (isSegmentCollisionFree(nodes[i].x, nodes[i].y, goalPt.x, goalPt.y, useDynamic, startPt)) {
            const gCost = nodes[i].cost + computeSegmentCost(nodes[i].x, nodes[i].y, goalPt.x, goalPt.y);
            if (gCost < bestGoalCost) {
              bestGoalCost = gCost;
              bestGoalParent = i;
            }
          }
        }
      }
    }

    const elapsedMs = Math.max(0, safeNow() - t0);
    const finalEdges = [];
    for (let i = 1; i < nodes.length; i++) {
      const p = nodes[i].parent;
      if (p >= 0) {
        finalEdges.push({ ax: nodes[p].x, ay: nodes[p].y, bx: nodes[i].x, by: nodes[i].y });
      }
    }

    const pathPoints = [];
    if (bestGoalParent !== -1) {
      finalEdges.push({ ax: nodes[bestGoalParent].x, ay: nodes[bestGoalParent].y, bx: goalPt.x, by: goalPt.y });
      pathPoints.push({ x: goalPt.x, y: goalPt.y });
      let cur = bestGoalParent;
      while (cur !== -1) {
        pathPoints.push({ x: nodes[cur].x, y: nodes[cur].y });
        cur = nodes[cur].parent;
      }
      pathPoints.reverse();
    }

    const metrics = computePathMetrics(pathPoints);
    return {
      algoId: "rrt_star",
      found: bestGoalParent !== -1,
      reason: bestGoalParent !== -1 ? "" : "采样上限未连通",
      note: state.inflateEnabled ? "重连优化 + 软代价" : `邻域重连 ${rewireCount} 次`,
      pathPoints,
      exploredCells: [],
      jumpPoints: [],
      jumpSegments: [],
      treeEdges,
      finalEdges,
      dwaArcs: [],
      exploredCount: nodes.length,
      exploredSubText: `重连 ${rewireCount} 次`,
      exploredUnit: "点",
      length: metrics.length,
      totalTurnDeg: metrics.totalTurnDeg,
      turnCount: metrics.turnCount,
      avgCurvature: metrics.avgCurvature,
      elapsedMs,
      rewireCount
    };
  }

  // 计算到终点的全局 Dijkstra 距离场（仅供 DWA 全局引导模式使用）
  function computeGuidanceDistanceField(goalCell, useDynamic) {
    const field = new Float32Array(TOTAL);
    field.fill(Infinity);
    const goalIdx = idxOf(goalCell.x, goalCell.y);
    if (walls[goalIdx] === 1 || (state.inflateEnabled && costLayer[goalIdx] === 2)) {
      return field;
    }

    const heap = new MinHeap();
    field[goalIdx] = 0;
    heap.push({ idx: goalIdx, x: goalCell.x, y: goalCell.y, g: 0, h: 0, f: 0 });

    while (heap.size > 0) {
      const cur = heap.pop();
      if (cur.g > field[cur.idx] + 1e-6) continue;

      for (const dir of DIRS) {
        const nx = cur.x + dir.dx;
        const ny = cur.y + dir.dy;
        if (!inBounds(nx, ny)) continue;
        const nIdx = idxOf(nx, ny);
        if (walls[nIdx] === 1) continue;
        if (state.inflateEnabled && costLayer[nIdx] === 2) continue;
        if (useDynamic && dynamicBlocked[nIdx] === 1) continue;

        if (dir.dx !== 0 && dir.dy !== 0) {
          if (
            walls[idxOf(cur.x + dir.dx, cur.y)] === 1 ||
            walls[idxOf(cur.x, cur.y + dir.dy)] === 1
          ) {
            continue;
          }
          if (
            state.inflateEnabled &&
            (costLayer[idxOf(cur.x + dir.dx, cur.y)] === 2 || costLayer[idxOf(cur.x, cur.y + dir.dy)] === 2)
          ) {
            continue;
          }
        }

        const stepCost = dir.cost + getCellSoftPenalty(nx, ny) * 0.45;
        const ng = cur.g + stepCost;
        if (ng < field[nIdx]) {
          field[nIdx] = ng;
          heap.push({ idx: nIdx, x: nx, y: ny, g: ng, h: 0, f: ng });
        }
      }
    }
    return field;
  }

  // 预计算 DWA 静态净空快速查表（远离开障碍物时 O(1) 返回，大幅加速前向弧线采样）
  function ensureDwaStaticClearance() {
    if (!dwaClearDirty) return;
    dwaStaticClear.fill(3.0);
    const blockedCells = [];
    for (let y = 0; y < ROWS; y++) {
      for (let x = 0; x < COLS; x++) {
        const idx = idxOf(x, y);
        if (walls[idx] === 1 || (state.inflateEnabled && costLayer[idx] === 2)) {
          blockedCells.push([x, y]);
          dwaStaticClear[idx] = -1;
        }
      }
    }
    const pad = 2;
    for (const [bx, by] of blockedCells) {
      const minY = Math.max(0, by - pad);
      const maxY = Math.min(ROWS - 1, by + pad);
      const minX = Math.max(0, bx - pad);
      const maxX = Math.min(COLS - 1, bx + pad);
      for (let y = minY; y <= maxY; y++) {
        for (let x = minX; x <= maxX; x++) {
          const idx = idxOf(x, y);
          if (dwaStaticClear[idx] < 0) continue;
          const cx = clamp(x + 0.5, bx, bx + 1);
          const cy = clamp(y + 0.5, by, by + 1);
          const d = Math.hypot(x + 0.5 - cx, y + 0.5 - cy);
          if (d < dwaStaticClear[idx]) dwaStaticClear[idx] = d;
        }
      }
    }
    dwaClearDirty = false;
  }

  // 查询 DWA 到最近障碍物/致死区的精确表面距离（含碰撞判定）
  function measureRobotClearance(px, py, useDynamic, allowStartPt) {
    let minClear = Math.min(px, COLS - px, py, ROWS - py) - ROBOT_RADIUS;
    if (minClear < 0) return -1;

    ensureDwaStaticClearance();
    const gx0 = clamp(Math.floor(px), 0, COLS - 1);
    const gy0 = clamp(Math.floor(py), 0, ROWS - 1);
    const centerClear = dwaStaticClear[idxOf(gx0, gy0)];

    const inAllowZone = allowStartPt && Math.hypot(px - allowStartPt.x, py - allowStartPt.y) < 0.55;
    if (centerClear > 1.7 && !inAllowZone) {
      minClear = Math.min(minClear, centerClear - 0.71 - ROBOT_RADIUS);
    } else {
      const minX = Math.max(0, gx0 - 2);
      const maxX = Math.min(COLS - 1, gx0 + 2);
      const minY = Math.max(0, gy0 - 2);
      const maxY = Math.min(ROWS - 1, gy0 + 2);

      for (let y = minY; y <= maxY; y++) {
        for (let x = minX; x <= maxX; x++) {
          const idx = idxOf(x, y);
          const isWall = walls[idx] === 1;
          const isLethal = !inAllowZone && state.inflateEnabled && costLayer[idx] === 2;
          if (!isWall && !isLethal) continue;

          const cx = clamp(px, x, x + 1);
          const cy = clamp(py, y, y + 1);
          const dist = Math.hypot(px - cx, py - cy) - ROBOT_RADIUS;
          if (dist < minClear) minClear = dist;
          if (minClear < 0) return -1;
        }
      }
    }

    if (useDynamic) {
      for (const obs of state.dynamicObstacles) {
        const cx = clamp(px, obs.x - obs.halfSize, obs.x + obs.halfSize);
        const cy = clamp(py, obs.y - obs.halfSize, obs.y + obs.halfSize);
        const dist = Math.hypot(px - cx, py - cy) - ROBOT_RADIUS - 0.12;
        if (dist < minClear) minClear = dist;
        if (minClear < 0) return -1;
      }
    }

    return minClear;
  }

  // 双线性采样引导场距离（遇到墙体格子自动忽略，保证平滑梯度）
  function sampleGuidanceDist(field, px, py) {
    if (!field) return Infinity;
    const gx = clamp(Math.floor(px), 0, COLS - 1);
    const gy = clamp(Math.floor(py), 0, ROWS - 1);
    const base = field[idxOf(gx, gy)];
    if (!Number.isFinite(base)) return Infinity;

    const fx = clamp(px - 0.5, 0, COLS - 1.001);
    const fy = clamp(py - 0.5, 0, ROWS - 1.001);
    const x0 = Math.floor(fx);
    const y0 = Math.floor(fy);
    const x1 = Math.min(COLS - 1, x0 + 1);
    const y1 = Math.min(ROWS - 1, y0 + 1);
    const tx = fx - x0;
    const ty = fy - y0;

    let sum = 0;
    let wSum = 0;
    const pts = [
      [x0, y0, (1 - tx) * (1 - ty)],
      [x1, y0, tx * (1 - ty)],
      [x0, y1, (1 - tx) * ty],
      [x1, y1, tx * ty]
    ];
    for (const [cx, cy, w] of pts) {
      const val = field[idxOf(cx, cy)];
      if (Number.isFinite(val)) {
        sum += val * w;
        wSum += w;
      }
    }
    return wSum > 0.01 ? sum / wSum : base;
  }

  // 计算单步 DWA（动态窗口法）：速度空间采样前向弧线并综合打分
  function computeDwaStep(pose, vel, goalPt, useDynamic, guidanceField, allowStartPt, options) {
    if (!pose || !goalPt || !Number.isFinite(pose.x) || !Number.isFinite(pose.y) || !Number.isFinite(pose.angle) || !Number.isFinite(goalPt.x) || !Number.isFinite(goalPt.y)) {
      return { v: 0, omega: 0, arcs: [], evalCount: 0, foundValid: false };
    }

    const vMin = 0.0;
    const rawVMax = options && options.vMax !== undefined ? Number(options.vMax) : 5.4;
    const vMax = Number.isFinite(rawVMax) && rawVMax >= 0 ? rawVMax : 5.4;
    const wMax = 3.2;
    const accV = 12.0;
    const accW = 10.5;
    const predictSteps = 12; // 1.08 秒前向预测

    const curV = vel && Number.isFinite(vel.v) ? clamp(vel.v, vMin, vMax) : 0;
    const curW = vel && Number.isFinite(vel.omega) ? clamp(vel.omega, -wMax, wMax) : 0;

    const winVMin = Math.max(vMin, curV - accV * DWA_FIXED_DT * 1.4);
    const winVMax = Math.min(vMax, curV + accV * DWA_FIXED_DT * 1.4);
    const winWMin = Math.max(-wMax, curW - accW * DWA_FIXED_DT * 1.5);
    const winWMax = Math.min(wMax, curW + accW * DWA_FIXED_DT * 1.5);

    const vSamples = winVMax - winVMin < 1e-6 ? 1 : 5;
    const wSamples = winWMax - winWMin < 1e-6 ? 1 : 13;

    const useGuide =
      guidanceField && Number.isFinite(sampleGuidanceDist(guidanceField, pose.x, pose.y));
    const curGoalDist = useGuide
      ? sampleGuidanceDist(guidanceField, pose.x, pose.y)
      : Math.hypot(goalPt.x - pose.x, goalPt.y - pose.y);

    // 预计算局部目标引导方向角（纯局部模式直指终点；引导模式取距离场最速下降方向）
    let guideAngle = Math.atan2(goalPt.y - pose.y, goalPt.x - pose.x);
    if (useGuide) {
      let bestGradDist = curGoalDist;
      const sampleR = 1.1;
      for (let i = 0; i < 16; i++) {
        const ang = (i / 16) * Math.PI * 2;
        const sx = pose.x + Math.cos(ang) * sampleR;
        const sy = pose.y + Math.sin(ang) * sampleR;
        const d = sampleGuidanceDist(guidanceField, sx, sy);
        if (d < bestGradDist - 0.02) {
          bestGradDist = d;
          guideAngle = ang;
        }
      }
    }

    const arcs = [];
    let bestScore = -Infinity;
    let bestArc = null;
    let evalCount = 0;

    for (let iv = 0; iv < vSamples; iv++) {
      const v =
        vSamples === 1 ? winVMax : winVMin + ((winVMax - winVMin) * iv) / (vSamples - 1);

      for (let iw = 0; iw < wSamples; iw++) {
        const w =
          wSamples === 1 ? 0 : winWMin + ((winWMax - winWMin) * iw) / (wSamples - 1);

        evalCount += 1;
        let x = pose.x;
        let y = pose.y;
        let th = pose.angle;
        const pts = [{ x, y }];

        let blocked = false;
        let minClear = Infinity;
        let softSum = 0;

        for (let s = 0; s < predictSteps; s++) {
          x += v * Math.cos(th) * DWA_FIXED_DT;
          y += v * Math.sin(th) * DWA_FIXED_DT;
          th = normalizeAngle(th + w * DWA_FIXED_DT);
          pts.push({ x, y });

          const clr = measureRobotClearance(x, y, useDynamic, allowStartPt);
          if (clr < 0) {
            blocked = true;
            break;
          }
          if (clr < minClear) minClear = clr;
          if (state.inflateEnabled) {
            softSum += getCellSoftPenalty(Math.floor(x), Math.floor(y));
          }
        }

        const arc = { points: pts, v, omega: w, blocked, selected: false, score: -Infinity };
        arcs.push(arc);
        if (blocked) continue;

        const endDist = useGuide
          ? sampleGuidanceDist(guidanceField, x, y)
          : Math.hypot(goalPt.x - x, goalPt.y - y);
        if (!Number.isFinite(endDist)) continue;

        const progress = (curGoalDist - endDist) / Math.max(0.5, vMax * predictSteps * DWA_FIXED_DT);
        const angleToTarget = useGuide ? guideAngle : Math.atan2(goalPt.y - y, goalPt.x - x);
        const headingAlign = (Math.cos(normalizeAngle(angleToTarget - th)) + 1) * 0.5;
        const clearanceScore = clamp(minClear / 1.4, 0, 1);
        const velScore = vMax > 1e-6 ? v / vMax : 0;
        const softPenalty = state.inflateEnabled ? (softSum / predictSteps) * 0.24 : 0;

        // 稍微鼓励优先前进而不是无谓原地打转，但朝向偏差大时允许原地旋转脱困
        const spinPenalty = v < 0.25 ? 0.35 : 0;
        const score =
          2.6 * progress +
          1.35 * headingAlign +
          0.65 * clearanceScore +
          0.45 * velScore -
          softPenalty -
          spinPenalty;

        arc.score = score;
        if (score > bestScore) {
          bestScore = score;
          bestArc = arc;
        }
      }
    }

    // 若全部前向弧线都被挡住，尝试温和原地转向脱困
    if (!bestArc) {
      const turnDir = normalizeAngle(guideAngle - pose.angle) >= 0 ? 1 : -1;
      return {
        v: 0,
        omega: turnDir * wMax * 0.85,
        arcs,
        evalCount,
        foundValid: false
      };
    }

    bestArc.selected = true;
    return {
      v: bestArc.v,
      omega: bestArc.omega,
      arcs,
      evalCount,
      foundValid: true
    };
  }

  // 6. DWA 离线完整模拟（用于同图对比 PK 模式，带超时和防卡死保护）
  function runDWASimulation(startPt, goalPt, useDynamic, options) {
    const t0 = safeNow();
    if (!isValidPoint(startPt) || !isValidPoint(goalPt)) {
      return createEmptyAlgoResult("dwa", false, "起终点坐标无效", "", "条", "0 控制步", safeNow() - t0);
    }
    const startCell = { x: Math.floor(startPt.x), y: Math.floor(startPt.y) };
    const goalCell = { x: Math.floor(goalPt.x), y: Math.floor(goalPt.y) };
    const epCheck = validateAlgorithmEndpoints(startCell, goalCell, useDynamic);
    if (!epCheck.ok) {
      return createEmptyAlgoResult(
        "dwa",
        false,
        epCheck.reason,
        state.dwaGuided ? "全局引导（阻断）" : "纯局部窗口（阻断）",
        "条",
        "端点不可通行",
        safeNow() - t0
      );
    }

    const startGoalDist = Math.hypot(goalPt.x - startPt.x, goalPt.y - startPt.y);
    if (startGoalDist < 1e-4) {
      return createEmptyAlgoResult(
        "dwa",
        true,
        "",
        "起终点重合",
        "条",
        "0 控制步",
        safeNow() - t0,
        [{ x: startPt.x, y: startPt.y }]
      );
    }

    const guidanceField = state.dwaGuided ? computeGuidanceDistanceField(goalCell, useDynamic) : null;

    // 若启用全局引导且距离场显示起点与终点不连通，直接诚实返回无可行路径，避免无谓超时等待
    if (guidanceField && !Number.isFinite(sampleGuidanceDist(guidanceField, startPt.x, startPt.y))) {
      return {
        algoId: "dwa",
        found: false,
        reason: "无可行路径",
        note: "全局引导（不可达）",
        pathPoints: [{ x: startPt.x, y: startPt.y }],
        exploredCells: [],
        jumpPoints: [],
        jumpSegments: [],
        treeEdges: [],
        finalEdges: [],
        dwaArcs: [],
        exploredCount: 0,
        exploredSubText: "引导场判定阻断",
        exploredUnit: "条",
        length: 0,
        totalTurnDeg: 0,
        turnCount: 0,
        avgCurvature: 0,
        elapsedMs: Math.max(0, safeNow() - t0),
        rewireCount: 0
      };
    }

    let initAngle = Math.atan2(goalPt.y - startPt.y, goalPt.x - startPt.x);
    if (guidanceField) {
      const curD = sampleGuidanceDist(guidanceField, startPt.x, startPt.y);
      let bestD = curD;
      for (let i = 0; i < 16; i++) {
        const ang = (i / 16) * Math.PI * 2;
        const d = sampleGuidanceDist(guidanceField, startPt.x + Math.cos(ang) * 1.1, startPt.y + Math.sin(ang) * 1.1);
        if (d < bestD - 0.02) {
          bestD = d;
          initAngle = ang;
        }
      }
    }

    const pose = { x: startPt.x, y: startPt.y, angle: initAngle };
    const vel = { v: 0, omega: 0 };
    const pathPoints = [{ x: pose.x, y: pose.y }];
    const history = [{ x: pose.x, y: pose.y }];
    let snapshotArcs = [];
    let midArcs = [];

    const rawMaxSteps = options && options.maxSteps !== undefined ? Number(options.maxSteps) : 320;
    const MAX_STEPS = Number.isFinite(rawMaxSteps) && rawMaxSteps >= 0 ? Math.floor(rawMaxSteps) : 320;
    const GOAL_DIST = 0.62;
    let totalEvals = 0;
    let found = false;
    let reason = "达到步数上限";

    for (let step = 0; step < MAX_STEPS; step++) {
      if (Math.hypot(goalPt.x - pose.x, goalPt.y - pose.y) <= GOAL_DIST) {
        pathPoints.push({ x: goalPt.x, y: goalPt.y });
        found = true;
        reason = "";
        break;
      }

      const res = computeDwaStep(pose, vel, goalPt, useDynamic, guidanceField, startPt, options);
      totalEvals += res.evalCount;
      vel.v = Number.isFinite(res.v) ? res.v : 0;
      vel.omega = Number.isFinite(res.omega) ? res.omega : 0;

      if (step === 6) midArcs = res.arcs;
      snapshotArcs = res.arcs;

      const nextX = pose.x + vel.v * Math.cos(pose.angle) * DWA_FIXED_DT;
      const nextY = pose.y + vel.v * Math.sin(pose.angle) * DWA_FIXED_DT;
      const nextAngle = normalizeAngle(pose.angle + vel.omega * DWA_FIXED_DT);

      if (
        Number.isFinite(nextX) &&
        Number.isFinite(nextY) &&
        measureRobotClearance(nextX, nextY, useDynamic, startPt) >= 0
      ) {
        pose.x = nextX;
        pose.y = nextY;
      }
      if (Number.isFinite(nextAngle)) pose.angle = nextAngle;
      pathPoints.push({ x: pose.x, y: pose.y });

      // 卡死 / 原地兜圈检测
      history.push({ x: pose.x, y: pose.y });
      if (history.length > 36) {
        const old = history.shift();
        if (Math.hypot(pose.x - old.x, pose.y - old.y) < 0.3) {
          reason = state.dwaGuided ? "窄道/障碍卡死" : "局部极小/卡死";
          break;
        }
      }
    }

    const elapsedMs = Math.max(0, safeNow() - t0);
    const metrics = computePathMetrics(pathPoints);
    const mergedArcs = midArcs.length > 0 ? midArcs.concat(snapshotArcs) : snapshotArcs;

    return {
      algoId: "dwa",
      found,
      reason,
      note: state.dwaGuided ? "全局引导" : "纯局部窗口",
      pathPoints,
      exploredCells: [],
      jumpPoints: [],
      jumpSegments: [],
      treeEdges: [],
      finalEdges: [],
      dwaArcs: mergedArcs,
      exploredCount: totalEvals,
      exploredSubText: `${pathPoints.length - 1} 控制步`,
      exploredUnit: "条",
      length: metrics.length,
      totalTurnDeg: metrics.totalTurnDeg,
      turnCount: metrics.turnCount,
      avgCurvature: metrics.avgCurvature,
      elapsedMs,
      rewireCount: 0
    };
  }

  // 统一算法调度器
  function executeAlgorithm(algoId, startPt, goalPt, useDynamic, options) {
    if (!isValidPoint(startPt) || !isValidPoint(goalPt)) {
      const unit = algoId === "dwa" ? "条" : algoId === "jps" ? "跳点" : algoId === "rrt" || algoId === "rrt_star" ? "点" : "个";
      return createEmptyAlgoResult(algoId, false, "起终点坐标无效", "", unit, "", 0);
    }
    const startCell = { x: Math.floor(startPt.x), y: Math.floor(startPt.y) };
    const goalCell = { x: Math.floor(goalPt.x), y: Math.floor(goalPt.y) };

    if (algoId === "astar") return runGridSearch("astar", startCell, goalCell, useDynamic);
    if (algoId === "dijkstra") return runGridSearch("dijkstra", startCell, goalCell, useDynamic);
    if (algoId === "jps") return runJPS(startCell, goalCell, useDynamic);
    if (algoId === "rrt") return runRRT(startPt, goalPt, useDynamic, options);
    if (algoId === "rrt_star") return runRRTStar(startPt, goalPt, useDynamic, options);
    if (algoId === "dwa") return runDWASimulation(startPt, goalPt, useDynamic, options);
    return runGridSearch("astar", startCell, goalCell, useDynamic);
  }

  // ==================== 起点/终点合法性校验 ====================

  function validateStartGoal() {
    if (!state.start || !inBounds(state.start.x, state.start.y)) {
      return { ok: false, title: "起点位置无效", msg: "起点超出地图范围，请重新设置起点。" };
    }
    if (!state.goal || !inBounds(state.goal.x, state.goal.y)) {
      return { ok: false, title: "终点位置无效", msg: "终点超出地图范围，请重新设置终点。" };
    }
    if (walls[idxOf(state.start.x, state.start.y)] === 1) {
      return { ok: false, title: "起点不可通行", msg: "起点被障碍物占据，请重新设置起点。" };
    }
    if (state.inflateEnabled && costLayer[idxOf(state.start.x, state.start.y)] === 2) {
      return {
        ok: false,
        title: "起点位于致死红区",
        msg: "起点在双层膨胀的危险红区内，请移开起点、减小致死半径或关闭代价层。"
      };
    }
    if (walls[idxOf(state.goal.x, state.goal.y)] === 1) {
      return { ok: false, title: "终点不可通行", msg: "终点被障碍物占据，请重新设置终点。" };
    }
    if (state.inflateEnabled && costLayer[idxOf(state.goal.x, state.goal.y)] === 2) {
      return {
        ok: false,
        title: "终点位于致死红区",
        msg: "终点在双层膨胀的危险红区内，请移开终点、减小致死半径或关闭代价层。"
      };
    }
    return { ok: true };
  }

  // ==================== 单算法实时演示 & 动态重规划 ====================

  function isPathBlockedAhead() {
    if (state.dynamicObstacles.length === 0 || state.pathSegments.length === 0) return false;

    const lookAheadDist = 7.5;
    const curDist = state.robot.distanceTraveled;
    const endDist = Math.min(state.totalPathLength, curDist + lookAheadDist);

    for (let d = curDist + 0.3; d <= endDist; d += 0.35) {
      const pt = samplePathAt(d);
      const gx = Math.floor(pt.x);
      const gy = Math.floor(pt.y);
      if (inBounds(gx, gy) && dynamicBlocked[idxOf(gx, gy)] === 1) return true;
      for (const obs of state.dynamicObstacles) {
        if (Math.hypot(pt.x - obs.x, pt.y - obs.y) < obs.halfSize + 0.32) return true;
      }
    }

    if (state.lidarEnabled && state.lidarHits.length > 0) {
      for (const hit of state.lidarHits) {
        if (hit.hitType === "dynamic" && hit.dist < 4.2) {
          for (let d = curDist + 0.25; d <= Math.min(state.totalPathLength, curDist + 4.8); d += 0.45) {
            const pt = samplePathAt(d);
            if (Math.hypot(pt.x - hit.x, pt.y - hit.y) < 0.72) return true;
          }
        }
      }
    }
    return false;
  }

  function triggerDynamicReplan() {
    recomputeDynamicBlocked();
    const startPt = { x: state.robot.x, y: state.robot.y };
    const goalPt = { x: state.goal.x + 0.5, y: state.goal.y + 0.5 };
    const result = executeAlgorithm(state.selectedAlgo, startPt, goalPt, true);

    state.replanCooldown = 0.3;
    state.calcTimeMs = result.elapsedMs;

    if (result.found && result.pathPoints.length >= 1) {
      state.replanCount += 1;
      state.replanFlash = 0.85;
      state.activeResult = result;

      const smoothPoints = [{ x: state.robot.x, y: state.robot.y }];
      for (let i = 1; i < result.pathPoints.length; i++) {
        smoothPoints.push(result.pathPoints[i]);
      }
      if (smoothPoints.length === 1) smoothPoints.push(goalPt);

      const built = buildPathSegmentsFromPoints(smoothPoints);
      state.pathSegments = built.segments;
      state.totalPathLength = built.total;
      state.robot.distanceTraveled = 0;

      // 重规划后直接展示完整搜索层和路径
      state.exploredShown = getExplorationTotal(result);
      state.pathShown = result.pathPoints.length;
      state.phase = "moving";

      updateMetrics(
        result.length,
        result.totalTurnDeg,
        result.exploredCount,
        result.elapsedMs,
        result.exploredUnit
      );
      setStatus(
        "moving",
        `检测到动态障碍物 · ${ALGO_MAP[state.selectedAlgo].name} 已重规划 (${state.replanCount}次)`,
        "激光雷达/路径监测发现前方受阻，已从当前位置实时重新规划绕行。"
      );
      return true;
    }

    state.phase = "waiting";
    setStatus(
      "searching",
      "前方被动态障碍物封堵 · 等待重规划…",
      "正在持续扫描周围环境，待动态障碍物移开后将自动重规划继续前进。"
    );
    return false;
  }

  function samplePathAt(distance) {
    const segs = state.pathSegments;
    if (segs.length === 0) return { x: state.start.x + 0.5, y: state.start.y + 0.5, angle: 0 };
    if (!Number.isFinite(distance) || distance <= 0) return { x: segs[0].ax, y: segs[0].ay, angle: segs[0].angle };
    if (distance >= state.totalPathLength) {
      const last = segs[segs.length - 1];
      return { x: last.bx, y: last.by, angle: last.angle };
    }
    for (const seg of segs) {
      if (distance <= seg.endDist) {
        const t = seg.len > 0 ? clamp((distance - seg.startDist) / seg.len, 0, 1) : 0;
        return {
          x: seg.ax + (seg.bx - seg.ax) * t,
          y: seg.ay + (seg.by - seg.ay) * t,
          angle: seg.angle
        };
      }
    }
    const last = segs[segs.length - 1];
    return { x: last.bx, y: last.by, angle: last.angle };
  }

  function getExplorationTotal(result) {
    if (!result) return 0;
    if (result.algoId === "rrt" || result.algoId === "rrt_star") {
      return result.treeEdges.length;
    }
    return result.exploredCells.length;
  }

  function startPlanning() {
    if (isPlanningBusy) return;
    isPlanningBusy = true;
    try {
      clearSearchResult(false);
      recomputeCostmap();
      recomputeDynamicBlocked();

      const check = validateStartGoal();
      if (!check.ok) {
        state.phase = "error";
        updateMetrics(null, null, 0, 0, state.selectedAlgo === "dwa" ? "条" : "个");
        setStatus("error", check.title, check.msg);
        render();
        return;
      }

      // 单独运行 DWA：直接启动实时速度空间动态窗口控制！
      if (state.selectedAlgo === "dwa") {
        resetRobotToStart();
        resetDwaRuntime();
        if (isSameCell(state.start, state.goal)) {
          state.phase = "done";
          metricExploredLabel.textContent = ALGO_MAP.dwa.exploredLabel;
          updateMetrics(0, 0, 0, 0, "条");
          computeLidarScan();
          setStatus("success", "起点与终点重合", "小车已在目标位置。");
          render();
          return;
        }
        state.dwa.guidanceField = state.dwaGuided
          ? computeGuidanceDistanceField(state.goal, false)
          : null;
        if (state.dwa.guidanceField) {
          const sx = state.robot.x;
          const sy = state.robot.y;
          let bestD = sampleGuidanceDist(state.dwa.guidanceField, sx, sy);
          for (let i = 0; i < 16; i++) {
            const ang = (i / 16) * Math.PI * 2;
            const d = sampleGuidanceDist(
              state.dwa.guidanceField,
              sx + Math.cos(ang) * 1.1,
              sy + Math.sin(ang) * 1.1
            );
            if (d < bestD - 0.02) {
              bestD = d;
              state.robot.angle = ang;
            }
          }
        }
        state.dwa.trace = [{ x: state.robot.x, y: state.robot.y }];
        state.dwa.history = [{ x: state.robot.x, y: state.robot.y }];
        state.phase = "dwa_moving";
        metricExploredLabel.textContent = ALGO_MAP.dwa.exploredLabel;
        updateMetrics(null, null, 0, 0, "条");
        computeLidarScan();
        setStatus(
          "moving",
          `DWA 实时动态窗口航行中（${state.dwaGuided ? "全局引导" : "纯局部"}）`,
          "绿色弧线为可通行候选 (v, ω) 轨迹，灰色为碰撞轨迹，高亮黄绿粗线为当前最优选择；可随时添加动态障碍物测试实时避障！"
        );
        ensureLoopRunning();
        return;
      }

      // 退出 PK 高亮，切回单算法演示
      if (state.pkResults.length > 0 && state.pkViewMode === "single") {
        state.pkViewMode = "overlay";
        syncPkModeButtons();
      }

      const startPt = { x: state.start.x + 0.5, y: state.start.y + 0.5 };
      const goalPt = { x: state.goal.x + 0.5, y: state.goal.y + 0.5 };
      const useDynamic = state.dynamicObstacles.length > 0;

      let result = executeAlgorithm(state.selectedAlgo, startPt, goalPt, useDynamic);
      if (!result.found && useDynamic) {
        result = executeAlgorithm(state.selectedAlgo, startPt, goalPt, false);
      }

      state.activeResult = result;
      state.calcTimeMs = result.elapsedMs;
      state.exploredShown = 0;
      state.pathShown = 0;

      if (result.found) {
        const built = buildPathSegmentsFromPoints(result.pathPoints);
        state.pathSegments = built.segments;
        state.totalPathLength = built.total;
      } else {
        state.pathSegments = [];
        state.totalPathLength = 0;
      }

      resetRobotToStart();
      computeLidarScan();
      state.phase = "exploring";
      state.lastFrameTime = safeNow();

      const meta = ALGO_MAP[state.selectedAlgo];
      metricExploredLabel.textContent = meta.exploredLabel;
      updateMetrics(null, null, 0, state.calcTimeMs, result.exploredUnit);
      setStatus(
        "searching",
        `正在演示 ${meta.name} 搜索过程…`,
        result.note ? `当前模式：${result.note}。观察画布中的探索波前或采样树生长动画。` : meta.desc
      );
      ensureLoopRunning();
    } finally {
      isPlanningBusy = false;
    }
  }

  // 主动画循环
  function animationLoop(now) {
    const safeTs = Number.isFinite(now) ? now : safeNow();
    const dt = clamp((safeTs - state.lastFrameTime) / 1000, 0, 0.05);
    state.lastFrameTime = safeTs;

    if (state.replanCooldown > 0) state.replanCooldown = Math.max(0, state.replanCooldown - dt);
    if (state.replanFlash > 0) state.replanFlash = Math.max(0, state.replanFlash - dt);

    updateDynamicObstacles(dt);

    if (state.phase === "exploring" && state.activeResult) {
      const total = getExplorationTotal(state.activeResult);
      const speedPerSec =
        state.activeResult.algoId === "rrt" || state.activeResult.algoId === "rrt_star"
          ? Math.max(260, Math.min(1800, total * 1.15))
          : Math.max(200, Math.min(950, total * 1.2));

      state.exploredShown = Math.min(total, state.exploredShown + Math.max(1, Math.round(speedPerSec * dt)));
      const ratio = total > 0 ? state.exploredShown / total : 1;
      updateMetrics(
        null,
        null,
        Math.round(state.activeResult.exploredCount * ratio),
        state.calcTimeMs,
        state.activeResult.exploredUnit
      );

      if (state.exploredShown >= total) {
        if (state.activeResult.found) {
          state.phase = "pathing";
          state.pathShown = 1;
          setStatus(
            "searching",
            `正在点亮 ${ALGO_MAP[state.activeResult.algoId].name} 路径…`,
            state.activeResult.algoId === "rrt_star"
              ? `RRT* 已完成 ${state.activeResult.rewireCount} 次局部重连优化，正在绘制最终更短更直的路径！`
              : "搜索完成！正在逐段生成规划路径。"
          );
        } else {
          state.phase = "error";
          updateMetrics(
            null,
            null,
            state.activeResult.exploredCount,
            state.calcTimeMs,
            state.activeResult.exploredUnit
          );
          setStatus(
            "error",
            `${ALGO_MAP[state.activeResult.algoId].name} 未找到可行路径`,
            `原因：${state.activeResult.reason || "路径受阻"}。请擦除部分障碍物或调整代价层后再试。`
          );
        }
      }
    } else if (state.phase === "pathing" && state.activeResult) {
      const pathLen = state.activeResult.pathPoints.length;
      const segsPerSec = Math.max(36, pathLen * 2.4);
      state.pathShown = Math.min(pathLen, state.pathShown + Math.max(1, segsPerSec * dt));

      if (state.pathShown >= pathLen) {
        state.pathShown = pathLen;
        updateMetrics(
          state.activeResult.length,
          state.activeResult.totalTurnDeg,
          state.activeResult.exploredCount,
          state.calcTimeMs,
          state.activeResult.exploredUnit
        );

        if (state.totalPathLength <= 0.001) {
          state.phase = "done";
          setStatus("success", "起点与终点重合", "小车已在目标位置。");
        } else {
          state.phase = "moving";
          state.robot.distanceTraveled = 0;
          const p0 = samplePathAt(0);
          state.robot.x = p0.x;
          state.robot.y = p0.y;
          state.robot.angle = p0.angle;
          setStatus(
            "moving",
            `小车正沿 ${ALGO_MAP[state.activeResult.algoId].name} 路径航行…`,
            "拖动「小车速度」滑块可实时调速；点击「添加动态障碍物」可测试实时重规划！"
          );
        }
      }
    } else if (state.phase === "moving") {
      computeLidarScan();
      if (state.replanCooldown <= 0 && isPathBlockedAhead()) {
        triggerDynamicReplan();
      }
      if (state.phase === "moving") {
        state.robot.distanceTraveled = Math.min(
          state.totalPathLength,
          state.robot.distanceTraveled + state.speed * dt
        );
        const sample = samplePathAt(state.robot.distanceTraveled);
        state.robot.x = sample.x;
        state.robot.y = sample.y;
        state.robot.angle = lerpAngle(state.robot.angle, sample.angle, Math.min(1, dt * 16));

        if (state.robot.distanceTraveled >= state.totalPathLength) {
          state.phase = "done";
          const suffix = state.replanCount > 0 ? `（重规划 ${state.replanCount} 次）` : "";
          setStatus(
            "success",
            `已到达终点！${suffix}`,
            "可切换其他算法继续演示，或点击「一键同图 PK」进行横向量化对比。"
          );
        }
      }
    } else if (state.phase === "dwa_moving") {
      // DWA 实时闭环控制：按小车速度滑块等比例缩放虚拟控制频率，保证运动弧线真实一致
      const rate = clamp(state.speed / 5.4, 0.35, 2.5);
      state.dwa.accum += dt * rate;
      const goalPt = { x: state.goal.x + 0.5, y: state.goal.y + 0.5 };
      const useDyn = state.dynamicObstacles.length > 0;
      const startPt = { x: state.start.x + 0.5, y: state.start.y + 0.5 };

      while (state.dwa.accum >= DWA_FIXED_DT && state.phase === "dwa_moving") {
        state.dwa.accum -= DWA_FIXED_DT;

        if (Math.hypot(goalPt.x - state.robot.x, goalPt.y - state.robot.y) <= 0.62) {
          state.dwa.trace.push({ x: goalPt.x, y: goalPt.y });
          const m = computePathMetrics(state.dwa.trace);
          updateMetrics(m.length, m.totalTurnDeg, state.dwa.evalTotal, state.calcTimeMs, "条");
          state.phase = "done";
          setStatus(
            "success",
            `DWA 已安全抵达终点！（${state.dwa.steps} 步）`,
            "DWA 通过速度空间采样实时避开了所有障碍物，可切换到「一键同图 PK」对比其平滑度表现。"
          );
          break;
        }

        const tStep0 = safeNow();
        const res = computeDwaStep(
          { x: state.robot.x, y: state.robot.y, angle: state.robot.angle },
          { v: state.dwa.v, omega: state.dwa.omega },
          goalPt,
          useDyn,
          state.dwa.guidanceField,
          startPt
        );
        state.calcTimeMs += Math.max(0, safeNow() - tStep0);
        state.dwa.evalTotal += res.evalCount;
        state.dwa.v = Number.isFinite(res.v) ? res.v : 0;
        state.dwa.omega = Number.isFinite(res.omega) ? res.omega : 0;
        state.dwa.arcs = res.arcs;
        state.dwa.steps += 1;

        const nextX = state.robot.x + state.dwa.v * Math.cos(state.robot.angle) * DWA_FIXED_DT;
        const nextY = state.robot.y + state.dwa.v * Math.sin(state.robot.angle) * DWA_FIXED_DT;
        const nextAngle = normalizeAngle(state.robot.angle + state.dwa.omega * DWA_FIXED_DT);

        if (measureRobotClearance(nextX, nextY, useDyn, startPt) >= 0) {
          state.robot.x = nextX;
          state.robot.y = nextY;
        }
        state.robot.angle = nextAngle;
        state.dwa.trace.push({ x: state.robot.x, y: state.robot.y });
        state.dwa.history.push({ x: state.robot.x, y: state.robot.y });

        if (state.dwa.history.length > 52) {
          const old = state.dwa.history.shift();
          if (Math.hypot(state.robot.x - old.x, state.robot.y - old.y) < 0.25) {
            state.phase = "error";
            const m = computePathMetrics(state.dwa.trace);
            updateMetrics(m.length, m.totalTurnDeg, state.dwa.evalTotal, state.calcTimeMs, "条");
            setStatus(
              "error",
              `DWA 未到达（${state.dwaGuided ? "窄道/障碍卡死" : "陷入局部极小"}）`,
              state.dwaGuided
                ? "当前障碍布局过窄，机器人圆体半径无法平滑转弯通过。"
                : "这正是纯局部 DWA 的经典局限：遇到 U 型凹槽或长挡板容易卡死！开启「DWA 全局距离引导」后再试。"
            );
            break;
          }
        }

        if (state.dwa.steps >= 520) {
          state.phase = "error";
          const m = computePathMetrics(state.dwa.trace);
          updateMetrics(m.length, m.totalTurnDeg, state.dwa.evalTotal, state.calcTimeMs, "条");
          setStatus("error", "DWA 达到步数上限", "已保护性停止，请调整障碍布局或开启全局距离引导。");
          break;
        }

        if (state.dwa.steps % 3 === 0) {
          const m = computePathMetrics(state.dwa.trace);
          updateMetrics(m.length, m.totalTurnDeg, state.dwa.evalTotal, state.calcTimeMs, "条");
        }
      }
    } else if (state.phase === "waiting") {
      computeLidarScan();
      if (state.replanCooldown <= 0) {
        triggerDynamicReplan();
      }
    }

    computeLidarScan();
    render();

    if (needsLoop()) {
      state.rafId = requestAnimationFrame(animationLoop);
    } else {
      state.rafId = null;
    }
  }

  // ==================== 同地图对比 PK 模式 ====================

  function syncPkModeButtons() {
    const isOverlay = state.pkViewMode === "overlay";
    const isSingle = state.pkViewMode === "single";
    btnPkOverlay.classList.toggle("active", isOverlay);
    btnPkSingle.classList.toggle("active", isSingle);
    setAriaPressed(btnPkOverlay, isOverlay);
    setAriaPressed(btnPkSingle, isSingle);
  }

  function runComparisonPK() {
    if (isPkBusy) return;
    isPkBusy = true;
    try {
      const selectedIds = pkAlgoCheckboxes.filter((cb) => cb.checked).map((cb) => cb.value);
      if (selectedIds.length === 0) {
        setStatus("error", "未勾选算法", "请至少勾选 1 个参与同图对比 PK 的算法。");
        return;
      }

      // 停掉正在播放的单算法动画，确保 PK 计时纯净准确
      clearSearchResult(false);
      recomputeCostmap();

      const check = validateStartGoal();
      if (!check.ok) {
        setStatus("error", check.title, check.msg);
        render();
        return;
      }

      const startPt = { x: state.start.x + 0.5, y: state.start.y + 0.5 };
      const goalPt = { x: state.goal.x + 0.5, y: state.goal.y + 0.5 };

      // 在完全相同的静态地图、起终点和代价层设置下，依次同步执行并精确计时
      const results = [];
      for (const id of selectedIds) {
        results.push(executeAlgorithm(id, startPt, goalPt, false));
      }

      state.pkResults = results;
      state.pkViewMode = "overlay";
      state.pkSelectedAlgoId = null;
      syncPkModeButtons();

      const successCount = results.filter((r) => r.found).length;
      const costLabel = state.inflateEnabled
        ? `双层膨胀（红 ${state.lethalRadius.toFixed(1)} / 黄 ${state.softRadius.toFixed(1)}）`
        : "无膨胀";
      pkMeta.textContent = `已完成 ${results.length} 个算法同图评测（${successCount} 个成功到达 · ${costLabel}）· 点击任意行高亮探索过程`;

      renderPkTable();
      setStatus(
        "success",
        `同图 PK 完成 · ${successCount}/${results.length} 到达终点`,
        "画布已叠加显示所有成功算法的路径；点击 PK 表格任意一行可聚焦查看该算法的波前 / 跳点 / 采样树 / 预测弧线！"
      );
      render();

      // 若小屏幕下表格在可视区外，温和滚动至可见区域
      const pkPanel = document.getElementById("pkPanel");
      if (pkPanel && typeof pkPanel.getBoundingClientRect === "function") {
        const rect = pkPanel.getBoundingClientRect();
        const winH = typeof window !== "undefined" && Number.isFinite(window.innerHeight) ? window.innerHeight : 0;
        if (rect && Number.isFinite(rect.top) && winH > 0 && rect.top > winH - 60 && typeof pkPanel.scrollIntoView === "function") {
          pkPanel.scrollIntoView({ behavior: "smooth", block: "nearest" });
        }
      }
    } finally {
      isPkBusy = false;
    }
  }

  function renderPkTable() {
    if (state.pkResults.length === 0) {
      pkTableBody.innerHTML =
        '<tr class="pk-empty-row"><td colspan="5">尚未运行同图对比，点击右上角「一键同图 PK」立即生成实测数据；点击结果行可在画布高亮对应算法路径与探索过程。</td></tr>';
      return;
    }

    // 计算每一列的最优值（仅统计成功到达且为有限数值的指标，防止 NaN/Infinity 污染整列）
    const okList = state.pkResults.filter((r) => r.found);
    const safeMin = (vals) => {
      const finite = vals.filter((v) => Number.isFinite(v));
      return finite.length > 0 ? Math.min(...finite) : Infinity;
    };
    const minExplored = safeMin(okList.map((r) => r.exploredCount));
    const minLength = safeMin(okList.map((r) => r.length));
    const minTurn = safeMin(okList.map((r) => r.totalTurnDeg));
    const minTime = safeMin(okList.map((r) => r.elapsedMs));

    const badge = '<span class="best-badge">🥇 最优</span>';
    const rowsHtml = state.pkResults
      .map((r) => {
        const meta = ALGO_MAP[r.algoId] || { name: r.algoId || "未知" };
        const isSelected = state.pkSelectedAlgoId === r.algoId;
        const rowClass = `${isSelected ? "pk-row-selected" : ""} ${!r.found ? "pk-row-failed" : ""}`.trim();

        const exploredVal = Number.isFinite(r.exploredCount) ? r.exploredCount : 0;
        const lenVal = Number.isFinite(r.length) ? r.length : 0;
        const turnVal = Number.isFinite(r.totalTurnDeg) ? r.totalTurnDeg : 0;
        const turnCountVal = Number.isFinite(r.turnCount) ? r.turnCount : 0;
        const curvVal = Number.isFinite(r.avgCurvature) ? r.avgCurvature : 0;
        const timeVal = Number.isFinite(r.elapsedMs) ? Math.max(0, r.elapsedMs) : 0;

        const exploredBest = r.found && Number.isFinite(minExplored) && exploredVal === minExplored;
        const lenBest = r.found && Number.isFinite(minLength) && Math.abs(lenVal - minLength) < 1e-3;
        const turnBest = r.found && Number.isFinite(minTurn) && Math.abs(turnVal - minTurn) < 0.05;
        const timeBest = r.found && Number.isFinite(minTime) && Math.abs(timeVal - minTime) < 1e-4;

        const exploredSub = r.exploredSubText
          ? `<span class="pk-cell-sub">${escapeHtml(r.exploredSubText)}</span>`
          : "";

        const lengthCell = r.found
          ? `<span class="pk-cell-main">${lenVal.toFixed(2)}${lenBest ? badge : ""}</span>`
          : `<span class="pk-status-fail">${escapeHtml(r.reason || "未到达")}</span>`;

        const smoothCell = r.found
          ? `<span class="pk-cell-main">${turnVal.toFixed(1)}°${turnBest ? badge : ""}</span><span class="pk-cell-sub">拐点 ${turnCountVal} · 均曲率 ${curvVal.toFixed(1)}°/格</span>`
          : `<span class="pk-cell-sub">--</span>`;

        const timeCell = r.found
          ? `<span class="pk-cell-main">${timeVal.toFixed(2)}${timeBest ? badge : ""}</span>`
          : `<span class="pk-cell-main">${timeVal.toFixed(2)}</span><span class="pk-cell-sub">未连通</span>`;

        const rowAriaLabel = `聚焦查看 ${meta.name} 算法路径，${r.found ? `已到达，长度 ${lenVal.toFixed(2)} 格，耗时 ${timeVal.toFixed(2)} 毫秒` : r.reason || "未到达"}`;

        return `
          <tr class="${rowClass}" data-pk-algo="${escapeHtml(r.algoId)}" role="row" tabindex="0" aria-selected="${isSelected ? "true" : "false"}" aria-label="${escapeHtml(rowAriaLabel)}" title="点击或按 Enter/Space 聚焦查看 ${escapeHtml(meta.name)} 的探索过程与路径">
            <td>
              <div class="pk-algo-cell">
                <span class="pk-algo-head"><span class="algo-dot dot-${escapeHtml(r.algoId)}" aria-hidden="true"></span>${escapeHtml(meta.name)}</span>
                <span class="pk-algo-note">${escapeHtml(r.note)}</span>
              </div>
            </td>
            <td>
              <span class="pk-cell-main">${exploredVal} ${escapeHtml(r.exploredUnit)}${exploredBest ? badge : ""}</span>
              ${exploredSub}
            </td>
            <td>${lengthCell}</td>
            <td>${smoothCell}</td>
            <td>${timeCell}</td>
          </tr>
        `;
      })
      .join("");

    pkTableBody.innerHTML = rowsHtml;

    const activatePkRow = (algoId, restoreFocus) => {
      if (state.pkSelectedAlgoId === algoId && state.pkViewMode === "single") {
        // 再次激活同一行回到叠加模式
        state.pkSelectedAlgoId = null;
        state.pkViewMode = "overlay";
      } else {
        state.pkSelectedAlgoId = algoId;
        state.pkViewMode = "single";
      }
      syncPkModeButtons();
      renderPkTable();

      if (restoreFocus) {
        const nextRow = Array.from(pkTableBody.querySelectorAll("tr[data-pk-algo]")).find(
          (item) => item.dataset.pkAlgo === algoId
        );
        if (nextRow && typeof nextRow.focus === "function") {
          nextRow.focus();
        }
      }

      const picked = state.pkResults.find((item) => item.algoId === algoId);
      if (state.pkViewMode === "single" && picked) {
        const meta = ALGO_MAP[algoId];
        metricExploredLabel.textContent = meta.exploredLabel;
        updateMetrics(
          picked.found ? picked.length : null,
          picked.found ? picked.totalTurnDeg : null,
          picked.exploredCount,
          picked.elapsedMs,
          picked.exploredUnit
        );
        setStatus(
          picked.found ? "success" : "error",
          `正在聚焦查看 ${meta.name}（${picked.found ? "已到达" : picked.reason || "未到达"}）`,
          "再次点击该行、按 Enter/Space 或点击「叠加全部路径」可恢复多算法路径对比。"
        );
      } else if (picked) {
        const okCount = state.pkResults.filter((item) => item.found).length;
        setStatus(
          okCount > 0 ? "success" : "idle",
          `已恢复叠加全部路径（${okCount}/${state.pkResults.length} 到达）`,
          "点击或按 Enter/Space 选中表格行可聚焦查看对应算法的探索过程。"
        );
      }
      render();
    };

    // 绑定表格行点击与键盘 Enter/Space 事件：切换聚焦查看指定算法
    Array.from(pkTableBody.querySelectorAll("tr[data-pk-algo]")).forEach((tr) => {
      tr.addEventListener("click", () => activatePkRow(tr.dataset.pkAlgo, false));
      tr.addEventListener("keydown", (e) => {
        if (!e) return;
        const isEnter = e.key === "Enter";
        const isSpace = e.key === " " || e.code === "Space";
        if (!isEnter && !isSpace) return;
        if (typeof e.preventDefault === "function") e.preventDefault();
        if (typeof e.stopPropagation === "function") e.stopPropagation();
        activatePkRow(tr.dataset.pkAlgo, true);
      });
    });
  }

  // ==================== 画布尺寸与编辑操作 ====================

  function resetRobotOnly() {
    resetRobotToStart();
    resetDwaRuntime();
    state.replanCount = 0;
    state.replanFlash = 0;
    state.phase = "idle";
    computeLidarScan();
    if (needsLoop()) ensureLoopRunning();
    else cancelAnimation();
    setStatus("idle", "小车已回到起点", "地图与障碍物已保留，点击「开始规划」可重新启动演示。");
    render();
  }

  function clearMap() {
    walls.fill(0);
    state.dynamicObstacles = [];
    recomputeDynamicBlocked();
    recomputeCostmap();
    clearPkResults(false);
    clearSearchResult(true);
    computeLidarScan();
    setStatus("idle", "地图已清空", "可在画布上拖动绘制新障碍物，或使用随机场景按钮快速生成地图。");
    render();
  }

  function resizeCanvas() {
    if (!canvasStage || !canvas) return;
    const rect = typeof canvasStage.getBoundingClientRect === "function" ? canvasStage.getBoundingClientRect() : null;
    const rawW = rect && Number.isFinite(rect.width) ? rect.width : 0;
    const rawH = rect && Number.isFinite(rect.height) ? rect.height : 0;
    // 窄屏减小内边距留白，防止画布在 390px 等手机视口下发生溢出裁切
    const pad = rawW > 0 && rawW < 420 ? 12 : 20;
    const availW = Math.max(180, rawW - pad);
    const availH = Math.max(120, rawH - pad);
    const cellSize = Math.floor(Math.min(availW / COLS, availH / ROWS));
    state.cellSize = Math.max(6, cellSize);

    const cssW = state.cellSize * COLS;
    const cssH = state.cellSize * ROWS;
    state.dpr = getSafeDpr();

    canvas.style.width = `${cssW}px`;
    canvas.style.height = `${cssH}px`;
    canvas.width = Math.max(1, Math.round(cssW * state.dpr));
    canvas.height = Math.max(1, Math.round(cssH * state.dpr));
    render();
  }

  function getCellFromEvent(e) {
    const rect = canvas.getBoundingClientRect();
    const cellW = rect && Number.isFinite(rect.width) && rect.width > 0 ? rect.width / COLS : state.cellSize;
    const cellH = rect && Number.isFinite(rect.height) && rect.height > 0 ? rect.height / ROWS : state.cellSize;
    const x = Math.floor((e.clientX - rect.left) / cellW);
    const y = Math.floor((e.clientY - rect.top) / cellH);
    if (!inBounds(x, y)) return null;
    return { x, y };
  }

  function applyToolAt(cell, tool) {
    if (!cell) return false;
    const idx = idxOf(cell.x, cell.y);

    if (tool === "draw") {
      if (isSameCell(cell, state.start) || isSameCell(cell, state.goal)) return false;
      if (walls[idx] === 1) return false;
      walls[idx] = 1;
      return true;
    }
    if (tool === "erase") {
      if (walls[idx] === 0) return false;
      walls[idx] = 0;
      return true;
    }
    if (tool === "start") {
      if (isSameCell(cell, state.goal)) return false;
      walls[idx] = 0;
      state.start = { x: cell.x, y: cell.y };
      return true;
    }
    if (tool === "goal") {
      if (isSameCell(cell, state.start)) return false;
      walls[idx] = 0;
      state.goal = { x: cell.x, y: cell.y };
      return true;
    }
    return false;
  }

  function applyToolLine(from, to, tool) {
    let changed = false;
    let x0 = from.x;
    let y0 = from.y;
    const x1 = to.x;
    const y1 = to.y;
    const dx = Math.abs(x1 - x0);
    const dy = Math.abs(y1 - y0);
    const sx = x0 < x1 ? 1 : -1;
    const sy = y0 < y1 ? 1 : -1;
    let err = dx - dy;

    while (true) {
      if (applyToolAt({ x: x0, y: y0 }, tool)) changed = true;
      if (x0 === x1 && y0 === y1) break;
      const e2 = err * 2;
      if (e2 > -dy) {
        err -= dy;
        x0 += sx;
      }
      if (e2 < dx) {
        err += dx;
        y0 += sy;
      }
    }
    return changed;
  }

  // ==================== 分层渲染引擎 ====================

  function drawRoundedRect(x, y, w, h, r) {
    const rr = Math.min(r, w / 2, h / 2);
    ctx.beginPath();
    ctx.moveTo(x + rr, y);
    ctx.lineTo(x + w - rr, y);
    ctx.quadraticCurveTo(x + w, y, x + w, y + rr);
    ctx.lineTo(x + w, y + h - rr);
    ctx.quadraticCurveTo(x + w, y + h, x + w - rr, y + h);
    ctx.lineTo(x + rr, y + h);
    ctx.quadraticCurveTo(x, y + h, x, y + h - rr);
    ctx.lineTo(x, y + rr);
    ctx.quadraticCurveTo(x, y, x + rr, y);
    ctx.closePath();
  }

  function drawCostmapLayer(cs) {
    if (!state.inflateEnabled) return;
    for (let y = 0; y < ROWS; y++) {
      for (let x = 0; x < COLS; x++) {
        const idx = idxOf(x, y);
        const layer = costLayer[idx];
        if (layer === 0 || layer === 3) continue;
        const px = x * cs;
        const py = y * cs;

        if (layer === 2) {
          // 致死红区（禁止进入）
          ctx.fillStyle = "rgba(244, 63, 94, 0.28)";
          ctx.fillRect(px + 0.5, py + 0.5, cs - 1, cs - 1);

          ctx.strokeStyle = "rgba(251, 113, 133, 0.34)";
          ctx.lineWidth = 1;
          ctx.beginPath();
          ctx.moveTo(px + 2, py + cs - 2);
          ctx.lineTo(px + cs - 2, py + 2);
          ctx.moveTo(px + 2, py + 2);
          ctx.lineTo(px + cs - 2, py + cs - 2);
          ctx.stroke();
        } else if (layer === 1) {
          // 软代价黄区（按代价值梯度加深透明度）
          const intensity = clamp(softCost[idx] / SOFT_COST_MAX, 0.12, 1);
          ctx.fillStyle = `rgba(245, 158, 11, ${(0.08 + intensity * 0.24).toFixed(3)})`;
          ctx.fillRect(px + 0.5, py + 0.5, cs - 1, cs - 1);
        }
      }
    }
  }

  function drawExplorationForResult(result, cs, shownLimit) {
    if (!result) return;
    const meta = ALGO_MAP[result.algoId];

    // 网格波前（A* / Dijkstra / JPS）
    if (result.exploredCells && result.exploredCells.length > 0) {
      const total = Math.min(result.exploredCells.length, shownLimit);
      const waveStart = Math.max(0, total - 28);

      ctx.fillStyle = meta.fillRgba;
      for (let i = 0; i < waveStart; i++) {
        const idx = result.exploredCells[i];
        ctx.fillRect((idx % COLS) * cs + 1, Math.floor(idx / COLS) * cs + 1, cs - 2, cs - 2);
      }

      for (let i = waveStart; i < total; i++) {
        const idx = result.exploredCells[i];
        const ratio = (i - waveStart + 1) / Math.max(1, total - waveStart);
        ctx.fillStyle = `${meta.wavePrefix} ${(0.28 + ratio * 0.42).toFixed(2)})`;
        ctx.fillRect((idx % COLS) * cs + 1, Math.floor(idx / COLS) * cs + 1, cs - 2, cs - 2);
      }
    }

    // JPS 专属：跳点虚线骨架与菱形跳点标记
    if (result.algoId === "jps" && shownLimit >= result.exploredCells.length) {
      if (result.jumpSegments && result.jumpSegments.length > 0) {
        ctx.save();
        ctx.strokeStyle = "rgba(52, 211, 153, 0.72)";
        ctx.lineWidth = Math.max(1.2, cs * 0.08);
        ctx.setLineDash([4, 3]);
        ctx.beginPath();
        for (const seg of result.jumpSegments) {
          ctx.moveTo(seg.ax * cs, seg.ay * cs);
          ctx.lineTo(seg.bx * cs, seg.by * cs);
        }
        ctx.stroke();
        ctx.restore();
      }
      if (result.jumpPoints && result.jumpPoints.length > 0) {
        ctx.save();
        ctx.fillStyle = "#6ee7b7";
        ctx.strokeStyle = "#064e3b";
        ctx.lineWidth = 1;
        const r = Math.max(2.6, cs * 0.16);
        for (const idx of result.jumpPoints) {
          const cx = ((idx % COLS) + 0.5) * cs;
          const cy = (Math.floor(idx / COLS) + 0.5) * cs;
          ctx.beginPath();
          ctx.moveTo(cx, cy - r);
          ctx.lineTo(cx + r, cy);
          ctx.lineTo(cx, cy + r);
          ctx.lineTo(cx - r, cy);
          ctx.closePath();
          ctx.fill();
          ctx.stroke();
        }
        ctx.restore();
      }
    }

    // RRT / RRT* 采样树枝
    if (result.algoId === "rrt" || result.algoId === "rrt_star") {
      const doneExploring = shownLimit >= result.treeEdges.length;
      const edgesToDraw =
        doneExploring && result.algoId === "rrt_star" && result.finalEdges.length > 0
          ? result.finalEdges
          : result.treeEdges;
      const count = doneExploring ? edgesToDraw.length : Math.min(edgesToDraw.length, shownLimit);

      if (count > 0) {
        ctx.save();
        ctx.strokeStyle =
          result.algoId === "rrt" ? "rgba(251, 146, 60, 0.42)" : "rgba(244, 114, 182, 0.46)";
        ctx.lineWidth = Math.max(0.9, cs * 0.055);
        ctx.beginPath();
        for (let i = 0; i < count; i++) {
          const e = edgesToDraw[i];
          ctx.moveTo(e.ax * cs, e.ay * cs);
          ctx.lineTo(e.bx * cs, e.by * cs);
        }
        ctx.stroke();
        ctx.restore();
      }
    }

    // DWA 候选预测弧线
    if (result.algoId === "dwa" && result.dwaArcs && result.dwaArcs.length > 0) {
      drawDwaArcs(result.dwaArcs, cs);
    }
  }

  function drawDwaArcs(arcs, cs) {
    if (!arcs || arcs.length === 0) return;
    ctx.save();
    ctx.lineCap = "round";
    ctx.lineJoin = "round";

    // 先画碰撞/受阻灰色或淡红弧线
    ctx.lineWidth = Math.max(0.9, cs * 0.05);
    ctx.strokeStyle = "rgba(148, 163, 184, 0.24)";
    ctx.beginPath();
    for (const arc of arcs) {
      if (!arc.blocked || arc.points.length < 2) continue;
      ctx.moveTo(arc.points[0].x * cs, arc.points[0].y * cs);
      for (let i = 1; i < arc.points.length; i++) {
        ctx.lineTo(arc.points[i].x * cs, arc.points[i].y * cs);
      }
    }
    ctx.stroke();

    // 再画安全候选绿色弧线
    ctx.lineWidth = Math.max(1.1, cs * 0.065);
    ctx.strokeStyle = "rgba(74, 222, 128, 0.42)";
    ctx.beginPath();
    for (const arc of arcs) {
      if (arc.blocked || arc.selected || arc.points.length < 2) continue;
      ctx.moveTo(arc.points[0].x * cs, arc.points[0].y * cs);
      for (let i = 1; i < arc.points.length; i++) {
        ctx.lineTo(arc.points[i].x * cs, arc.points[i].y * cs);
      }
    }
    ctx.stroke();

    // 最后高亮选中最优弧线
    for (const arc of arcs) {
      if (!arc.selected || arc.points.length < 2) continue;
      ctx.shadowColor = "rgba(163, 230, 53, 0.9)";
      ctx.shadowBlur = Math.max(6, cs * 0.35);
      ctx.strokeStyle = "#a3e635";
      ctx.lineWidth = Math.max(2.4, cs * 0.16);
      ctx.beginPath();
      ctx.moveTo(arc.points[0].x * cs, arc.points[0].y * cs);
      for (let i = 1; i < arc.points.length; i++) {
        ctx.lineTo(arc.points[i].x * cs, arc.points[i].y * cs);
      }
      ctx.stroke();
      ctx.shadowBlur = 0;
    }

    ctx.restore();
  }

  function drawPolyline(points, color, cs, widthScale = 0.2, glow = true, limit = null, dashed = false) {
    if (!points || points.length < 2) return;
    const end = limit === null ? points.length : Math.min(points.length, Math.floor(limit));
    if (end < 2) return;

    ctx.save();
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    if (dashed) ctx.setLineDash([6, 4]);
    if (glow) {
      ctx.shadowColor = color;
      ctx.shadowBlur = Math.max(6, cs * 0.38);
    }
    ctx.strokeStyle = color;
    ctx.lineWidth = Math.max(2.2, cs * widthScale);

    ctx.beginPath();
    ctx.moveTo(points[0].x * cs, points[0].y * cs);
    for (let i = 1; i < end; i++) {
      ctx.lineTo(points[i].x * cs, points[i].y * cs);
    }
    ctx.stroke();

    if (glow && !dashed) {
      ctx.shadowBlur = 0;
      ctx.strokeStyle = "rgba(255, 255, 255, 0.72)";
      ctx.lineWidth = Math.max(0.9, cs * 0.065);
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawDynamicObstacles(cs) {
    for (const obs of state.dynamicObstacles) {
      const halfPx = obs.halfSize * cs;
      const sizePx = halfPx * 2;
      const cx = obs.x * cs;
      const cy = obs.y * cs;
      const x = cx - halfPx;
      const y = cy - halfPx;

      ctx.save();
      ctx.shadowColor = "rgba(249, 115, 22, 0.78)";
      ctx.shadowBlur = Math.max(8, cs * 0.4);

      const grad = ctx.createLinearGradient(x, y, x + sizePx, y + sizePx);
      grad.addColorStop(0, "#fb923c");
      grad.addColorStop(1, "#ec4899");
      ctx.fillStyle = grad;
      drawRoundedRect(x, y, sizePx, sizePx, Math.max(3, cs * 0.18));
      ctx.fill();

      ctx.shadowBlur = 0;
      ctx.strokeStyle = "#ffedd5";
      ctx.lineWidth = Math.max(1.1, cs * 0.055);
      ctx.stroke();

      const dirAngle = Math.atan2(obs.vy, obs.vx);
      ctx.translate(cx, cy);
      ctx.rotate(dirAngle);
      ctx.fillStyle = "#fff7ed";
      const a = halfPx * 0.56;
      ctx.beginPath();
      ctx.moveTo(a, 0);
      ctx.lineTo(-a * 0.65, -a * 0.62);
      ctx.lineTo(-a * 0.35, 0);
      ctx.lineTo(-a * 0.65, a * 0.62);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    }
  }

  function drawLidar(cs) {
    const ox = state.robot.x * cs;
    const oy = state.robot.y * cs;
    const hits = state.lidarHits;
    if (!hits || hits.length === 0) return;

    ctx.save();
    ctx.strokeStyle = "rgba(34, 211, 238, 0.14)";
    ctx.fillStyle = "rgba(34, 211, 238, 0.032)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.arc(ox, oy, LIDAR_MAX_RANGE * cs, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    ctx.lineWidth = Math.max(0.85, cs * 0.042);
    for (const hit of hits) {
      ctx.strokeStyle =
        hit.hitType === "dynamic" ? "rgba(251, 146, 60, 0.44)" : "rgba(34, 211, 238, 0.22)";
      ctx.beginPath();
      ctx.moveTo(ox, oy);
      ctx.lineTo(hit.x * cs, hit.y * cs);
      ctx.stroke();
    }

    for (const hit of hits) {
      if (hit.hitType === "none") continue;
      const hx = hit.x * cs;
      const hy = hit.y * cs;
      const dotR = hit.hitType === "dynamic" ? Math.max(2.6, cs * 0.13) : Math.max(1.8, cs * 0.09);

      ctx.fillStyle =
        hit.hitType === "dynamic"
          ? "rgba(255, 59, 48, 0.96)"
          : hit.hitType === "wall"
            ? "rgba(255, 112, 67, 0.92)"
            : "rgba(251, 191, 36, 0.72)";
      ctx.beginPath();
      ctx.arc(hx, hy, dotR, 0, Math.PI * 2);
      ctx.fill();

      if (hit.hitType !== "bound") {
        ctx.fillStyle = "rgba(255, 240, 220, 0.85)";
        ctx.beginPath();
        ctx.arc(hx, hy, dotR * 0.4, 0, Math.PI * 2);
        ctx.fill();
      }
    }
    ctx.restore();
  }

  function drawMarker(gx, gy, color, label, cs) {
    const cx = (gx + 0.5) * cs;
    const cy = (gy + 0.5) * cs;
    const pad = Math.max(2, cs * 0.12);
    const size = cs - pad * 2;

    ctx.save();
    ctx.shadowColor = color;
    ctx.shadowBlur = 10;
    ctx.fillStyle = color;
    drawRoundedRect(gx * cs + pad, gy * cs + pad, size, size, Math.max(3, cs * 0.2));
    ctx.fill();
    ctx.shadowBlur = 0;

    if (cs >= 14) {
      ctx.fillStyle = "#06101d";
      ctx.font = `700 ${Math.round(cs * 0.46)}px "Segoe UI", system-ui, sans-serif`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(label, cx, cy + 0.5);
    }
    ctx.restore();
  }

  function drawRobot(px, py, angle, cs) {
    const radius = cs * 0.4;
    ctx.save();
    ctx.translate(px, py);
    ctx.rotate(angle);

    ctx.shadowColor = "rgba(56, 189, 248, 0.85)";
    ctx.shadowBlur = 14;

    ctx.fillStyle = "#0f172a";
    ctx.strokeStyle = "#38bdf8";
    ctx.lineWidth = 1;
    const wheelW = radius * 0.95;
    const wheelH = Math.max(2.5, radius * 0.34);
    ctx.fillRect(-wheelW * 0.5, -radius * 1.05, wheelW, wheelH);
    ctx.fillRect(-wheelW * 0.5, radius * 1.05 - wheelH, wheelW, wheelH);

    const grad = ctx.createRadialGradient(-radius * 0.25, -radius * 0.25, radius * 0.1, 0, 0, radius);
    grad.addColorStop(0, "#7dd3fc");
    grad.addColorStop(0.55, "#0284c7");
    grad.addColorStop(1, "#312e81");
    ctx.fillStyle = grad;
    ctx.beginPath();
    ctx.arc(0, 0, radius, 0, Math.PI * 2);
    ctx.fill();

    ctx.shadowBlur = 0;
    ctx.strokeStyle = "#e0f2fe";
    ctx.lineWidth = Math.max(1.2, cs * 0.06);
    ctx.stroke();

    ctx.fillStyle = "#fef08a";
    ctx.beginPath();
    ctx.moveTo(radius * 1.18, 0);
    ctx.lineTo(radius * 0.12, -radius * 0.52);
    ctx.lineTo(radius * 0.34, 0);
    ctx.lineTo(radius * 0.12, radius * 0.52);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function render() {
    if (!ctx) return;
    const cs = state.cellSize;
    if (!Number.isFinite(cs) || cs <= 0) return;
    const dpr = Number.isFinite(state.dpr) && state.dpr > 0 ? state.dpr : 1;
    const width = COLS * cs;
    const height = ROWS * cs;

    ctx.save();
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    // 深色科技底板
    ctx.fillStyle = "#080e1a";
    ctx.fillRect(0, 0, width, height);

    // 1. 双层膨胀代价层（位于探索层底部，避免遮盖树枝与路径）
    drawCostmapLayer(cs);

    // 2. 探索可视化层（PK 聚焦模式 或 当前单算法演示）
    const isPkActive =
      state.pkResults.length > 0 &&
      (state.phase === "idle" || state.phase === "done" || state.phase === "error") &&
      !state.activeResult;

    if (isPkActive && state.pkViewMode === "single" && state.pkSelectedAlgoId) {
      const target = state.pkResults.find((r) => r.algoId === state.pkSelectedAlgoId);
      if (target) {
        drawExplorationForResult(target, cs, Infinity);
      }
    } else if (state.activeResult) {
      drawExplorationForResult(state.activeResult, cs, state.exploredShown);
    }

    // 3. 实体静态障碍物
    for (let y = 0; y < ROWS; y++) {
      for (let x = 0; x < COLS; x++) {
        if (walls[idxOf(x, y)] === 1) {
          const px = x * cs;
          const py = y * cs;
          ctx.fillStyle = "#263652";
          ctx.fillRect(px + 1, py + 1, cs - 2, cs - 2);
          ctx.fillStyle = "rgba(148, 184, 235, 0.18)";
          ctx.fillRect(px + 1, py + 1, cs - 2, Math.max(2, cs * 0.14));
          ctx.strokeStyle = "rgba(96, 130, 182, 0.42)";
          ctx.lineWidth = 1;
          ctx.strokeRect(px + 1, py + 1, cs - 2, cs - 2);
        }
      }
    }

    // 4. 网格线
    ctx.strokeStyle = "rgba(71, 105, 158, 0.18)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = 0; x <= COLS; x++) {
      const px = x * cs + 0.5;
      ctx.moveTo(px, 0);
      ctx.lineTo(px, height);
    }
    for (let y = 0; y <= ROWS; y++) {
      const py = y * cs + 0.5;
      ctx.moveTo(0, py);
      ctx.lineTo(width, py);
    }
    ctx.stroke();

    // 5. 悬停提示框
    if (state.hoverCell && !state.isPointerDown) {
      const hx = state.hoverCell.x * cs;
      const hy = state.hoverCell.y * cs;
      ctx.strokeStyle =
        state.tool === "erase"
          ? "rgba(244, 63, 94, 0.7)"
          : state.tool === "start"
            ? "rgba(16, 185, 129, 0.85)"
            : state.tool === "goal"
              ? "rgba(244, 63, 94, 0.85)"
              : "rgba(34, 211, 238, 0.75)";
      ctx.lineWidth = 1.6;
      ctx.strokeRect(hx + 1, hy + 1, cs - 2, cs - 2);
    }

    // 6. 路径渲染（PK 多算法叠加 / PK 聚焦单算法 / 实时单算法路径 / DWA 实时轨迹+弧线）
    if (isPkActive) {
      if (state.pkViewMode === "overlay") {
        // 叠加所有成功路径（按轻微偏移区分完全重合的网格线）
        state.pkResults.forEach((r, idx) => {
          if (!r.found || r.pathPoints.length < 2) return;
          const meta = ALGO_MAP[r.algoId];
          const offset = (idx - (state.pkResults.length - 1) / 2) * 1.1;
          ctx.save();
          ctx.translate(offset * 0.65, offset * 0.65);
          drawPolyline(r.pathPoints, meta.color, cs, 0.145, false, null, r.algoId === "dijkstra");
          ctx.restore();
        });
      } else if (state.pkSelectedAlgoId) {
        const target = state.pkResults.find((r) => r.algoId === state.pkSelectedAlgoId);
        if (target && target.pathPoints.length >= 2) {
          drawPolyline(target.pathPoints, ALGO_MAP[target.algoId].color, cs, 0.22, target.found, null, !target.found);
        }
      }
    } else if (state.selectedAlgo === "dwa" && (state.phase === "dwa_moving" || state.dwa.trace.length >= 2)) {
      drawDwaArcs(state.dwa.arcs, cs);
      drawPolyline(state.dwa.trace, ALGO_MAP.dwa.color, cs, 0.2, true);
    } else if (state.activeResult && state.activeResult.pathPoints.length >= 2 && state.pathShown >= 2) {
      const meta = ALGO_MAP[state.activeResult.algoId];
      if (state.replanCount > 0 && state.pathSegments.length > 0) {
        const pts = [{ x: state.pathSegments[0].ax, y: state.pathSegments[0].ay }];
        for (const seg of state.pathSegments) pts.push({ x: seg.bx, y: seg.by });
        drawPolyline(pts, meta.color, cs, 0.22, true);
      } else {
        drawPolyline(state.activeResult.pathPoints, meta.color, cs, 0.22, true, state.pathShown);
      }
    }

    // 7. 动态障碍物、激光雷达、起终点、重规划脉冲与小车
    drawDynamicObstacles(cs);
    if (state.lidarEnabled) drawLidar(cs);
    drawMarker(state.start.x, state.start.y, "#10b981", "S", cs);
    drawMarker(state.goal.x, state.goal.y, "#f43f5e", "G", cs);

    if (state.replanFlash > 0) {
      const progress = 1 - state.replanFlash / 0.85;
      const pulseR = cs * (0.55 + progress * 2.2);
      ctx.save();
      ctx.strokeStyle = `rgba(34, 211, 238, ${(1 - progress) * 0.85})`;
      ctx.lineWidth = Math.max(1.5, cs * 0.1);
      ctx.beginPath();
      ctx.arc(state.robot.x * cs, state.robot.y * cs, pulseR, 0, Math.PI * 2);
      ctx.stroke();
      ctx.restore();
    }

    drawRobot(state.robot.x * cs, state.robot.y * cs, state.robot.angle, cs);
    ctx.restore();
  }

  // ==================== 事件绑定 ====================

  function setAlgorithm(algoId) {
    if (!ALGO_MAP[algoId]) return;
    state.selectedAlgo = algoId;
    algoButtons.forEach((btn) => {
      const isActive = btn.dataset.algo === algoId;
      btn.classList.toggle("active", isActive);
      setAriaPressed(btn, isActive);
    });
    const meta = ALGO_MAP[algoId];
    algoDesc.textContent = meta.desc;
    metricExploredLabel.textContent = meta.exploredLabel;

    // 若当前没有显示 PK 结果，清理旧动画结果便于立即切换演示
    if (state.phase !== "idle") {
      clearSearchResult(true);
    } else {
      updateMetrics(null, null, 0, 0, algoId === "dwa" ? "条" : "个");
    }
    setStatus("idle", `已选择 ${meta.name} 算法`, `点击「开始规划」或按 Space 即可演示 ${meta.name}；也可以点击「一键同图 PK」或按 P 横向对比。`);
    render();
  }

  function setTool(tool) {
    state.tool = tool;
    toolButtons.forEach((btn) => {
      const isActive = btn.dataset.tool === tool;
      btn.classList.toggle("active", isActive);
      setAriaPressed(btn, isActive);
    });
  }

  algoButtons.forEach((btn) => btn.addEventListener("click", () => setAlgorithm(btn.dataset.algo)));
  toolButtons.forEach((btn) => btn.addEventListener("click", () => setTool(btn.dataset.tool)));

  if (dwaGuideToggle) {
    dwaGuideToggle.addEventListener("change", () => {
      state.dwaGuided = dwaGuideToggle.checked;
      setStatus(
        "idle",
        state.dwaGuided ? "已开启 DWA 全局距离引导" : "已切换为纯局部 DWA",
        state.dwaGuided
          ? "DWA 将结合全局距离场避免 U 型凹槽卡死。"
          : "纯局部 DWA 仅根据目标方向与障碍物避让打分，遇到大型凹槽可能陷入局部极小。"
      );
    });
  }

  btnPlan.addEventListener("click", startPlanning);
  btnResetRobot.addEventListener("click", resetRobotOnly);
  btnClearMap.addEventListener("click", clearMap);
  btnRandomObstacles.addEventListener("click", generateRandomObstacles);
  btnRandomMaze.addEventListener("click", generateRandomMaze);
  btnAddDynamic.addEventListener("click", addDynamicObstacle);

  btnRunPk.addEventListener("click", runComparisonPK);
  btnPkOverlay.addEventListener("click", () => {
    state.pkViewMode = "overlay";
    state.pkSelectedAlgoId = null;
    syncPkModeButtons();
    if (state.pkResults.length > 0) {
      const okCount = state.pkResults.filter((r) => r.found).length;
      setStatus(
        okCount > 0 ? "success" : "idle",
        `已恢复叠加全部路径（${okCount}/${state.pkResults.length} 到达）`,
        "点击表格任意算法行可聚焦查看其探索波前、跳点或采样树。"
      );
      if (metricLength) metricLength.innerHTML = `--<small>格</small>`;
      if (metricSmooth) metricSmooth.innerHTML = `--<small>°</small>`;
      if (metricExplored) metricExplored.innerHTML = `0<small>个</small>`;
      if (metricTime) metricTime.innerHTML = `0.00<small>ms</small>`;
    }
    renderPkTable();
    render();
  });
  btnPkSingle.addEventListener("click", () => {
    if (state.pkResults.length === 0) return;
    if (!state.pkSelectedAlgoId || !state.pkResults.some((r) => r.algoId === state.pkSelectedAlgoId)) {
      state.pkSelectedAlgoId = state.pkResults[0].algoId;
    }
    state.pkViewMode = "single";
    syncPkModeButtons();
    renderPkTable();
    render();
  });
  btnPkClear.addEventListener("click", () => {
    state.pkResults = [];
    state.pkSelectedAlgoId = null;
    state.pkViewMode = "overlay";
    syncPkModeButtons();
    pkMeta.textContent = "已清除对比结果，勾选算法后可随时再次点击「一键同图 PK」";
    renderPkTable();
    render();
  });

  speedSlider.addEventListener("input", () => {
    state.speed = clamp(parseFiniteOr(speedSlider.value, DEFAULT_SPEED), MIN_SPEED, MAX_SPEED);
    speedSlider.value = String(state.speed);
    speedValue.textContent = `${state.speed.toFixed(1)} 格/秒`;
  });

  const onLidarToggleChange = () => {
    state.lidarEnabled = Boolean(lidarToggle.checked);
    computeLidarScan();
    setStatus(
      state.phase === "moving" || state.phase === "dwa_moving" ? "moving" : "idle",
      state.lidarEnabled ? "已开启激光雷达" : "已关闭激光雷达",
      state.lidarEnabled
        ? "小车正在发射 360° 激光射线探测周围障碍物与动态目标。"
        : "已隐藏激光射线与点云显示（动态障碍物检测仍保持运行）。"
    );
    render();
  };

  lidarToggle.addEventListener("change", onLidarToggleChange);

  const onCostmapParamChange = () => {
    state.lethalRadius = clamp(parseFiniteOr(lethalRadiusSlider.value, DEFAULT_LETHAL_RADIUS), 0, COSTMAP_MAX_RADIUS);
    state.softRadius = clamp(parseFiniteOr(softRadiusSlider.value, DEFAULT_SOFT_RADIUS), 0, COSTMAP_MAX_RADIUS);
    updateCostmapUi();
    recomputeCostmap();
    clearPkResults(false);
    clearSearchResult(true);
    setStatus(
      "idle",
      state.inflateEnabled
        ? `双层代价层已更新（红 ${state.lethalRadius.toFixed(1)} / 黄 ${state.softRadius.toFixed(1)}）`
        : "已关闭双层膨胀代价层",
      state.inflateEnabled
        ? "红色致死区禁止进入，琥珀黄区尽量绕行（无路时允许低速穿过）。"
        : "所有规划器按静态障碍物原始边缘通行。"
    );
    render();
  };

  inflateToggle.addEventListener("change", () => {
    state.inflateEnabled = inflateToggle.checked;
    onCostmapParamChange();
  });
  lethalRadiusSlider.addEventListener("input", onCostmapParamChange);
  softRadiusSlider.addEventListener("input", onCostmapParamChange);

  // 全局键盘快捷键：严格避开表单聚焦态与修饰键组合
  function isEditableTarget(target) {
    if (!target) return false;
    const tag = String(target.tagName || "").toUpperCase();
    if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT") return true;
    return target.isContentEditable === true;
  }

  function isInteractiveSpaceTarget(target) {
    if (!target) return false;
    const tag = String(target.tagName || "").toUpperCase();
    if (tag === "BUTTON" || tag === "A" || tag === "SUMMARY") return true;
    if (target.dataset && target.dataset.pkAlgo) return true;
    if (typeof target.getAttribute === "function") {
      const role = target.getAttribute("role");
      if (role === "button" || role === "row" || role === "link") return true;
    }
    return false;
  }

  function handleGlobalKeydown(e) {
    if (!e || e.defaultPrevented || e.isComposing) return;
    if (e.ctrlKey || e.metaKey || e.altKey) return;

    const target = e.target || (typeof document !== "undefined" ? document.activeElement : null);
    if (isEditableTarget(target)) return;

    const key = typeof e.key === "string" ? e.key : "";
    const lower = key.toLowerCase();

    // Space：开始规划；若当前正在规划/航行中则停止并重置小车（不抢占按钮/链接/PK行原生交互）
    if (e.code === "Space" || key === " ") {
      if (isInteractiveSpaceTarget(target)) return;
      if (typeof e.preventDefault === "function") e.preventDefault();
      if (isSimulationRunning()) {
        resetRobotOnly();
        setStatus("idle", "已停止并重置小车（Space）", "按 Space 或点击「开始规划」可重新启动演示。");
      } else {
        startPlanning();
      }
      return;
    }

    if (lower === "r") {
      if (typeof e.preventDefault === "function") e.preventDefault();
      resetRobotOnly();
      return;
    }
    if (lower === "p") {
      if (typeof e.preventDefault === "function") e.preventDefault();
      runComparisonPK();
      return;
    }
    if (lower === "l") {
      if (typeof e.preventDefault === "function") e.preventDefault();
      if (lidarToggle) {
        lidarToggle.checked = !state.lidarEnabled;
      }
      onLidarToggleChange();
      return;
    }
    if (lower === "i") {
      if (typeof e.preventDefault === "function") e.preventDefault();
      const nextInflate = !state.inflateEnabled;
      if (inflateToggle) {
        inflateToggle.checked = nextInflate;
      }
      state.inflateEnabled = nextInflate;
      onCostmapParamChange();
      return;
    }
    if (/^[1-6]$/.test(key)) {
      const idx = Number(key) - 1;
      if (ALGO_LIST[idx]) {
        if (typeof e.preventDefault === "function") e.preventDefault();
        setAlgorithm(ALGO_LIST[idx].id);
      }
    }
  }

  if (typeof window !== "undefined" && typeof window.addEventListener === "function") {
    window.addEventListener("keydown", handleGlobalKeydown);
  }

  // 画布鼠标/触控交互
  canvas.addEventListener("contextmenu", (e) => e.preventDefault());

  canvas.addEventListener("pointerdown", (e) => {
    const cell = getCellFromEvent(e);
    if (!cell) return;
    try {
      if (e.pointerId !== undefined && typeof canvas.setPointerCapture === "function") {
        canvas.setPointerCapture(e.pointerId);
      }
    } catch (_err) {
      // 忽略部分浏览器/测试环境下的指针捕获异常
    }
    state.isPointerDown = true;
    state.activePointerTool = e.button === 2 ? "erase" : state.tool;
    state.lastCell = cell;

    if (applyToolAt(cell, state.activePointerTool)) {
      recomputeCostmap();
      clearPkResults(false);
      clearSearchResult(true);
      computeLidarScan();
      setStatus(
        "idle",
        state.activePointerTool === "start"
          ? "已更新起点"
          : state.activePointerTool === "goal"
            ? "已更新终点"
            : "地图已修改",
        "点击「开始规划」或「一键同图 PK」重新计算路径。"
      );
      render();
    }
  });

  canvas.addEventListener("pointermove", (e) => {
    const cell = getCellFromEvent(e);
    state.hoverCell = cell;
    if (!state.isPointerDown || !cell) {
      render();
      return;
    }
    if (state.activePointerTool === "draw" || state.activePointerTool === "erase") {
      if (applyToolLine(state.lastCell || cell, cell, state.activePointerTool)) {
        recomputeCostmap();
        clearPkResults(false);
        clearSearchResult(true);
        computeLidarScan();
        setStatus("idle", "地图已修改", "点击「开始规划」或「一键同图 PK」重新计算路径。");
      }
      state.lastCell = cell;
    }
    render();
  });

  function stopPointer(e) {
    if (!state.isPointerDown) return;
    state.isPointerDown = false;
    state.lastCell = null;
    try {
      if (
        e &&
        e.pointerId !== undefined &&
        typeof canvas.hasPointerCapture === "function" &&
        canvas.hasPointerCapture(e.pointerId) &&
        typeof canvas.releasePointerCapture === "function"
      ) {
        canvas.releasePointerCapture(e.pointerId);
      }
    } catch (_err) {
      // 忽略部分浏览器/测试环境下的指针释放异常
    }
    render();
  }

  canvas.addEventListener("pointerup", stopPointer);
  canvas.addEventListener("pointercancel", stopPointer);
  canvas.addEventListener("pointerleave", () => {
    state.hoverCell = null;
    if (!state.isPointerDown) render();
  });

  if (typeof ResizeObserver !== "undefined") {
    const ro = new ResizeObserver(resizeCanvas);
    ro.observe(canvasStage);
  } else {
    window.addEventListener("resize", resizeCanvas);
  }

  // 初始化
  speedValue.textContent = `${state.speed.toFixed(1)} 格/秒`;
  updateCostmapUi();
  resizeCanvas();
  loadDemoMap();

  // 仅在显式开启的离线测试沙箱中暴露内部接口，浏览器正常运行时零副作用
  if (typeof globalThis !== "undefined" && globalThis.__ENABLE_NAV_SIM_TEST_API__ === true) {
    globalThis.__NAV_SIM_TEST_API__ = {
      COLS,
      ROWS,
      TOTAL,
      walls,
      distField,
      costLayer,
      softCost,
      dynamicBlocked,
      state,
      safeNow,
      getSafeDpr,
      computePathMetrics,
      buildPathSegmentsFromPoints,
      samplePathAt,
      recomputeCostmap,
      recomputeDynamicBlocked,
      updateCostmapUi,
      validateStartGoal,
      executeAlgorithm,
      runGridSearch,
      runJPS,
      runRRT,
      runRRTStar,
      runDWASimulation,
      computeDwaStep,
      isCellBlocked,
      isPointHardBlocked,
      isSegmentCollisionFree,
      computeLidarScan,
      addDynamicObstacle,
      generateRandomObstacles,
      generateRandomMaze,
      loadDemoMap,
      clearMap,
      resetRobotOnly,
      startPlanning,
      runComparisonPK,
      renderPkTable,
      handleGlobalKeydown,
      animationLoop,
      ensureLoopRunning,
      cancelAnimation,
      resizeCanvas,
      render
    };
  }
})();
