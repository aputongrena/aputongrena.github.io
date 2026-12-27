/* ==========================================================================
   2D 激光定位与建图交互实验室 · 核心仿真与可视化引擎（纯原生 JS，零外链）
   模块：
   1. 三张室内栅格地图 + 欧氏距离场预计算（与 Python 核心库几何一致）
   2. 差速机器人运动学、里程计漂移、IMU 航向与 360° 激光射线投射
   3. AMCL 粒子滤波（似然场 + 低方差重采样 + 自适应随机粒子注入绑架恢复）
   4. EKF 传感器融合（雅可比传播 + Joseph 更新 + 95% 置信椭圆）
   5. Log-Odds 激光在线占据栅格建图（Bresenham 光线投射 + 饱和钳位）
   ========================================================================== */

(function () {
  'use strict';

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
      var t = Math.imul(s ^ (s >>> 15), 1 | s);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  function randn(rng) {
    var u1 = Math.max(1e-12, rng());
    var u2 = rng();
    return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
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

  function addOuterWalls(grid, w, h, t) {
    for (var y = 0; y < h; y++) {
      for (var x = 0; x < w; x++) {
        if (x < t || x >= w - t || y < t || y >= h - t) {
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

    // 客厅家具（10m × 7m）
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
      title: '客厅家具',
      w: lrW,
      h: lrH,
      res: res,
      grid: lr,
      landmarks: [[0.6, 0.6], [4.9, 0.6], [9.4, 0.6], [9.4, 6.4], [5.8, 6.4], [0.6, 6.4], [4.9, 2.7]],
      waypoints: [[1.0, 2.2], [4.3, 2.2], [4.5, 3.6], [6.0, 3.6], [6.1, 5.7], [8.9, 5.7], [8.9, 2.3], [6.3, 1.7], [4.2, 1.8]],
      start: [1.1, 2.2, 0.0],
      kidnap: [8.7, 5.5, Math.PI]
    };

    // 长走廊退化场景（12m × 6m）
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
      title: '长走廊退化场景',
      w: coW,
      h: coH,
      res: res,
      grid: co,
      landmarks: [[0.6, 0.8], [0.6, 5.2], [6.0, 5.4], [11.4, 5.2], [11.4, 0.8], [3.9, 0.8], [8.1, 0.8]],
      waypoints: [[1.8, 3.0], [5.5, 3.0], [10.0, 3.0], [10.2, 1.1], [10.2, 4.9], [10.0, 3.0], [4.0, 3.0], [1.8, 3.0], [1.8, 1.1]],
      start: [1.9, 3.0, 0.0],
      kidnap: [9.9, 4.8, Math.PI]
    };

    // 多房间迷宫（10m × 8m）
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
      title: '多房间迷宫',
      w: mzW,
      h: mzH,
      res: res,
      grid: mz,
      landmarks: [[0.7, 0.7], [5.0, 0.7], [9.3, 0.7], [9.3, 7.3], [5.0, 7.3], [0.7, 7.3], [5.0, 4.9]],
      waypoints: [[2.4, 2.05], [4.1, 2.05], [5.0, 1.85], [6.0, 1.85], [8.2, 1.85], [8.2, 4.8], [8.2, 5.95], [5.9, 5.95], [4.1, 6.05], [1.85, 6.05], [1.85, 2.6]],
      start: [2.2, 2.05, 0.0],
      kidnap: [8.2, 5.8, Math.PI]
    };

    // 预计算距离场与安全空闲栅格索引（用于 AMCL 似然场和随机注入）
    var keys = Object.keys(maps);
    for (var k = 0; k < keys.length; k++) {
      var m = maps[keys[k]];
      m.distField = computeDistanceField(m);
      m.freeCells = buildFreeCells(m, 0.22);
      m.logLikField = buildLogLikField(m, 0.16, 0.90, 0.10, 8.0);
    }
    return maps;
  }

  // 两遍 Chamfer 近似欧氏距离场（O(W*H)，浏览器秒级完成）
  function computeDistanceField(m) {
    var w = m.w, h = m.h, n = w * h;
    var dist = new Float32Array(n);
    var INF = 1e6;
    for (var i = 0; i < n; i++) {
      dist[i] = m.grid[i] === 1 ? 0 : INF;
    }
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
    for (var j = 0; j < n; j++) {
      dist[j] = Math.min(8.0, dist[j] * m.res);
    }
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
      var t = i / steps;
      if (isOccupiedWorld(m, x0 + (x1 - x0) * t, y0 + (y1 - y0) * t)) return false;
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
        if (isOccupiedWorld(m, x0 + dx * d, y0 + dy * d)) {
          hit = true;
          break;
        }
        d += step;
      }
      var r = hit ? d : MAX_RANGE;
      if (hit && rangeNoise > 0) r += randn(rng) * rangeNoise;
      if (rng() < 0.02) r = MAX_RANGE;
      ranges[i] = clamp(r, 0.08, MAX_RANGE);
    }
    return ranges;
  }

  function bresenham(x0, y0, x1, y1, visit) {
    var dx = Math.abs(x1 - x0);
    var dy = Math.abs(y1 - y0);
    var sx = x1 >= x0 ? 1 : -1;
    var sy = y1 >= y0 ? 1 : -1;
    var err = dx - dy;
    var x = x0, y = y0;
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
     3. EKF 定位器（3×3 协方差、Joseph 稳定更新、95% 置信椭圆）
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
    return new Float64Array([
      a[0], a[3], a[6],
      a[1], a[4], a[7],
      a[2], a[5], a[8]
    ]);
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
      x: initPose[0],
      y: initPose[1],
      th: initPose[2],
      P: new Float64Array([0.04, 0, 0, 0, 0.04, 0, 0, 0, 0.03]),
      lastObs: []
    };
  }

  function ekfPredict(ekf, v, w, dt) {
    var ds = v * dt;
    var dth = w * dt;
    var mid = ekf.th + 0.5 * dth;
    var c = Math.cos(mid), s = Math.sin(mid);
    ekf.x += ds * c;
    ekf.y += ds * s;
    ekf.th = wrapAngle(ekf.th + dth);

    var F = new Float64Array([1, 0, -ds * s, 0, 1, ds * c, 0, 0, 1]);
    var FP = matMul3(F, ekf.P);
    var P = matMul3(FP, matT3(F));
    var mm = Math.abs(ds) + 0.04 * dt;
    var rm = Math.abs(dth) + 0.04 * dt;
    var qx = (0.16 * mm) * (0.16 * mm) + 1.5e-3 * Math.abs(ds) + 1e-4 * dt;
    var qt = (0.22 * rm + 0.06 * mm) * (0.22 * rm + 0.06 * mm) + 1e-3 * Math.abs(dth) + 1e-4 * dt;
    P[0] += qx;
    P[4] += qx;
    P[8] += qt;
    ekf.P = symCov3(P);
  }

  function ekfUpdateImu(ekf, imuYaw, imuStd) {
    var sigma = Math.max(0.004, imuStd);
    var R = sigma * sigma;
    var innov = wrapAngle(imuYaw - ekf.th);
    var S = ekf.P[8] + R;
    if (!Number.isFinite(S) || S <= 1e-12) return;
    var k0 = ekf.P[2] / S, k1 = ekf.P[5] / S, k2 = ekf.P[8] / S;
    ekf.x += k0 * innov;
    ekf.y += k1 * innov;
    ekf.th = wrapAngle(ekf.th + k2 * innov);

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

    // H 为 2×3 雅可比
    var h00 = -dx / sq, h01 = -dy / sq;
    var h10 = dy / q, h11 = -dx / q, h12 = -1;
    var P = ekf.P;
    // P * H^T (3×2)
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

    ekf.x += k00 * i0 + k01 * i1;
    ekf.y += k10 * i0 + k11 * i1;
    ekf.th = wrapAngle(ekf.th + k20 * i0 + k21 * i1);

    var IKH = new Float64Array([
      1 - (k00 * h00 + k01 * h10), -(k00 * h01 + k01 * h11), -(k01 * h12),
      -(k10 * h00 + k11 * h10), 1 - (k10 * h01 + k11 * h11), -(k11 * h12),
      -(k20 * h00 + k21 * h10), -(k20 * h01 + k21 * h11), 1 - (k21 * h12)
    ]);
    var Pn = matMul3(matMul3(IKH, P), matT3(IKH));
    var rr = rStd * rStd, rb = bStd * bStd;
    var ks = [[k00, k01], [k10, k11], [k20, k21]];
    for (var r = 0; r < 3; r++) {
      for (var c = 0; c < 3; c++) {
        Pn[r * 3 + c] += ks[r][0] * rr * ks[c][0] + ks[r][1] * rb * ks[c][1];
      }
    }
    ekf.P = symCov3(Pn);
    return true;
  }

  function getConfidenceEllipse(ekf) {
    var a = ekf.P[0], b = ekf.P[1], d = ekf.P[4];
    var tr = a + d;
    var diff = a - d;
    var root = Math.sqrt(Math.max(0, diff * diff + 4 * b * b));
    var l1 = Math.max(1e-6, 0.5 * (tr + root));
    var l2 = Math.max(1e-6, 0.5 * (tr - root));
    var chi2 = 5.99146454710798; // -2 ln(1 - 0.95)
    var angle = 0.5 * Math.atan2(2 * b, diff);
    return {
      cx: ekf.x,
      cy: ekf.y,
      major: Math.sqrt(chi2 * l1),
      minor: Math.sqrt(chi2 * l2),
      angle: angle
    };
  }

  /* ------------------------------------------------------------------------
     4. AMCL 粒子滤波器（似然场 + 低方差重采样 + 自适应绑架恢复）
     ------------------------------------------------------------------------ */
  function createAMCL(m, count, initPose, rng) {
    var n = Math.max(50, count);
    var amcl = {
      n: n,
      x: new Float64Array(n),
      y: new Float64Array(n),
      th: new Float64Array(n),
      w: new Float64Array(n),
      wSlow: 0,
      wFast: 0,
      neff: n,
      meanHitProb: 1.0,
      injected: 0,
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
    var bestMeanIdx = 0;
    var bestMeanVal = -1e9;

    for (var i = 0; i < n; i++) {
      var px = amcl.x[i], py = amcl.y[i], pth = amcl.th[i];
      var sum = 0;
      for (var k = 0; k < validIdx.length; k++) {
        var bi = validIdx[k];
        var ang = pth + SCAN_ANGLES[bi];
        var r = ranges[bi];
        var gx = Math.floor((px + r * Math.cos(ang)) / m.res);
        var gy = Math.floor((py + r * Math.sin(ang)) / m.res);
        if (gx < 0 || gy < 0 || gx >= m.w || gy >= m.h) {
          sum += logPRand;
        } else {
          sum += m.logLikField[gy * m.w + gx];
        }
      }
      var mlp = sum / validIdx.length;
      meanLogP[i] = mlp;
      var ll = sum * scale;
      if (isOccupiedWorld(m, px, py)) ll -= 10.0;
      logLik[i] = ll;
      if (mlp > bestMeanVal) { bestMeanVal = mlp; bestMeanIdx = i; }
    }

    // 计算最优粒子命中概率评估是否遭遇“绑架机器人”
    var bpx = amcl.x[bestMeanIdx], bpy = amcl.y[bestMeanIdx], bpth = amcl.th[bestMeanIdx];
    var hitSum = 0;
    for (var k2 = 0; k2 < validIdx.length; k2++) {
      var bi2 = validIdx[k2];
      var a2 = bpth + SCAN_ANGLES[bi2];
      var r2 = ranges[bi2];
      var gx2 = Math.floor((bpx + r2 * Math.cos(a2)) / m.res);
      var gy2 = Math.floor((bpy + r2 * Math.sin(a2)) / m.res);
      var d = (gx2 < 0 || gy2 < 0 || gx2 >= m.w || gy2 >= m.h) ? MAX_RANGE : m.distField[gy2 * m.w + gx2];
      hitSum += Math.exp(-0.5 * (d / 0.16) * (d / 0.16));
    }
    var mhp = hitSum / validIdx.length;
    amcl.meanHitProb = mhp;

    var wAvg = 0;
    for (var i2 = 0; i2 < n; i2++) {
      wAvg += Math.exp(clamp(meanLogP[i2], -20, 2));
    }
    wAvg /= n;
    if (amcl.wSlow <= 1e-12) {
      amcl.wSlow = wAvg;
      amcl.wFast = wAvg;
    } else {
      amcl.wSlow += 0.005 * (wAvg - amcl.wSlow);
      amcl.wFast += 0.20 * (wAvg - amcl.wFast);
    }

    // 对数域归一化防下溢与除零
    var maxLog = -1e9;
    var logW = new Float64Array(n);
    for (var i3 = 0; i3 < n; i3++) {
      var prior = amcl.w[i3] > 0 && Number.isFinite(amcl.w[i3]) ? amcl.w[i3] : 1 / n;
      var lw = Math.log(Math.max(prior, 1e-300)) + logLik[i3];
      logW[i3] = lw;
      if (lw > maxLog) maxLog = lw;
    }
    var wSum = 0;
    for (var i4 = 0; i4 < n; i4++) {
      var nw = Math.exp(clamp(logW[i4] - maxLog, -700, 0));
      amcl.w[i4] = nw;
      wSum += nw;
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
    if (mhp < 0.68) {
      pInj = Math.max(pInj, 0.20 + 0.35 * ((0.68 - mhp) / 0.68));
    }
    pInj = clamp(pInj, 0, 0.50);

    var injected = 0;
    if (pInj > 0.01 || neff < 0.55 * n) {
      // 保留前 5% 精英粒子防止误删真假设
      var eliteCount = Math.max(1, Math.floor(n * 0.05));
      var order = [];
      for (var idx = 0; idx < n; idx++) order.push(idx);
      order.sort(function (a, b) { return amcl.w[b] - amcl.w[a]; });
      var eliteX = [], eliteY = [], eliteT = [];
      for (var e = 0; e < eliteCount; e++) {
        eliteX.push(amcl.x[order[e]]);
        eliteY.push(amcl.y[order[e]]);
        eliteT.push(amcl.th[order[e]]);
      }

      // 低方差系统重采样
      var nx = new Float64Array(n), ny = new Float64Array(n), nt = new Float64Array(n);
      var cdf = new Float64Array(n);
      var acc = 0;
      for (var c = 0; c < n; c++) { acc += amcl.w[c]; cdf[c] = acc; }
      cdf[n - 1] = 1.0;
      var step = 1 / n;
      var r0 = rng() * step;
      var ptr = 0;
      for (var j = 0; j < n; j++) {
        var u = r0 + j * step;
        while (ptr < n - 1 && u > cdf[ptr]) ptr++;
        nx[j] = amcl.x[ptr];
        ny[j] = amcl.y[ptr];
        nt[j] = amcl.th[ptr];
      }

      if (pInj > 0.01 && m.freeCells.length > 0) {
        injected = Math.min(n - eliteCount, Math.max(1, Math.round(n * pInj)));
        for (var e2 = 0; e2 < eliteCount; e2++) {
          nx[e2] = eliteX[e2];
          ny[e2] = eliteY[e2];
          nt[e2] = eliteT[e2];
        }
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
    var n = amcl.n;
    var anchorIdx = 0;
    var maxW = -1;
    for (var i = 0; i < n; i++) {
      if (amcl.w[i] > maxW) { maxW = amcl.w[i]; anchorIdx = i; }
    }
    var ax = amcl.x[anchorIdx], ay = amcl.y[anchorIdx];
    if (maxW <= 1.5 / n && n >= 20) {
      // 刚重采样完权重均匀时，取最密集 0.8m 网格簇中心
      var bins = Object.create(null);
      var bestKey = null, bestCnt = -1;
      for (var k = 0; k < n; k++) {
        var key = Math.floor(amcl.x[k] / 0.8) + ',' + Math.floor(amcl.y[k] / 0.8);
        var val = (bins[key] || 0) + 1;
        bins[key] = val;
        if (val > bestCnt) { bestCnt = val; bestKey = key; }
      }
      var sx = 0, sy = 0, cnt = 0;
      for (var k2 = 0; k2 < n; k2++) {
        var key2 = Math.floor(amcl.x[k2] / 0.8) + ',' + Math.floor(amcl.y[k2] / 0.8);
        if (key2 === bestKey) { sx += amcl.x[k2]; sy += amcl.y[k2]; cnt++; }
      }
      if (cnt > 0) { ax = sx / cnt; ay = sy / cnt; }
    }

    var wSum = 0, ex = 0, ey = 0, esin = 0, ecos = 0;
    for (var j = 0; j < n; j++) {
      var d2 = (amcl.x[j] - ax) * (amcl.x[j] - ax) + (amcl.y[j] - ay) * (amcl.y[j] - ay);
      if (d2 <= 1.44) {
        wSum += amcl.w[j];
        ex += amcl.w[j] * amcl.x[j];
        ey += amcl.w[j] * amcl.y[j];
        esin += amcl.w[j] * Math.sin(amcl.th[j]);
        ecos += amcl.w[j] * Math.cos(amcl.th[j]);
      }
    }
    if (wSum > 0.15) {
      return [ex / wSum, ey / wSum, wrapAngle(Math.atan2(esin, ecos))];
    }
    ex = 0; ey = 0; esin = 0; ecos = 0;
    for (var j2 = 0; j2 < n; j2++) {
      ex += amcl.w[j2] * amcl.x[j2];
      ey += amcl.w[j2] * amcl.y[j2];
      esin += amcl.w[j2] * Math.sin(amcl.th[j2]);
      ecos += amcl.w[j2] * Math.cos(amcl.th[j2]);
    }
    return [ex, ey, wrapAngle(Math.atan2(esin, ecos))];
  }

  /* ------------------------------------------------------------------------
     5. Log-Odds 建图器
     ------------------------------------------------------------------------ */
  function createMapper(m) {
    return {
      w: m.w,
      h: m.h,
      res: m.res,
      lo: new Float32Array(m.w * m.h),
      frames: 0,
      coverage: 0,
      iou: 0,
      acc: 0
    };
  }

  function updateMapper(mapper, pose, ranges) {
    var gx0 = Math.floor(pose[0] / mapper.res);
    var gy0 = Math.floor(pose[1] / mapper.res);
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
        if (isEnd && isHit) {
          lo[idx] = clamp(lo[idx] + 1.05, -5.0, 5.0);
        } else {
          lo[idx] = clamp(lo[idx] - 0.35, -5.0, 5.0);
        }
      });
    }
    mapper.frames++;
  }

  function evalMapper(mapper, gtGrid) {
    var n = mapper.w * mapper.h;
    var known = 0, tp = 0, fp = 0, fn = 0, correct = 0;
    for (var i = 0; i < n; i++) {
      var p = 1 / (1 + Math.exp(-clamp(mapper.lo[i], -20, 20)));
      var isOcc = p >= 0.62;
      var isFree = p <= 0.38;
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
     6. 应用状态、UI 绑定与主循环
     ------------------------------------------------------------------------ */
  var MAPS = buildMaps();
  var state = {
    mode: 'amcl',       // amcl | ekf | mapping
    mapName: 'living_room',
    running: true,
    manualDrive: false,
    showTruthWall: false,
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
    rng: createRng(42)
  };

  var sim = null;
  var ekf = null;
  var amcl = null;
  var mapper = null;
  var history = {
    amclErr: [],
    neffRatio: [],
    odomErr: [],
    ekfErr: [],
    cov: [],
    iou: [],
    kidnapMarks: []
  };
  var MAX_HIST = 200;

  // DOM 引用
  var simCanvas = document.getElementById('simCanvas');
  var simCtx = simCanvas.getContext('2d');
  var chartCanvas = document.getElementById('chartCanvas');
  var chartCtx = chartCanvas.getContext('2d');
  var statusBadge = document.getElementById('statusBadge');
  var modeDesc = document.getElementById('modeDesc');
  var legendBar = document.getElementById('legendBar');
  var chartTitle = document.getElementById('chartTitle');
  var chartLegend = document.getElementById('chartLegend');
  var mappingControls = document.getElementById('mappingControls');
  var groupParticles = document.getElementById('groupParticles');
  var btnKidnap = document.getElementById('btnKidnap');
  var btnPlayPause = document.getElementById('btnPlayPause');
  var algoTip = document.getElementById('algoTip');

  function initSimulation(keepSeed) {
    var m = MAPS[state.mapName];
    state.rng = createRng(keepSeed ? 2026 : (Math.floor(Math.random() * 1e6) + 7));
    sim = {
      map: m,
      truePose: [m.start[0], m.start[1], m.start[2]],
      odomPose: [m.start[0], m.start[1], m.start[2]],
      wpIdx: 0,
      lastRanges: new Float64Array(NUM_BEAMS),
      trueTrail: [[m.start[0], m.start[1]]],
      odomTrail: [[m.start[0], m.start[1]]],
      ekfTrail: [[m.start[0], m.start[1]]],
      amclTrail: [[m.start[0], m.start[1]]]
    };
    ekf = createEKF(m.start);
    amcl = createAMCL(m, state.particleCount, m.start, state.rng);
    mapper = createMapper(m);
    sim.lastRanges = castLidarScan(m, sim.truePose, state.lidarNoise, state.rng);
    updateMapper(mapper, sim.truePose, sim.lastRanges);
    evalMapper(mapper, m.grid);

    state.stepCount = 0;
    state.kidnapAtStep = -1;
    state.kidnapRipple = 0;
    state.recoverySteps = null;
    state.recoveryStreak = 0;
    history.amclErr = [];
    history.neffRatio = [];
    history.odomErr = [];
    history.ekfErr = [];
    history.cov = [];
    history.iou = [];
    history.kidnapMarks = [];
    updateModeUI();
    updateTelemetry();
    render();
  }

  function triggerKidnap() {
    var m = sim.map;
    // 在当前位置与预设绑架点之间切换，或随机挑选远端安全点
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
    sim.truePose = [target[0], target[1], target[2]];
    // 绑架后将巡航航点切到最近可见点，避免对着墙顶撞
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
    // 绑架后前 12 步轻微原地旋转+前探，模拟自然巡检观测
    if (state.kidnapAtStep >= 0 && state.stepCount - state.kidnapAtStep < 12) {
      return [0.25, 0.95];
    }
    var m = sim.map;
    var wp = m.waypoints[sim.wpIdx];
    var dx = wp[0] - sim.truePose[0];
    var dy = wp[1] - sim.truePose[1];
    if (Math.hypot(dx, dy) < 0.45) {
      sim.wpIdx = (sim.wpIdx + 1) % m.waypoints.length;
      wp = m.waypoints[sim.wpIdx];
      dx = wp[0] - sim.truePose[0];
      dy = wp[1] - sim.truePose[1];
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
    var m = sim.map;
    var dt = 0.1;
    var cmd = computeControl();
    var v = cmd[0], w = cmd[1];

    var x = sim.truePose[0], y = sim.truePose[1], th = sim.truePose[2];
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

    // 带漂移里程计与 IMU
    var ns = state.odomNoiseScale;
    var odomDs = realDs;
    var odomDth = dth;
    if (Math.abs(realDs) > 1e-6 || Math.abs(dth) > 1e-6) {
      odomDs = realDs * (1 + 0.08 * ns) + randn(state.rng) * 0.025 * ns * Math.max(Math.abs(realDs), 0.02);
      odomDth = dth + 0.055 * ns * dt + randn(state.rng) * 0.035 * ns * Math.max(Math.abs(dth), 0.02);
    }
    var odomV = odomDs / dt;
    var odomW = odomDth / dt;
    var oMid = sim.odomPose[2] + 0.5 * odomDth;
    sim.odomPose = [
      sim.odomPose[0] + odomDs * Math.cos(oMid),
      sim.odomPose[1] + odomDs * Math.sin(oMid),
      wrapAngle(sim.odomPose[2] + odomDth)
    ];
    var imuYaw = wrapAngle(sim.truePose[2] + randn(state.rng) * state.imuNoise);

    // 激光扫描
    var ranges = castLidarScan(m, sim.truePose, state.lidarNoise, state.rng);
    sim.lastRanges = ranges;

    // EKF 更新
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
        if (ekfUpdateLandmark(ekf, lm[0], lm[1], rm, bm, 0.06, 0.03)) {
          ekf.lastObs.push(lm);
        }
      }
    }

    // AMCL 更新
    amclPredict(amcl, odomV, odomW, dt, state.rng);
    amclUpdate(amcl, m, ranges, state.rng);

    // 在线建图更新
    updateMapper(mapper, sim.truePose, ranges);
    if (state.stepCount % 3 === 0) evalMapper(mapper, m.grid);

    // 轨迹记录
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

    // 指标记录与绑架恢复监控
    var amclErr = Math.hypot(amcl.est[0] - sim.truePose[0], amcl.est[1] - sim.truePose[1]);
    var odomErr = Math.hypot(sim.odomPose[0] - sim.truePose[0], sim.odomPose[1] - sim.truePose[1]);
    var ekfErr = Math.hypot(ekf.x - sim.truePose[0], ekf.y - sim.truePose[1]);
    pushHist(history.amclErr, amclErr);
    pushHist(history.neffRatio, amcl.neff / amcl.n);
    pushHist(history.odomErr, odomErr);
    pushHist(history.ekfErr, ekfErr);
    pushHist(history.cov, mapper.coverage);
    pushHist(history.iou, mapper.iou);

    if (state.kidnapAtStep >= 0 && state.recoverySteps === null) {
      var yawErrDeg = Math.abs((wrapAngle(amcl.est[2] - sim.truePose[2]) * 180) / Math.PI);
      if (amclErr <= 0.60 && yawErrDeg <= 30) {
        state.recoveryStreak++;
        if (state.recoveryStreak >= 3) {
          state.recoverySteps = state.stepCount - state.kidnapAtStep;
        }
      } else {
        state.recoveryStreak = 0;
      }
    }

    if (state.kidnapRipple > 0) {
      state.kidnapRipple = Math.max(0, state.kidnapRipple - 0.05);
    }
    state.stepCount++;
    updateTelemetry();
  }

  /* ------------------------------------------------------------------------
     7. Canvas 渲染引擎（主画布 + 实时双曲线）
     ------------------------------------------------------------------------ */
  function themeColors() {
    var light = document.documentElement.getAttribute('data-theme') === 'light';
    return light ? {
      bg: '#f8fafc',
      wall: '#1e293b',
      wallOutline: 'rgba(15, 23, 42, 0.25)',
      free: '#e2e8f0',
      unknown: '#94a3b8',
      grid: 'rgba(15, 39, 68, 0.06)',
      truth: '#059669',
      amcl: '#0284c7',
      ekf: '#2563eb',
      odom: '#64748b',
      ray: 'rgba(14, 116, 144, 0.20)',
      hit: '#0e7490',
      landmark: '#d97706',
      particle: 'rgba(2, 132, 199, 0.65)',
      particleLow: 'rgba(225, 29, 72, 0.72)',
      text: '#334155',
      axis: 'rgba(15, 39, 68, 0.14)'
    } : {
      bg: '#09101a',
      wall: '#2b3e55',
      wallOutline: 'rgba(52, 211, 153, 0.22)',
      free: '#152232',
      unknown: '#263344',
      grid: 'rgba(148, 184, 218, 0.055)',
      truth: '#34d399',
      amcl: '#22d3ee',
      ekf: '#38bdf8',
      odom: '#94a3b8',
      ray: 'rgba(34, 211, 238, 0.16)',
      hit: '#34d399',
      landmark: '#fbbf24',
      particle: 'rgba(56, 189, 248, 0.68)',
      particleLow: 'rgba(244, 63, 94, 0.78)',
      text: '#93a8bf',
      axis: 'rgba(148, 184, 218, 0.16)'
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
    ctx.beginPath();
    ctx.arc(0, 0, rad, 0, Math.PI * 2);
    ctx.fillStyle = dashed ? 'transparent' : color;
    ctx.globalAlpha = dashed ? 0.85 : 0.22;
    ctx.fill();
    ctx.globalAlpha = 1;
    ctx.lineWidth = 2.1;
    ctx.strokeStyle = color;
    if (dashed) ctx.setLineDash([4, 3]);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(rad * 1.45, 0);
    ctx.lineWidth = 2.2;
    ctx.stroke();
    ctx.restore();
  }

  function drawTrail(ctx, tx, ty, trail, color, dashed, width) {
    if (trail.length < 2) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = width || 2;
    if (dashed) ctx.setLineDash([6, 5]);
    ctx.beginPath();
    ctx.moveTo(tx(trail[0][0]), ty(trail[0][1]));
    for (var i = 1; i < trail.length; i++) ctx.lineTo(tx(trail[i][0]), ty(trail[i][1]));
    ctx.stroke();
    ctx.restore();
  }

  function render() {
    var m = sim.map;
    var c = themeColors();
    var fit = fitCanvas(simCanvas);
    var ctx = fit.ctx, W = fit.w, H = fit.h;
    ctx.fillStyle = c.bg;
    ctx.fillRect(0, 0, W, H);

    var mapW = m.w * m.res, mapH = m.h * m.res;
    var pad = 16;
    var scale = Math.min((W - 2 * pad) / mapW, (H - 2 * pad) / mapH);
    var ox = (W - mapW * scale) * 0.5;
    var oy = (H - mapH * scale) * 0.5;
    var tx = function (wx) { return ox + wx * scale; };
    var ty = function (wy) { return oy + wy * scale; };
    var cs = m.res * scale;

    // 1. 底图绘制
    if (state.mode === 'mapping') {
      // 实时渲染 Log-Odds 灰度概率图：灰=未知，亮/白=空闲，深黑/翡翠=障碍
      var light = document.documentElement.getAttribute('data-theme') === 'light';
      for (var y = 0; y < m.h; y++) {
        for (var x = 0; x < m.w; x++) {
          var lval = mapper.lo[y * m.w + x];
          if (Math.abs(lval) < 0.05) {
            ctx.fillStyle = light ? '#cbd5e1' : '#334155';
          } else {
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
            if (m.grid[wy2 * m.w + wx2] === 1) {
              ctx.fillRect(ox + wx2 * cs, oy + wy2 * cs, cs, cs);
            }
          }
        }
      }
    } else {
      ctx.strokeStyle = c.grid;
      ctx.lineWidth = 1;
      for (var gx = 0; gx <= Math.ceil(mapW); gx++) {
        ctx.beginPath(); ctx.moveTo(tx(gx), ty(0)); ctx.lineTo(tx(gx), ty(mapH)); ctx.stroke();
      }
      for (var gy = 0; gy <= Math.ceil(mapH); gy++) {
        ctx.beginPath(); ctx.moveTo(tx(0), ty(gy)); ctx.lineTo(tx(mapW), ty(gy)); ctx.stroke();
      }
      ctx.fillStyle = c.wall;
      for (var y0 = 0; y0 < m.h; y0++) {
        for (var x0 = 0; x0 < m.w; x0++) {
          if (m.grid[y0 * m.w + x0] === 1) {
            ctx.fillRect(ox + x0 * cs, oy + y0 * cs, cs + 0.4, cs + 0.4);
          }
        }
      }
    }

    // 2. 激光射线与命中点
    ctx.strokeStyle = c.ray;
    ctx.lineWidth = 1;
    var rx0 = tx(sim.truePose[0]), ry0 = ty(sim.truePose[1]);
    for (var b = 0; b < NUM_BEAMS; b += (state.mode === 'ekf' ? 3 : 2)) {
      var r = sim.lastRanges[b];
      var ang = sim.truePose[2] + SCAN_ANGLES[b];
      var hx = tx(sim.truePose[0] + r * Math.cos(ang));
      var hy = ty(sim.truePose[1] + r * Math.sin(ang));
      ctx.beginPath(); ctx.moveTo(rx0, ry0); ctx.lineTo(hx, hy); ctx.stroke();
      if (r < MAX_RANGE - 0.05) {
        ctx.fillStyle = c.hit;
        ctx.beginPath(); ctx.arc(hx, hy, 2.2, 0, Math.PI * 2); ctx.fill();
      }
    }

    // 3. 模式专属图层
    if (state.mode === 'amcl') {
      drawTrail(ctx, tx, ty, sim.odomTrail, c.odom, true, 1.5);
      drawTrail(ctx, tx, ty, sim.trueTrail, c.truth, false, 2.0);

      // 粒子云（绑架注入时红色高亮低置信探索粒子）
      var isInjecting = amcl.injected > 0;
      for (var p = 0; p < amcl.n; p++) {
        var px = tx(amcl.x[p]), py = ty(amcl.y[p]);
        ctx.fillStyle = isInjecting && p >= amcl.n - amcl.injected ? c.particleLow : c.particle;
        ctx.beginPath();
        ctx.arc(px, py, 2.3, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = ctx.fillStyle;
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(px, py);
        ctx.lineTo(px + Math.cos(amcl.th[p]) * 6, py + Math.sin(amcl.th[p]) * 6);
        ctx.stroke();
      }

      drawRobot(ctx, tx, ty, scale, sim.odomPose, c.odom, true);
      drawRobot(ctx, tx, ty, scale, amcl.est, c.amcl, false);
      drawRobot(ctx, tx, ty, scale, sim.truePose, c.truth, false);
    } else if (state.mode === 'ekf') {
      // 路标信标与当前观测连线
      for (var li = 0; li < ekf.lastObs.length; li++) {
        var lo = ekf.lastObs[li];
        ctx.save();
        ctx.strokeStyle = 'rgba(251, 191, 36, 0.36)';
        ctx.setLineDash([4, 4]);
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.moveTo(tx(sim.truePose[0]), ty(sim.truePose[1]));
        ctx.lineTo(tx(lo[0]), ty(lo[1]));
        ctx.stroke();
        ctx.restore();
      }
      for (var lmIdx = 0; lmIdx < m.landmarks.length; lmIdx++) {
        var lm = m.landmarks[lmIdx];
        ctx.fillStyle = c.landmark;
        ctx.beginPath();
        ctx.arc(tx(lm[0]), ty(lm[1]), 4.5, 0, Math.PI * 2);
        ctx.fill();
      }

      drawTrail(ctx, tx, ty, sim.odomTrail, c.odom, true, 1.9);
      drawTrail(ctx, tx, ty, sim.trueTrail, c.truth, false, 2.2);
      drawTrail(ctx, tx, ty, sim.ekfTrail, c.ekf, false, 2.4);

      // 实时 95% 置信椭圆
      var ell = getConfidenceEllipse(ekf);
      ctx.save();
      ctx.translate(tx(ell.cx), ty(ell.cy));
      ctx.rotate(ell.angle);
      ctx.beginPath();
      ctx.ellipse(0, 0, Math.max(4, ell.major * scale), Math.max(4, ell.minor * scale), 0, 0, Math.PI * 2);
      ctx.fillStyle = 'rgba(56, 189, 248, 0.16)';
      ctx.fill();
      ctx.strokeStyle = c.ekf;
      ctx.lineWidth = 1.8;
      ctx.stroke();
      ctx.restore();

      drawRobot(ctx, tx, ty, scale, sim.odomPose, c.odom, true);
      drawRobot(ctx, tx, ty, scale, [ekf.x, ekf.y, ekf.th], c.ekf, false);
      drawRobot(ctx, tx, ty, scale, sim.truePose, c.truth, false);
    } else {
      drawTrail(ctx, tx, ty, sim.trueTrail, c.truth, false, 2.0);
      drawRobot(ctx, tx, ty, scale, sim.truePose, c.truth, false);
    }

    // 4. 绑架瞬移扩散波纹
    if (state.kidnapRipple > 0) {
      ctx.save();
      ctx.strokeStyle = 'rgba(244, 63, 94, ' + (state.kidnapRipple * 0.9) + ')';
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.arc(rx0, ry0, (1.1 - state.kidnapRipple) * 90 + 10, 0, Math.PI * 2);
      ctx.stroke();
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

    // 网格底线
    ctx.strokeStyle = c.axis;
    ctx.lineWidth = 1;
    for (var g = 0; g <= 2; g++) {
      var gy = padT + (ph * g) / 2;
      ctx.beginPath(); ctx.moveTo(padL, gy); ctx.lineTo(W - padR, gy); ctx.stroke();
    }

    function drawSeries(arr, maxVal, color, dashed) {
      if (arr.length < 2) return;
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      if (dashed) ctx.setLineDash([5, 4]);
      ctx.beginPath();
      for (var i = 0; i < arr.length; i++) {
        var px = padL + (pw * i) / Math.max(1, MAX_HIST - 1);
        var py = padT + ph - clamp(arr[i] / maxVal, 0, 1) * ph;
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      }
      ctx.stroke();
      ctx.restore();
    }

    ctx.font = '11px ui-monospace, Consolas, monospace';
    ctx.fillStyle = c.text;
    ctx.textAlign = 'right';

    if (state.mode === 'amcl') {
      var maxE = 2.0;
      for (var i = 0; i < history.amclErr.length; i++) {
        if (history.amclErr[i] > maxE) maxE = Math.min(10.0, history.amclErr[i] * 1.15);
      }
      ctx.fillText(maxE.toFixed(1) + 'm', padL - 6, padT + 9);
      ctx.fillText('0.0m', padL - 6, padT + ph + 3);
      // 绑架标记虚线
      ctx.save();
      ctx.strokeStyle = 'rgba(244, 63, 94, 0.55)';
      ctx.setLineDash([3, 3]);
      for (var km = 0; km < history.kidnapMarks.length; km++) {
        var kx = padL + (pw * history.kidnapMarks[km]) / Math.max(1, MAX_HIST - 1);
        ctx.beginPath(); ctx.moveTo(kx, padT); ctx.lineTo(kx, padT + ph); ctx.stroke();
      }
      ctx.restore();
      drawSeries(history.neffRatio, 1.0, '#f59e0b', true);
      drawSeries(history.amclErr, maxE, c.amcl, false);
    } else if (state.mode === 'ekf') {
      var maxO = 1.5;
      for (var j = 0; j < history.odomErr.length; j++) {
        if (history.odomErr[j] > maxO) maxO = Math.min(8.0, history.odomErr[j] * 1.15);
      }
      ctx.fillText(maxO.toFixed(1) + 'm', padL - 6, padT + 9);
      ctx.fillText('0.0m', padL - 6, padT + ph + 3);
      drawSeries(history.odomErr, maxO, c.odom, true);
      drawSeries(history.ekfErr, maxO, c.ekf, false);
    } else {
      ctx.fillText('100%', padL - 6, padT + 9);
      ctx.fillText('0%', padL - 6, padT + ph + 3);
      drawSeries(history.cov, 1.0, c.truth, false);
      drawSeries(history.iou, 1.0, c.amcl, true);
    }
  }

  /* ------------------------------------------------------------------------
     8. UI 文案与遥测刷新
     ------------------------------------------------------------------------ */
  function setLegend(el, items) {
    while (el.firstChild) el.removeChild(el.firstChild);
    for (var i = 0; i < items.length; i++) {
      var wrap = document.createElement('span');
      wrap.className = 'legend-item';
      var sw = document.createElement('span');
      sw.className = items[i].line ? 'swatch-line' : 'swatch';
      sw.style.background = items[i].color;
      wrap.appendChild(sw);
      wrap.appendChild(document.createTextNode(items[i].label));
      el.appendChild(wrap);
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
    groupParticles.hidden = state.mode !== 'amcl';
    btnKidnap.hidden = state.mode !== 'amcl';

    if (state.mode === 'amcl') {
      modeDesc.textContent = '实时渲染粒子云、激光射线与估计位姿；点击「一键绑架机器人」观察自适应重定位恢复';
      chartTitle.textContent = '实时位置误差（蓝）与归一化有效粒子数 N_eff/N（橙虚线）';
      algoTip.innerHTML = '<strong>AMCL</strong> 使用欧氏距离场给粒子打分；绑架后命中率骤降时，自动保留 5% 精英粒子并注入全局随机粒子，经低方差重采样快速锁定新位置。';
      setLegend(legendBar, [
        { color: '#34d399', label: '真值位姿' },
        { color: '#22d3ee', label: 'AMCL 估计' },
        { color: '#94a3b8', label: '纯里程计漂移', line: true },
        { color: '#38bdf8', label: '跟踪粒子' },
        { color: '#f43f5e', label: '绑架注入探索粒子' }
      ]);
      setLegend(chartLegend, [
        { color: '#22d3ee', label: '位置误差 (m)', line: true },
        { color: '#f59e0b', label: 'N_eff / N', line: true }
      ]);
    } else if (state.mode === 'ekf') {
      modeDesc.textContent = '同屏对比真值（绿）、纯里程计漂移（灰虚线）、EKF 融合轨迹（蓝）与 95% 置信椭圆';
      chartTitle.textContent = '纯里程计漂移误差（灰虚线） vs EKF 融合误差（蓝）';
      algoTip.innerHTML = '<strong>EKF</strong> 按差速运动学预测并传播 3×3 协方差，再融合 IMU 航向与已知路标观测；拖动左侧噪声滑块可实时观察置信椭圆缩放与漂移抑制效果。';
      setLegend(legendBar, [
        { color: '#34d399', label: '真值轨迹', line: true },
        { color: '#94a3b8', label: '纯里程计漂移', line: true },
        { color: '#38bdf8', label: 'EKF 融合 + 95% 置信椭圆', line: true },
        { color: '#fbbf24', label: '已知路标信标' }
      ]);
      setLegend(chartLegend, [
        { color: '#94a3b8', label: '里程计误差', line: true },
        { color: '#38bdf8', label: 'EKF 误差', line: true }
      ]);
    } else {
      modeDesc.textContent = '激光射线实时将未知灰图扫出清晰黑白占据栅格，支持自动巡航与 WASD/方向键/屏幕按键遥控';
      chartTitle.textContent = '建图覆盖率（绿）与已知区占据 IoU（蓝虚线）';
      algoTip.innerHTML = '<strong>Log-Odds 建图</strong> 使用整数 Bresenham 光线投射：射线沿途扣减空闲对数几率，命中墙体累加占据对数几率，并钳位在 [-5, +5] 防止数值饱和。';
      setLegend(legendBar, [
        { color: '#334155', label: '未知栅格 (P=0.5)' },
        { color: '#d9ecee', label: '空闲区域' },
        { color: '#0b111a', label: '占据墙体' },
        { color: '#34d399', label: '机器人与轨迹' }
      ]);
      setLegend(chartLegend, [
        { color: '#34d399', label: '覆盖率 (%)', line: true },
        { color: '#22d3ee', label: '占据 IoU (%)', line: true }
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
      l0.textContent = 'AMCL 误差'; v0.textContent = err.toFixed(2) + ' m';
      l1.textContent = '航向误差'; v1.textContent = yawErr.toFixed(1) + '°';
      l2.textContent = '有效粒子 N_eff'; v2.textContent = Math.round(amcl.neff) + ' / ' + amcl.n;
      l3.textContent = '定位状态';
      if (state.kidnapAtStep >= 0 && state.recoverySteps === null) {
        v3.textContent = '重定位中…';
        statusBadge.textContent = '重定位恢复中';
        statusBadge.setAttribute('data-state', 'kidnapped');
      } else if (state.recoverySteps !== null) {
        v3.textContent = state.recoverySteps + ' 步恢复';
        statusBadge.textContent = state.running ? '已恢复收敛' : '已暂停';
        statusBadge.setAttribute('data-state', state.running ? 'running' : 'paused');
      } else {
        v3.textContent = err < 0.35 ? '已收敛' : '收敛中';
        statusBadge.textContent = state.running ? '运行中' : '已暂停';
        statusBadge.setAttribute('data-state', state.running ? 'running' : 'paused');
      }
    } else if (state.mode === 'ekf') {
      var oErr = Math.hypot(sim.odomPose[0] - sim.truePose[0], sim.odomPose[1] - sim.truePose[1]);
      var eErr = Math.hypot(ekf.x - sim.truePose[0], ekf.y - sim.truePose[1]);
      var ell = getConfidenceEllipse(ekf);
      var gain = oErr > 0.05 ? clamp((1 - eErr / oErr) * 100, 0, 99.9) : 0;
      l0.textContent = '里程计漂移'; v0.textContent = oErr.toFixed(2) + ' m';
      l1.textContent = 'EKF 误差'; v1.textContent = eErr.toFixed(3) + ' m';
      l2.textContent = '95% 椭圆长短半轴'; v2.textContent = ell.major.toFixed(2) + ' / ' + ell.minor.toFixed(2);
      l3.textContent = '漂移抑制率'; v3.textContent = gain.toFixed(1) + '%';
      statusBadge.textContent = state.running ? '运行中' : '已暂停';
      statusBadge.setAttribute('data-state', state.running ? 'running' : 'paused');
    } else {
      l0.textContent = '建图覆盖率'; v0.textContent = (mapper.coverage * 100).toFixed(1) + '%';
      l1.textContent = '占据格 IoU'; v1.textContent = mapper.iou.toFixed(3);
      l2.textContent = '已知区准确率'; v2.textContent = (mapper.acc * 100).toFixed(1) + '%';
      l3.textContent = '累计扫描帧'; v3.textContent = String(mapper.frames);
      statusBadge.textContent = state.running ? (state.manualDrive ? '手动遥控' : '自动巡航') : '已暂停';
      statusBadge.setAttribute('data-state', state.running ? 'running' : 'paused');
    }
  }

  /* ------------------------------------------------------------------------
     9. 事件监听与动画驱动
     ------------------------------------------------------------------------ */
  function setRunning(next) {
    state.running = next;
    btnPlayPause.textContent = next ? '暂停' : '继续';
    updateTelemetry();
  }

  function switchMode(nextMode) {
    if (nextMode !== 'amcl' && nextMode !== 'ekf' && nextMode !== 'mapping') return;
    state.mode = nextMode;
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
      for (var k = 0; k < mapChips.length; k++) {
        mapChips[k].classList.toggle('is-active', mapChips[k] === this);
      }
      initSimulation(true);
    });
  }

  btnPlayPause.addEventListener('click', function () { setRunning(!state.running); });
  document.getElementById('btnStep').addEventListener('click', function () {
    setRunning(false);
    stepSimulation();
    render();
  });
  document.getElementById('btnReset').addEventListener('click', function () { initSimulation(true); });
  btnKidnap.addEventListener('click', triggerKidnap);

  // 主题切换
  var btnTheme = document.getElementById('btnTheme');
  var themeIcon = document.getElementById('themeIcon');
  function syncThemeIcon() {
    var light = document.documentElement.getAttribute('data-theme') === 'light';
    themeIcon.textContent = light ? '☾' : '☀';
  }
  syncThemeIcon();
  btnTheme.addEventListener('click', function () {
    var light = document.documentElement.getAttribute('data-theme') === 'light';
    var next = light ? 'dark' : 'light';
    document.documentElement.setAttribute('data-theme', next);
    try { localStorage.setItem('slam_lab_theme', next); } catch (e) {}
    syncThemeIcon();
    render();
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
    state.showTruthWall = this.checked;
    render();
  });

  // 屏幕方向键
  var dpadBtns = document.querySelectorAll('.dpad-btn');
  for (var db = 0; db < dpadBtns.length; db++) {
    (function (btn) {
      var dir = btn.getAttribute('data-dir');
      function press(e) {
        e.preventDefault();
        setManualDrive(true);
        state.keys[dir] = true;
        btn.classList.add('is-pressed');
      }
      function release() {
        state.keys[dir] = false;
        btn.classList.remove('is-pressed');
      }
      btn.addEventListener('pointerdown', press);
      btn.addEventListener('pointerup', release);
      btn.addEventListener('pointerleave', release);
      btn.addEventListener('pointercancel', release);
    })(dpadBtns[db]);
  }

  // 参数滑块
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
    updateTelemetry();
    render();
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
    if (e.target && (e.target.tagName === 'INPUT' || e.target.tagName === 'TEXTAREA')) return;
    if (e.code === 'Space') { e.preventDefault(); setRunning(!state.running); return; }
    if (e.code === 'KeyR') { initSimulation(true); return; }
    if (e.code === 'KeyK') {
      if (state.mode !== 'amcl') switchMode('amcl');
      triggerKidnap();
      return;
    }
    if (e.key === '1') { switchMode('amcl'); return; }
    if (e.key === '2') { switchMode('ekf'); return; }
    if (e.key === '3') { switchMode('mapping'); return; }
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
  var lastTs = performance.now();
  var accum = 0;
  function loop(ts) {
    var dtReal = Math.min(0.1, (ts - lastTs) / 1000);
    lastTs = ts;
    if (state.running) {
      accum += dtReal * state.simSpeed;
      var stepInterval = 0.085;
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
  if (initialHash === 'amcl' || initialHash === 'ekf' || initialHash === 'mapping') {
    state.mode = initialHash;
  }
  initSimulation(true);
  window.requestAnimationFrame(loop);
})();
