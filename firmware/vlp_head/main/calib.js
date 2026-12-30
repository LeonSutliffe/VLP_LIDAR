// Mount calibration in the phone's browser: a JavaScript port of the PC
// app's solver (pc_tool/vlp_process/calib.py + the decode/transform steps it
// relies on). The head sends a thinned copy of the calibration scan
// (main/calstream.h); this works out the puck's roll, pitch (and yaw) on the head.
//
// Runs as a Web Worker from the phone page (served by the head at /calib.js,
// no internet needed). Also loads in Node for the tests
// (pc_tool/tests/test_calib_js.py), which check it against the PC solver.
//
// Keep in step with the PC code: same frames, same mount conventions, same
// two stages (coarse voxel search, then plane refit).
(function () {
  'use strict';

  const SOLVER_VERSION = 'vlp_head-phone-calib-2';

  // ---- VLP-16 (vlp16.py) ----
  const PACKET_LEN = 1206, BLOCKS = 12, SEQ_US = 55.296, FIRING_US = 2.304, BLOCK_US = 2 * SEQ_US;
  const RETURN_DUAL = 0x39;
  const ELEVATION_DEG = [-15, 1, -13, 3, -11, 5, -9, 7, -7, 9, -5, 11, -3, 13, -1, 15];
  const VERT_CORRECTION_MM = [11.2, -0.7, 9.7, -2.2, 8.1, -3.7, 6.6, -5.1,
                              5.1, -6.6, 3.7, -8.1, 2.2, -9.7, 0.7, -11.2];
  const MIN_RANGE = 0.4, MAX_RANGE = 120.0;

  // ---- bottom cut (filters.py): keep the same two numbers as the PC app ----
  const BOTTOM_CUT_START_DEG = null;
  const BOTTOM_CUT_END_DEG = null;

  // ---- transform.py ----
  const OPTICAL_OFFSET_M = 0.0377 - 0.0717 / 2.0;   // 1.85 mm

  // ---- mount.py ----
  const KEYS = ['mount_x', 'mount_y', 'mount_z', 'mount_roll_deg', 'mount_pitch_deg', 'mount_yaw_deg'];
  const DEFAULT_MOUNT = {mount_x: 0, mount_y: 0, mount_z: 0, mount_roll_deg: 90, mount_pitch_deg: 270, mount_yaw_deg: 0};
  const PITCH_CHOICES_DEG = [0, 45, 90, 135, 180, 225, 270, 315];

  // ---- calib.py ----
  const SEARCH_DEG = 25.0, COARSE_STEP_DEG = 2.5, VOXEL_M = 0.05, HEADING_KEEP_COS = 0.2;
  const MAX_POINTS = 400000, COARSE_POINTS = 120000;

  const D2R = Math.PI / 180;

  // ---------- stream from the head ----------
  function parseStream(ab) {
    const dv = new DataView(ab), u8 = new Uint8Array(ab);
    if (ab.byteLength < 8 || String.fromCharCode(u8[0], u8[1], u8[2], u8[3]) !== 'VLPC')
      throw new Error('not a calibration download');
    if (u8[4] !== 1) throw new Error('calibration download version ' + u8[4] + ' not supported');
    let off = 8, header = {}, end = null;
    const counts = [], offsets = [];
    while (off + 4 <= ab.byteLength) {
      const type = u8[off], len = dv.getUint16(off + 2, true), body = off + 4;
      if (body + len > ab.byteLength) break;    // cut short: use what arrived
      if (type === 1) header = JSON.parse(new TextDecoder().decode(u8.subarray(body, body + len)));
      else if (type === 2 && len === 8 + PACKET_LEN) { counts.push(dv.getFloat64(body, true)); offsets.push(body + 8); }
      else if (type === 3) end = {kept: dv.getUint32(body, true), seen: dv.getUint32(body + 4, true),
                                  step: dv.getUint32(body + 8, true), dropped: dv.getUint32(body + 12, true)};
      off = body + len;
    }
    return {u8, dv, header, counts, offsets, end};
  }

  function inBottomCut(az) {
    if (BOTTOM_CUT_START_DEG === null || BOTTOM_CUT_END_DEG === null) return false;
    const a = ((az % 360) + 360) % 360, s = ((BOTTOM_CUT_START_DEG % 360) + 360) % 360,
          e = ((BOTTOM_CUT_END_DEG % 360) + 360) % 360;
    return s <= e ? (a >= s && a <= e) : (a >= s || a <= e);
  }

  // Packets -> sensor-frame points + head angle per point.
  function decode(st) {
    const {u8, dv, header, counts, offsets} = st;
    const cpr = header.encoder_counts_per_rev || 16384, sign = header.encoder_sign || 1;
    const c0 = typeof header.start_counts === 'number' ? header.start_counts : (counts.length ? counts[0] : 0);
    const cap = offsets.length * 384;
    const x = new Float64Array(cap), y = new Float64Array(cap), z = new Float64Array(cap), h = new Float64Array(cap);
    const az = new Float64Array(BLOCKS), gap = new Float64Array(BLOCKS);
    let n = 0, hmin = Infinity, hmax = -Infinity;
    for (let k = 0; k < offsets.length; k++) {
      const o = offsets[k];
      const dual = u8[o + 1204] === RETURN_DUAL;   // return mode byte
      const headDeg = sign * (counts[k] - c0) * 360 / cpr;
      if (headDeg < hmin) hmin = headDeg;
      if (headDeg > hmax) hmax = headDeg;
      const headRad = headDeg * D2R;
      for (let b = 0; b < BLOCKS; b++) az[b] = dv.getUint16(o + b * 100 + 2, true) / 100;
      const step = dual ? 2 : 1;
      for (let b = 0; b < BLOCKS - step; b++) gap[b] = (((az[b + step] - az[b]) % 360) + 360) % 360;
      for (let b = BLOCKS - step; b < BLOCKS; b++) gap[b] = gap[b - step];
      for (let b = 0; b < BLOCKS; b++) {
        const base = o + b * 100 + 4;
        for (let s = 0; s < 32; s++) {
          const d = dv.getUint16(base + s * 3, true) * 0.002;
          if (d < MIN_RANGE || d > MAX_RANGE) continue;
          // Dual return: odd blocks repeat the even block when both returns match.
          if (dual && (b & 1) && dv.getUint16(o + (b - 1) * 100 + 4 + s * 3, true) * 0.002 === d) continue;
          const ch = s & 15, tIn = (s >> 4) * SEQ_US + ch * FIRING_US;
          const a = (az[b] + gap[b] * (tIn / BLOCK_US)) % 360;
          if (inBottomCut(a)) continue;
          const alpha = a * D2R, omega = ELEVATION_DEG[ch] * D2R;
          const xy = d * Math.cos(omega);
          x[n] = xy * Math.cos(alpha);
          y[n] = -xy * Math.sin(alpha);
          z[n] = d * Math.sin(omega) + VERT_CORRECTION_MM[ch] / 1000;
          h[n] = headRad;
          n++;
        }
      }
    }
    return {x: x.subarray(0, n), y: y.subarray(0, n), z: z.subarray(0, n), h: h.subarray(0, n), n,
            turned: offsets.length ? hmax - hmin : 0};
  }

  // ---------- small maths ----------
  function rng32(seed) {   // mulberry32
    let a = seed >>> 0;
    return function () {
      a = (a + 0x6D2B79F5) >>> 0;
      let t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  // k distinct indices from 0..n-1 (partial Fisher-Yates).
  function choice(rand, n, k) {
    k = Math.min(k, n);
    const a = new Int32Array(n);
    for (let i = 0; i < n; i++) a[i] = i;
    for (let i = 0; i < k; i++) {
      const j = i + Math.floor(rand() * (n - i));
      const t = a[i]; a[i] = a[j]; a[j] = t;
    }
    return a.subarray(0, k);
  }

  function eulerZYX(rollDeg, pitchDeg, yawDeg) {
    const cr = Math.cos(rollDeg * D2R), sr = Math.sin(rollDeg * D2R);
    const cp = Math.cos(pitchDeg * D2R), sp = Math.sin(pitchDeg * D2R);
    const cy = Math.cos(yawDeg * D2R), sy = Math.sin(yawDeg * D2R);
    // Rz * Ry * Rx, row major
    return [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
            -sp, cp * sr, cp * cr];
  }

  function mul3(A, B) {
    const C = new Array(9);
    for (let i = 0; i < 3; i++)
      for (let j = 0; j < 3; j++)
        C[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j];
    return C;
  }

  // The starting rotation tilted by a about head x, then b about head y
  // (calib.py corrected): R = Rx(a) Ry(b) R0.
  function corrected(R0, aDeg, bDeg) {
    const ca = Math.cos(aDeg * D2R), sa = Math.sin(aDeg * D2R);
    const cb = Math.cos(bDeg * D2R), sb = Math.sin(bDeg * D2R);
    const RxRy = [cb, 0, sb, sa * sb, ca, -sa * cb, -ca * sb, sa, ca * cb];
    return mul3(RxRy, R0);
  }

  // Rotation -> [roll, pitch, yaw] in degrees, the triple closest to near
  // (calib.py to_euler_deg).
  function toEuler(R, near) {
    const nearTurn = (a, ref) => a - 360 * Math.round((a - ref) / 360);
    const pitch = Math.asin(Math.max(-1, Math.min(1, -R[6])));
    let roll, yaw;
    if (Math.hypot(R[7], R[8]) < 1e-9) {
      const sp = -R[6];
      yaw = near[2] * D2R;
      roll = (yaw - Math.atan2(-R[1], R[4])) / sp;
    } else {
      roll = Math.atan2(R[7], R[8]);
      yaw = Math.atan2(R[3], R[0]);
    }
    const a = [roll / D2R, pitch / D2R, yaw / D2R];
    const b = [a[0] + 180, 180 - a[1], a[2] + 180];
    const cands = [a, b].map(c => c.map((v, i) => nearTurn(v, near[i])));
    const dist = c => c.reduce((s, v, i) => s + Math.abs(v - near[i]), 0);
    return dist(cands[0]) <= dist(cands[1]) ? cands[0] : cands[1];
  }

  // Symmetric 3x3 (a00,a01,a02,a11,a12,a22) -> smallest eigenvalue + vector (Jacobi).
  function smallestEig(a00, a01, a02, a11, a12, a22) {
    const A = [[a00, a01, a02], [a01, a11, a12], [a02, a12, a22]];
    const V = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    for (let sweep = 0; sweep < 50; sweep++) {
      const off = A[0][1] * A[0][1] + A[0][2] * A[0][2] + A[1][2] * A[1][2];
      if (off < 1e-30) break;
      for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
        if (Math.abs(A[p][q]) < 1e-300) continue;
        const theta = (A[q][q] - A[p][p]) / (2 * A[p][q]);
        const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
        const c = 1 / Math.sqrt(t * t + 1), s = t * c;
        for (let k = 0; k < 3; k++) {
          const akp = A[k][p], akq = A[k][q];
          A[k][p] = c * akp - s * akq; A[k][q] = s * akp + c * akq;
        }
        for (let k = 0; k < 3; k++) {
          const apk = A[p][k], aqk = A[q][k];
          A[p][k] = c * apk - s * aqk; A[q][k] = s * apk + c * aqk;
        }
        for (let k = 0; k < 3; k++) {
          const vkp = V[k][p], vkq = V[k][q];
          V[k][p] = c * vkp - s * vkq; V[k][q] = s * vkp + c * vkq;
        }
      }
    }
    let m = 0;
    if (A[1][1] < A[m][m]) m = 1;
    if (A[2][2] < A[m][m]) m = 2;
    return {val: A[m][m], vec: [V[0][m], V[1][m], V[2][m]]};
  }

  // Mean + covariance of the points at idx (all when idx is null).
  function planeFit(X, Y, Z, idx, count) {
    const n = idx ? count : X.length;
    let mx = 0, my = 0, mz = 0;
    for (let k = 0; k < n; k++) { const i = idx ? idx[k] : k; mx += X[i]; my += Y[i]; mz += Z[i]; }
    mx /= n; my /= n; mz /= n;
    let xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
    for (let k = 0; k < n; k++) {
      const i = idx ? idx[k] : k;
      const dx = X[i] - mx, dy = Y[i] - my, dz = Z[i] - mz;
      xx += dx * dx; xy += dx * dy; xz += dx * dz; yy += dy * dy; yz += dy * dz; zz += dz * dz;
    }
    const e = smallestEig(xx / n, xy / n, xz / n, yy / n, yz / n, zz / n);
    return {c: [mx, my, mz], n: e.vec, rms: Math.sqrt(Math.max(e.val, 0))};
  }

  // ---------- clouds ----------
  function subset(src, idx) {
    const n = idx.length, o = {x: new Float64Array(n), y: new Float64Array(n), z: new Float64Array(n),
                               c: new Float64Array(n), s: new Float64Array(n), h: new Float64Array(n), hdeg: new Float64Array(n), n};
    for (let k = 0; k < n; k++) {
      const i = idx[k];
      o.x[k] = src.x[i]; o.y[k] = src.y[i]; o.z[k] = src.z[i];
      const hr = src.h[i];
      o.h[k] = hr;
      o.c[k] = Math.cos(hr); o.s[k] = Math.sin(hr);
      o.hdeg[k] = ((hr / D2R) % 360 + 360) % 360;
    }
    o.wx = new Float64Array(n); o.wy = new Float64Array(n); o.wz = new Float64Array(n);
    return o;
  }

  // Sensor -> world for the whole cloud, into cl.wx/wy/wz (calib.py _to_world).
  function toWorld(cl, m, R) {
    const tx = m.mount_x, ty = m.mount_y, tz = m.mount_z;
    for (let i = 0; i < cl.n; i++) {
      const px = cl.x[i], py = cl.y[i], pz = cl.z[i] + OPTICAL_OFFSET_M;
      const qx = R[0] * px + R[1] * py + R[2] * pz + tx;
      const qy = R[3] * px + R[4] * py + R[5] * pz + ty;
      const qz = R[6] * px + R[7] * py + R[8] * pz + tz;
      const c = cl.c[i], s = cl.s[i];
      cl.wx[i] = qx * c - qy * s;
      cl.wy[i] = qx * s + qy * c;
      cl.wz[i] = qz;
    }
  }

  // Distinct voxels the world cloud fills (a sharp cloud fills fewer).
  function voxelCounter(n) {
    let size = 1;
    while (size < 2 * n) size <<= 1;
    const keys = new Float64Array(size), stamp = new Uint32Array(size), mask = size - 1;
    let gen = 0;
    return function (cl, voxel) {
      gen++;
      let count = 0;
      for (let i = 0; i < cl.n; i++) {
        const ix = Math.floor(cl.wx[i] / voxel), iy = Math.floor(cl.wy[i] / voxel), iz = Math.floor(cl.wz[i] / voxel);
        const key = ((ix + 16384) * 32768 + (iy + 16384)) * 32768 + (iz + 16384);
        let hsh = (Math.imul(ix, 73856093) ^ Math.imul(iy, 19349663) ^ Math.imul(iz, 83492791)) & mask;
        for (;;) {
          if (stamp[hsh] !== gen) { stamp[hsh] = gen; keys[hsh] = key; count++; break; }
          if (keys[hsh] === key) break;
          hsh = (hsh + 1) & mask;
        }
      }
      return count;
    };
  }

  function compassSearch(obj, x0, step0, minStep, maxRounds) {
    let x = x0.slice(), best = obj(x);
    const step = step0.slice();
    for (let r = 0; r < (maxRounds || 200); r++) {
      let improved = false;
      for (let i = 0; i < x.length; i++) {
        for (const sign of [1, -1]) {
          const cand = x.slice();
          cand[i] += sign * step[i];
          const v = obj(cand);
          if (v < best) { x = cand; best = v; improved = true; }
        }
      }
      if (!improved) {
        for (let i = 0; i < step.length; i++) step[i] *= 0.5;
        if (step.every(s => s < minStep)) break;
      }
    }
    return {x, best};
  }

  // RANSAC planes on the world cloud, several rounds (calib.py _find_planes).
  function findPlanes(cl, rand, opts) {
    const o = Object.assign({iterations: 400, threshold: 0.03, minInliers: 300, rounds: 5, maxSearch: 20000}, opts || {});
    const X = cl.wx, Y = cl.wy, Z = cl.wz, thr = o.threshold;
    let remaining = new Int32Array(cl.n);
    for (let i = 0; i < cl.n; i++) remaining[i] = i;
    const found = [];
    for (let round = 0; round < o.rounds; round++) {
      const m = remaining.length;
      if (m < o.minInliers) break;
      const pick = choice(rand, m, o.maxSearch), ns = pick.length;
      const sp = new Int32Array(ns);
      for (let k = 0; k < ns; k++) sp[k] = remaining[pick[k]];
      let bestN = 0, best = null;
      for (let it = 0; it < o.iterations; it++) {
        const t3 = choice3(rand, ns);
        const a = sp[t3[0]], b = sp[t3[1]], c = sp[t3[2]];
        const ux = X[b] - X[a], uy = Y[b] - Y[a], uz = Z[b] - Z[a];
        const vx = X[c] - X[a], vy = Y[c] - Y[a], vz = Z[c] - Z[a];
        let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        const nn = Math.hypot(nx, ny, nz);
        if (nn < 1e-9) continue;
        nx /= nn; ny /= nn; nz /= nn;
        const ax = X[a], ay = Y[a], az = Z[a];
        let k = 0;
        for (let q = 0; q < ns; q++) {
          const i = sp[q];
          if (Math.abs((X[i] - ax) * nx + (Y[i] - ay) * ny + (Z[i] - az) * nz) <= thr) k++;
        }
        if (k > bestN) { bestN = k; best = [ax, ay, az, nx, ny, nz]; }
      }
      if (!best || bestN < o.minInliers * ns / Math.max(m, 1)) break;
      // fit to the sample's inliers, then refit on all remaining points 3 times
      const inl = new Int32Array(ns);
      let ni = 0;
      for (let q = 0; q < ns; q++) {
        const i = sp[q];
        if (Math.abs((X[i] - best[0]) * best[3] + (Y[i] - best[1]) * best[4] + (Z[i] - best[2]) * best[5]) <= thr) inl[ni++] = i;
      }
      let fit = planeFit(X, Y, Z, inl, ni);
      let full = null, nf = 0;
      for (let pass = 0; pass < 4; pass++) {
        full = new Int32Array(m); nf = 0;
        const [cx, cy, cz] = fit.c, [nx, ny, nz] = fit.n;
        for (let q = 0; q < m; q++) {
          const i = remaining[q];
          if (Math.abs((X[i] - cx) * nx + (Y[i] - cy) * ny + (Z[i] - cz) * nz) <= thr) full[nf++] = i;
        }
        if (pass < 3) fit = planeFit(X, Y, Z, full, nf);
      }
      if (nf < o.minInliers) break;
      const inPlane = new Uint8Array(cl.n);
      for (let q = 0; q < nf; q++) inPlane[full[q]] = 1;
      found.push(full.slice(0, nf));
      const rest = new Int32Array(m - nf);
      let r = 0;
      for (let q = 0; q < m; q++) if (!inPlane[remaining[q]]) rest[r++] = remaining[q];
      remaining = rest;
    }
    return found;
  }

  function choice3(rand, n) {
    const a = Math.floor(rand() * n);
    let b = Math.floor(rand() * (n - 1)); if (b >= a) b++;
    let c = Math.floor(rand() * (n - 2));
    const lo = Math.min(a, b), hi = Math.max(a, b);
    if (c >= lo) c++;
    if (c >= hi) c++;
    return [a, b, c];
  }

  function ptp(arr, idx) {
    let lo = Infinity, hi = -Infinity;
    for (let k = 0; k < idx.length; k++) { const v = arr[idx[k]]; if (v < lo) lo = v; if (v > hi) hi = v; }
    return hi - lo;
  }

  function cleanMount(o) {
    if (!o || typeof o !== 'object') return null;
    const m = {};
    for (const k of KEYS) {
      if (typeof o[k] !== 'number' || !isFinite(o[k])) return null;
      m[k] = o[k];
    }
    return m;
  }

  // Start values: the calibration the head had when the scan was taken
  // (embedded in its header), else the defaults.
  function startMount(header) {
    const m = cleanMount(header && header.mount);
    return m ? {mount: m, fromDefault: false} : {mount: Object.assign({}, DEFAULT_MOUNT), fromDefault: true};
  }

  // ---------- the solver (calib.py solve) ----------
  function solve(ab, opts) {
    opts = opts || {};
    const say = opts.progress || function () {};
    say(0.02, 'decoding calibration scan');
    const st = parseStream(ab);
    const start = opts.start ? {mount: Object.assign({}, DEFAULT_MOUNT, opts.start), fromDefault: false} : startMount(st.header);
    const m = start.mount;
    const out = {success: false, error: null, solver_version: SOLVER_VERSION, start_mount: m,
                 start_from_default: start.fromDefault, packets: st.offsets.length, download: st.end,
                 source_scan: st.header.scan_name || ''};
    if (st.header.calibration === false) {
      out.error = 'that scan is not a calibration scan';
      return out;
    }
    const pts = decode(st);
    if (pts.n < 5000) { out.error = 'only ' + pts.n + ' points in the scan'; return out; }
    if (pts.turned < 300) {
      out.error = 'head turned only ' + Math.round(pts.turned) + ' deg; a calibration scan needs a full turn';
      return out;
    }
    const rand = rng32(opts.seed || 1);
    const ps = subset(pts, choice(rand, pts.n, opts.maxPoints || MAX_POINTS));
    const cps = subset(ps, choice(rand, ps.n, COARSE_POINTS));
    const count = voxelCounter(cps.n);
    const Rstart = eulerZYX(m.mount_roll_deg, m.mount_pitch_deg, m.mount_yaw_deg);
    const scoreR = (R, vox) => { toWorld(cps, m, R); return count(cps, vox || VOXEL_M); };

    let r0 = m.mount_roll_deg, p0 = m.mount_pitch_deg;
    const y0 = m.mount_yaw_deg;
    // No earlier calibration: try the rough 45-degree pitch choices first
    // (on the PC this is the app's pitch drop-down). The default goes first,
    // so it wins a tie.
    if (start.fromDefault) {
      let bestV = Infinity;
      const choices = [p0].concat(PITCH_CHOICES_DEG.filter(p => p !== p0));
      for (const p of choices) {
        const v = scoreR(eulerZYX(r0, p, y0));
        if (v < bestV) { bestV = v; p0 = p; }
      }
      out.pitch_guess_deg = p0;
      out.pitch_guess_is_default = p0 === m.mount_pitch_deg;
    }
    const R0 = eulerZYX(r0, p0, y0);
    const near = [r0, p0, y0];
    // Search over small tilts about the head's x and y (calib.py): roll and
    // pitch themselves can't find a sideways tilt when azimuth 0 points up.
    const score = (x, vox) => scoreR(corrected(R0, x[0], x[1]), vox);

    // 1. coarse grid on voxel occupancy
    const beforeVox = scoreR(Rstart);
    let best = [score([0, 0]), 0, 0];
    const nsteps = Math.round(2 * SEARCH_DEG / COARSE_STEP_DEG) + 1;
    for (let i = 0; i < nsteps; i++) {
      const da = -SEARCH_DEG + i * COARSE_STEP_DEG;
      for (let j = 0; j < nsteps; j++) {
        const db = -SEARCH_DEG + j * COARSE_STEP_DEG;
        const v = score([da, db]);
        if (v < best[0]) best = [v, da, db];
      }
      say(0.05 + 0.55 * (i + 1) / nsteps, 'coarse search');
    }
    let cs = compassSearch(x => score(x, 0.02), [best[1], best[2]], [1, 1], 0.05);
    let x = cs.x;

    // 2. fine: planes seen across the widest range of head angles. Planes
    //    picked at the coarse answer can hold a few stray points near
    //    corners, so pick them again at the refined answer and refine once
    //    more (the PC solver stops after the first pass).
    const coarse = toEuler(corrected(R0, x[0], x[1]), near);
    out.coarse_roll_deg = coarse[0]; out.coarse_pitch_deg = coarse[1];
    let beforeRms = null, nPlanes = 0;
    for (let pass = 0; pass < 2; pass++) {
      say(pass ? 0.85 : 0.65, 'fitting planes');
      toWorld(ps, m, corrected(R0, x[0], x[1]));
      let planes = findPlanes(ps, rand);
      if (!planes.length) { out.error = 'no flat surface found; calibrate in a room with flat walls and floor'; return out; }
      const wide = planes.filter(ix => ptp(ps.hdeg, ix) > 90);
      planes = (wide.length ? wide : planes).sort((a, b) => b.length - a.length).slice(0, 3);
      const sets = planes.map(ix => subset(ps, ix.length <= 20000 ? ix : Array.from(choice(rand, ix.length, 20000), k => ix[k])));
      const planeObjR = R => {
        let s = 0;
        for (const cl of sets) {
          toWorld(cl, m, R);
          s += cl.n < 10 ? Infinity : planeFit(cl.wx, cl.wy, cl.wz, null, 0).rms;
        }
        return s / sets.length;
      };
      if (pass === 0) beforeRms = planeObjR(Rstart);
      say(pass ? 0.95 : 0.8, 'refining');
      cs = compassSearch(v => planeObjR(corrected(R0, v[0], v[1])), x, [pass ? 0.1 : 0.5, pass ? 0.1 : 0.5], 0.002);
      x = cs.x;
      nPlanes = sets.length;
    }
    let [roll, pitch, yaw] = toEuler(corrected(R0, x[0], x[1]), near);
    // Away from pitch +-90 a stray turn about the head's z is all yaw and
    // only turns the whole cloud: give yaw back its starting value (calib.py).
    if (Math.abs(Math.cos(pitch * D2R)) > HEADING_KEEP_COS) yaw = y0;
    say(1.0, 'done');
    return Object.assign(out, {
      success: true,
      mount_roll_deg: roll, mount_pitch_deg: pitch, mount_yaw_deg: yaw,
      tilt_x_deg: x[0], tilt_y_deg: x[1],
      start_roll_deg: m.mount_roll_deg, start_pitch_deg: m.mount_pitch_deg, start_yaw_deg: m.mount_yaw_deg,
      plane_rms_before_mm: Math.round(beforeRms * 100000) / 100,
      plane_rms_after_mm: Math.round(cs.best * 100000) / 100,
      voxels_before: beforeVox, voxels_after: best[0],
      planes_used: nPlanes, points_used: ps.n,
      // solution at the edge of the search window = probably not found
      at_search_edge: Math.abs(x[0]) > SEARCH_DEG - 1 || Math.abs(x[1]) > SEARCH_DEG - 1,
    });
  }

  const api = {solve, parseStream, decode, startMount, cleanMount, eulerZYX, corrected, toEuler, smallestEig,
               SOLVER_VERSION, KEYS, DEFAULT_MOUNT, BOTTOM_CUT_START_DEG, BOTTOM_CUT_END_DEG, OPTICAL_OFFSET_M};

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = api;
  } else if (typeof WorkerGlobalScope !== 'undefined' && self instanceof WorkerGlobalScope) {
    self.onmessage = e => {
      try {
        const r = solve(e.data.buf, {start: e.data.start, progress: (f, t) => self.postMessage({type: 'progress', f, t})});
        self.postMessage({type: 'result', result: r});
      } catch (err) {
        self.postMessage({type: 'result', result: {success: false, error: String(err && err.message || err)}});
      }
    };
  }
})();
