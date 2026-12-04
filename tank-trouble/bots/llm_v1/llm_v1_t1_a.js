const PI = Math.PI;
const TAU = 2 * PI;
const DT = 1 / 60;
const TURN = 3.3 / 60;
const BS = 245 / 60;
const BR = 3.5;
const BODY = 13;
const HIT = BODY + BR;
const H = 52;
const P = 154;
const K = 6;

const clamp = (x, lo, hi) => x < lo ? lo : x > hi ? hi : x;
const sq = x => x * x;

function wrap(a) {
  if (a > PI) return a - TAU;
  if (a < -PI) return a + TAU;
  return a;
}

function segmentD2(x, y, ax, ay, dx, dy, inv) {
  let px = x - ax, py = y - ay;
  const t = clamp((px * dx + py * dy) * inv, 0, 1);
  px -= t * dx;
  py -= t * dy;
  return px * px + py * py;
}

function makeBot() {
  let maze, cols, rows, left, top, right, bottom, cw, ch, half, tankPad, bulletPad;
  let wx, wy, ux, uy, wallIds, horizontal, bins, adj, cx, cy, distances, queue;
  let routeEnd = -1;
  let rayD = 0, rayAxis = 0, rx = 0, ry = 0;
  let bx = 0, by = 0, bvx = 0, bvy = 0, bn = 0;
  let seenTick = -1, oldEX = 0, oldEY = 0, oldEA = 0, eTurn = 0, idle = 0;
  let enemyFire = -10000, lastAim = 0, lastRaw = 0, lastScan = -100, lastSight = false;
  let lastMove = 0, enemyMove = 0;
  let shots = [];
  const bulletCache = new Map();
  const real = Array.from({ length: H + 1 }, () => []);
  const ghost = Array.from({ length: H + 1 }, () => []);
  const ex = Array.from({ length: K }, () => new Float64Array(P + 1));
  const ey = Array.from({ length: K }, () => new Float64Array(P + 1));
  const loX = new Float64Array(P + 1), hiX = new Float64Array(P + 1);
  const loY = new Float64Array(P + 1), hiY = new Float64Array(P + 1);
  const weights = new Float64Array(K), hitScores = new Float64Array(K);
  const discounts = new Float64Array(P + 1);
  for (let t = 0; t <= P; ++t) discounts[t] = 1 / (1 + .009 * t + .00021 * t * t);
  const marks = new Int32Array(480);
  let mark = 0;
  let state, s, e, ed, sight, nEnemy, haveReal, haveGhost, predicted;
  let gx, gy, progressW, aim, aimW, horizon, firstBad;
  const options = [];

  function init(m) {
    maze = m;
    cols = m.cols;
    rows = m.rows;
    const n = m.walls.length;
    wx = new Float64Array(n); wy = new Float64Array(n);
    ux = new Float64Array(n); uy = new Float64Array(n);
    horizontal = new Uint8Array(n);
    wallIds = [];
    left = top = Infinity;
    right = bottom = -Infinity;
    half = m.wallThickness * .5;
    tankPad = BODY + half;
    bulletPad = BR + half;
    for (let i = 0; i < n; ++i) {
      const w = m.walls[i];
      wx[i] = Math.min(w.x1, w.x2);
      wy[i] = Math.min(w.y1, w.y2);
      ux[i] = Math.max(w.x1, w.x2);
      uy[i] = Math.max(w.y1, w.y2);
      horizontal[i] = w.orientation === 'H' ? 1 : 0;
      left = Math.min(left, wx[i]); right = Math.max(right, ux[i]);
      top = Math.min(top, wy[i]); bottom = Math.max(bottom, uy[i]);
      wallIds.push(i);
    }
    cw = (right - left) / cols;
    ch = (bottom - top) / rows;
    const size = cols * rows;
    bins = Array.from({ length: size }, () => []);
    adj = Array.from({ length: size }, () => []);
    cx = new Float64Array(size); cy = new Float64Array(size);
    distances = new Int32Array(size); queue = new Int32Array(size);
    for (let i = 0; i < n; ++i) {
      const pad = tankPad + 3;
      const c0 = clamp(Math.floor((wx[i] - pad - left) / cw), 0, cols - 1);
      const c1 = clamp(Math.floor((ux[i] + pad - left) / cw), 0, cols - 1);
      const r0 = clamp(Math.floor((wy[i] - pad - top) / ch), 0, rows - 1);
      const r1 = clamp(Math.floor((uy[i] + pad - top) / ch), 0, rows - 1);
      for (let r = r0; r <= r1; ++r)
        for (let c = c0; c <= c1; ++c) bins[r * cols + c].push(i);
    }
    for (let r = 0; r < rows; ++r) for (let c = 0; c < cols; ++c) {
      const i = r * cols + c;
      cx[i] = left + (c + .5) * cw;
      cy[i] = top + (r + .5) * ch;
      const cell = m.cells[r][c];
      if (!cell.N && r) adj[i].push(i - cols);
      if (!cell.E && c + 1 < cols) adj[i].push(i + 1);
      if (!cell.S && r + 1 < rows) adj[i].push(i + cols);
      if (!cell.W && c) adj[i].push(i - 1);
    }
    seenTick = -1; routeEnd = -1; lastScan = -100;
    enemyFire = -10000; lastRaw = 0; lastSight = false; lastMove = 0;
    eTurn = 0; idle = 0; shots = [];
    bulletCache.clear();
  }

  function cellAt(x, y) {
    const c = clamp(Math.floor((x - left) / cw), 0, cols - 1);
    const r = clamp(Math.floor((y - top) / ch), 0, rows - 1);
    return r * cols + c;
  }

  // Slab queries use original wall order to break corner ties.
  function cast(x, y, dx, dy, limit, pad) {
    let c = Math.floor((x - left) / cw), r = Math.floor((y - top) / ch);
    const outside = c < 0 || c >= cols || r < 0 || r >= rows;
    const ix = Math.abs(dx) * limit < 1e-9 ? 0 : 1 / dx;
    const iy = Math.abs(dy) * limit < 1e-9 ? 0 : 1 / dy;
    const sx = ix < 0 ? -1 : 1, sy = iy < 0 ? -1 : 1;
    let tx = !ix ? Infinity : (left + (c + (sx > 0 ? 1 : 0)) * cw - x) * ix;
    let ty = !iy ? Infinity : (top + (r + (sy > 0 ? 1 : 0)) * ch - y) * iy;
    const stepx = Math.abs(cw * ix), stepy = Math.abs(ch * iy);
    const eps = limit * 1e-7;
    let best = limit, id = Infinity, axis = 0;
    for (;;) {
      const list = outside ? wallIds : bins[r * cols + c];
      for (let j = 0; j < list.length; ++j) {
        const w = list[j];
        const minx = wx[w] - pad, maxx = ux[w] + pad;
        const miny = wy[w] - pad, maxy = uy[w] + pad;
        let a = -Infinity, b = Infinity, q = -Infinity, z = Infinity;
        if (ix > 0) {
          a = (minx - x) * ix;
          if (a > best) continue;
          b = (maxx - x) * ix;
        } else if (ix < 0) {
          a = (maxx - x) * ix;
          if (a > best) continue;
          b = (minx - x) * ix;
        } else if (x < minx || x > maxx) continue;
        if (iy > 0) {
          q = (miny - y) * iy;
          if (q > best) continue;
          z = (maxy - y) * iy;
        } else if (iy < 0) {
          q = (maxy - y) * iy;
          if (q > best) continue;
          z = (miny - y) * iy;
        } else if (y < miny || y > maxy) continue;
        const t = a >= q ? a : q;
        if (t <= eps || t > b || t > z || t > best || (t === best && w >= id)) continue;
        best = t; id = w; axis = a >= q ? 1 : 2;
      }
      if (outside || best <= Math.min(tx, ty)) break;
      if (tx <= ty) {
        c += sx; tx += stepx;
        if (c < 0 || c >= cols) break;
      } else {
        r += sy; ty += stepy;
        if (r < 0 || r >= rows) break;
      }
    }
    rayD = best; rayAxis = axis;
  }

  function clear(x, y, xx, yy, pad, tolerance = .15) {
    const dx = xx - x, dy = yy - y, d = Math.hypot(dx, dy);
    if (d < .001) return true;
    cast(x, y, dx / d, dy / d, d, pad);
    return rayD >= d - tolerance;
  }

  function resolve(x, y) {
    const r2 = tankPad * tankPad;
    for (let pass = 0; pass < 3; ++pass) {
      const list = bins[cellAt(x, y)];
      let touched = false;
      for (let j = 0; j < list.length; ++j) {
        const i = list[j];
        const dx = x - clamp(x, wx[i], ux[i]);
        if (Math.abs(dx) >= tankPad) continue;
        const dy = y - clamp(y, wy[i], uy[i]);
        const d2 = dx * dx + dy * dy;
        if (d2 >= r2) continue;
        touched = true;
        if (d2 > 1e-12) {
          const f = tankPad / Math.sqrt(d2) - 1;
          x += dx * f; y += dy * f;
        } else if (horizontal[i]) y += tankPad;
        else x += tankPad;
      }
      if (!touched) break;
    }
    rx = x; ry = y;
  }

  function ballistic(x, y, vx, vy, pad) {
    let rem = DT, count = 0;
    for (let i = 0; i < 5 && rem > 1e-6; ++i) {
      const dx = vx * rem, dy = vy * rem;
      cast(x, y, dx, dy, 1, pad);
      if (!rayAxis) {
        x += dx; y += dy;
        break;
      }
      const t = Math.max(0, rayD - 1e-4);
      x += dx * t; y += dy * t;
      if (rayAxis === 1) vx = -vx;
      else vy = -vy;
      ++count;
      rem *= Math.max(0, 1 - rayD);
    }
    bx = x; by = y; bvx = vx; bvy = vy; bn = count;
  }

  function muzzle(x, y, dx, dy) {
    cast(x, y, dx, dy, 20, half + 2.5);
    const d = rayD < 19 ? 7.8 : 20;
    bx = x + d * dx; by = y + d * dy;
  }

  function bfs(to) {
    if (routeEnd === to) return;
    routeEnd = to;
    distances.fill(9999);
    distances[to] = 0; queue[0] = to;
    let end = 1;
    for (let j = 0; j < end; ++j) {
      const v = queue[j], d = distances[v] + 1;
      for (const w of adj[v]) if (distances[w] === 9999) {
        distances[w] = d; queue[end++] = w;
      }
    }
  }

  function forecasts() {
    if (predicted) return;
    predicted = true;
    const actual = seenTick < 0 ? 0 : Math.hypot(e.x - oldEX, e.y - oldEY);
    const still = enemyMove === 0;
    if (still) {
      weights[0] = idle > 35 ? .76 : idle > 12 ? .67 : .53;
      weights[1] = .10; weights[2] = .08; weights[3] = .06; weights[4] = .05;
      weights[5] = 1 - weights[0] - .29;
      if (weights[5] < .025) {
        const f = (1 - weights[0] - .025) / .29;
        for (let k = 1; k <= 4; ++k) weights[k] *= f;
        weights[5] = .025;
      }
    } else {
      const turning = Math.min(1, Math.abs(eTurn) / .038);
      weights[0] = .29 + .14 * turning;
      weights[1] = .29 - .13 * turning;
      weights[2] = actual < .65 ? .18 : .12;
      weights[3] = .11; weights[4] = .11;
      weights[5] = 1 - weights[0] - weights[1] - weights[2] - .22;
    }
    for (let k = 0; k < K; ++k) {
      const xx = ex[k], yy = ey[k];
      let x = e.x, y = e.y, a = e.angle;
      xx[0] = x; yy[0] = y;
      for (let t = 1; t <= P; ++t) {
        let m = enemyMove, turn = 0;
        if (still) {
          if (k === 0) m = 0;
          else {
            const wake = k === 5 ? 12 : 5;
            m = t <= wake ? 0 : (k === 2 || k === 4 ? -1 : 1);
            if (k === 3 && t <= 22) turn = TURN;
            if (k === 4 && t <= 22) turn = -TURN;
            if (k === 5 && t <= 38)
              turn = clamp(wrap(Math.atan2(s.y - y, s.x - x) - a), -TURN, TURN);
          }
        } else if (k === 0) {
          turn = eTurn * (t <= 15 ? 1 : Math.max(0, (34 - t) / 19));
        } else if (k === 2) {
          if (t >= 7) m = 0;
          else turn = eTurn * .7;
        } else if (k === 3 || k === 4) {
          turn = t <= 6 ? eTurn : t <= 27 ? (k === 3 ? TURN : -TURN) : 0;
        } else if (k === 5) {
          if (t > 8) m = -m;
          if (t <= 11) turn = eTurn * .6;
        }
        a = wrap(a + turn);
        const speed = m > 0 ? 2.25 : m < 0 ? -95 / 60 : 0;
        if (speed) {
          resolve(x + Math.cos(a) * speed, y + Math.sin(a) * speed);
          x = rx; y = ry;
        }
        xx[t] = x; yy[t] = y;
      }
    }
    for (let t = 0; t <= P; ++t) {
      let l = ex[0][t], r = l, u = ey[0][t], d = u;
      for (let k = 1; k < K; ++k) {
        const x = ex[k][t], y = ey[k][t];
        if (x < l) l = x; if (x > r) r = x;
        if (y < u) u = y; if (y > d) d = y;
      }
      loX[t] = l; hiX[t] = r; loY[t] = u; hiY[t] = d;
    }
  }

  function putFrame(frame, x, y, xx, yy, r2) {
    const dx = xx - x, dy = yy - y, len = dx * dx + dy * dy;
    frame.push(x, y, dx, dy, len > 1e-10 ? 1 / len : 0, r2);
  }

  function projectBullets() {
    haveReal = false; haveGhost = false; nEnemy = 0;
    for (let t = 1; t <= H; ++t) {
      real[t].length = 0;
      ghost[t].length = 0;
    }
    const now = state.tick;
    for (const b of state.bullets) {
      const own = b.owner === s.id;
      if (!own) {
        ++nEnemy;
        enemyFire = Math.max(enemyFire, now + 1 - Math.round(b.age / DT));
      }
      const n = Math.min(H, Math.floor((b.remainingLife - 1e-9) / DT));
      if (n <= 0 || sq(b.x - s.x) + sq(b.y - s.y) > sq(30 + 6.4 * n)) continue;
      let track = bulletCache.get(b.id);
      if (!track) {
        track = { p: new Float64Array(128 * 5), end: -1, seen: now };
        bulletCache.set(b.id, track);
      }
      const p = track.p, i = (now & 127) * 5;
      if (track.seen < now - 1 || track.end < now ||
          Math.abs(p[i] - b.x) + Math.abs(p[i + 1] - b.y) > 1e-7 ||
          p[i + 2] !== b.vx || p[i + 3] !== b.vy || p[i + 4] !== b.bounces) {
        p[i] = b.x; p[i + 1] = b.y; p[i + 2] = b.vx; p[i + 3] = b.vy; p[i + 4] = b.bounces;
        track.end = now;
      }
      track.seen = now;
      for (let t = track.end + 1; t <= now + n; ++t) {
        const j = ((t - 1) & 127) * 5, l = (t & 127) * 5;
        ballistic(p[j], p[j + 1], p[j + 2], p[j + 3], b.radius + half);
        p[l] = bx; p[l + 1] = by; p[l + 2] = bvx; p[l + 3] = bvy;
        p[l + 4] = p[j + 4] + bn;
      }
      track.end = Math.max(track.end, now + n);
      for (let t = 1; t <= n; ++t) {
        const j = ((now + t - 1) & 127) * 5, l = ((now + t) & 127) * 5;
        if (own && !p[l + 4] && b.age + t * DT < .14) continue;
        if (sq(p[j] - s.x) + sq(p[j + 1] - s.y) > sq(32 + 2.25 * t)) continue;
        haveReal = true;
        putFrame(real[t], p[j], p[j + 1], p[l], p[l + 1], sq(BODY + b.radius));
      }
    }
    for (const [id, tr] of bulletCache) if (tr.seen < now - 2) bulletCache.delete(id);
  }

  function possibleFire() {
    if (!e.alive || nEnemy >= 5 || ed > 175 || (!sight && ed > 70)) return;
    const wait = Math.max(1, 10 - (state.tick - enemyFire));
    const target = Math.atan2(s.y - e.y, s.x - e.x);
    const da = wrap(target - e.angle);
    if (Math.abs(da) > (ed < 60 ? .95 : .59)) return;
    forecasts();
    for (let j = 0; j < 2; ++j) {
      let start = wait;
      let a = wrap(e.angle + clamp(eTurn * start, -.27, .27));
      if (j) {
        const flight = clamp((ed - 20) / BS, 1, 28);
        a = Math.atan2(s.y + s.vy * DT * flight * .75 - e.y,
                       s.x + s.vx * DT * flight * .75 - e.x);
        start = Math.max(start + 2, Math.ceil(Math.abs(wrap(a - e.angle)) / TURN));
        if (start > 13) continue;
      } else if (Math.abs(wrap(a - target)) > Math.asin(Math.min(.98, 27 / Math.max(27, ed))) + .07) {
        continue;
      }
      const dx = Math.cos(a), dy = Math.sin(a);
      muzzle(ex[0][start], ey[0][start], dx, dy);
      let x = bx, y = by, vx = 245 * dx, vy = 245 * dy;
      for (let t = start; t <= Math.min(H, start + 30); ++t) {
        ballistic(x, y, vx, vy, bulletPad);
        if (sq(x - s.x) + sq(y - s.y) < sq(32 + 2.25 * t)) {
          haveGhost = true;
          putFrame(ghost[t], x, y, bx, by, j ? .56 : 1);
        }
        x = bx; y = by; vx = bvx; vy = bvy;
        if (bn && ed > 65) break;
      }
    }
  }

  // Score a moving target against each leg of the ricochet path.
  function shotScore(ox, oy, a, delay) {
    const ax = Math.cos(a), ay = Math.sin(a);
    muzzle(ox, oy, ax, ay);
    let x = bx, y = by, dx = ax, dy = ay, time = 0;
    const limit = Math.min(101, P - 2 - delay, Math.max(57, (ed + 155) / BS));
    hitScores.fill(0);
    let selfReturn = 100, goodTime = 100;
    for (let leg = 0; leg < 8 && time < limit - .001; ++leg) {
      const maxDist = (limit - time) * BS;
      cast(x, y, dx, dy, maxDist, bulletPad);
      const length = rayD, axis = rayAxis;
      const end = time + length / BS;
      if (leg && time < 23) {
        const px = ox - x, py = oy - y;
        const d = clamp(px * dx + py * dy, 0, length);
        if (sq(px - d * dx) + sq(py - d * dy) < sq(17.3))
          selfReturn = Math.min(selfReturn, time + d / BS);
      }
      const vx = dx * BS, vy = dy * BS;
      let t = time, xx = x, yy = y;
      while (t < end - 1e-7) {
        const next = Math.min(end, (Math.floor(t * .25) + 1) * 4);
        const dt = next - t;
        const nx = xx + vx * dt, ny = yy + vy * dt;
        const f = t + delay + .55, g = next + delay + .55;
        const i = f | 0, j = g | 0;
        const minx = Math.min(loX[i], loX[j + 1]) - 27;
        const maxx = Math.max(hiX[i], hiX[j + 1]) + 27;
        const miny = Math.min(loY[i], loY[j + 1]) - 27;
        const maxy = Math.max(hiY[i], hiY[j + 1]) + 27;
        if (Math.max(xx, nx) >= minx && Math.min(xx, nx) <= maxx &&
            Math.max(yy, ny) >= miny && Math.min(yy, ny) <= maxy) {
          const f1 = f - i, g1 = g - j;
          const disc = discounts[(t + next) * .5 | 0] * (1 - .024 * leg);
          for (let k = 0; k < K; ++k) {
            if (hitScores[k] >= disc) continue;
            const tx = ex[k], ty = ey[k];
            const px = xx - (tx[i] + (tx[i + 1] - tx[i]) * f1);
            const py = yy - (ty[i] + (ty[i + 1] - ty[i]) * f1);
            if (Math.abs(px) > 52 || Math.abs(py) > 52) continue;
            const qx = nx - (tx[j] + (tx[j + 1] - tx[j]) * g1) - px;
            const qy = ny - (ty[j] + (ty[j + 1] - ty[j]) * g1) - py;
            const len2 = qx * qx + qy * qy;
            const h = len2 > 1e-9 ? clamp(-(px * qx + py * qy) / len2, 0, 1) : 0;
            const d2 = sq(px + h * qx) + sq(py + h * qy);
            if (d2 >= 625) continue;
            let v;
            if (d2 < 16.25 * 16.25) {
              v = disc * (1 - .23 * d2 / (16.25 * 16.25));
              if (weights[k] > .09 && t + h * dt < goodTime) goodTime = t + h * dt;
            } else {
              v = disc * .175 * (625 - d2) / (625 - 16.25 * 16.25);
            }
            if (v > hitScores[k]) hitScores[k] = v;
          }
        }
        t = next; xx = nx; yy = ny;
      }
      if (!axis) break;
      x += dx * Math.max(0, length - .00032);
      y += dy * Math.max(0, length - .00032);
      if (axis === 1) dx = -dx; else dy = -dy;
      time = end;
    }
    let val = 0;
    for (let k = 0; k < K; ++k) val += weights[k] * hitScores[k];
    if (selfReturn < 23 && goodTime + 4 > selfReturn)
      val *= clamp((selfReturn - 3) / 22, .04, .91);
    if (ed > 61) for (const sh of shots) {
      const age = state.tick - sh.t;
      if (age > 31) continue;
      const angle = Math.abs(wrap(a - sh.a));
      const lateral = Math.abs((ox - sh.x) * ay - (oy - sh.y) * ax);
      if (angle < .24 && lateral < 19)
        val *= 1 - .35 * (1 - angle / .24) * (1 - lateral / 19) * (1 - age / 37);
    }
    return val;
  }

  function intercept(k, reflectAxis, plane) {
    let t = 0, a = s.angle;
    for (let j = 0; j < 4; ++j) {
      let x = ex[k][t], y = ey[k][t];
      if (reflectAxis === 1) x = 2 * plane - x;
      if (reflectAxis === 2) y = 2 * plane - y;
      a = Math.atan2(y - s.y, x - s.x);
      const d = Math.hypot(x - s.x, y - s.y);
      t = clamp(Math.round((d - 17) / BS + Math.abs(wrap(a - s.angle)) / TURN), 1, P - 4);
    }
    return a;
  }

  function scan() {
    forecasts();
    ++mark;
    let best = -.1, ba = lastAim, br = 0;
    const previous = lastAim;
    function offer(a) {
      a = wrap(a);
      const bin = clamp(Math.floor((a + PI) * (480 / TAU)), 0, 479);
      if (marks[bin] === mark) return 0;
      marks[bin] = mark;
      const delay = Math.min(59, Math.max(0, Math.ceil(Math.abs(wrap(a - s.angle)) / TURN) - 1));
      const raw = shotScore(s.x, s.y, a, delay);
      const bias = .010 * Math.max(0, 1 - Math.abs(wrap(a - previous)) / .28);
      const value = raw / (1 + .023 * delay) + bias + (delay < 2 ? .005 : 0);
      if (value > best) { best = value; ba = a; br = raw; }
      return raw;
    }
    if (lastRaw > .04) offer(lastAim);
    offer(s.angle);
    const direct = Math.atan2(e.y - s.y, e.x - s.x);
    offer(direct);
    for (let k = 0; k < K; ++k) {
      if (weights[k] < .065) continue;
      const a = intercept(k, 0, 0);
      offer(a);
      if (k < 3) {
        const spread = clamp(8 / Math.max(34, ed), .026, .19);
        offer(a + spread); offer(a - spread);
      }
    }
    if (ed < 355 && (ed > 35 || br < .53)) {
      for (let w = 0; w < wx.length; ++w) {
        const axis = horizontal[w] ? 2 : 1;
        const face = axis === 1 ? wx[w] : wy[w];
        const src = axis === 1 ? s.x : s.y, dst = axis === 1 ? e.x : e.y;
        const sign = src < face ? -1 : 1;
        const p = face + sign * bulletPad;
        if ((src - p) * sign < 0 || (dst - p) * sign < -15 ||
            Math.abs(src - p) + Math.abs(dst - p) > 360) continue;
        const from = axis === 1 ? s.y : s.x;
        const lo = axis === 1 ? wy[w] : wx[w], hi = axis === 1 ? uy[w] : ux[w];
        if (Math.abs(from - clamp(from, lo, hi)) > 270) continue;
        for (let k = 0; k < 3; ++k) {
          if (k && weights[k] < .1) continue;
          const a = intercept(k, axis, p);
          const dx = Math.cos(a), dy = Math.sin(a);
          const component = axis === 1 ? dx : dy;
          if (Math.abs(component) < .0001) continue;
          const d = (p - src) / component;
          if (d < 2 || d > 245) continue;
          const at = from + d * (axis === 1 ? dy : dx);
          if (at < lo - bulletPad - 1 || at > hi + bulletPad + 1) continue;
          offer(a);
        }
      }
      if (ed < 278 && (!sight || br < .26)) {
        const n = ed < 155 ? 44 : 36;
        const offset = (mark % 4) * .23;
        for (let j = 0; j < n; ++j) {
          const a = -PI + (j + offset) * TAU / n;
          const raw = offer(a);
          if (raw > .12) { offer(a + .036); offer(a - .036); }
        }
      }
    }
    if (br > .06) {
      const a = ba;
      offer(a - .024); offer(a + .024);
    }
    lastAim = ba; lastRaw = br; lastScan = state.tick;
  }

  function setGoal() {
    gx = s.x; gy = s.y; progressW = 0;
    if (!e.alive) return;
    const here = cellAt(s.x, s.y), there = cellAt(e.x, e.y);
    const direct = Math.atan2(e.y - s.y, e.x - s.x);
    const enemyAngle = Math.abs(wrap(direct + PI - e.angle > PI ?
      direct + PI - e.angle - TAU : direct + PI - e.angle));
    const loaded = s.activeBullets < 5;
    const navSight = sight && clear(s.x, s.y, e.x, e.y, tankPad + .5);
    if (sight && ed < 265) {
      let range = !loaded ? 143 : ed < 78 && lastRaw > .51 ? 39 :
        enemyAngle > 1.13 || nEnemy >= 5 ? 54 : 78;
      if (s.shootCooldown > .09 && enemyAngle < .45) range += 13;
      if (idle > 45 && loaded) range = 53;
      if (!loaded && nEnemy < 5 && ed < 185) {
        let cost = Infinity;
        let pick = -1;
        for (const v of [here, ...adj[here]]) {
          if (!clear(s.x, s.y, cx[v], cy[v], tankPad + .5)) continue;
          if (clear(e.x, e.y, cx[v], cy[v], bulletPad, 1)) continue;
          const d = Math.hypot(cx[v] - s.x, cy[v] - s.y);
          if (d < cost) { cost = d; pick = v; }
        }
        if (pick >= 0) {
          gx = cx[pick]; gy = cy[pick]; progressW = 1.1;
          return;
        }
      }
      if (ed > range + 5 && navSight) {
        const d = Math.min(ed - range, 110);
        gx = s.x + Math.cos(direct) * d;
        gy = s.y + Math.sin(direct) * d;
        progressW = .91;
        return;
      }
      if (ed < range - 7 && (ed < 49 || !loaded || enemyAngle < .55)) {
        const d = Math.min(72, range - ed);
        gx = s.x - Math.cos(direct) * d;
        gy = s.y - Math.sin(direct) * d;
        progressW = !loaded ? 1.14 : .71;
        return;
      }
      if (navSight) return;
    }
    if (navSight) {
      gx = e.x; gy = e.y; progressW = 1;
      return;
    }

    bfs(there);
    let v = here, selected = -1;
    let bestAim = Infinity;
    for (let j = 0; j < 9; ++j) {
      const choices = adj[v];
      let next = -1, score = Infinity;
      for (const w of choices) {
        if (distances[w] >= distances[v]) continue;
        const d = Math.hypot(cx[w] - s.x, cy[w] - s.y);
        const a = Math.abs(wrap(Math.atan2(cy[w] - s.y, cx[w] - s.x) - s.angle));
        const q = d + 12 * Math.min(a, PI - a + .36) +
          (j === 0 && !clear(s.x, s.y, cx[w], cy[w], tankPad + .6) ? 48 : 0);
        if (q < score) { score = q; next = w; }
      }
      if (next < 0) break;
      v = next;
      if (clear(s.x, s.y, cx[v], cy[v], tankPad + .6)) {
        selected = v; bestAim = j;
      } else if (bestAim < Infinity && j - bestAim > 3) break;
      if (v === there) break;
    }
    if (selected < 0) selected = here;
    gx = cx[selected]; gy = cy[selected]; progressW = 1.08;
    if (Math.hypot(gx - s.x, gy - s.y) < 8 && here !== there && selected === here) {
      let v = -1;
      for (const w of adj[here]) if (distances[w] < distances[here]) { v = w; break; }
      if (v >= 0) { gx = cx[v]; gy = cy[v]; }
    }
  }

  function rocketRisk(frame, x, y, isGhost) {
    let out = 0;
    for (let j = 0; j < frame.length; j += 6) {
      const ax = frame[j], ay = frame[j + 1];
      if (Math.abs(x - ax) > 32 || Math.abs(y - ay) > 32) continue;
      const d2 = segmentD2(x, y, ax, ay, frame[j + 2], frame[j + 3], frame[j + 4]);
      if (isGhost) {
        if (d2 < 645) {
          const v = frame[j + 5] * (d2 < HIT * HIT ? 16 + (645 - d2) * .056 : (645 - d2) * .035);
          if (v > out) out = v;
        }
      } else {
        if (d2 <= frame[j + 5] + .05) return -1;
        if (d2 < 670) out += (670 - d2) * .047;
      }
    }
    return out;
  }

  function moveScore(opt) {
    const dir = opt[0], m0 = opt[1], change = opt[2], m1 = opt[3];
    let x = s.x, y = s.y, a = s.angle;
    let value = (m0 === lastMove ? .52 : 0) - .25 * (m0 < 0);
    let nearMax = 0, nearSum = 0, ghostMax = 0, ghostSum = 0;
    firstBad = H + 1;
    const d0 = progressW ? Math.hypot(gx - x, gy - y) : 0;
    const contact = e.alive && ed < 54 && predicted;
    for (let t = 1; t <= horizon; ++t) {
      a = wrap(a + clamp(wrap(dir - a), -TURN, TURN));
      const m = t <= change ? m0 : m1;
      if (m) {
        const speed = m > 0 ? 2.25 : -95 / 60;
        resolve(x + Math.cos(a) * speed, y + Math.sin(a) * speed);
        x = rx; y = ry;
      }
      if (contact && t <= 18) {
        const dx = x - ex[0][t], dy = y - ey[0][t], d2 = dx * dx + dy * dy;
        if (d2 < 676 && d2 > .000001) {
          const f = 13 / Math.sqrt(d2) - .5;
          x += dx * f; y += dy * f;
        }
      }
      if (haveReal && real[t].length) {
        const risk = rocketRisk(real[t], x, y, false);
        if (risk < 0) {
          firstBad = t;
          return -2190 + 33 * t + value - nearMax * .35;
        }
        const q = risk * (1 - .0105 * t);
        if (q > nearMax) nearMax = q;
        nearSum += q;
      }
      if (haveGhost && ghost[t].length) {
        const q = rocketRisk(ghost[t], x, y, true) * Math.max(.20, 1.08 - .024 * t);
        if (q > ghostMax) ghostMax = q;
        ghostSum += q;
      }
      if (t === 9 || t === 21 || t === 33 || t === horizon) {
        const w = t === 9 ? .28 : t === 21 ? .35 : t === 33 ? .23 : .14;
        if (progressW) value += w * progressW * (d0 - Math.hypot(gx - x, gy - y));
        if (aimW) {
          const delta = Math.abs(wrap(aim - a));
          const aw = t === 9 ? .42 : t === 21 ? .34 : t === 33 ? .17 : .07;
          value -= aw * aimW * Math.min(2.6, delta + .11 * Math.min(1, delta * 9));
        } else if (progressW && t === 9 && d0 > 9) {
          const d = Math.abs(wrap(Math.atan2(gy - y, gx - x) - a));
          value -= 2.6 * Math.min(d, PI - d + .28);
        }
      }
    }
    if (aimW && Math.abs(wrap(aim - s.angle)) < .19) {
      const a1 = wrap(s.angle + clamp(wrap(dir - s.angle), -TURN, TURN));
      value -= 14 * Math.abs(wrap(aim - a1));
    }
    return value - nearMax * 1.05 - .073 * nearSum - .91 * ghostMax - .036 * ghostSum;
  }

  function chooseMove() {
    options.length = 0;
    const a = s.angle;
    const moving = progressW > 0 && sq(gx - s.x) + sq(gy - s.y) > 16;
    const nav = moving ? Math.atan2(gy - s.y, gx - s.x) : a;
    const rev = wrap(nav + PI);
    const tense = haveReal || haveGhost;
    horizon = haveReal ? H : haveGhost ? 42 : 36;
    function add(heading, m, change = H + 1, m2 = m) {
      options.push([wrap(heading), m, change, m2]);
    }
    add(aimW ? aim : moving ? nav : a, 0);
    if (aimW) {
      add(aim, 1); add(aim, -1);
      if (tense) {
        add(aim, 1, 14, -1); add(aim, -1, 14, 1);
        add(aim, 1, 12, 0); add(aim, -1, 12, 0);
        add(aim, 0, 9, 1); add(aim, 0, 9, -1);
      }
    }
    if (moving) {
      add(nav, 1); add(rev, -1);
      if (Math.abs(wrap(nav - a)) > .65) add(nav, 0, 10, 1);
      if (Math.abs(wrap(rev - a)) > .65) add(rev, 0, 10, -1);
      const dist = Math.hypot(gx - s.x, gy - s.y);
      if (dist < 77) {
        add(nav, 1, Math.max(2, Math.round(dist / 2.25)), 0);
        add(rev, -1, Math.max(2, Math.round(dist / (95 / 60))), 0);
      }
      const lean = Math.abs(wrap(nav - a)) < 1.2 ? nav : rev;
      add(wrap(a + .53 * wrap(lean - a)), lean === nav ? 1 : -1);
    }
    if (tense) {
      add(a, 0); add(a, 1); add(a, -1);
      for (const d of [-1.63, -1.03, -.49, .49, 1.03, 1.63]) {
        add(a + d, 1); add(a + d, -1);
        if (haveReal && Math.abs(d) > 1.5) {
          add(a + d, 0, 10, 1); add(a + d, 0, 10, -1);
        }
      }
      if (haveReal) {
        add(a, 1, 7, 0); add(a, -1, 7, 0);
        add(a, 1, 17, 0); add(a, -1, 17, 0);
        add(a, 1, 9, -1); add(a, -1, 9, 1);
        add(a, 1, 23, -1); add(a, -1, 23, 1);
        add(a, 0, 10, 1); add(a, 0, 10, -1);
      }
    }
    let best = -Infinity, opt = options[0], bad = H + 1;
    for (const trial of options) {
      const value = moveScore(trial);
      if (value > best) { best = value; opt = trial; bad = firstBad; }
    }
    firstBad = bad;
    return opt;
  }

  function shotSafe(a, x, y, opt, raw, originalA, bad) {
    const dx = Math.cos(a), dy = Math.sin(a);
    muzzle(x, y, dx, dy);
    let xB = bx, yB = by, vxB = 245 * dx, vyB = 245 * dy, bounces = 0;
    const detour = Math.abs(wrap(a - originalA)) > .011;
    const h = raw > .54 ? 32 : 43;
    for (let t = 1; t <= h; ++t) {
      if (t > 1) {
        a = wrap(a + clamp(wrap(opt[0] - a), -TURN, TURN));
        const m = t <= opt[2] ? opt[1] : opt[3];
        if (m) {
          const speed = m > 0 ? 2.25 : -95 / 60;
          resolve(x + Math.cos(a) * speed, y + Math.sin(a) * speed);
          x = rx; y = ry;
        }
      }
      if (ed < 54 && t <= 18) {
        const qx = x - ex[0][t], qy = y - ey[0][t], d2 = qx * qx + qy * qy;
        if (d2 < 676 && d2 > .000001) {
          const f = 13 / Math.sqrt(d2) - .5;
          x += qx * f; y += qy * f;
        }
      }
      if (detour && t < bad && t <= 18 && real[t].length &&
          rocketRisk(real[t], x, y, false) < 0) return false;
      ballistic(xB, yB, vxB, vyB, bulletPad);
      bounces += bn;
      if ((bounces || t * DT >= .14) && Math.abs(x - xB) < 23 && Math.abs(y - yB) < 23) {
        const qx = bx - xB, qy = by - yB, d2 = qx * qx + qy * qy;
        if (segmentD2(x, y, xB, yB, qx, qy, d2 > 1e-10 ? 1 / d2 : 0) < 17.1 * 17.1)
          return false;
      }
      xB = bx; yB = by; vxB = bvx; vyB = bvy;
    }
    return true;
  }

  function fire(opt, a, bad) {
    if (!e.alive || s.shootCooldown > DT + 1e-9 || s.activeBullets >= 5 || ed > 435) return null;
    forecasts();
    const m = opt[1];
    const avail = s.activeBullets;
    let threshold = avail === 0 ? .135 : avail === 1 ? .157 : avail === 2 ? .19 : avail === 3 ? .245 : .355;
    if (ed > 124 && avail === 4) threshold += .085;
    if (ed < 92) threshold *= .76 + .24 * Math.max(0, ed - 25) / 67;
    if (state.time > 28 && avail < 4) threshold *= .82;
    if (bad < 17) threshold *= .74;
    const angles = [a, s.angle, wrap(s.angle - TURN), wrap(s.angle + TURN),
      wrap(s.angle - TURN * .53), wrap(s.angle + TURN * .53)];
    const reach = q => wrap(s.angle + clamp(wrap(q - s.angle), -TURN, TURN));
    angles.push(reach(lastAim));
    if (ed < 135 && sight) {
      angles.push(reach(intercept(0, 0, 0)));
      angles.push(reach(Math.atan2(e.y - s.y, e.x - s.x)));
    }
    const results = [];
    for (let j = 0; j < angles.length; ++j) {
      const angle = angles[j];
      if (j && angles.slice(0, j).some(q => Math.abs(wrap(q - angle)) < .006)) continue;
      if (haveReal && Math.abs(wrap(angle - a)) > .084 && bad > 18) continue;
      const speed = m > 0 ? 2.25 : m < 0 ? -95 / 60 : 0;
      resolve(s.x + speed * Math.cos(angle), s.y + speed * Math.sin(angle));
      const x = rx, y = ry;
      const raw = shotScore(x, y, angle, 0);
      if (raw < threshold) continue;
      if (ed > 75 && bad > 18 && Math.abs(wrap(lastAim - s.angle)) < .24 &&
          raw < lastRaw * .76 && lastRaw - raw > .085) continue;
      const rank = raw - Math.abs(wrap(angle - a)) * (haveReal ? 1.12 : .45);
      results.push({ a: angle, x, y, raw, rank });
    }
    results.sort((p, q) => q.rank - p.rank);
    for (let j = 0; j < Math.min(4, results.length); ++j) {
      const p = results[j];
      if (shotSafe(p.a, p.x, p.y, opt, p.raw, a, bad)) return p;
    }
    return null;
  }

  function decide(st) {
    const none = { forward: false, backward: false, turnLeft: false, turnRight: false, turn: 0, shoot: false };
    if (!st.self.alive) return none;
    if (st.maze !== maze || st.tick < seenTick) init(st.maze);
    state = st; s = st.self; e = st.enemy;
    ed = Math.hypot(e.x - s.x, e.y - s.y);
    const ev = e.vx * Math.cos(e.angle) + e.vy * Math.sin(e.angle);
    enemyMove = ev > 15 ? 1 : ev < -15 ? -1 : 0;
    if (seenTick === state.tick - 1 && seenTick >= 0) {
      const av = clamp(wrap(e.angle - oldEA), -TURN, TURN);
      eTurn = .54 * av + .46 * eTurn;
      if (enemyMove === 0 || sq(e.x - oldEX) + sq(e.y - oldEY) < .13) ++idle;
      else idle = 0;
    } else {
      eTurn = 0;
      idle = 0;
    }
    if (shots.length && state.tick - shots[0].t > 34) shots.shift();
    predicted = false;
    sight = e.alive && clear(s.x, s.y, e.x, e.y, bulletPad, 1);
    projectBullets();
    possibleFire();
    const fight = e.alive && ed < 435;
    const canPlan = fight && s.activeBullets < 5;
    if (canPlan && (state.tick - lastScan >= (ed < 94 ? 2 : ed < 255 ? 4 : 6) || sight !== lastSight)) scan();
    else if (!canPlan) { lastRaw = 0; lastScan = -100; }
    if (e.alive && ed < 54) forecasts();
    setGoal();
    aimW = 0; aim = s.angle;
    if (fight) {
      const good = lastRaw >= (sight ? .105 : .134);
      if (good && canPlan) {
        aim = lastAim;
        const angle = Math.abs(wrap(aim - s.angle));
        aimW = (sight ? 24 : 4) + Math.min(65, 87 * lastRaw);
        if (!sight && angle > 1.18 && lastRaw < .34) aimW *= .58;
        if (s.activeBullets === 4 && lastRaw < (ed > 123 ? .36 : .23) && !sight) aimW *= .48;
        if (ed < 97 && sight) aimW += 13;
      } else if (sight && ed < 251) {
        aim = Math.atan2(e.y - s.y, e.x - s.x);
        if (canPlan) {
          forecasts();
          aim = intercept(0, 0, 0);
        }
        aimW = canPlan ? ed < 120 ? 37 : 18 : ed < 82 ? 7 : 2;
      }
    }
    const opt = chooseMove();
    let a = wrap(s.angle + clamp(wrap(opt[0] - s.angle), -TURN, TURN));
    const sh = fire(opt, a, firstBad);
    if (sh) {
      a = sh.a;
      shots.push({ a, x: sh.x, y: sh.y, t: state.tick });
    }
    lastMove = opt[1];
    oldEX = e.x; oldEY = e.y; oldEA = e.angle;
    lastSight = sight; seenTick = state.tick;
    const turn = clamp(wrap(a - s.angle) / TURN, -1, 1);
    return {
      forward: opt[1] > 0,
      backward: opt[1] < 0,
      turnLeft: turn < 0,
      turnRight: turn > 0,
      turn,
      shoot: sh !== null
    };
  }

  return { decide };
}

export default {
  id: 'llm_v1_t1_a',
  name: 'LLM Bot (llm_v1_t1_a)',
  author: 'anonymous-llm',
  create: makeBot
};