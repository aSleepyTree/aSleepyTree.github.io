const DT = 1 / 60;
const CELL = 72;
const PI = Math.PI;
const TAU = 2 * PI;
const R = 13;
const BR = 3.5;
const BS = 380;
const LIFE = 4.2;
const SAFE = 0.12;
const HIT = R + BR;
const H = 46;
const COMMIT = 22;
const PRED = 108;
const STRIDE = 3;
const PN = PRED / STRIDE + 1;
const EPS = 1e-8;

const clamp = (x, a, b) => x < a ? a : x > b ? b : x;
const wrap = a => {
  a %= TAU;
  return a > PI ? a - TAU : a < -PI ? a + TAU : a;
};
const approach = (x, target, step) =>
  x < target ? Math.min(target, x + step) : Math.max(target, x - step);
const angleOf = t => t.angle ?? t.rotation ?? t.heading ?? t.a ?? 0;

function buildMaze(maze) {
  const source = maze.walls ?? [];
  let mx = 0, my = 0;
  for (const w of source) {
    mx = Math.max(mx, w.x1, w.x2);
    my = Math.max(my, w.y1, w.y2);
  }
  const cols = maze.cols ?? (Math.round(mx / CELL) || 7);
  const rows = maze.rows ?? (Math.round(my / CELL) || 5);
  const nx = Math.max(cols, Math.ceil(mx / CELL)) + 2;
  const ny = Math.max(rows, Math.ceil(my / CELL)) + 2;
  const buckets = Array.from({ length: nx * ny }, () => []);
  const walls = [];
  for (const w of source) {
    const x0 = Math.min(w.x1, w.x2) - 2.5;
    const y0 = Math.min(w.y1, w.y2) - 2.5;
    const x1 = Math.max(w.x1, w.x2) + 2.5;
    const y1 = Math.max(w.y1, w.y2) + 2.5;
    const i = walls.length;
    walls.push({
      x0, y0, x1, y1, a: x0 - BR, b: y0 - BR,
      c: x1 + BR, d: y1 + BR, vertical: y1 - y0 > x1 - x0
    });
    // The same buckets serve bullet rays and local tank contact queries.
    for (let y = Math.max(0, Math.floor((y0 - R) / CELL) + 1);
      y <= Math.min(ny - 1, Math.floor((y1 + R) / CELL) + 1); ++y) {
      for (let x = Math.max(0, Math.floor((x0 - R) / CELL) + 1);
        x <= Math.min(nx - 1, Math.floor((x1 + R) / CELL) + 1); ++x) {
        buckets[y * nx + x].push(i);
      }
    }
  }
  const m = {
    source, cols, rows, nx, ny, buckets, walls,
    seen: new Uint32Array(walls.length), stamp: 0, normal: 0,
    edges: new Uint8Array(cols * rows), degree: new Uint8Array(cols * rows)
  };
  const dx = [1, 0, -1, 0], dy = [0, 1, 0, -1];
  for (let y = 0; y < rows; ++y) for (let x = 0; x < cols; ++x) {
    const i = y * cols + x;
    for (let k = 0; k < 4; ++k) {
      const u = x + dx[k], v = y + dy[k];
      if (u < 0 || v < 0 || u >= cols || v >= rows) continue;
      if (wallRay(m, (x + 0.5) * CELL, (y + 0.5) * CELL,
        dx[k], dy[k], CELL) >= CELL) {
        m.edges[i] |= 1 << k;
        ++m.degree[i];
      }
    }
  }
  return m;
}

function sameMaze(m, maze) {
  if (!m || (maze.cols != null && maze.cols !== m.cols) ||
    (maze.rows != null && maze.rows !== m.rows)) return false;
  const a = maze.walls ?? [], b = m.source;
  if (a === b) return true;
  if (a.length !== b.length) return false;
  for (let i = 0; i < a.length; ++i) {
    const u = a[i], v = b[i];
    if (u.x1 !== v.x1 || u.x2 !== v.x2 || u.y1 !== v.y1 || u.y2 !== v.y2) return false;
  }
  m.source = a;
  return true;
}

// Grid traversal with swept-point slabs against bullet-expanded walls.
function wallRay(m, x, y, ux, uy, limit) {
  let ix = Math.floor(x / CELL) + 1, iy = Math.floor(y / CELL) + 1;
  const sx = ux < 0 ? -1 : 1, sy = uy < 0 ? -1 : 1;
  const rx = Math.abs(ux) > EPS ? 1 / ux : Infinity;
  const ry = Math.abs(uy) > EPS ? 1 / uy : Infinity;
  let tx = Number.isFinite(rx) ? ((ix - (sx < 0 ? 1 : 0)) * CELL - x) * rx : Infinity;
  let ty = Number.isFinite(ry) ? ((iy - (sy < 0 ? 1 : 0)) * CELL - y) * ry : Infinity;
  const stepx = CELL * Math.abs(rx), stepy = CELL * Math.abs(ry);
  m.stamp = (m.stamp + 1) >>> 0;
  if (!m.stamp) { m.seen.fill(0); m.stamp = 1; }
  const stamp = m.stamp;
  let best = limit, normal = 0;
  while (ix >= 0 && iy >= 0 && ix < m.nx && iy < m.ny) {
    const b = m.buckets[iy * m.nx + ix];
    for (let j = 0; j < b.length; ++j) {
      const i = b[j];
      if (m.seen[i] === stamp) continue;
      m.seen[i] = stamp;
      const w = m.walls[i];
      let a = -Infinity, c = Infinity, d = -Infinity, e = Infinity;
      if (Number.isFinite(rx)) {
        a = ((sx > 0 ? w.a : w.c) - x) * rx;
        c = ((sx > 0 ? w.c : w.a) - x) * rx;
      } else if (x < w.a || x > w.c) continue;
      if (Number.isFinite(ry)) {
        d = ((sy > 0 ? w.b : w.d) - y) * ry;
        e = ((sy > 0 ? w.d : w.b) - y) * ry;
      } else if (y < w.b || y > w.d) continue;
      const enter = Math.max(a, d);
      if (enter < -EPS || enter > best + EPS || Math.min(c, e) < Math.max(enter, 0)) continue;
      const mask = Math.abs(a - d) < EPS ? 3 : a > d ? 1 : 2;
      if (enter < best - EPS) { best = Math.max(0, enter); normal = mask; }
      else normal |= mask;
    }
    if (best <= Math.min(tx, ty) + EPS) break;
    if (tx <= ty) { ix += sx; tx += stepx; }
    else { iy += sy; ty += stepy; }
  }
  m.normal = normal;
  return best;
}

// Segment format: [start time, end time, start x, start y, vx, vy, bounces].
function trace(m, out, x, y, ux, uy, duration, bounces, cap) {
  let t = 0, n = 0;
  for (let k = 0; k <= cap && t < duration - EPS; ++k) {
    const limit = (duration - t) * BS;
    const d = wallRay(m, x, y, ux, uy, limit), mask = m.normal;
    const end = t + d / BS;
    if (end > t + EPS) {
      out[n++] = t; out[n++] = end; out[n++] = x; out[n++] = y;
      out[n++] = ux * BS; out[n++] = uy * BS; out[n++] = bounces;
    }
    if (!mask || d >= limit - EPS) { t = duration; break; }
    x += d * ux; y += d * uy;
    if (mask & 1) ux = -ux;
    if (mask & 2) uy = -uy;
    x += ux * 1e-5; y += uy * 1e-5;
    t = end + 1e-5 / BS;
    ++bounces;
  }
  out.length = n;
  return t >= duration - EPS;
}

function blocked(m, x, y) {
  const ix = Math.floor(x / CELL) + 1, iy = Math.floor(y / CELL) + 1;
  if (ix < 0 || iy < 0 || ix >= m.nx || iy >= m.ny) return true;
  const b = m.buckets[iy * m.nx + ix];
  for (let j = 0; j < b.length; ++j) {
    const w = m.walls[b[j]];
    const dx = x - clamp(x, w.x0, w.x1), dy = y - clamp(y, w.y0, w.y1);
    if (dx * dx + dy * dy < R * R - EPS) return true;
  }
  return false;
}

function load(p, t) {
  p.x = t.x; p.y = t.y; p.a = angleOf(t);
  p.s = t.speed ?? ((t.vx ?? 0) * Math.cos(p.a) + (t.vy ?? 0) * Math.sin(p.a));
  p.w = t.omega ?? 0;
}

function step(m, p, targetSpeed, turn) {
  p.s = approach(p.s, targetSpeed, (!targetSpeed || p.s * targetSpeed < 0) ? 9 : 7.5);
  p.w = approach(p.w, turn * 3.4, 0.4);
  p.a += p.w * DT;
  if (p.s === 0) return;
  const x = p.x, y = p.y, d = p.s * DT;
  const dx = Math.cos(p.a) * d, dy = Math.sin(p.a) * d;
  if (!blocked(m, x + dx, y + dy)) {
    p.x += dx; p.y += dy;
    return;
  }
  let lo = 0, hi = 1;
  for (let k = 0; k < 5; ++k) {
    const f = (lo + hi) * 0.5;
    if (blocked(m, x + dx * f, y)) hi = f; else lo = f;
  }
  p.x = x + dx * lo;
  lo = 0; hi = 1;
  for (let k = 0; k < 5; ++k) {
    const f = (lo + hi) * 0.5;
    if (blocked(m, p.x, y + dy * f)) hi = f; else lo = f;
  }
  p.y = y + dy * lo;
  const mx = p.x - x, my = p.y - y;
  p.s = (d < 0 ? -60 : 60) * Math.sqrt(mx * mx + my * my);
}

function near2(rx, ry, dx, dy) {
  const dd = dx * dx + dy * dy;
  const f = dd > EPS ? clamp(-(rx * dx + ry * dy) / dd, 0, 1) : 0;
  const x = rx + f * dx, y = ry + f * dy;
  return x * x + y * y;
}

function ownBullet(b, self) {
  const owner = b.ownerId ?? b.shooterId ?? b.tankId ?? b.owner ?? b.shooter;
  if (owner === self || owner === "self" || b.isOwn === true) return true;
  if (owner == null) return false;
  const id = typeof owner === "object" ? owner.id ?? owner.playerId : owner;
  return id != null && (id === self.id || id === self.playerId || id === self.tankId);
}

function addThreat(rows, seg, age, own, self) {
  const range = 145 * H * DT + HIT + 18;
  for (let i = 0; i < seg.length; i += 7) {
    const t0 = seg[i], t1 = seg[i + 1];
    const start = own && seg[i + 6] < 1 ? Math.max(t0, SAFE - age) : t0;
    if (start >= t1) continue;
    const x = seg[i + 2], y = seg[i + 3], vx = seg[i + 4], vy = seg[i + 5];
    if (near2(x - self.x, y - self.y, vx * (t1 - t0), vy * (t1 - t0)) > range * range) continue;
    const end = Math.min(H - 1, Math.ceil(t1 * 60) - 1);
    for (let k = Math.floor(start * 60); k <= end; ++k) {
      const a = Math.max(start, k * DT), b = Math.min(t1, (k + 1) * DT);
      if (b <= a) continue;
      rows[k].push((a - k * DT) * 60, (b - a) * 60,
        x + vx * (a - t0), y + vy * (a - t0), vx * (b - a), vy * (b - a));
    }
  }
}

function safeShot(seg, path) {
  // The selected macro brakes to rest. Check that executable escape all
  // the way to expiration, even if the shot misses the opponent.
  const margin2 = (HIT + 4) ** 2;
  for (let i = 0; i < seg.length; i += 7) {
    const t0 = seg[i], t1 = seg[i + 1];
    const a = seg[i + 6] ? t0 : Math.max(t0, SAFE);
    if (a >= t1) continue;
    const x = seg[i + 2], y = seg[i + 3], vx = seg[i + 4], vy = seg[i + 5];
    const last = Math.min(H, Math.ceil(t1 * 60));
    for (let k = Math.floor(a * 60); k < last; ++k) {
      const u = Math.max(a, k * DT), v = Math.min(t1, (k + 1) * DT);
      if (v <= u) continue;
      const f = (u - k * DT) * 60, g = (v - u) * 60;
      const j = k * 2, dx = path[j + 2] - path[j], dy = path[j + 3] - path[j + 1];
      if (near2(path[j] + dx * f - x - vx * (u - t0),
        path[j + 1] + dy * f - y - vy * (u - t0),
        dx * g - vx * (v - u), dy * g - vy * (v - u)) < margin2) return false;
    }
    if (t1 > H * DT) {
      const u = Math.max(a, H * DT);
      if (near2(path[2 * H] - x - vx * (u - t0),
        path[2 * H + 1] - y - vy * (u - t0),
        -vx * (t1 - u), -vy * (t1 - u)) < margin2) return false;
    }
  }
  return true;
}

const WEIGHTS = [0.25, 0.20, 0.13, 0.15, 0.15, 0.12];

function predict(m, p, enemy, pred) {
  for (let k = 0; k < WEIGHTS.length; ++k) {
    load(p, enemy);
    const drive = p.s < -16 ? -100 : 145;
    const v = k === 0 ? p.s : k === 1 ? 0 : k === 2 ? (drive > 0 ? -100 : 145) : drive;
    const w = k === 3 ? -1 : k === 4 ? 1 : k === 0 || k === 5 ? clamp(p.w / 3.4, -1, 1) : 0;
    const q = pred[k];
    q[0] = p.x; q[1] = p.y;
    for (let i = 1; i <= PRED; ++i) {
      step(m, p, v, w);
      if (i % STRIDE === 0) {
        const j = (i / STRIDE) * 2;
        q[j] = p.x; q[j + 1] = p.y;
      }
    }
  }
}

function shotScore(seg, pred, lag) {
  let sum = 0, hits = 0;
  const rate = 60 / STRIDE, inv = 1 / (BS * BS);
  for (let k = 0; k < pred.length; ++k) {
    const q = pred[k];
    let quality = 0, hit = false;
    for (let i = 0; i < seg.length; i += 7) {
      const a = seg[i], b = Math.min(seg[i + 1], PRED * DT - lag);
      if (a >= b) continue;
      const x = seg[i + 2], y = seg[i + 3], vx = seg[i + 4], vy = seg[i + 5];
      let t = clamp(-lag + ((q[0] - x) * vx + (q[1] - y) * vy) * inv + a, a, b);
      let qx = 0, qy = 0;
      for (let r = 0; r < 3; ++r) {
        const u = clamp((t + lag) * rate, 0, PN - 1 - EPS);
        const j = u | 0, f = u - j, z = j * 2;
        qx = q[z] + (q[z + 2] - q[z]) * f;
        qy = q[z + 1] + (q[z + 3] - q[z + 1]) * f;
        if (r === 2) break;
        const dx = vx - (q[z + 2] - q[z]) * rate;
        const dy = vy - (q[z + 3] - q[z + 1]) * rate;
        const d2 = dx * dx + dy * dy;
        if (d2 > EPS) t = clamp(t + ((qx - x - vx * (t - a)) * dx +
          (qy - y - vy * (t - a)) * dy) / d2, a, b);
      }
      const dx = qx - x - vx * (t - a), dy = qy - y - vy * (t - a);
      const d2 = dx * dx + dy * dy;
      if (d2 < HIT * HIT) hit = true;
      const ql = clamp((900 - d2) / 775, 0, 1) / (1 + 0.58 * t + 0.10 * seg[i + 6]);
      if (ql > quality) quality = ql;
    }
    if (hit) hits += WEIGHTS[k];
    sum += WEIGHTS[k] * quality;
  }
  return hits > 0 ? 0.72 * sum + 0.28 * hits : 0.42 * sum;
}

function muzzle(m, p, a, out) {
  const ux = Math.cos(a), uy = Math.sin(a);
  const d = wallRay(m, p.x, p.y, ux, uy, 20.001);
  // Skip ambiguous near-wall spawns: a rejected shot costs less than a
  // bounce directly off the wall in front of the turret.
  if (d < 20.001) return false;
  out.x = p.x + 20 * ux; out.y = p.y + 20 * uy;
  out.ux = ux; out.uy = uy;
  return true;
}

function cell(m, x, y) {
  return clamp(Math.floor(x / CELL), 0, m.cols - 1) +
    m.cols * clamp(Math.floor(y / CELL), 0, m.rows - 1);
}

function neighbor(i, k, cols) {
  return i + (k === 0 ? 1 : k === 1 ? cols : k === 2 ? -1 : -cols);
}

export default {
  id: 'llm_v2_t1_c',
  name: 'LLM Bot (llm_v2_t1_c)',
  author: 'anonymous-llm',
  create() {
    let m, tick = 0, predTick = -100, lastFire = -100, lastAngle = 0;
    let aim = 0, aimValue = 0, aimValid = false, bankCursor = 0, goalCell = -1;
    let lastMove = 0, lastTurn = 0, rewind = false, prevTime = -Infinity;
    const distances = new Int16Array(128), queue = new Int16Array(128);
    const danger = Array.from({ length: H }, () => []);
    const seg = [], trial = [], shot = [];
    const p = {}, spawn = {};
    const pred = WEIGHTS.map(() => new Float64Array(PN * 2));
    const path = new Float64Array((H + 1) * 2), bestPath = new Float64Array(path.length);
    const bankA = new Float64Array(9), bankCost = new Float64Array(9);
    const output = { forward: false, backward: false, turnLeft: false, turnRight: false, turn: 0, shoot: false };

    function search(self, enemy, dist, a) {
      predict(m, p, enemy, pred);
      predTick = tick;
      let best = -Infinity, chosen = aim;
      const duration = Math.min(PRED * DT - 0.06, (dist + 425) / BS);
      function test(heading) {
        heading = wrap(heading);
        if (!muzzle(m, self, heading, spawn)) return;
        trace(m, trial, spawn.x, spawn.y, spawn.ux, spawn.uy, duration, 0, 2);
        const q = shotScore(trial, pred, 0.035);
        const da = Math.abs(wrap(heading - a));
        const repeats = tick - lastFire < 18 ?
          0.07 * Math.max(0, 1 - Math.abs(wrap(heading - lastAngle)) / 0.18) : 0;
        const score = q - 0.080 * da - repeats;
        if (score > best) { best = score; chosen = heading; aimValue = q; }
      }

      const straight = Math.atan2(enemy.y - self.y, enemy.x - self.x);
      const leadIndex = clamp(Math.round(Math.max(0, dist - 20) / BS * 60 / STRIDE), 0, PN - 1) * 2;
      const leadX = pred[0][leadIndex], leadY = pred[0][leadIndex + 1];
      const lead = Math.atan2(leadY - self.y, leadX - self.x);
      aimValue = 0;
      test(a); test(straight); test(lead);
      test(lead - 0.10); test(lead + 0.10);
      if (aimValid) { test(aim); test(aim - 0.045); test(aim + 0.045); }

      // Mirror through the projectile collision face, not the wall center.
      bankCost.fill(Infinity);
      const walls = m.walls, offset = bankCursor++;
      for (let j = 0; j < walls.length; ++j) {
        const w = walls[(j + offset) % walls.length];
        const v = w.vertical;
        const s = v ? self.x : self.y;
        const low = v ? w.a : w.b, high = v ? w.c : w.d;
        if (s >= low && s <= high) continue;
        const face = s < low ? low : high;
        let ex = leadX, ey = leadY, ux = 0, uy = 0, d = 0, f = 0;
        for (let pass = 0; pass < 2; ++pass) {
          ux = (v ? 2 * face - ex : ex) - self.x;
          uy = (v ? ey : 2 * face - ey) - self.y;
          f = (face - s) / (v ? ux : uy);
          if (!(f > 0 && f < 1)) break;
          d = Math.sqrt(ux * ux + uy * uy);
          if (pass === 0) {
            const i = clamp(Math.round(((d - 20) / BS + 0.035) * 60 / STRIDE), 0, PN - 1) * 2;
            const lane = (j + offset) % 5;
            ex = pred[lane][i]; ey = pred[lane][i + 1];
          }
        }
        if (!(f > 0 && f < 1) || d - 20 > duration * BS) continue;
        const along = v ? self.y + uy * f : self.x + ux * f;
        if (along < (v ? w.b : w.a) + 1 || along > (v ? w.d : w.c) - 1) continue;
        const h = Math.atan2(uy, ux);
        const cost = d + 34 * Math.abs(wrap(h - a));
        if (cost >= bankCost[8]) continue;
        if (wallRay(m, self.x, self.y, ux / d, uy / d, d * f) < d * f - 0.25) continue;
        let i = 8;
        while (i > 0 && cost < bankCost[i - 1]) {
          bankCost[i] = bankCost[i - 1]; bankA[i] = bankA[i - 1]; --i;
        }
        bankCost[i] = cost; bankA[i] = h;
      }
      for (let i = 0; i < 9 && bankCost[i] < Infinity; ++i) test(bankA[i]);
      // Interleaved angular samples cover two-bank lanes without a wall-pair scan.
      const sweep = (bankCursor * 0.61803398875) % 1;
      for (let i = 0; i < 5; ++i) test(straight + TAU * (i + sweep) / 5);
      aim = chosen;
      aimValid = best > -Infinity;
    }

    return {
      decide(state, helpers) {
        const self = state.self, enemy = state.enemy;
        const active = !!enemy && enemy.alive !== false && enemy.dead !== true &&
          enemy.destroyed !== true && enemy.hp !== 0;
        const now = state.roundTime ?? state.elapsedTime ?? state.time;
        rewind = Number.isFinite(now) && now < prevTime;
        if (Number.isFinite(now)) prevTime = now;
        if (rewind || !sameMaze(m, state.maze)) {
          m = buildMaze(state.maze);
          goalCell = -1; predTick = -100; lastFire = -100;
          aimValid = false; lastMove = 0; lastTurn = 0; bankCursor = 0;
        }
        ++tick;
        const a = angleOf(self), sx = self.x, sy = self.y;
        let gx = sx, gy = sy, dist = 0, direct = false;
        if (active) {
          const ex = enemy.x - sx, ey = enemy.y - sy;
          dist = Math.sqrt(ex * ex + ey * ey);
          direct = dist < EPS || wallRay(m, sx, sy, ex / dist, ey / dist, dist) >= dist;
          const here = cell(m, sx, sy), there = cell(m, enemy.x, enemy.y);
          if (there !== goalCell) {
            goalCell = there;
            distances.fill(-1);
            let head = 0, tail = 1;
            queue[0] = there; distances[there] = 0;
            while (head < tail) {
              const i = queue[head++], mask = m.edges[i];
              for (let k = 0; k < 4; ++k) if (mask & (1 << k)) {
                const j = neighbor(i, k, m.cols);
                if (distances[j] < 0) { distances[j] = distances[i] + 1; queue[tail++] = j; }
              }
            }
          }
          if (direct && dist > 112) {
            gx = enemy.x; gy = enemy.y;
          } else if (direct && dist < 55 && dist > EPS) {
            gx = sx - 58 * ex / dist; gy = sy - 58 * ey / dist;
            if (blocked(m, gx, gy)) { gx = sx; gy = sy; }
          }
          if (gx === sx && gy === sy) {
            let chosen = here, best = -Infinity;
            const mask = m.edges[here];
            for (let k = 0; k < 4; ++k) if (mask & (1 << k)) {
              const j = neighbor(here, k, m.cols);
              const x = (j % m.cols + 0.5) * CELL, y = ((j / m.cols | 0) + 0.5) * CELL;
              const dx = x - enemy.x, dy = y - enemy.y;
              const spacing = Math.sqrt(dx * dx + dy * dy);
              const facing = Math.abs(wrap(Math.atan2(y - sy, x - sx) - a));
              const route = direct ? -0.14 * Math.abs(spacing - 100) :
                distances[j] < 0 ? -1000 : -24 * distances[j];
              const score = route + 2.3 * m.degree[j] - Math.min(facing, PI - facing) +
                0.8 * Math.cos((tick / 100 | 0) + k * 1.6);
              if (score > best) { best = score; chosen = j; }
            }
            gx = (chosen % m.cols + 0.5) * CELL;
            gy = ((chosen / m.cols | 0) + 0.5) * CELL;
          }
          if (tick - predTick >= (direct ? 3 : 4)) search(self, enemy, dist, a);
        }

        for (let i = 0; i < H; ++i) danger[i].length = 0;
        const bullets = state.bullets ?? state.projectiles ?? [];
        let ownCount = 0;
        for (const b of bullets) {
          if (b.alive === false || b.active === false) continue;
          const own = ownBullet(b, self);
          if (own) ++ownCount;
          const age = b.age ?? 0;
          const dur = Math.min(H * DT, b.remainingLife ?? b.ttl ?? LIFE - age);
          if (!(dur > 0) || !Number.isFinite(b.x) || !Number.isFinite(b.y)) continue;
          const dx = b.x - sx, dy = b.y - sy;
          const reach = HIT + 7 + dur * (BS + 145);
          if (dx * dx + dy * dy > reach * reach) continue;
          let ux = b.vx ?? b.velocity?.x, uy = b.vy ?? b.velocity?.y;
          const mag2 = ux * ux + uy * uy;
          if (mag2 > EPS) {
            const inv = 1 / Math.sqrt(mag2); ux *= inv; uy *= inv;
          } else {
            const h = angleOf(b); ux = Math.cos(h); uy = Math.sin(h);
          }
          trace(m, seg, b.x, b.y, ux, uy, dur, b.bounces ?? b.bounceCount ?? 0, 48);
          addThreat(danger, seg, age, own, self);
        }

        const dx = gx - sx, dy = gy - sy;
        const gl = Math.sqrt(dx * dx + dy * dy);
        const nav = gl > 2 ? Math.atan2(dy, dx) : a;
        const navRev = Math.abs(wrap(nav - a)) > 1.67;
        const engage = active && aimValid && aimValue > 0.24;
        const facing = engage ? aim : wrap(nav + (navRev ? PI : 0));
        const alignment = Math.cos(nav - a);
        const steer = (h, heading, omega) => clamp(3.1 * wrap(h - heading) - 0.19 * omega, -1, 1);
        const track = steer(facing, a, self.omega ?? 0);
        const want = !active || gl < 5 || Math.abs(alignment) < 0.39 ? 0 : alignment > 0 ? 1 : -1;
        let best = -Infinity, bestRisk = Infinity, move = 0, turn = 0;
        path[0] = sx; path[1] = sy;

        // Nine open-loop controls plus three heading-tracking controls.
        for (let i = 0; i < 12; ++i) {
          const drive = i < 9 ? (i / 3 | 0) - 1 : i - 10;
          const tracking = i >= 9;
          const angular = tracking ? track : i % 3 - 1;
          load(p, self);
          let risk = 0, worst = 0, score = 0;
          for (let k = 0; k < H; ++k) {
            const x = p.x, y = p.y;
            const command = k >= COMMIT ? 0 : tracking && k !== 0 ? steer(facing, p.a, p.w) : angular;
            step(m, p, k >= COMMIT ? 0 : drive > 0 ? 145 : drive < 0 ? -100 : 0, command);
            path[2 * k + 2] = p.x; path[2 * k + 3] = p.y;
            const threats = danger[k];
            let penalty = 0;
            for (let j = 0; j < threats.length; j += 6) {
              const f = threats[j], g = threats[j + 1], vx = p.x - x, vy = p.y - y;
              const d2 = near2(x + f * vx - threats[j + 2], y + f * vy - threats[j + 3],
                g * vx - threats[j + 4], g * vy - threats[j + 5]);
              if (d2 >= 1024) continue;
              let c = (1024 - d2) * 0.031;
              if (d2 < 361) c += 620 + (361 - d2) * 0.8;
              if (c > penalty) penalty = c;
            }
            const cost = penalty * (1 - 0.57 * k / H);
            risk += cost * 0.07;
            if (cost > worst) worst = cost;
            if (k === 8 || k === COMMIT - 1) {
              const e = Math.abs(wrap(facing - p.a));
              score -= (engage ? 13 : active ? 4 : 0.6) * e;
            }
          }
          if (active) {
            const tx = gx - p.x, ty = gy - p.y;
            score += 0.73 * (gl - Math.sqrt(tx * tx + ty * ty));
            if (drive === want) score += 1.15;
          } else {
            const tx = p.x - sx, ty = p.y - sy;
            score -= 0.22 * Math.sqrt(tx * tx + ty * ty) + Math.abs(angular);
            if (!drive) score += 2;
          }
          score -= risk + worst;
          score -= 0.38 * Math.abs(drive - lastMove) + 0.28 * Math.abs(angular - lastTurn);
          if (score > best) {
            best = score; move = drive; turn = angular; bestRisk = worst;
            bestPath.set(path);
          }
        }

        let fire = false;
        const cd = self.shootCooldownRemaining ?? self.cooldownRemaining;
        if (active && tick - lastFire >= 8 && ownCount < 8 &&
          !(cd > DT + EPS) && bestRisk < 600 && muzzle(m, self, a, spawn)) {
          const duration = Math.min(PRED * DT - 0.09, (dist + 425) / BS);
          trace(m, trial, spawn.x, spawn.y, spawn.ux, spawn.uy, duration, 0, 3);
          const q = shotScore(trial, pred, (tick - predTick) * DT);
          const spread = Math.abs(wrap(a - lastAngle));
          const recent = tick - lastFire < 16;
          const threshold = (direct && dist < 180 ? 0.36 : 0.43) +
            (ownCount >= 6 ? 0.10 : 0) + (recent && spread < 0.055 ? 0.09 : 0);
          if (q >= threshold &&
            (!helpers.hasLineOfSight ||
              helpers.hasLineOfSight(state.maze, sx, sy, spawn.x, spawn.y)) &&
            trace(m, shot, spawn.x, spawn.y, spawn.ux, spawn.uy, LIFE, 0, 96) &&
            safeShot(shot, bestPath)) {
            fire = true;
            lastFire = tick; lastAngle = a;
          }
        }
        lastMove = move; lastTurn = turn;
        output.forward = move > 0;
        output.backward = move < 0;
        output.turn = turn;
        output.shoot = fire;
        return output;
      }
    };
  }
};