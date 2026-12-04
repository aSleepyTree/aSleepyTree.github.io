const DT = 1 / 60, TAU = Math.PI * 2, TR = 13, BR = 3.5, BS = 245, TURN = 3.3, FS = 135, RS = 95;
const H = 60, HOWN = 150, LEADCAP = 0.6;

function normA(a) { while (a > Math.PI) a -= TAU; while (a < -Math.PI) a += TAU; return a; }
function clamp(v, a, b) { return v < a ? a : v > b ? b : v; }

let HX = 0, HY = 0, BX = 0, BY = 0, SHOT_B = 0;

function isect(ox, oy, dx, dy, invDx, invDy, x1, y1, x2, y2, isH, pad) {
  let minX, maxX, minY, maxY;
  if (isH) { minX = x1 - pad; maxX = x2 + pad; minY = y1 - pad; maxY = y1 + pad; }
  else { minX = x1 - pad; maxX = x1 + pad; minY = y1 - pad; maxY = y2 + pad; }
  if (dx >= 0 ? (ox > maxX || ox + dx < minX) : (ox < minX || ox + dx > maxX)) return -1;
  if (dy >= 0 ? (oy > maxY || oy + dy < minY) : (oy < minY || oy + dy > maxY)) return -1;
  let tMin = 0, tMax = 1, hx = 0, hy = 0;
  if (invDx === 0) { if (ox < minX || ox > maxX) return -1; }
  else {
    let t1 = (minX - ox) * invDx, t2 = (maxX - ox) * invDx, nx = -1;
    if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; nx = 1; }
    if (t1 > tMin) { tMin = t1; hx = nx; hy = 0; }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return -1;
  }
  if (invDy === 0) { if (oy < minY || oy > maxY) return -1; }
  else {
    let t1 = (minY - oy) * invDy, t2 = (maxY - oy) * invDy, ny = -1;
    if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; ny = 1; }
    if (t1 > tMin) { tMin = t1; hx = 0; hy = ny; }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return -1;
  }
  if (tMin <= 1e-7 || tMin > 1) return -1;
  if (dx * hx + dy * hy >= 0) return -1;
  HX = hx; HY = hy;
  return tMin;
}

function castFull(W, ox, oy, dx, dy, pad) {
  const invDx = Math.abs(dx) < 1e-9 ? 0 : 1 / dx;
  const invDy = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;
  let bt = -1, bx = 0, by = 0;
  const n = W.n, X1 = W.x1, Y1 = W.y1, X2 = W.x2, Y2 = W.y2, Hh = W.h;
  for (let i = 0; i < n; i++) {
    const t = isect(ox, oy, dx, dy, invDx, invDy, X1[i], Y1[i], X2[i], Y2[i], Hh[i], pad);
    if (t >= 0 && (bt < 0 || t < bt)) { bt = t; bx = HX; by = HY; }
  }
  BX = bx; BY = by;
  return bt;
}

function stepBullet(W, b) {
  let remDt = DT;
  const pad = b.r + W.wt * 0.5;
  for (let iter = 0; iter < 5 && remDt > 1e-6; iter++) {
    const dx = b.vx * remDt, dy = b.vy * remDt;
    const t = castFull(W, b.x, b.y, dx, dy, pad);
    if (t < 0) { b.x += dx; b.y += dy; break; }
    const eps = 1e-4;
    b.x += dx * Math.max(0, t - eps);
    b.y += dy * Math.max(0, t - eps);
    if (BX !== 0) b.vx = -b.vx;
    if (BY !== 0) b.vy = -b.vy;
    b.bounces += 1;
    remDt *= Math.max(0, 1 - t);
  }
}

function buildWalls(maze) {
  const ws = maze.walls || [], n = ws.length;
  const W = { n, x1: new Float64Array(n), y1: new Float64Array(n), x2: new Float64Array(n), y2: new Float64Array(n), h: new Uint8Array(n), wt: maze.wallThickness || 0 };
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (let i = 0; i < n; i++) {
    const w = ws[i];
    W.x1[i] = w.x1; W.y1[i] = w.y1; W.x2[i] = w.x2; W.y2[i] = w.y2; W.h[i] = w.orientation === 'H' ? 1 : 0;
    minX = Math.min(minX, w.x1, w.x2); maxX = Math.max(maxX, w.x1, w.x2);
    minY = Math.min(minY, w.y1, w.y2); maxY = Math.max(maxY, w.y1, w.y2);
  }
  W.cols = maze.cols || 1; W.rows = maze.rows || 1;
  W.ox = isFinite(minX) ? minX : 0; W.oy = isFinite(minY) ? minY : 0;
  W.csx = (maxX - minX) / W.cols; W.csy = (maxY - minY) / W.rows;
  if (!(W.csx > 0)) W.csx = maze.cellSize || 60;
  if (!(W.csy > 0)) W.csy = maze.cellSize || 60;
  W.cells = maze.cells;
  return W;
}

function cellOf(W, x, y) {
  const c = clamp(Math.floor((x - W.ox) / W.csx), 0, W.cols - 1);
  const r = clamp(Math.floor((y - W.oy) / W.csy), 0, W.rows - 1);
  return r * W.cols + c;
}

function bfs(W, s, t) {
  if (s === t) return [t];
  const N = W.cols * W.rows;
  const par = new Int32Array(N).fill(-1);
  const vis = new Uint8Array(N);
  const q = new Int32Array(N);
  let qh = 0, qt = 0;
  q[qt++] = s; vis[s] = 1;
  let found = false;
  while (qh < qt) {
    const cur = q[qh++];
    if (cur === t) { found = true; break; }
    const r = Math.floor(cur / W.cols), c = cur % W.cols;
    const cell = W.cells && W.cells[r] ? W.cells[r][c] : null;
    if (!cell) continue;
    const opts = [['N', 0, -1], ['E', 1, 0], ['S', 0, 1], ['W', -1, 0]];
    for (let k = 0; k < 4; k++) {
      const o = opts[k];
      if (cell[o[0]]) continue;
      const nc = c + o[1], nr = r + o[2];
      if (nc < 0 || nc >= W.cols || nr < 0 || nr >= W.rows) continue;
      const nk = nr * W.cols + nc;
      if (!vis[nk]) { vis[nk] = 1; par[nk] = cur; q[qt++] = nk; }
    }
  }
  if (!found) return [t];
  const path = [];
  let cur = t;
  while (cur !== -1 && cur !== s) { path.push(cur); cur = par[cur]; }
  path.reverse();
  return path;
}

function evalShot(W, sx, sy, ang, E, maxB, maxD, hitR, selfX, selfY) {
  const c = Math.cos(ang), s = Math.sin(ang);
  let mx = sx + c * 20, my = sy + s * 20;
  const tl = castFull(W, sx, sy, c * 20, s * 20, 2.5 + W.wt * 0.5);
  if (tl >= 0 && 20 * tl < 19) { mx = sx + c * TR * 0.6; my = sy + s * TR * 0.6; }
  let x = mx, y = my, vx = c, vy = s, trav = 0, b = 0;
  const pad = BR + W.wt * 0.5;
  const sr = TR + BR + 1.5, sr2 = sr * sr, hr2 = hitR * hitR;
  for (let seg = 0; seg <= maxB && trav < maxD; seg++) {
    const rem = maxD - trav;
    const dx = vx * rem, dy = vy * rem;
    const t = castFull(W, x, y, dx, dy, pad);
    const bnx = BX, bny = BY;
    const wT = t < 0 ? 1 : t;
    const len = rem * wT;
    let eu = -1;
    if (E) {
      let u = (E.x - x) * vx + (E.y - y) * vy;
      u = clamp(u, 0, len);
      const tm = Math.min((trav + u) / BS, LEADCAP);
      const px = E.x + E.vx * tm, py = E.y + E.vy * tm;
      let u2 = clamp((px - x) * vx + (py - y) * vy, 0, len);
      const qx = x + vx * u2 - px, qy = y + vy * u2 - py;
      if (qx * qx + qy * qy < hr2) eu = u2;
    }
    let su = -1;
    {
      const lo = seg === 0 ? 34.5 : 0;
      if (len > lo) {
        let u = clamp((selfX - x) * vx + (selfY - y) * vy, lo, len);
        const qx = x + vx * u - selfX, qy = y + vy * u - selfY;
        if (qx * qx + qy * qy < sr2) su = u;
      }
    }
    if (su >= 0 && (eu < 0 || su < eu)) return -2;
    if (eu >= 0) { SHOT_B = b; return trav + eu; }
    if (t < 0) break;
    x = x + dx * Math.max(0, t - 1e-4);
    y = y + dy * Math.max(0, t - 1e-4);
    if (bnx !== 0) vx = -vx;
    if (bny !== 0) vy = -vy;
    b++;
    trav += len;
  }
  return -1;
}

function segDist2(px, py, ax, ay, bx, by) {
  const dx = bx - ax, dy = by - ay;
  const l = dx * dx + dy * dy;
  let t = 0;
  if (l > 1e-9) t = clamp(((px - ax) * dx + (py - ay) * dy) / l, 0, 1);
  const qx = ax + dx * t - px, qy = ay + dy * t - py;
  return qx * qx + qy * qy;
}

function nearWalls(W, x, y, R) {
  const arr = [];
  for (let i = 0; i < W.n; i++) {
    if (segDist2(x, y, W.x1[i], W.y1[i], W.x2[i], W.y2[i]) < R * R) arr.push(i);
  }
  return arr;
}

function resolveT(W, near, x, y) {
  const minD = TR + W.wt * 0.5;
  let cx = x, cy = y;
  for (let pass = 0; pass < 3; pass++) {
    let any = false;
    for (let k = 0; k < near.length; k++) {
      const i = near[k];
      const x1 = W.x1[i], y1 = W.y1[i], x2 = W.x2[i], y2 = W.y2[i];
      const dx = x2 - x1, dy = y2 - y1, l = dx * dx + dy * dy;
      let t = 0;
      if (l > 1e-9) t = clamp(((cx - x1) * dx + (cy - y1) * dy) / l, 0, 1);
      const px = x1 + t * dx, py = y1 + t * dy;
      const ex = cx - px, ey = cy - py;
      const d = Math.hypot(ex, ey);
      if (d < minD) {
        any = true;
        if (d > 1e-6) { const p = minD - d; cx += ex / d * p; cy += ey / d * p; }
        else if (W.h[i]) cy += minD; else cx += minD;
      }
    }
    if (!any) break;
  }
  return [cx, cy];
}

const CANDS = [];
for (const m of [1, 0, -1]) for (const t of [-1, 0, 1]) CANDS.push([[H, m, t]]);
for (const m of [1, -1]) for (const t of [-1, 1]) CANDS.push([[10, m, t], [H, m, 0]]);
CANDS.push([[12, 1, 0], [H, 0, 0]]);
CANDS.push([[12, -1, 0], [H, 0, 0]]);
CANDS.push([[20, 1, 1], [H, 0, 0]]);
CANDS.push([[20, 1, -1], [H, 0, 0]]);

function simPlan(W, near, me, plan, threats) {
  let x = me.x, y = me.y, a = me.angle;
  let si = 0, segEnd = plan[0][0];
  let minClear = 1e9;
  for (let k = 1; k <= H; k++) {
    while (k > segEnd && si < plan.length - 1) { si++; segEnd += plan[si][0]; }
    const m = plan[si][1], tr = plan[si][2];
    a = normA(a + tr * TURN * DT);
    const sp = m > 0 ? FS : m < 0 ? -RS : 0;
    if (sp !== 0) {
      const r = resolveT(W, near, x + Math.cos(a) * sp * DT, y + Math.sin(a) * sp * DT);
      x = r[0]; y = r[1];
    } else {
      // stationary: no movement
    }
    const margin = 1 + k * 0.04;
    for (let j = 0; j < threats.length; j++) {
      const th = threats[j], e = th.e;
      const i1 = th.idx + k, i0 = i1 - 1;
      if (i1 >= e.xs.length || i0 < 0) continue;
      if (!e.ab[i1]) continue;
      const R = TR + th.r;
      const d = Math.sqrt(segDist2(x, y, e.xs[i0], e.ys[i0], e.xs[i1], e.ys[i1])) - R;
      if (d < margin) return { hit: k, clear: d };
      if (d < minClear) minClear = d;
    }
  }
  return { hit: H + 1, clear: minClear };
}

export default {
  id: 'llm_v1_t1_e',
  name: 'LLM Bot (llm_v1_t1_e)',
  author: 'anonymous-llm',
  create() {
    let mazeRef = null, W = null, cache = new Map();
    let aim = null, lastSearch = -100;
    let lastX = 0, lastY = 0, slowCount = 0, stuckTicks = 0;

    function think(state, out) {
      const me = state.self, en = state.enemy;
      if (!me || !me.alive) return out;
      if (state.maze !== mazeRef) { mazeRef = state.maze; W = buildWalls(state.maze); cache = new Map(); aim = null; lastSearch = -100; }
      const T = state.tick;
      const enAlive = en && en.alive;

      // Bullet prediction
      const seen = new Set();
      const threats = [];
      let pendingHit = false;
      const bullets = state.bullets || [];
      for (let bi = 0; bi < bullets.length; bi++) {
        const b = bullets[bi];
        seen.add(b.id);
        const own = b.owner === me.id;
        let e = cache.get(b.id);
        if (e) {
          const i = T - e.base;
          if (i < 0 || i >= e.xs.length || Math.abs(e.xs[i] - b.x) > 0.02 || Math.abs(e.ys[i] - b.y) > 0.02) e = null;
        }
        if (!e) {
          e = { base: T, xs: [b.x], ys: [b.y], ab: [b.canHitSelf ? 1 : 0],
            s: { x: b.x, y: b.y, vx: b.vx, vy: b.vy, bounces: b.bounces, age: b.age, end: b.age + b.remainingLife, r: b.radius || BR },
            dead: false };
          cache.set(b.id, e);
        }
        const idx = T - e.base;
        const need = idx + (own ? HOWN : H);
        while (!e.dead && e.xs.length - 1 < need) {
          const s = e.s;
          s.age += DT;
          if (s.age >= s.end - 1e-9) { e.dead = true; break; }
          stepBullet(W, s);
          e.xs.push(s.x); e.ys.push(s.y);
          e.ab.push(own ? ((s.age >= 0.14 || s.bounces > 0) ? 1 : 0) : 1);
        }
        const r = b.radius || BR;
        threats.push({ e, idx, r });
        if (own && enAlive && !pendingHit) {
          const R2 = (TR + r) * (TR + r);
          const lim = Math.min(e.xs.length - 1, idx + HOWN);
          for (let i = idx + 1; i <= lim; i++) {
            if (segDist2(en.x, en.y, e.xs[i - 1], e.ys[i - 1], e.xs[i], e.ys[i]) < R2) { pendingHit = true; break; }
          }
        }
      }
      for (const k of cache.keys()) if (!seen.has(k)) cache.delete(k);

      const near = nearWalls(W, me.x, me.y, TR + W.wt * 0.5 + H * FS * DT + 6);

      // Plan
      let move = 0, turn = 0;
      if (enAlive) {
        if (T - lastSearch >= 3 || !aim) {
          lastSearch = T;
          aim = null;
          const E = { x: en.x, y: en.y, vx: en.vx || 0, vy: en.vy || 0 };
          let best = null, bestScore = 1e9;
          const a0 = me.angle;
          const consider = (ang) => {
            const d = evalShot(W, me.x, me.y, ang, E, 4, 1100, TR + BR - 3, me.x, me.y);
            if (d >= 0) {
              const sc = Math.abs(normA(ang - a0)) / TURN + d / BS + SHOT_B * 0.12;
              if (sc < bestScore) { bestScore = sc; best = ang; }
            }
          };
          const N = 144;
          for (let i = 0; i < N; i++) consider(-Math.PI + i * TAU / N);
          consider(Math.atan2(en.y - me.y, en.x - me.x));
          if (best !== null) {
            const step = 0.25 * Math.PI / 180;
            const hits = [];
            for (let k = -8; k <= 8; k++) hits.push(evalShot(W, me.x, me.y, best + k * step, E, 4, 1100, TR + BR - 0.5, me.x, me.y) >= 0);
            let ci = -1;
            for (let d = 0; d <= 8 && ci < 0; d++) {
              if (hits[8 - d]) ci = 8 - d; else if (hits[8 + d]) ci = 8 + d;
            }
            let ang = best;
            if (ci >= 0) {
              let l = ci, r = ci;
              while (l > 0 && hits[l - 1]) l--;
              while (r < 16 && hits[r + 1]) r++;
              ang = best + ((l + r) / 2 - 8) * step;
            }
            aim = { ang: normA(ang), score: bestScore };
          }
        }
        if (aim && aim.score < 3) {
          const diff = normA(aim.ang - me.angle);
          turn = clamp(diff / (TURN * DT), -1, 1);
          move = 0;
        } else {
          // navigate
          const sc = cellOf(W, me.x, me.y), tc = cellOf(W, en.x, en.y);
          let tx = en.x, ty = en.y;
          if (sc !== tc) {
            const path = bfs(W, sc, tc);
            const pad = 8 + W.wt * 0.5;
            let chosen = 0;
            const lim = Math.min(path.length, 4);
            for (let j = lim - 1; j >= 1; j--) {
              const c = path[j] % W.cols, r = Math.floor(path[j] / W.cols);
              const cx = W.ox + (c + 0.5) * W.csx, cy = W.oy + (r + 0.5) * W.csy;
              if (castFull(W, me.x, me.y, cx - me.x, cy - me.y, pad) < 0) { chosen = j; break; }
            }
            const pk = path[chosen];
            const c = pk % W.cols, r = Math.floor(pk / W.cols);
            if (pk === tc && chosen === path.length - 1) { tx = en.x; ty = en.y; }
            else { tx = W.ox + (c + 0.5) * W.csx; ty = W.oy + (r + 0.5) * W.csy; }
          }
          const h = Math.atan2(ty - me.y, tx - me.x);
          const diff = normA(h - me.angle);
          turn = clamp(diff / (TURN * DT), -1, 1);
          move = Math.abs(diff) < 0.5 ? 1 : 0;
        }
      }

      // Stuck handling
      const moved = Math.hypot(me.x - lastX, me.y - lastY);
      lastX = me.x; lastY = me.y;
      if (stuckTicks > 0) { stuckTicks--; move = -1; turn = 1; }
      else if (move === 1 && moved < 0.3) { slowCount++; if (slowCount > 20) { stuckTicks = 14; slowCount = 0; } }
      else slowCount = 0;

      // Danger check
      if (threats.length > 0) {
        const planRes = simPlan(W, near, me, [[H, move, turn]], threats);
        if (planRes.hit <= H || planRes.clear < 4) {
          let bestS = (planRes.hit > H ? 1e6 : planRes.hit * 1000) + Math.min(planRes.clear, 40) * 10 + 8;
          let bm = move, bt = turn;
          for (let ci = 0; ci < CANDS.length; ci++) {
            const pl = CANDS[ci];
            const r = simPlan(W, near, me, pl, threats);
            let sim = 0;
            if (pl[0][1] === move) sim += 3;
            if (Math.sign(pl[0][2]) === Math.sign(turn)) sim += 2;
            const s = (r.hit > H ? 1e6 : r.hit * 1000) + Math.min(r.clear, 40) * 10 + sim;
            if (s > bestS) { bestS = s; bm = pl[0][1]; bt = pl[0][2]; }
          }
          move = bm; turn = bt;
        }
      }

      // Shoot check
      if (enAlive && !pendingHit && (me.activeBullets | 0) < 5 && me.shootCooldown - DT <= 1e-9) {
        const nA = normA(me.angle + turn * TURN * DT);
        const sp = move > 0 ? FS : move < 0 ? -RS : 0;
        const nx = me.x + Math.cos(nA) * sp * DT, ny = me.y + Math.sin(nA) * sp * DT;
        const E = { x: en.x, y: en.y, vx: en.vx || 0, vy: en.vy || 0 };
        const d = evalShot(W, nx, ny, nA, E, 5, 1500, TR + BR - 1, nx, ny);
        if (d >= 0) out.shoot = true;
      }

      out.forward = move > 0;
      out.backward = move < 0;
      out.turn = clamp(turn, -1, 1);
      out.turnRight = turn > 0.01;
      out.turnLeft = turn < -0.01;
      return out;
    }

    return {
      decide(state, helpers) {
        const out = { forward: false, backward: false, turnLeft: false, turnRight: false, turn: 0, shoot: false };
        try {
          return think(state, out);
        } catch (e) {
          return { forward: false, backward: false, turnLeft: false, turnRight: false, turn: 0, shoot: false };
        }
      },
    };
  },
};