const TR = 13, BS = 245, TS = 3.3, DT = 1 / 60, FWD = 135, REV = 95;

function norm(a) { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; }

function interSeg(ox, oy, dx, dy, invDx, invDy, w, pad) {
  let minX, maxX, minY, maxY;
  if (w.orientation === 'H') { minX = w.x1 - pad; maxX = w.x2 + pad; minY = w.y1 - pad; maxY = w.y1 + pad; }
  else { minX = w.x1 - pad; maxX = w.x1 + pad; minY = w.y1 - pad; maxY = w.y2 + pad; }
  if (dx >= 0 ? (ox > maxX || ox + dx < minX) : (ox < minX || ox + dx > maxX)) return null;
  if (dy >= 0 ? (oy > maxY || oy + dy < minY) : (oy < minY || oy + dy > maxY)) return null;
  let tMin = 0, tMax = 1, nx0 = 0, ny0 = 0;
  if (invDx === 0) { if (ox < minX || ox > maxX) return null; }
  else {
    let t1 = (minX - ox) * invDx, t2 = (maxX - ox) * invDx, nx = -1;
    if (t1 > t2) { const t = t1; t1 = t2; t2 = t; nx = 1; }
    if (t1 > tMin) { tMin = t1; nx0 = nx; ny0 = 0; }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }
  if (invDy === 0) { if (oy < minY || oy > maxY) return null; }
  else {
    let t1 = (minY - oy) * invDy, t2 = (maxY - oy) * invDy, ny = -1;
    if (t1 > t2) { const t = t1; t1 = t2; t2 = t; ny = 1; }
    if (t1 > tMin) { tMin = t1; nx0 = 0; ny0 = ny; }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }
  if (tMin <= 1e-7 || tMin > 1) return null;
  if (dx * nx0 + dy * ny0 >= 0) return null;
  return { t: tMin, nx: nx0, ny: ny0 };
}

function stepBullet(b, walls, wt) {
  let rem = DT; const pad = b.radius + wt * 0.5;
  for (let it = 0; it < 5 && rem > 1e-6; it++) {
    const dx = b.vx * rem, dy = b.vy * rem;
    const ix = Math.abs(dx) < 1e-9 ? 0 : 1 / dx, iy = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;
    let best = null;
    for (let i = 0; i < walls.length; i++) {
      const h = interSeg(b.x, b.y, dx, dy, ix, iy, walls[i], pad);
      if (h && (!best || h.t < best.t)) best = h;
    }
    if (!best) { b.x += dx; b.y += dy; break; }
    b.x += dx * Math.max(0, best.t - 1e-4); b.y += dy * Math.max(0, best.t - 1e-4);
    if (best.nx !== 0) b.vx = -b.vx;
    if (best.ny !== 0) b.vy = -b.vy;
    b.bounces++;
    rem *= Math.max(0, 1 - best.t);
  }
}

function resolve(x, y, r, walls, wt) {
  const md = r + wt * 0.5;
  for (let p = 0; p < 3; p++) {
    let any = false;
    for (let i = 0; i < walls.length; i++) {
      const w = walls[i];
      const dx0 = w.x2 - w.x1, dy0 = w.y2 - w.y1;
      const l2 = dx0 * dx0 + dy0 * dy0;
      let t = l2 < 1e-9 ? 0 : ((x - w.x1) * dx0 + (y - w.y1) * dy0) / l2;
      t = t < 0 ? 0 : t > 1 ? 1 : t;
      const cx = w.x1 + t * dx0, cy = w.y1 + t * dy0;
      const ddx = x - cx, ddy = y - cy, d = Math.hypot(ddx, ddy);
      if (d < md) {
        any = true;
        if (d > 1e-6) { x += ddx / d * (md - d); y += ddy / d * (md - d); }
        else if (w.orientation === 'H') y += md; else x += md;
      }
    }
    if (!any) break;
  }
  return [x, y];
}

const H = 54;

export default {
  id: 'llm_v2_t1_d',
  name: 'LLM Bot (llm_v2_t1_d)',
  author: 'anonymous-llm',
  create() {
    let lastPathTick = -100, path = null;
    return {
      decide(state, helpers) {
        const me = state.self, en = state.enemy, maze = state.maze;
        const walls = maze.walls, wt = maze.wallThickness;
        if (!me.alive) return {};
        const myId = me.id;

        const mkTraj = (x, y, vx, vy, radius, bounces, age, life, owner) => {
          const b = { x, y, vx, vy, radius, bounces };
          const arr = new Float32Array(H * 3);
          for (let k = 0; k < H; k++) {
            age += DT;
            if (age >= life) break;
            stepBullet(b, walls, wt);
            const act = owner !== myId || age >= 0.14 || b.bounces > 0;
            arr[k * 3] = b.x; arr[k * 3 + 1] = b.y; arr[k * 3 + 2] = act ? b.radius : 0;
          }
          return arr;
        };

        const traj = [];
        for (const b0 of state.bullets) {
          traj.push(mkTraj(b0.x, b0.y, b0.vx, b0.vy, b0.radius, b0.bounces, b0.age, b0.age + b0.remainingLife, b0.owner));
        }
        // virtual enemy shots (anticipation)
        const soft = [];
        if (en.alive) {
          for (const da of [-0.07, 0, 0.07]) {
            const a = en.angle + da;
            let mx = en.x + Math.cos(a) * 20, my = en.y + Math.sin(a) * 20;
            if (!helpers.hasLineOfSight(maze, en.x, en.y, mx, my, 2.5)) { mx = en.x + Math.cos(a) * 7.8; my = en.y + Math.sin(a) * 7.8; }
            soft.push(mkTraj(mx, my, Math.cos(a) * BS, Math.sin(a) * BS, 3.5, 0, 0, 8.5, en.id));
          }
        }

        function simAction(turn, move, holdTicks) {
          let x = me.x, y = me.y, a = me.angle;
          let minClear = 1e9, softHit = H + 1;
          for (let k = 0; k < H; k++) {
            const tn = k < holdTicks ? turn : 0, mv = k < holdTicks ? move : 0;
            a += tn * TS * DT;
            const sp = mv > 0 ? FWD : mv < 0 ? -REV : 0;
            if (sp !== 0) { const r = resolve(x + Math.cos(a) * sp * DT, y + Math.sin(a) * sp * DT, TR, walls, wt); x = r[0]; y = r[1]; }
            for (const arr of traj) {
              const br = arr[k * 3 + 2];
              if (br === 0) continue;
              const d = Math.hypot(arr[k * 3] - x, arr[k * 3 + 1] - y) - TR - br;
              if (d < 1.5) return { hit: k, clear: d, softHit };
              const w = d / (1 + k * 0.08);
              if (w < minClear) minClear = w;
            }
            if (softHit > H) {
              for (const arr of soft) {
                const br = arr[k * 3 + 2];
                if (br === 0) continue;
                const d = Math.hypot(arr[k * 3] - x, arr[k * 3 + 1] - y) - TR - br;
                if (d < 1) { softHit = k; break; }
              }
            }
          }
          return { hit: H + 1, clear: minClear, softHit };
        }

        // ---- aim solutions ----
        let aim = null;
        const tgts = en.alive ? [
          { id: 'e', x: en.x, y: en.y, radius: TR - 2 },
          { id: 's', x: me.x, y: me.y, radius: TR + 1, ignoreFirstBounce: true },
        ] : [];
        const trace = (ox, oy, a, nb) => helpers.traceRay(maze, ox, oy, a, { maxDist: 900, maxBounces: nb, bulletRadius: 3.5, targets: tgts });
        const muzzle = (x, y, a) => {
          const mx = x + Math.cos(a) * 20, my = y + Math.sin(a) * 20;
          if (!helpers.hasLineOfSight(maze, x, y, mx, my, 2.5)) return [x + Math.cos(a) * TR * 0.6, y + Math.sin(a) * TR * 0.6];
          return [mx, my];
        };
        if (en.alive) {
          const N = 120;
          const hits = new Array(N);
          for (let i = 0; i < N; i++) {
            const a = -Math.PI + (i + 0.5) * 2 * Math.PI / N;
            const r = trace(me.x, me.y, a, 3);
            hits[i] = !!(r.hitTarget && r.hitTarget.id === 'e');
          }
          let start = -1;
          for (let i = 0; i < N; i++) if (!hits[i]) { start = i; break; }
          const cands = [];
          if (start === -1) cands.push({ a: Math.atan2(en.y - me.y, en.x - me.x), w: N });
          else {
            let i = 0;
            while (i < N) {
              const idx = (start + i) % N;
              if (hits[idx]) {
                let j = i; while (j < N && hits[(start + j) % N]) j++;
                const mid = start + (i + j - 1) / 2;
                const a = -Math.PI + (mid + 0.5) * 2 * Math.PI / N;
                cands.push({ a: norm(a), w: j - i });
                i = j;
              } else i++;
            }
          }
          if (helpers.hasLineOfSight(maze, me.x, me.y, en.x, en.y, 3.5)) {
            cands.push({ a: Math.atan2(en.y - me.y, en.x - me.x), w: 3, direct: true });
          }
          let best = null, bc = 1e9;
          for (const c of cands) {
            const m = muzzle(me.x, me.y, c.a);
            const r = trace(m[0], m[1], c.a, 3);
            if (!r.hitTarget || r.hitTarget.id !== 'e') continue;
            const cost = Math.abs(norm(c.a - me.angle)) / TS + r.hitTarget.dist / BS + r.hitTarget.bounces * 0.12 - Math.min(c.w, 4) * 0.03;
            if (cost < bc) { bc = cost; best = { a: c.a, cost, dist: r.hitTarget.dist, b: r.hitTarget.bounces }; }
          }
          aim = best;
        }

        // ---- desired control ----
        let dTurn = 0, dMove = 0;
        const turnTo = (a) => { const d = norm(a - me.angle); return Math.max(-1, Math.min(1, d / (TS * DT))); };
        if (aim && aim.cost < 2.2) {
          dTurn = turnTo(aim.a);
        } else if (en.alive) {
          if (!path || state.tick - lastPathTick > 15) { path = helpers.findMazePath(maze, me.x, me.y, en.x, en.y); lastPathTick = state.tick; }
          while (path && path.length > 1 && Math.hypot(path[0].x - me.x, path[0].y - me.y) < 10) path.shift();
          const wp = path && path[0];
          if (wp) {
            const a = Math.atan2(wp.y - me.y, wp.x - me.x);
            const d = norm(a - me.angle);
            dTurn = turnTo(a);
            dMove = Math.abs(d) < 0.5 ? 1 : 0;
            if (Math.hypot(en.x - me.x, en.y - me.y) < 60) dMove = 0;
          }
        }

        // ---- safety selection ----
        let turn = dTurn, move = dMove;
        const des = simAction(dTurn, dMove, H);
        if (des.hit <= H || des.clear < 6 || des.softHit <= 30) {
          let bestS = -1e9, bestA = null;
          const opts = [];
          for (const t of [-1, 0, 1]) for (const m of [-1, 0, 1]) { opts.push([t, m, H]); opts.push([t, m, 12]); }
          opts.push([dTurn, dMove, H]);
          for (const [t, m, hd] of opts) {
            const r = simAction(t, m, hd);
            let s = r.hit * 10 + Math.min(r.clear, 30) * 0.5;
            if (r.softHit <= H) s -= (H - r.softHit) * 0.6;
            if (t === dTurn) s += 0.5;
            if (m === dMove) s += 0.5;
            if (s > bestS) { bestS = s; bestA = [t, m]; }
          }
          turn = bestA[0]; move = bestA[1];
        }

        // ---- shoot ----
        let shoot = false;
        if (en.alive && me.canShoot) {
          const na = norm(me.angle + turn * TS * DT);
          const sp = move > 0 ? FWD : move < 0 ? -REV : 0;
          const nx = me.x + Math.cos(na) * sp * DT, ny = me.y + Math.sin(na) * sp * DT;
          const m = muzzle(nx, ny, na);
          const r = trace(m[0], m[1], na, 3);
          if (r.hitTarget && r.hitTarget.id === 'e') {
            if (r.hitTarget.bounces === 0 || me.activeBullets < 4) shoot = true;
          }
        }

        return { turn, forward: move > 0, backward: move < 0, shoot };
      },
    };
  },
};