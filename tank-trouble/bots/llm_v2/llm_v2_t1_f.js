const H = 36;
const DT = 1 / 60;

function norm(a) { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; }

function closestPt(px, py, x1, y1, x2, y2) {
  const dx = x2 - x1, dy = y2 - y1;
  const l = dx * dx + dy * dy;
  if (l < 1e-9) return { x: x1, y: y1 };
  const t = Math.max(0, Math.min(1, ((px - x1) * dx + (py - y1) * dy) / l));
  return { x: x1 + t * dx, y: y1 + t * dy };
}

function resolve(x, y, r, walls, wt) {
  const md = r + wt * 0.5;
  let cx = x, cy = y;
  for (let pass = 0; pass < 3; pass++) {
    let any = false;
    for (let i = 0; i < walls.length; i++) {
      const w = walls[i];
      const cp = closestPt(cx, cy, w.x1, w.y1, w.x2, w.y2);
      const dx = cx - cp.x, dy = cy - cp.y;
      const d = Math.hypot(dx, dy);
      if (d < md) {
        any = true;
        if (d > 1e-6) { const p = md - d; cx += dx / d * p; cy += dy / d * p; }
        else if (w.orientation === 'H') cy += md; else cx += md;
      }
    }
    if (!any) break;
  }
  return { x: cx, y: cy };
}

function rayWall(ox, oy, dx, dy, invDx, invDy, w, pad) {
  let minX, maxX, minY, maxY;
  if (w.orientation === 'H') { minX = w.x1 - pad; maxX = w.x2 + pad; minY = w.y1 - pad; maxY = w.y1 + pad; }
  else { minX = w.x1 - pad; maxX = w.x1 + pad; minY = w.y1 - pad; maxY = w.y2 + pad; }
  if (dx >= 0 ? (ox > maxX || ox + dx < minX) : (ox < minX || ox + dx > maxX)) return null;
  if (dy >= 0 ? (oy > maxY || oy + dy < minY) : (oy < minY || oy + dy > maxY)) return null;
  let tMin = 0, tMax = 1, nxx = 0, nyy = 0;
  if (invDx === 0) { if (ox < minX || ox > maxX) return null; }
  else {
    let t1 = (minX - ox) * invDx, t2 = (maxX - ox) * invDx, nx = -1;
    if (t1 > t2) { const t = t1; t1 = t2; t2 = t; nx = 1; }
    if (t1 > tMin) { tMin = t1; nxx = nx; nyy = 0; }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }
  if (invDy === 0) { if (oy < minY || oy > maxY) return null; }
  else {
    let t1 = (minY - oy) * invDy, t2 = (maxY - oy) * invDy, ny = -1;
    if (t1 > t2) { const t = t1; t1 = t2; t2 = t; ny = 1; }
    if (t1 > tMin) { tMin = t1; nxx = 0; nyy = ny; }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }
  if (tMin <= 1e-7 || tMin > 1) return null;
  if (dx * nxx + dy * nyy >= 0) return null;
  return { t: tMin, nx: nxx, ny: nyy };
}

function stepBullet(b, walls, pad) {
  let rem = DT;
  for (let it = 0; it < 5 && rem > 1e-6; it++) {
    const dx = b.vx * rem, dy = b.vy * rem;
    const iX = Math.abs(dx) < 1e-9 ? 0 : 1 / dx;
    const iY = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;
    let best = null;
    for (let i = 0; i < walls.length; i++) {
      const h = rayWall(b.x, b.y, dx, dy, iX, iY, walls[i], pad);
      if (h && (!best || h.t < best.t)) best = h;
    }
    if (!best) { b.x += dx; b.y += dy; break; }
    b.x += dx * Math.max(0, best.t - 1e-4);
    b.y += dy * Math.max(0, best.t - 1e-4);
    if (best.nx !== 0) b.vx = -b.vx;
    if (best.ny !== 0) b.vy = -b.vy;
    b.bounces++;
    rem *= Math.max(0, 1 - best.t);
  }
}

function segCircle(x1, y1, x2, y2, cx, cy, r) {
  const dx = x2 - x1, dy = y2 - y1, fx = x1 - cx, fy = y1 - cy;
  const a = dx * dx + dy * dy;
  if (a < 1e-9) return fx * fx + fy * fy <= r * r;
  const b = 2 * (fx * dx + fy * dy), c = fx * fx + fy * fy - r * r;
  let disc = b * b - 4 * a * c;
  if (disc < 0) return false;
  disc = Math.sqrt(disc);
  const t1 = (-b - disc) / (2 * a), t2 = (-b + disc) / (2 * a);
  return (t1 >= 0 && t1 <= 1) || (t2 >= 0 && t2 <= 1);
}

function nearWalls(walls, x, y, rad) {
  const out = [];
  for (let i = 0; i < walls.length; i++) {
    const w = walls[i];
    const minX = Math.min(w.x1, w.x2) - rad, maxX = Math.max(w.x1, w.x2) + rad;
    const minY = Math.min(w.y1, w.y2) - rad, maxY = Math.max(w.y1, w.y2) + rad;
    if (x >= minX && x <= maxX && y >= minY && y <= maxY) out.push(w);
  }
  return out;
}

export default {
  id: 'llm_v2_t1_f',
  name: 'LLM Bot (llm_v2_t1_f)',
  author: 'anonymous-llm',
  create() {
    let cache = { tick: -100, angs: [] };
    let lastPos = null, stuck = 0, unstick = 0;
    return {
      decide(state, h) {
        const S = state.self, E = state.enemy, maze = state.maze;
        if (!S.alive) return {};
        const walls = maze.walls, wt = maze.wallThickness;
        const cfg = state.config;
        const dEnemy = Math.hypot(E.x - S.x, E.y - S.y);

        // ---- bullet trajectories
        const trajs = [];
        for (const b of state.bullets) {
          if (Math.hypot(b.x - S.x, b.y - S.y) > 270) continue;
          const lw = nearWalls(walls, b.x, b.y, H * 4.4 + b.radius + wt);
          const pad = b.radius + wt * 0.5;
          const sim = { x: b.x, y: b.y, vx: b.vx, vy: b.vy, radius: b.radius, bounces: b.bounces };
          const pts = [{ x: b.x, y: b.y, ok: true }];
          for (let k = 1; k <= H; k++) {
            const age = b.age + k * DT;
            if (age >= b.age + b.remainingLife) break;
            stepBullet(sim, lw, pad);
            const can = b.owner !== S.id || age >= cfg.selfSafeTime || sim.bounces > 0;
            pts.push({ x: sim.x, y: sim.y, ok: can });
          }
          trajs.push({ pts, r: b.radius });
        }

        // ---- candidate actions
        const lwT = nearWalls(walls, S.x, S.y, 100);
        const cands = [];
        for (const mv of [1, 0, -1]) {
          for (const tn of [-1, 0, 1]) {
            let x = S.x, y = S.y, a = S.angle;
            const pos = [];
            for (let k = 1; k <= H; k++) {
              a = norm(a + tn * cfg.turnSpeed * DT);
              const sp = mv > 0 ? cfg.forwardSpeed : mv < 0 ? -cfg.reverseSpeed : 0;
              const r = resolve(x + Math.cos(a) * sp * DT, y + Math.sin(a) * sp * DT, S.radius, lwT, wt);
              x = r.x; y = r.y;
              pos.push({ x, y });
            }
            let danger = 0;
            for (const tr of trajs) {
              for (let k = 1; k < tr.pts.length; k++) {
                const p0 = tr.pts[k - 1], p1 = tr.pts[k];
                if (!p1.ok) continue;
                if (segCircle(p0.x, p0.y, p1.x, p1.y, pos[k - 1].x, pos[k - 1].y, S.radius + tr.r + 2.5)) {
                  danger += 1 + 2 * (H - k) / H;
                  break;
                }
              }
            }
            cands.push({ mv, tn, danger, a, x, y });
          }
        }

        // ---- aiming
        const tgtsFor = (ex, ey, extra) => {
          const t = [{ id: E.id, x: ex, y: ey, radius: E.radius }, { id: S.id, x: S.x, y: S.y, radius: S.radius, ignoreFirstBounce: true }];
          if (extra) t.push({ id: E.id, x: extra.x, y: extra.y, radius: E.radius });
          return t;
        };
        const los = h.hasLineOfSight(maze, S.x, S.y, E.x, E.y, 4);
        const tl = dEnemy / cfg.bulletSpeed;
        const lead = { x: E.x + E.vx * tl * 0.8, y: E.y + E.vy * tl * 0.8 };
        let directAng = Math.atan2(E.y - S.y, E.x - S.x);
        if (los && h.hasLineOfSight(maze, S.x, S.y, lead.x, lead.y, 4)) directAng = Math.atan2(lead.y - S.y, lead.x - S.x);

        if (state.tick - cache.tick >= 3) {
          cache.tick = state.tick;
          cache.angs = [];
          if (!los) {
            const N = 180;
            for (let i = 0; i < N; i++) {
              const ang = -Math.PI + (i + 0.5) * 2 * Math.PI / N;
              const sx = S.x + Math.cos(ang) * 20, sy = S.y + Math.sin(ang) * 20;
              const r = h.traceRay(maze, sx, sy, ang, { maxDist: 800, maxBounces: 3, bulletRadius: 3.5, targets: tgtsFor(E.x, E.y) });
              if (r.hitTarget && r.hitTarget.id === E.id) cache.angs.push({ ang, b: r.hitTarget.bounces });
            }
          }
        }
        let aimAng = null, aimType = 'none';
        if (los) { aimAng = directAng; aimType = 'direct'; }
        else {
          let bc = 1e9;
          for (const c of cache.angs) {
            const cost = Math.abs(norm(c.ang - S.angle)) + 0.3 * c.b;
            if (cost < bc) { bc = cost; aimAng = c.ang; }
          }
          if (aimAng !== null) aimType = 'bounce';
        }

        // ---- navigation target
        let navAng;
        if (aimAng !== null && aimType === 'direct') navAng = aimAng;
        else {
          const path = h.findMazePath(maze, S.x, S.y, E.x, E.y);
          let wp = path[0];
          if (wp && Math.hypot(wp.x - S.x, wp.y - S.y) < 8 && path.length > 1) wp = path[1];
          navAng = wp ? Math.atan2(wp.y - S.y, wp.x - S.x) : directAng;
        }
        let turnTarget = navAng;
        let moveDesire = 1;
        if (aimType === 'direct') {
          turnTarget = aimAng;
          moveDesire = (Math.abs(norm(aimAng - S.angle)) < 0.12 && dEnemy < 320) ? 0 : (dEnemy > 140 ? 1 : 0);
        } else if (aimType === 'bounce') {
          turnTarget = aimAng;
          moveDesire = Math.abs(norm(aimAng - S.angle)) < 0.15 ? 0 : 0;
        } else {
          const e = Math.abs(norm(navAng - S.angle));
          moveDesire = e < 0.9 ? 1 : 0;
        }

        // unstick
        if (lastPos && Math.hypot(S.x - lastPos.x, S.y - lastPos.y) < 0.3 && moveDesire > 0) stuck++; else stuck = 0;
        lastPos = { x: S.x, y: S.y };
        if (stuck > 25) { unstick = 30; stuck = 0; }

        // ---- choose
        let best = null, bs = -1e18;
        for (const c of cands) {
          const err = Math.abs(norm(turnTarget - c.a));
          let pref = -2.5 * err;
          if (moveDesire > 0) pref += 0.6 * c.mv; else pref -= 0.25 * Math.abs(c.mv);
          if (unstick > 0) pref = -c.mv * 1.0 + (c.tn === 1 ? 0.3 : 0);
          const score = pref - 40 * c.danger;
          if (score > bs) { bs = score; best = c; }
        }
        if (unstick > 0) unstick--;

        // ---- shooting
        let shoot = false;
        if (S.canShoot) {
          const sx = S.x + Math.cos(S.angle) * 20, sy = S.y + Math.sin(S.angle) * 20;
          const r = h.traceRay(maze, sx, sy, S.angle, { maxDist: 800, maxBounces: 3, bulletRadius: 3.5, targets: tgtsFor(E.x, E.y, lead) });
          if (r.hitTarget && r.hitTarget.id === E.id && (r.hitTarget.bounces === 0 || S.activeBullets < 4)) shoot = true;
        }

        return {
          turn: best.tn,
          forward: best.mv > 0,
          backward: best.mv < 0,
          shoot,
        };
      },
    };
  },
};