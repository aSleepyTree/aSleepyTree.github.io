// Pro · 几何大师 — Mirror-reflection ricochet sniper, multi-bounce DWA threat shield, & corner tactician.
export default {
  id: 'pro_tactician',
  name: 'LLM Bot (pro_tactician)',
  author: 'anonymous-llm',
  description: '镜像几何精确反弹狙击 + 多段子弹时空推演闪避 + 切角控距与道具抢占。',
  create() {
    let lastTick = -1, fireCd = 0, cachedShot = null, prevEnemyAng = 0;
    let stuckT = 0, unstickT = 0, noSmoothT = 0, aimHoldT = 0, lastX = 0, lastY = 0;
    return {
      decide(state, helpers) {
        const { self, enemy, maze, powerups, config, dt } = state, debugLines = [];
        const cmd = { forward: false, backward: false, turnLeft: false, turnRight: false, shoot: false, debugLines };
        if (!self.alive) return cmd;
        if (state.tick <= lastTick) {
          fireCd = 0; cachedShot = null; stuckT = 0; unstickT = 0; noSmoothT = 0; aimHoldT = 0; prevEnemyAng = enemy.angle;
        }
        lastTick = state.tick; fireCd = Math.max(0, fireCd - dt); unstickT = Math.max(0, unstickT - 1); noSmoothT = Math.max(0, noSmoothT - 1);
        const moved = Math.hypot(self.x - lastX, self.y - lastY);
        stuckT = state.tick > 2 && moved < 0.25 && Math.hypot(self.vx, self.vy) > 20 ? stuckT + 1 : 0;
        if (stuckT >= 10) { unstickT = 18; noSmoothT = 40; stuckT = 0; }
        lastX = self.x; lastY = self.y;
        const enemyOmega = helpers.angleDiff(prevEnemyAng, enemy.angle) / dt; prevEnemyAng = enemy.angle;
        const maxTurn = config.turnSpeed * dt, walls = nearWalls(maze.walls, self.x, self.y, 135);
        const tracks = buildTracks(state, helpers, debugLines), enemyLOS = enemy.alive && helpers.hasLineOfSight(maze, self.x, self.y, enemy.x, enemy.y, 4);
        const dEnemy = enemy.alive ? helpers.dist(self.x, self.y, enemy.x, enemy.y) : 999;
        const rollouts = evalRollouts(state, tracks, walls, enemyLOS), stay = rollouts[4];

        if (enemy.alive) {
          if (state.tick % 2 === 1 || !cachedShot || self.weapon === 'laser') cachedShot = findBestShot(state, helpers, enemyOmega);
          else {
            const rc = checkShot(state, cachedShot.angle, self.weapon === 'laser' ? 5 : 2, helpers, 0.85, false, self.x, self.y, enemyOmega);
            cachedShot = rc.hitsEnemy && !rc.hitsSelf && isShotSafe(state, self.x, self.y, cachedShot.angle, rc, helpers) ? { angle: cachedShot.angle, ...rc } : findBestShot(state, helpers, enemyOmega);
          }
        } else cachedShot = null;

        if (stay.hitTime < 0.85 || stay.minMargin < 7.5) {
          aimHoldT = 0;
          const bestR = bestRollout(rollouts, rolloutScore);
          applyCmd(cmd, bestR.move, bestR.turn);
          debugLines.push({ x1: self.x, y1: self.y, x2: bestR.endX, y2: bestR.endY, color: 'rgba(234,88,12,0.85)' });
          tryShoot(state, cmd, bestR.move, bestR.turn, maxTurn, helpers, true, () => { fireCd = 0.24; }, debugLines);
          return cmd;
        }

        const goal = selectGoal(state, helpers, enemyLOS, dEnemy, powerups);
        const needPow = goal !== enemy && (goal.type === 'laser' || !cachedShot || cachedShot.bounces > 0);
        if (cachedShot && aimHoldT < 45 && !needPow) {
          aimHoldT++; pushPoly(debugLines, cachedShot.points, 'rgba(37,99,235,0.55)');
          const diff = helpers.angleDiff(self.angle, cachedShot.angle), turnRate = clamp(diff / maxTurn, -1, 1);
          const eAim = Math.abs(helpers.angleDiff(enemy.angle, Math.atan2(self.y - enemy.y, self.x - enemy.x)));
          let wantMove = 0;
          if (enemyLOS && dEnemy < 115) wantMove = -1;
          else if (enemyLOS && eAim < 0.34 && dEnemy < 330) wantMove = Math.abs(diff) < 0.55 ? -1 : 1;
          else if (!enemyLOS && cachedShot.bounces === 1 && dEnemy < 280) wantMove = stay.wallClear < 13 ? 1 : 0;
          else if (Math.abs(diff) > 0.5 && dEnemy > 210) wantMove = 1;
          const safeMove = pickSafeMove(rollouts, wantMove, turnRate >= 0.05 ? 1 : turnRate <= -0.05 ? -1 : 0);
          applyCmd(cmd, safeMove, turnRate);
          if (self.canShoot && fireCd <= 0 && shouldFire(state, cachedShot, diff)) {
            tryShoot(state, cmd, safeMove, turnRate, maxTurn, helpers, false, (v) => { fireCd = getCd(state, v); aimHoldT = 0; }, debugLines);
          }
          return cmd;
        }
        aimHoldT = 0;

        const path = helpers.findMazePath(maze, self.x, self.y, goal.x, goal.y);
        let wp = noSmoothT > 0 ? (path.length > 1 && helpers.dist(self.x, self.y, path[0].x, path[0].y) < 20 ? path[1] : path[0]) : smoothWp(maze, self.x, self.y, path, helpers);
        const cc = { x: (Math.floor(self.x / maze.cellSize) + 0.5) * maze.cellSize, y: (Math.floor(self.y / maze.cellSize) + 0.5) * maze.cellSize };
        if (!canPass(maze, self.x, self.y, wp.x, wp.y, helpers) && helpers.dist(self.x, self.y, cc.x, cc.y) > 10) wp = cc;
        const desiredAng = Math.atan2(wp.y - self.y, wp.x - self.x);
        debugLines.push({ x1: self.x, y1: self.y, x2: wp.x, y2: wp.y, color: 'rgba(147,51,234,0.45)' });
        const steer = pickSafeNav(state, rollouts, desiredAng, helpers, unstickT > 0);
        applyCmd(cmd, steer.move, steer.turn);
        if (enemy.alive && self.canShoot && fireCd <= 0) tryShoot(state, cmd, steer.move, steer.turn, maxTurn, helpers, false, (v) => { fireCd = getCd(state, v); }, debugLines);
        return cmd;
      },
    };
  },
};

const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);
const moveSpd = (m, c) => (m > 0 ? c.forwardSpeed : m < 0 ? -c.reverseSpeed : 0);
const applyCmd = (cmd, m, t) => { cmd.forward = m > 0; cmd.backward = m < 0; cmd.turn = clamp(t, -1, 1); cmd.turnRight = t > 0.02; cmd.turnLeft = t < -0.02; };
function bestRollout(rollouts, fn) { let b = rollouts[0], bs = fn(b); for (let i = 1; i < rollouts.length; i++) { const s = fn(rollouts[i]); if (s > bs) { bs = s; b = rollouts[i]; } } return b; }
function tryShoot(state, cmd, move, turn, maxTurn, helpers, oppOnly, onFire, debugLines) {
  const { self, config, dt } = state; if (!self.canShoot) return;
  const nAng = helpers.normalizeAngle(self.angle + clamp(turn, -1, 1) * maxTurn);
  const nx = self.x + Math.cos(nAng) * moveSpd(move, config) * dt, ny = self.y + Math.sin(nAng) * moveSpd(move, config) * dt;
  const v = checkShot(state, nAng, self.weapon === 'laser' ? 5 : oppOnly ? 1 : 2, helpers, 0.85, oppOnly, nx, ny, 0);
  if (v.hitsEnemy && !v.hitsSelf && isShotSafe(state, nx, ny, nAng, v, helpers)) { cmd.shoot = true; onFire(v); pushPoly(debugLines, v.points, 'rgba(22,163,74,0.9)'); }
}
function nearWalls(walls, x, y, pad) {
  const out = [];
  for (let i = 0; i < walls.length; i++) { const w = walls[i]; if (Math.max(w.x1, w.x2) + pad >= x && Math.min(w.x1, w.x2) - pad <= x && Math.max(w.y1, w.y2) + pad >= y && Math.min(w.y1, w.y2) - pad <= y) out.push(w); }
  return out;
}
function stepTankSim(x, y, ang, move, turn, dt, walls, halfT, rad) {
  const nAng = ang + turn * 3.3 * dt, spd = move > 0 ? 135 : move < 0 ? -95 : 0, minDist = rad + halfT;
  let cx = x + Math.cos(nAng) * spd * dt, cy = y + Math.sin(nAng) * spd * dt, wallClear = 99;
  for (let p = 0; p < 2; p++) for (let i = 0; i < walls.length; i++) {
    const w = walls[i], dx = w.x2 - w.x1, dy = w.y2 - w.y1, l2 = dx * dx + dy * dy;
    const t = l2 < 1e-6 ? 0 : clamp(((cx - w.x1) * dx + (cy - w.y1) * dy) / l2, 0, 1);
    const ox = cx - (w.x1 + t * dx), oy = cy - (w.y1 + t * dy), d = Math.hypot(ox, oy);
    if (d - minDist < wallClear) wallClear = d - minDist;
    if (d < minDist && d > 1e-6) { const push = minDist - d; cx += (ox / d) * push; cy += (oy / d) * push; }
  }
  return { x: cx, y: cy, ang: nAng, wallClear };
}
function buildTracks(state, helpers, debugLines) {
  const { self, enemy, maze, bullets, config } = state, tracks = [];
  for (const b of bullets) {
    const spd = Math.hypot(b.vx, b.vy); if (spd < 1) continue;
    const horizon = Math.min(b.remainingLife, b.kind === 'gatling' ? 1.15 : 1.45);
    const ray = helpers.traceRay(maze, b.x, b.y, Math.atan2(b.vy, b.vx), { maxDist: spd * horizon, maxBounces: 7, bulletRadius: b.radius });
    const segs = [];
    for (let i = 0, tCur = 0; i < ray.points.length - 1; i++) {
      const p1 = ray.points[i], p2 = ray.points[i + 1], dtS = Math.hypot(p2.x - p1.x, p2.y - p1.y) / spd;
      segs.push({ x1: p1.x, y1: p1.y, x2: p2.x, y2: p2.y, t0: tCur, t1: tCur + dtS, lethalFrom: b.owner === self.id && b.bounces === 0 && i === 0 ? Math.max(0, config.selfSafeTime - b.age) : 0 });
      tCur += dtS;
    }
    if (segs.length > 0) {
      const endPt = ray.points[ray.points.length - 1];
      tracks.push({ segs, r: b.radius, fragAt: b.kind === 'frag' && b.remainingLife <= horizon ? { x: endPt.x, y: endPt.y, t: b.remainingLife } : null });
      if (b.canHitSelf && (b.owner !== self.id || ptSegDist(self.x, self.y, segs[0].x1, segs[0].y1, segs[0].x2, segs[0].y2) < 90)) pushPoly(debugLines, ray.points, 'rgba(220,38,38,0.28)');
    }
  }
  if (enemy.alive && enemy.weapon === 'laser') {
    const lr = helpers.traceRay(maze, enemy.x, enemy.y, enemy.angle, { maxDist: 1100, maxBounces: 4, bulletRadius: 2.5 }), lSegs = [];
    for (let i = 0; i < lr.points.length - 1; i++) lSegs.push({ x1: lr.points[i].x, y1: lr.points[i].y, x2: lr.points[i + 1].x, y2: lr.points[i + 1].y, t0: 0, t1: 0.45, lethalFrom: 0 });
    if (lSegs.length > 0) tracks.push({ segs: lSegs, r: 4, isLaserHint: true });
  }
  return tracks;
}
const DWA_DT = [0.03, 0.03, 0.04, 0.06, 0.08, 0.09, 0.1, 0.11, 0.12, 0.13, 0.14];
const MANEUVERS = [[1,-1,4],[1,0,0],[1,1,4],[0,-1,11],[0,0,0],[0,1,11],[-1,-1,4],[-1,0,0],[-1,1,4],[1,-1,6],[1,1,6],[-1,-1,6]];
function evalRollouts(state, tracks, walls, enemyLOS) {
  const { self, enemy, maze } = state, halfT = maze.wallThickness * 0.5;
  return MANEUVERS.map(([move, turn, turnEnd]) => {
    let x = self.x, y = self.y, ang = self.angle, t = 0, hitTime = Infinity, minMargin = 999, penalty = 0, wallClear = 99;
    for (let s = 0; s < DWA_DT.length; s++) {
      const dtS = DWA_DT[s], tPrev = t; t += dtS;
      const nxt = stepTankSim(x, y, ang, move, s < turnEnd ? turn : 0, dtS, walls, halfT, self.radius);
      const mx = (x + nxt.x) * 0.5, my = (y + nxt.y) * 0.5; x = nxt.x; y = nxt.y; ang = nxt.ang; wallClear = nxt.wallClear;
      for (let ti = 0; ti < tracks.length; ti++) {
        const tr = tracks[ti]; if (tr.isLaserHint && s > 4) continue;
        for (let si = 0; si < tr.segs.length; si++) {
          const sg = tr.segs[si]; if (sg.t1 < tPrev - 0.02 || sg.t0 > t + 0.02 || t < sg.lethalFrom) continue;
          const lT = Math.max(1e-5, sg.t1 - sg.t0), u0 = clamp((tPrev - sg.t0) / lT, 0, 1), u1 = clamp((t - sg.t0) / lT, 0, 1);
          const d = ptSegDist(mx, my, sg.x1 + (sg.x2 - sg.x1) * u0, sg.y1 + (sg.y2 - sg.y1) * u0, sg.x1 + (sg.x2 - sg.x1) * u1, sg.y1 + (sg.y2 - sg.y1) * u1);
          const margin = d - (self.radius + tr.r);
          if (margin < minMargin) minMargin = margin;
          if (margin <= 2.5 && !tr.isLaserHint && hitTime === Infinity) hitTime = t;
          if (margin < 20) penalty += (20 - margin) * (tr.isLaserHint ? 2 : 8) / (0.15 + t);
        }
        if (tr.fragAt && Math.abs(t - tr.fragAt.t) < 0.22) { const df = Math.hypot(x - tr.fragAt.x, y - tr.fragAt.y) - 52; if (df < minMargin) minMargin = df; if (df < 0) penalty += (52 - df) * 5; }
      }
    }
    if (enemy.alive && enemyLOS) { const dE = Math.hypot(x - enemy.x, y - enemy.y); if (dE < 85) penalty += (85 - dE) * 0.45; }
    return { move, turn, hitTime, minMargin, penalty, wallClear, endX: x, endY: y, endAng: ang };
  });
}
const rolloutScore = (r) => (r.hitTime === Infinity ? 100000 : r.hitTime * 22000) + Math.min(26, r.minMargin) * 26 - r.penalty - (r.wallClear < 3 ? (3 - r.wallClear) * 28 : 0) + Math.min(18, r.wallClear) * 3 + Math.abs(r.move) * 4;
function pickSafeMove(rollouts, wantMove, turnSign) {
  const idxOf = (m, t) => (m === 1 ? 0 : m === 0 ? 3 : 6) + (t < 0 ? 0 : t === 0 ? 1 : 2);
  for (const m of wantMove === 0 ? [0, -1, 1] : [wantMove, 0, -wantMove]) { const r = rollouts[idxOf(m, turnSign)]; if (r.hitTime === Infinity && r.minMargin > 6) return m; }
  return bestRollout(rollouts, rolloutScore).move;
}
function predictEnemy(state, helpers, alpha, omega) {
  const { self, enemy, maze, config } = state; if (self.weapon === 'laser' || alpha === 0) return { x: enemy.x, y: enemy.y };
  const spdB = self.weapon === 'gatling' ? config.bulletSpeed * 1.15 : self.weapon === 'frag' ? config.bulletSpeed * 0.95 : config.bulletSpeed;
  const tFly = clamp(helpers.dist(self.x, self.y, enemy.x, enemy.y) / spdB, 0, 0.8), eSpd = Math.hypot(enemy.vx, enemy.vy);
  if (eSpd < 10) return { x: enemy.x, y: enemy.y };
  return helpers.traceRay(maze, enemy.x, enemy.y, Math.atan2(enemy.vy, enemy.vx), { maxDist: eSpd * tFly * alpha * (Math.abs(omega) > 1.3 ? 0.55 : 1), maxBounces: 0, bulletRadius: enemy.radius }).points.at(-1);
}
function checkShot(state, angle, maxB, helpers, leadAlpha, fast, sx = state.self.x, sy = state.self.y, omega = 0) {
  const { enemy, maze, config } = state, isL = state.self.weapon === 'laser', bRad = isL ? 2.5 : state.self.weapon === 'gatling' ? 2.6 : config.bulletRadius;
  const mx = sx + Math.cos(angle) * (config.turretLength + 2), my = sy + Math.sin(angle) * (config.turretLength + 2);
  if (!helpers.hasLineOfSight(maze, sx, sy, mx, my, 2.5)) return { hitsEnemy: false, hitsSelf: true, points: [] };
  const lead = fast ? { x: enemy.x, y: enemy.y } : predictEnemy(state, helpers, leadAlpha, omega);
  const res = helpers.traceRay(maze, mx, my, angle, { maxDist: isL ? 1580 : 780, maxBounces: maxB, bulletRadius: bRad, targets: [{ id: 'enemy', x: lead.x, y: lead.y, radius: enemy.radius * (isL ? 0.85 : 0.78) }, { id: 'self', x: sx, y: sy, radius: state.self.radius + (isL ? 1 : 8), ignoreFirstBounce: true }] });
  if (res.hitTarget?.id === 'enemy') {
    const fl = res.points.length >= 2 ? helpers.dist(res.points[0].x, res.points[0].y, res.points[1].x, res.points[1].y) : 999;
    if (res.hitTarget.bounces > 0 && fl < 22) return { hitsEnemy: false, hitsSelf: true, points: res.points };
    return { hitsEnemy: true, hitsSelf: false, bounces: res.hitTarget.bounces, dist: res.hitTarget.dist, points: res.points };
  }
  return { hitsEnemy: false, hitsSelf: res.hitTarget?.id === 'self', points: res.points };
}
function isShotSafe(state, sx, sy, angle, shot, helpers) {
  const { self, maze, config } = state; if (self.weapon === 'laser') return !shot.hitsSelf;
  const mx = sx + Math.cos(angle) * (config.turretLength + 2), my = sy + Math.sin(angle) * (config.turretLength + 2);
  if (self.weapon === 'gatling') {
    for (const off of [-0.14, 0.14]) {
      const r = helpers.traceRay(maze, mx, my, angle + off, { maxDist: 380, maxBounces: 2, bulletRadius: 2.6, targets: [{ id: 'self', x: sx, y: sy, radius: self.radius + 10, ignoreFirstBounce: true }] });
      const fl = r.points.length >= 2 ? helpers.dist(r.points[0].x, r.points[0].y, r.points[1].x, r.points[1].y) : 999;
      if (fl < 42 || r.hitTarget?.id === 'self') return false;
    }
    return true;
  }
  if (shot.bounces === 0 && shot.dist < 110) return true;
  return !helpers.traceRay(maze, mx, my, angle, { maxDist: 500, maxBounces: 4, bulletRadius: config.bulletRadius, targets: [{ id: 'self', x: sx, y: sy, radius: self.radius + 9, ignoreFirstBounce: true }, { id: 'selfF', x: sx + self.vx * 0.35, y: sy + self.vy * 0.35, radius: self.radius + 7, ignoreFirstBounce: true }] }).hitTarget;
}
function findBestShot(state, helpers, enemyOmega) {
  const { self, enemy, maze, config } = state, isL = self.weapon === 'laser', maxB = isL ? 5 : 2, pad = (isL ? 2.5 : config.bulletRadius) + maze.wallThickness * 0.5;
  const lead = predictEnemy(state, helpers, isL ? 0 : 0.85, enemyOmega);
  if (!isL) for (const a of [0.85, 0.35]) {
    const lp = predictEnemy(state, helpers, a, enemyOmega), da = Math.atan2(lp.y - self.y, lp.x - self.x);
    const dr = checkShot(state, da, 0, helpers, a, false, self.x, self.y, enemyOmega);
    if (dr.hitsEnemy && !dr.hitsSelf && isShotSafe(state, self.x, self.y, da, dr, helpers)) return { angle: da, ...dr };
  }
  const cands = new Set(), addA = (a) => cands.add(Math.round(helpers.normalizeAngle(a) * 1e4) / 1e4), hP = [], vP = [];
  addA(self.angle); addA(Math.atan2(lead.y - self.y, lead.x - self.x)); addA(Math.atan2(enemy.y - self.y, enemy.x - self.x));
  for (const w of maze.walls) {
    if (w.orientation === 'H') { const s = (self.y < w.y1 && lead.y < w.y1) ? -pad : (self.y > w.y1 && lead.y > w.y1) ? pad : 0; if (s) { const py = w.y1 + s; addA(Math.atan2(2 * py - lead.y - self.y, lead.x - self.x)); if (Math.abs(w.y1 - self.y) < 220) hP.push(py); } }
    else { const s = (self.x < w.x1 && lead.x < w.x1) ? -pad : (self.x > w.x1 && lead.x > w.x1) ? pad : 0; if (s) { const px = w.x1 + s; addA(Math.atan2(lead.y - self.y, 2 * px - lead.x - self.x)); if (Math.abs(w.x1 - self.x) < 220) vP.push(px); } }
  }
  for (let i = 0; i < hP.length && i < 6; i++) for (let j = 0; j < vP.length && j < 6; j++) addA(Math.atan2(2 * hP[i] - lead.y - self.y, 2 * vP[j] - lead.x - self.x));
  const sweepN = isL ? 112 : 60, baseA = Math.atan2(lead.y - self.y, lead.x - self.x);
  for (let i = 0; i < sweepN; i++) addA(baseA + (Math.PI * 2 * i) / sweepN);
  const hits = [];
  for (const ang of cands) {
    const res = checkShot(state, ang, maxB, helpers, 0.85, false, self.x, self.y, enemyOmega);
    if (res.hitsEnemy && !res.hitsSelf) hits.push({ sc: res.dist + res.bounces * (isL ? 35 : 135) + Math.abs(helpers.angleDiff(self.angle, ang)) * (isL ? 65 : 105), angle: ang, ...res });
  }
  hits.sort((a, b) => a.sc - b.sc);
  for (let i = 0; i < hits.length && i < 8; i++) if (isShotSafe(state, self.x, self.y, hits[i].angle, hits[i], helpers)) return hits[i];
  return null;
}
const shouldFire = (s, shot, diff) => Math.abs(diff) <= 0.055 && (s.self.weapon !== 'normal' || (s.self.activeBullets < 4 ? !(shot.bounces >= 2 && s.self.activeBullets >= 3) : shot.bounces <= 1 && shot.dist < 240));
const getCd = (s, shot) => s.self.weapon !== 'normal' ? 0.2 : shot.bounces === 0 && shot.dist < 220 ? 0.18 : shot.bounces === 0 ? 0.24 : shot.bounces === 1 ? 0.28 : 0.36;
function selectGoal(state, helpers, enemyLOS, dEnemy, powerups) {
  const { self, enemy, maze } = state;
  if (self.weapon !== 'normal' || powerups.length === 0 || (enemyLOS && dEnemy < 155)) return enemy;
  let bestP = null, bestScore = 540;
  for (const p of powerups) {
    let len = 0, px = self.x, py = self.y;
    for (const pt of helpers.findMazePath(maze, self.x, self.y, p.x, p.y)) { len += Math.hypot(pt.x - px, pt.y - py); px = pt.x; py = pt.y; }
    const bonus = p.type === 'laser' ? 210 : p.type === 'gatling' ? 105 : 65;
    if (len - bonus < bestScore) { bestScore = len - bonus; bestP = p; }
  }
  return bestP || enemy;
}
function canPass(maze, sx, sy, tx, ty, helpers) {
  const ang = Math.atan2(ty - sy, tx - sx) + Math.PI * 0.5, ox = Math.cos(ang) * 9, oy = Math.sin(ang) * 9;
  return helpers.hasLineOfSight(maze, sx, sy, tx, ty, 2.5) && helpers.hasLineOfSight(maze, sx + ox, sy + oy, tx + ox, ty + oy, 2.5) && helpers.hasLineOfSight(maze, sx - ox, sy - oy, tx - ox, ty - oy, 2.5);
}
function smoothWp(maze, sx, sy, path, helpers) {
  for (let i = path.length - 1; i >= 1; i--) if (canPass(maze, sx, sy, path[i].x, path[i].y, helpers)) return path[i];
  return path.length > 1 && helpers.dist(sx, sy, path[0].x, path[0].y) < 20 ? path[1] : path[0];
}
function pickSafeNav(state, rollouts, desiredAng, helpers, forceUnstick) {
  const { self } = state, diff = helpers.angleDiff(self.angle, desiredAng), revDiff = helpers.angleDiff(self.angle + Math.PI, desiredAng);
  let wantMove = 0, wantTurn = clamp(diff / 0.055, -1, 1);
  if (forceUnstick) { wantMove = -1; wantTurn = clamp(helpers.angleDiff(self.angle, desiredAng + 1.2) / 0.055, -1, 1); }
  else if (Math.abs(diff) > Math.PI * 0.65) { wantMove = Math.abs(revDiff) < 0.88 ? -1 : 0; wantTurn = clamp(revDiff / 0.055, -1, 1); }
  else if (Math.abs(diff) < 0.88) wantMove = 1;
  const idxOf = (m, t) => (m === 1 ? 0 : m === 0 ? 3 : 6) + (t < -0.1 ? 0 : t > 0.1 ? 2 : 1);
  const p = rollouts[idxOf(wantMove, wantTurn)];
  if (p.hitTime === Infinity && p.minMargin > 6) return { move: wantMove, turn: wantTurn };
  const b = bestRollout(rollouts, (r) => rolloutScore(r) + Math.cos(helpers.angleDiff(r.endAng, desiredAng)) * (r.move > 0 ? 40 : r.move < 0 ? -35 : 0));
  return { move: b.move, turn: b.turn };
}
function ptSegDist(px, py, x1, y1, x2, y2) {
  const dx = x2 - x1, dy = y2 - y1, l2 = dx * dx + dy * dy;
  if (l2 < 1e-6) return Math.hypot(px - x1, py - y1);
  return Math.hypot(px - (x1 + clamp(((px - x1) * dx + (py - y1) * dy) / l2, 0, 1) * dx), py - (y1 + clamp(((px - x1) * dx + (py - y1) * dy) / l2, 0, 1) * dy));
}
function pushPoly(debugLines, pts, color) { for (let i = 0; i < pts.length - 1; i++) debugLines.push({ x1: pts[i].x, y1: pts[i].y, x2: pts[i + 1].x, y2: pts[i + 1].y, color }); }
