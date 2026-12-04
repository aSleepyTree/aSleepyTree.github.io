const DT = 1 / 60;
const TANK_R = 13;
const BULLET_R = 3.5;
const BULLET_SPD = 380;
const BULLET_LIFE = 4.2;
const MAX_BULLETS = 8;
const FWD_SPD = 145;
const REV_SPD = -100;
const ACCEL = 450;
const BRAKE = 540;
const TURN_SPD = 3.4;
const TURN_ACCEL = 24.0;
const HIT_R = TANK_R + BULLET_R;
const SAFE_HIT_R = HIT_R + 3.5;
const TWO_PI = Math.PI * 2;

function normAngle(a) {
  a %= TWO_PI;
  if (a > Math.PI) a -= TWO_PI;
  else if (a < -Math.PI) a += TWO_PI;
  return a;
}

function angleDiff(from, to) {
  return normAngle(to - from);
}

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function distSqPointSeg(px, py, x1, y1, x2, y2) {
  const vx = x2 - x1;
  const vy = y2 - y1;
  const wx = px - x1;
  const wy = py - y1;
  const c1 = vx * wx + vy * wy;
  if (c1 <= 0) return wx * wx + wy * wy;
  const c2 = vx * vx + vy * vy;
  if (c2 <= c1) {
    const dx = px - x2;
    const dy = py - y2;
    return dx * dx + dy * dy;
  }
  const t = c1 / c2;
  const dx = px - (x1 + t * vx);
  const dy = py - (y1 + t * vy);
  return dx * dx + dy * dy;
}

// Continuous moving circle vs moving circle min distance squared on [0, dt]
function minDistSqMoving(x1, y1, vx1, vy1, x2, y2, vx2, vy2, dt) {
  const dx = x1 - x2;
  const dy = y1 - y2;
  const rvx = vx1 - vx2;
  const rvy = vy1 - vy2;
  const a = rvx * rvx + rvy * rvy;
  let t = 0;
  if (a > 1e-6) {
    t = -(dx * rvx + dy * rvy) / a;
    if (t < 0) t = 0;
    else if (t > dt) t = dt;
  }
  const cx = dx + rvx * t;
  const cy = dy + rvy * t;
  return cx * cx + cy * cy;
}

class MazeCache {
  constructor(maze) {
    this.cols = maze.cols;
    this.rows = maze.rows;
    this.cellSize = maze.cellSize || 72;
    this.wallThickness = maze.wallThickness || 5;
    this.halfW = this.wallThickness * 0.5;
    this.width = this.cols * this.cellSize;
    this.height = this.rows * this.cellSize;

    const rawWalls = maze.walls || [];
    this.walls = [];
    for (let i = 0; i < rawWalls.length; i++) {
      const w = rawWalls[i];
      const minX = Math.min(w.x1, w.x2);
      const maxX = Math.max(w.x1, w.x2);
      const minY = Math.min(w.y1, w.y2);
      const maxY = Math.max(w.y1, w.y2);
      const horiz = Math.abs(w.y1 - w.y2) <= Math.abs(w.x1 - w.x2);
      this.walls.push({
        x1: w.x1,
        y1: w.y1,
        x2: w.x2,
        y2: w.y2,
        minX,
        maxX,
        minY,
        maxY,
        horiz,
      });
    }

    // Spatial bucket grid for fast wall queries
    this.buckets = new Array(this.cols * this.rows);
    for (let i = 0; i < this.buckets.length; i++) this.buckets[i] = [];

    const pad = TANK_R + this.halfW + 4;
    for (let i = 0; i < this.walls.length; i++) {
      const w = this.walls[i];
      const c0 = clamp(Math.floor((w.minX - pad) / this.cellSize), 0, this.cols - 1);
      const c1 = clamp(Math.floor((w.maxX + pad) / this.cellSize), 0, this.cols - 1);
      const r0 = clamp(Math.floor((w.minY - pad) / this.cellSize), 0, this.rows - 1);
      const r1 = clamp(Math.floor((w.maxY + pad) / this.cellSize), 0, this.rows - 1);
      for (let r = r0; r <= r1; r++) {
        for (let c = c0; c <= c1; c++) {
          this.buckets[r * this.cols + c].push(w);
        }
      }
    }

    // Build cell connectivity graph for fast BFS
    this.adj = new Array(this.cols * this.rows);
    this.openDirs = new Uint8Array(this.cols * this.rows);
    for (let r = 0; r < this.rows; r++) {
      for (let c = 0; c < this.cols; c++) {
        const idx = r * this.cols + c;
        const list = [];
        const cx = (c + 0.5) * this.cellSize;
        const cy = (r + 0.5) * this.cellSize;
        let dirs = 0;
        if (r > 0 && !this.segmentBlocked(cx, cy, cx, cy - this.cellSize, 2)) {
          list.push((r - 1) * this.cols + c);
          dirs++;
        }
        if (r < this.rows - 1 && !this.segmentBlocked(cx, cy, cx, cy + this.cellSize, 2)) {
          list.push((r + 1) * this.cols + c);
          dirs++;
        }
        if (c > 0 && !this.segmentBlocked(cx, cy, cx - this.cellSize, cy, 2)) {
          list.push(r * this.cols + (c - 1));
          dirs++;
        }
        if (c < this.cols - 1 && !this.segmentBlocked(cx, cy, cx + this.cellSize, cy, 2)) {
          list.push(r * this.cols + (c + 1));
          dirs++;
        }
        this.adj[idx] = list;
        this.openDirs[idx] = dirs;
      }
    }

    // Precompute all-pairs cell BFS distance & next-step table
    const N = this.cols * this.rows;
    this.cellDist = new Int16Array(N * N);
    this.cellNext = new Int16Array(N * N);
    this.cellDist.fill(999);
    this.cellNext.fill(-1);
    const q = new Int16Array(N);

    for (let src = 0; src < N; src++) {
      const base = src * N;
      this.cellDist[base + src] = 0;
      this.cellNext[base + src] = src;
      let head = 0;
      let tail = 0;
      q[tail++] = src;
      while (head < tail) {
        const u = q[head++];
        const d = this.cellDist[base + u];
        const neighbors = this.adj[u];
        for (let i = 0; i < neighbors.length; i++) {
          const v = neighbors[i];
          if (this.cellDist[base + v] === 999) {
            this.cellDist[base + v] = d + 1;
            this.cellNext[base + v] = u === src ? v : this.cellNext[base + u];
            q[tail++] = v;
          }
        }
      }
    }
  }

  matches(maze) {
    if (!maze) return false;
    const rawWalls = maze.walls || [];
    if (maze.cols !== this.cols || maze.rows !== this.rows || rawWalls.length !== this.walls.length) {
      return false;
    }
    if (rawWalls.length > 0) {
      const w0 = rawWalls[0];
      const c0 = this.walls[0];
      if (w0.x1 !== c0.x1 || w0.y1 !== c0.y1 || w0.x2 !== c0.x2 || w0.y2 !== c0.y2) return false;
      const wl = rawWalls[rawWalls.length - 1];
      const cl = this.walls[this.walls.length - 1];
      if (wl.x1 !== cl.x1 || wl.y1 !== cl.y1 || wl.x2 !== cl.x2 || wl.y2 !== cl.y2) return false;
    }
    return true;
  }

  cellIndex(x, y) {
    const c = clamp(Math.floor(x / this.cellSize), 0, this.cols - 1);
    const r = clamp(Math.floor(y / this.cellSize), 0, this.rows - 1);
    return r * this.cols + c;
  }

  segmentBlocked(x1, y1, x2, y2, radius = BULLET_R) {
    const pad = radius + this.halfW;
    const minX = Math.min(x1, x2) - pad;
    const maxX = Math.max(x1, x2) + pad;
    const minY = Math.min(y1, y2) - pad;
    const maxY = Math.max(y1, y2) + pad;

    const dx = x2 - x1;
    const dy = y2 - y1;
    const invDx = dx !== 0 ? 1 / dx : 0;
    const invDy = dy !== 0 ? 1 / dy : 0;

    for (let i = 0; i < this.walls.length; i++) {
      const w = this.walls[i];
      if (w.maxX + pad < minX || w.minX - pad > maxX || w.maxY + pad < minY || w.minY - pad > maxY) {
        continue;
      }
      const bMinX = w.minX - pad;
      const bMaxX = w.maxX + pad;
      const bMinY = w.minY - pad;
      const bMaxY = w.maxY + pad;

      let tmin = 0;
      let tmax = 1;
      if (dx === 0) {
        if (x1 < bMinX || x1 > bMaxX) continue;
      } else {
        let t1 = (bMinX - x1) * invDx;
        let t2 = (bMaxX - x1) * invDx;
        if (t1 > t2) {
          const tmp = t1;
          t1 = t2;
          t2 = tmp;
        }
        if (t1 > tmin) tmin = t1;
        if (t2 < tmax) tmax = t2;
        if (tmin > tmax) continue;
      }

      if (dy === 0) {
        if (y1 < bMinY || y1 > bMaxY) continue;
      } else {
        let t1 = (bMinY - y1) * invDy;
        let t2 = (bMaxY - y1) * invDy;
        if (t1 > t2) {
          const tmp = t1;
          t1 = t2;
          t2 = tmp;
        }
        if (t1 > tmin) tmin = t1;
        if (t2 < tmax) tmax = t2;
        if (tmin > tmax) continue;
      }

      return true;
    }
    return false;
  }

  resolveTankPoint(x, y, radius = TANK_R) {
    const r = radius + this.halfW;
    const rSq = r * r;
    let px = clamp(x, r, this.width - r);
    let py = clamp(y, r, this.height - r);
    const c = clamp(Math.floor(px / this.cellSize), 0, this.cols - 1);
    const row = clamp(Math.floor(py / this.cellSize), 0, this.rows - 1);
    const bucket = this.buckets[row * this.cols + c];

    for (let i = 0; i < bucket.length; i++) {
      const w = bucket[i];
      if (px < w.minX - r || px > w.maxX + r || py < w.minY - r || py > w.maxY + r) continue;
      const vx = w.x2 - w.x1;
      const vy = w.y2 - w.y1;
      const wx = px - w.x1;
      const wy = py - w.y1;
      const c1 = vx * wx + vy * wy;
      let cx, cy;
      if (c1 <= 0) {
        cx = w.x1;
        cy = w.y1;
      } else {
        const c2 = vx * vx + vy * vy;
        if (c2 <= c1) {
          cx = w.x2;
          cy = w.y2;
        } else {
          const t = c1 / c2;
          cx = w.x1 + t * vx;
          cy = w.y1 + t * vy;
        }
      }
      const dx = px - cx;
      const dy = py - cy;
      const dSq = dx * dx + dy * dy;
      if (dSq < rSq) {
        if (dSq > 1e-8) {
          const d = Math.sqrt(dSq);
          const overlap = r - d;
          px += (dx / d) * overlap;
          py += (dy / d) * overlap;
        } else if (w.horiz) {
          py += py >= w.y1 ? r : -r;
        } else {
          px += px >= w.x1 ? r : -r;
        }
      }
    }
    return { x: px, y: py };
  }

  pointClear(x, y, radius = TANK_R) {
    const r = radius + this.halfW;
    if (x < r || x > this.width - r || y < r || y > this.height - r) return false;
    const rSq = r * r;
    const c = clamp(Math.floor(x / this.cellSize), 0, this.cols - 1);
    const row = clamp(Math.floor(y / this.cellSize), 0, this.rows - 1);
    const bucket = this.buckets[row * this.cols + c];
    for (let i = 0; i < bucket.length; i++) {
      const w = bucket[i];
      if (x < w.minX - r || x > w.maxX + r || y < w.minY - r || y > w.maxY + r) continue;
      if (distSqPointSeg(x, y, w.x1, w.y1, w.x2, w.y2) < rSq) return false;
    }
    return true;
  }

  getMuzzle(tank) {
    const cos = Math.cos(tank.angle);
    const sin = Math.sin(tank.angle);
    const fullDist = 20;
    const shortDist = TANK_R * 0.6;
    const mx = tank.x + cos * fullDist;
    const my = tank.y + sin * fullDist;
    if (!this.segmentBlocked(tank.x, tank.y, mx, my, BULLET_R)) {
      return { x: mx, y: my, blocked: false };
    }
    const sx = tank.x + cos * shortDist;
    const sy = tank.y + sin * shortDist;
    return {
      x: sx,
      y: sy,
      blocked: this.segmentBlocked(tank.x, tank.y, sx, sy, BULLET_R),
    };
  }

  // Fast physics raycast with expanded AABBs for bullet bounce segments
  traceBulletSegments(x, y, vx, vy, remTime, maxBounces = 3, startBounces = 0) {
    const segs = [];
    let cx = x;
    let cy = y;
    let cvx = vx;
    let cvy = vy;
    let spd = Math.hypot(cvx, cvy) || BULLET_SPD;
    let dirX = cvx / spd;
    let dirY = cvy / spd;
    let tElapsed = 0;
    let bounces = startBounces;
    const pad = BULLET_R + this.halfW;
    let lastWall = -1;

    for (let iter = 0; iter <= maxBounces; iter++) {
      const remT = remTime - tElapsed;
      if (remT <= 0.001) break;
      const maxD = remT * spd;

      let bestDist = maxD;
      let bestWall = -1;
      let flipX = false;
      let flipY = false;

      // Also check outer boundary
      if (dirX < -1e-7) {
        const d = (pad - cx) / dirX;
        if (d >= 0 && d < bestDist) {
          bestDist = d;
          bestWall = -2;
          flipX = true;
          flipY = false;
        }
      } else if (dirX > 1e-7) {
        const d = (this.width - pad - cx) / dirX;
        if (d >= 0 && d < bestDist) {
          bestDist = d;
          bestWall = -2;
          flipX = true;
          flipY = false;
        }
      }
      if (dirY < -1e-7) {
        const d = (pad - cy) / dirY;
        if (d >= 0 && d < bestDist) {
          bestDist = d;
          bestWall = -3;
          flipX = false;
          flipY = true;
        }
      } else if (dirY > 1e-7) {
        const d = (this.height - pad - cy) / dirY;
        if (d >= 0 && d < bestDist) {
          bestDist = d;
          bestWall = -3;
          flipX = false;
          flipY = true;
        }
      }

      const invDx = Math.abs(dirX) > 1e-8 ? 1 / dirX : 0;
      const invDy = Math.abs(dirY) > 1e-8 ? 1 / dirY : 0;

      for (let i = 0; i < this.walls.length; i++) {
        if (i === lastWall) continue;
        const w = this.walls[i];
        const bMinX = w.minX - pad;
        const bMaxX = w.maxX + pad;
        const bMinY = w.minY - pad;
        const bMaxY = w.maxY + pad;

        let tmin = 0;
        let tmax = bestDist;
        let hitSideX = false;

        if (invDx === 0) {
          if (cx < bMinX || cx > bMaxX) continue;
        } else {
          let t1 = (bMinX - cx) * invDx;
          let t2 = (bMaxX - cx) * invDx;
          if (t1 > t2) {
            const tmp = t1;
            t1 = t2;
            t2 = tmp;
          }
          if (t1 > tmin) {
            tmin = t1;
            hitSideX = true;
          }
          if (t2 < tmax) tmax = t2;
          if (tmin > tmax) continue;
        }

        if (invDy === 0) {
          if (cy < bMinY || cy > bMaxY) continue;
        } else {
          let t1 = (bMinY - cy) * invDy;
          let t2 = (bMaxY - cy) * invDy;
          if (t1 > t2) {
            const tmp = t1;
            t1 = t2;
            t2 = tmp;
          }
          if (t1 > tmin) {
            tmin = t1;
            hitSideX = false;
          }
          if (t2 < tmax) tmax = t2;
          if (tmin > tmax) continue;
        }

        if (tmin >= 0 && tmin < bestDist) {
          bestDist = tmin;
          bestWall = i;
          if (hitSideX) {
            flipX = true;
            flipY = false;
          } else {
            flipX = false;
            flipY = true;
          }
        }
      }

      const dtSeg = bestDist / spd;
      const nx = cx + dirX * bestDist;
      const ny = cy + dirY * bestDist;

      segs.push({
        x1: cx,
        y1: cy,
        x2: nx,
        y2: ny,
        vx: dirX * spd,
        vy: dirY * spd,
        t0: tElapsed,
        t1: tElapsed + dtSeg,
        bounces,
      });

      tElapsed += dtSeg;
      if (bestWall === -1 || iter === maxBounces) break;

      cx = nx;
      cy = ny;
      if (flipX) dirX = -dirX;
      if (flipY) dirY = -dirY;
      cx += dirX * 0.15;
      cy += dirY * 0.15;
      bounces++;
      lastWall = bestWall;
    }

    return segs;
  }
}

// Step tank physics forward by dt with exact V2 inertia rules
function stepTankPhysics(s, throttle, turnCmd, dt, cache) {
  const targetOmega = turnCmd * TURN_SPD;
  const maxTurnDelta = TURN_ACCEL * dt;
  let omega = s.omega;
  if (omega < targetOmega) {
    omega = Math.min(targetOmega, omega + maxTurnDelta);
  } else if (omega > targetOmega) {
    omega = Math.max(targetOmega, omega - maxTurnDelta);
  }
  const angle = normAngle(s.angle + omega * dt);

  const targetSpd = throttle > 0 ? FWD_SPD : throttle < 0 ? REV_SPD : 0;
  let speed = s.speed;
  const useBrake = targetSpd === 0 || speed * targetSpd < 0;
  const rate = (useBrake ? BRAKE : ACCEL) * dt;
  if (speed < targetSpd) {
    speed = Math.min(targetSpd, speed + rate);
  } else if (speed > targetSpd) {
    speed = Math.max(targetSpd, speed - rate);
  }

  const rawX = s.x + Math.cos(angle) * speed * dt;
  const rawY = s.y + Math.sin(angle) * speed * dt;
  const res = cache.resolveTankPoint(rawX, rawY, TANK_R);
  const dx = res.x - s.x;
  const dy = res.y - s.y;
  const movedDist = Math.hypot(dx, dy);
  const sign = speed >= 0 ? 1 : -1;
  if (movedDist < Math.abs(speed * dt) * 0.85) {
    speed = sign * (movedDist / dt);
  }

  return {
    x: res.x,
    y: res.y,
    angle,
    speed,
    omega,
    vx: Math.cos(angle) * speed,
    vy: Math.sin(angle) * speed,
  };
}

// Generate enemy motion hypotheses over horizon (0..maxT in steps of sampleDt)
function buildEnemyHypotheses(enemy, cache, maxT = 1.15, sampleDt = DT * 2) {
  const steps = Math.ceil(maxT / sampleDt);
  const currentThrottle = enemy.speed > 20 ? 1 : enemy.speed < -20 ? -1 : 0;
  const currentTurn = enemy.omega > 0.4 ? 1 : enemy.omega < -0.4 ? -1 : 0;

  // 6 distinct behavior hypotheses covering commit, brake, reverse, juke left/right
  const plans = [
    { throttle: currentThrottle, turn: currentTurn, weight: 1.35 }, // commit current motion
    { throttle: 0, turn: 0, weight: 1.15 }, // immediate brake
    { throttle: currentThrottle >= 0 ? 1 : -1, turn: 0, weight: 1.1 }, // straight sprint
    { throttle: currentThrottle > 0 ? -1 : 1, turn: 0, weight: 0.95 }, // reverse juke
    { throttle: currentThrottle || 1, turn: 1, weight: 0.85 }, // hard right turn
    { throttle: currentThrottle || 1, turn: -1, weight: 0.85 }, // hard left turn
  ];

  const hyps = [];
  for (let p = 0; p < plans.length; p++) {
    const plan = plans[p];
    const traj = new Array(steps + 1);
    let cur = {
      x: enemy.x,
      y: enemy.y,
      angle: enemy.angle,
      speed: enemy.speed || 0,
      omega: enemy.omega || 0,
      vx: enemy.vx || Math.cos(enemy.angle) * (enemy.speed || 0),
      vy: enemy.vy || Math.sin(enemy.angle) * (enemy.speed || 0),
    };
    traj[0] = cur;
    for (let s = 1; s <= steps; s++) {
      cur = stepTankPhysics(cur, plan.throttle, plan.turn, sampleDt, cache);
      traj[s] = cur;
    }
    hyps.push({ weight: plan.weight, traj, sampleDt });
  }
  return hyps;
}

// Evaluate a candidate bullet trajectory (segments) against enemy hypotheses & self safety
function evaluateCandidateShot(segs, hyps, selfTraj, selfX, selfY, isBounceAllowed = true) {
  let hitWeight = 0;
  let totalWeight = 0;
  let earliestHitT = 99;
  let firstBounceCount = 0;

  // 1. Check self-kill risk against predicted self position and current position
  const selfSafeR2 = (HIT_R + 7) * (HIT_R + 7);
  for (let i = 0; i < segs.length; i++) {
    const seg = segs[i];
    if (seg.bounces >= 1 || seg.t1 >= 0.13) {
      const checkT0 = seg.bounces >= 1 ? seg.t0 : Math.max(seg.t0, 0.13);
      if (seg.t1 > checkT0 && checkT0 < 2.2) {
        const bx0 = seg.x1 + seg.vx * (checkT0 - seg.t0);
        const by0 = seg.y1 + seg.vy * (checkT0 - seg.t0);
        const dt = seg.t1 - checkT0;
        // Check against static self
        const d2Static = minDistSqMoving(bx0, by0, seg.vx, seg.vy, selfX, selfY, 0, 0, dt);
        if (d2Static < selfSafeR2 && checkT0 < 0.75) {
          return { score: -999, hitWeight: 0, earliestHitT: 99, selfDanger: true };
        }
        // Check against planned self trajectory
        if (selfTraj && selfTraj.length > 0) {
          const idx = clamp(Math.round(checkT0 / (DT * 2)), 0, selfTraj.length - 1);
          const sp = selfTraj[idx];
          const d2Move = minDistSqMoving(bx0, by0, seg.vx, seg.vy, sp.x, sp.y, sp.vx, sp.vy, Math.min(dt, 0.45));
          if (d2Move < selfSafeR2 && checkT0 < 1.35) {
            return { score: -999, hitWeight: 0, earliestHitT: 99, selfDanger: true };
          }
        }
      }
    }
  }

  // 2. Check hit probability across enemy hypotheses
  const hitR2 = (HIT_R - 0.8) * (HIT_R - 0.8);
  const nearR2 = (HIT_R + 14) * (HIT_R + 14);
  let proximityBonus = 0;

  for (let h = 0; h < hyps.length; h++) {
    const hyp = hyps[h];
    totalWeight += hyp.weight;
    let hitThisHyp = false;
    let bestNear = 999999;

    for (let i = 0; i < segs.length; i++) {
      const seg = segs[i];
      if (!isBounceAllowed && seg.bounces > 0) break;
      if (seg.t0 > 1.25) break;

      const s0 = Math.max(0, Math.floor(seg.t0 / hyp.sampleDt));
      const s1 = Math.min(hyp.traj.length - 1, Math.ceil(seg.t1 / hyp.sampleDt));

      for (let s = s0; s < s1; s++) {
        const tA = s * hyp.sampleDt;
        const tB = (s + 1) * hyp.sampleDt;
        const overlap0 = Math.max(seg.t0, tA);
        const overlap1 = Math.min(seg.t1, tB);
        if (overlap1 <= overlap0) continue;

        const dt = overlap1 - overlap0;
        const bx = seg.x1 + seg.vx * (overlap0 - seg.t0);
        const by = seg.y1 + seg.vy * (overlap0 - seg.t0);
        const ep = hyp.traj[s];
        const ex = ep.x + ep.vx * (overlap0 - tA);
        const ey = ep.y + ep.vy * (overlap0 - tA);

        const d2 = minDistSqMoving(bx, by, seg.vx, seg.vy, ex, ey, ep.vx, ep.vy, dt);
        if (d2 < bestNear) bestNear = d2;
        if (d2 <= hitR2) {
          hitThisHyp = true;
          const hitT = overlap0;
          if (hitT < earliestHitT) {
            earliestHitT = hitT;
            firstBounceCount = seg.bounces;
          }
          break;
        }
      }
      if (hitThisHyp) break;
    }

    if (hitThisHyp) {
      hitWeight += hyp.weight;
    } else if (bestNear < nearR2) {
      proximityBonus += hyp.weight * 0.18 * (1 - bestNear / nearR2);
    }
  }

  const hitProb = totalWeight > 0 ? hitWeight / totalWeight : 0;
  if (hitProb <= 0 && proximityBonus < 0.08) {
    return { score: 0, hitProb: 0, earliestHitT: 99, bounces: 0, selfDanger: false };
  }

  const timeFactor = earliestHitT < 99 ? 1 / (1 + earliestHitT * 1.15) : 0.35;
  const bounceBonus = firstBounceCount > 0 ? 1.08 : 1.0;
  const score = (hitProb * 100 + proximityBonus * 18) * timeFactor * bounceBonus;

  return {
    score,
    hitProb,
    earliestHitT,
    bounces: firstBounceCount,
    selfDanger: false,
  };
}

export default {
  id: 'llm_v2_t1_b',
  name: 'LLM Bot (llm_v2_t1_b)',
  author: 'anonymous-llm',
  create() {
    let cache = null;
    let lastShotAngle = null;
    let lastShotTime = -10;
    let stuckCounter = 0;
    let lastSelfX = 0;
    let lastSelfY = 0;

    // 11 candidate movement macros: [throttle, turn, label]
    const MACROS = [
      [1, 0],
      [1, -1],
      [1, 1],
      [1, -0.5],
      [1, 0.5],
      [-1, 0],
      [-1, -1],
      [-1, 1],
      [0, 0],
      [0, -1],
      [0, 1],
    ];

    return {
      decide(state, helpers) {
        const self = state.self;
        const enemy = state.enemy;
        const maze = state.maze;

        if (!self || !enemy || !maze) {
          return { forward: false, backward: false, turnLeft: false, turnRight: false, turn: 0, shoot: false };
        }

        if (!cache || !cache.matches(maze)) {
          cache = new MazeCache(maze);
          lastShotAngle = null;
          lastShotTime = -10;
          stuckCounter = 0;
        }

        const now = state.time || 0;
        if (now < lastShotTime) {
          lastShotTime = -10;
          lastShotAngle = null;
        }

        // Track if stuck against wall
        if (Math.hypot(self.x - lastSelfX, self.y - lastSelfY) < 0.45 && Math.abs(self.speed || 0) < 12) {
          stuckCounter++;
        } else {
          stuckCounter = Math.max(0, stuckCounter - 1);
        }
        lastSelfX = self.x;
        lastSelfY = self.y;

        // Pre-trace all active bullets up to 1.8s for fast MPC dodge
        const rawBullets = state.bullets || [];
        const bulletTraces = [];
        let ownActiveBullets = 0;

        for (let i = 0; i < rawBullets.length; i++) {
          const b = rawBullets[i];
          const isOwn = b.ownerId === self.id || b.owner === self.id;
          if (isOwn) ownActiveBullets++;
          const age = b.age || 0;
          const rem = Math.min(1.65, Math.max(0.05, BULLET_LIFE - age));
          const segs = cache.traceBulletSegments(b.x, b.y, b.vx, b.vy, rem, 2, b.bounces || 0);
          bulletTraces.push({
            id: b.id,
            isOwn,
            age,
            bounces: b.bounces || 0,
            segs,
          });
        }

        // Also anticipate an imminent enemy bullet if enemy is aiming near us or via bank shot
        const distToEnemy = Math.hypot(enemy.x - self.x, enemy.y - self.y);
        const hasLOS = !cache.segmentBlocked(self.x, self.y, enemy.x, enemy.y, BULLET_R);
        const enemyToSelfAngle = Math.atan2(self.y - enemy.y, self.x - enemy.x);
        const enemyAimDiff = Math.abs(angleDiff(enemy.angle, enemyToSelfAngle));

        if ((hasLOS && enemyAimDiff < 0.65) || distToEnemy < 220) {
          const em = cache.getMuzzle(enemy);
          if (!em.blocked) {
            const evx = Math.cos(enemy.angle) * BULLET_SPD;
            const evy = Math.sin(enemy.angle) * BULLET_SPD;
            const vSegs = cache.traceBulletSegments(em.x, em.y, evx, evy, 0.9, 1, 0);
            bulletTraces.push({
              id: -99,
              isOwn: false,
              age: 0,
              bounces: 0,
              isVirtual: true,
              segs: vSegs,
            });
          }
        }

        // Build enemy trajectory hypotheses for aiming
        const enemyHyps = buildEnemyHypotheses(enemy, cache, 1.15, DT * 2);

        // Cell-level tactical navigation target
        const selfCell = cache.cellIndex(self.x, self.y);
        const enemyCell = cache.cellIndex(enemy.x, enemy.y);
        const N = cache.cols * cache.rows;
        const cellDistToEnemy = cache.cellDist[selfCell * N + enemyCell];

        // Choose ideal tactical waypoint cell
        let targetX = enemy.x;
        let targetY = enemy.y;
        const nextCellOnPath = cache.cellNext[selfCell * N + enemyCell];

        if (cellDistToEnemy > 2 && nextCellOnPath >= 0) {
          const nc = nextCellOnPath % cache.cols;
          const nr = Math.floor(nextCellOnPath / cache.cols);
          targetX = (nc + 0.5) * cache.cellSize;
          targetY = (nr + 0.5) * cache.cellSize;

          // Look 1 step further if LOS to next cell is clear (smooth cornering)
          const next2 = cache.cellNext[nextCellOnPath * N + enemyCell];
          if (next2 >= 0 && next2 !== enemyCell) {
            const nc2 = next2 % cache.cols;
            const nr2 = Math.floor(next2 / cache.cols);
            const tx2 = (nc2 + 0.5) * cache.cellSize;
            const ty2 = (nr2 + 0.5) * cache.cellSize;
            if (!cache.segmentBlocked(self.x, self.y, tx2, ty2, TANK_R + 1)) {
              targetX = tx2;
              targetY = ty2;
            }
          }
        } else if (cellDistToEnemy <= 2 && !hasLOS) {
          // Flanking / bank-shot vantage cell selection: prefer neighbor cells with more exits and distance 2
          const neighbors = cache.adj[selfCell];
          let bestCell = nextCellOnPath >= 0 ? nextCellOnPath : selfCell;
          let bestCellScore = -999;
          for (let i = 0; i < neighbors.length; i++) {
            const nb = neighbors[i];
            const d = cache.cellDist[nb * N + enemyCell];
            const exits = cache.openDirs[nb];
            // Ideal firing pocket is 1~2 cells from enemy with >=2 escape routes
            let sc = exits * 6 - Math.abs(d - 1.5) * 8;
            if (sc > bestCellScore) {
              bestCellScore = sc;
              bestCell = nb;
            }
          }
          const bc = bestCell % cache.cols;
          const br = Math.floor(bestCell / cache.cols);
          targetX = (bc + 0.5) * cache.cellSize;
          targetY = (br + 0.5) * cache.cellSize;
        }

        // Sweep candidate firing angles (direct lead + 1~2 bounce bank shots)
        let bestAimAngle = enemyToSelfAngle + Math.PI;
        let bestAimScore = 0;
        let bestAimHitProb = 0;
        let bestAimHitT = 99;
        let bestAimBounces = 0;

        // Build candidate angle list:
        // 1) Direct lead angles towards enemy hypotheses
        // 2) Uniform 48-ray 360-degree sweep for bank shots
        // 3) Fine sweep around current turret angle and direct enemy angle
        const candidateAngles = [];
        const directToEnemy = Math.atan2(enemy.y - self.y, enemy.x - self.x);
        candidateAngles.push(self.angle);
        candidateAngles.push(directToEnemy);

        for (let h = 0; h < enemyHyps.length; h++) {
          const traj = enemyHyps[h].traj;
          for (let s = 2; s < traj.length; s += 3) {
            const pt = traj[s];
            candidateAngles.push(Math.atan2(pt.y - self.y, pt.x - self.x));
          }
        }

        // Fine local sweep around current angle so we know if immediate shot is valid
        for (let da = -0.36; da <= 0.36; da += 0.045) {
          candidateAngles.push(normAngle(self.angle + da));
        }
        // Fine sweep around direct angle
        for (let da = -0.45; da <= 0.45; da += 0.05) {
          candidateAngles.push(normAngle(directToEnemy + da));
        }
        // 360-degree sweep for 1-2 bounce bank shots
        const BANK_RAYS = 44;
        for (let i = 0; i < BANK_RAYS; i++) {
          candidateAngles.push(-Math.PI + (TWO_PI * i) / BANK_RAYS);
        }

        // Deduplicate closely spaced angles (~0.018 rad buckets)
        const seenBuckets = new Uint8Array(400);
        const uniqueAngles = [];
        for (let i = 0; i < candidateAngles.length; i++) {
          const a = normAngle(candidateAngles[i]);
          const b = clamp(Math.floor(((a + Math.PI) / TWO_PI) * 399), 0, 399);
          if (!seenBuckets[b] || i === 0) {
            seenBuckets[b] = 1;
            uniqueAngles.push(a);
          }
        }

        const maxBounceSearch = distToEnemy < 450 ? 2 : 1;

        for (let i = 0; i < uniqueAngles.length; i++) {
          const ang = uniqueAngles[i];
          const cos = Math.cos(ang);
          const sin = Math.sin(ang);
          const mx = self.x + cos * 20;
          const my = self.y + sin * 20;
          if (cache.segmentBlocked(self.x, self.y, mx, my, BULLET_R)) continue;

          const segs = cache.traceBulletSegments(mx, my, cos * BULLET_SPD, sin * BULLET_SPD, 1.35, maxBounceSearch, 0);
          const ev = evaluateCandidateShot(segs, enemyHyps, null, self.x, self.y, true);
          if (ev.selfDanger || ev.score <= 0) continue;

          // Pincer bonus: if we recently fired a shot, reward a complementary angle (~0.16..0.55 rad apart)
          let pincerMult = 1.0;
          if (lastShotAngle !== null && now - lastShotTime < 0.65) {
            const diffLast = Math.abs(angleDiff(ang, lastShotAngle));
            if (diffLast < 0.08) {
              pincerMult = 0.72; // avoid stacking identical redundant bullets
            } else if (diffLast >= 0.12 && diffLast <= 0.65) {
              pincerMult = 1.24; // pincer bracket bonus!
            }
          }

          // Factor in turret turn time required to reach this angle
          const turnNeeded = Math.abs(angleDiff(self.angle, ang));
          const turnTime = turnNeeded / TURN_SPD;
          const reachPenalty = 1 / (1 + turnTime * 1.4);

          const totalScore = ev.score * pincerMult * reachPenalty;
          if (totalScore > bestAimScore) {
            bestAimScore = totalScore;
            bestAimAngle = ang;
            bestAimHitProb = ev.hitProb;
            bestAimHitT = ev.earliestHitT;
            bestAimBounces = ev.bounces;
          }
        }

        // Local refinement around bestAimAngle
        if (bestAimScore > 5) {
          const center = bestAimAngle;
          for (let da = -0.06; da <= 0.06; da += 0.015) {
            if (da === 0) continue;
            const ang = normAngle(center + da);
            const cos = Math.cos(ang);
            const sin = Math.sin(ang);
            const mx = self.x + cos * 20;
            const my = self.y + sin * 20;
            if (cache.segmentBlocked(self.x, self.y, mx, my, BULLET_R)) continue;
            const segs = cache.traceBulletSegments(mx, my, cos * BULLET_SPD, sin * BULLET_SPD, 1.35, maxBounceSearch, 0);
            const ev = evaluateCandidateShot(segs, enemyHyps, null, self.x, self.y, true);
            if (ev.selfDanger || ev.score <= 0) continue;
            const turnNeeded = Math.abs(angleDiff(self.angle, ang));
            const totalScore = ev.score / (1 + (turnNeeded / TURN_SPD) * 1.4);
            if (totalScore > bestAimScore) {
              bestAimScore = totalScore;
              bestAimAngle = ang;
              bestAimHitProb = ev.hitProb;
              bestAimHitT = ev.earliestHitT;
              bestAimBounces = ev.bounces;
            }
          }
        }

        // Continuous Inertia MPC Dodge & Positioning Controller
        // Simulate each macro over 0.80s (24 steps of 2*DT)
        const MPC_STEPS = 24;
        const MPC_DT = DT * 2;
        const lethalR2 = (HIT_R + 1.8) * (HIT_R + 1.8);
        const dangerR2 = (SAFE_HIT_R + 11) * (SAFE_HIT_R + 11);

        let bestMacro = MACROS[0];
        let bestMacroScore = -1e9;
        let bestMacroTraj = null;
        let currentUnderThreat = false;

        // First check if standing/coasting has any bullet threat
        for (let m = 0; m < MACROS.length; m++) {
          const macro = MACROS[m];
          const throttle = macro[0];
          const turnCmd = macro[1];

          let cur = {
            x: self.x,
            y: self.y,
            angle: self.angle,
            speed: self.speed || 0,
            omega: self.omega || 0,
            vx: self.vx || Math.cos(self.angle) * (self.speed || 0),
            vy: self.vy || Math.sin(self.angle) * (self.speed || 0),
          };

          const traj = new Array(MPC_STEPS + 1);
          traj[0] = cur;

          let minRealBulletD2 = 999999;
          let earliestRealHitT = 99;
          let minVirtBulletD2 = 999999;
          let wallScrapePenalty = 0;

          for (let s = 1; s <= MPC_STEPS; s++) {
            const tA = (s - 1) * MPC_DT;
            const tB = s * MPC_DT;
            const prev = cur;
            cur = stepTankPhysics(cur, throttle, turnCmd, MPC_DT, cache);
            traj[s] = cur;

            // Detect wall collision / speed damping
            if (throttle !== 0 && Math.abs(cur.speed) < 25 && s > 3) {
              wallScrapePenalty += 4.5;
            }

            // Check against all traced bullets during [tA, tB]
            for (let b = 0; b < bulletTraces.length; b++) {
              const bt = bulletTraces[b];
              const segs = bt.segs;
              for (let k = 0; k < segs.length; k++) {
                const seg = segs[k];
                if (seg.t1 <= tA || seg.t0 >= tB) continue;

                // Own bullet safe rule: harmless if bounces === 0 and age + t < 0.12
                if (bt.isOwn && seg.bounces === 0 && bt.age + tB < 0.125) continue;

                const o0 = Math.max(tA, seg.t0);
                const o1 = Math.min(tB, seg.t1);
                if (o1 <= o0) continue;

                const dt = o1 - o0;
                const bx = seg.x1 + seg.vx * (o0 - seg.t0);
                const by = seg.y1 + seg.vy * (o0 - seg.t0);
                const tx = prev.x + cur.vx * (o0 - tA);
                const ty = prev.y + cur.vy * (o0 - tA);

                const d2 = minDistSqMoving(bx, by, seg.vx, seg.vy, tx, ty, cur.vx, cur.vy, dt);
                if (bt.isVirtual) {
                  if (d2 < minVirtBulletD2) minVirtBulletD2 = d2;
                } else {
                  if (d2 < minRealBulletD2) minRealBulletD2 = d2;
                  if (d2 < lethalR2 && o0 < earliestRealHitT) {
                    earliestRealHitT = o0;
                  }
                }
              }
            }
          }

          if (minRealBulletD2 < dangerR2) {
            currentUnderThreat = true;
          }

          let score = 0;

          // 1. Survival score (highest priority!)
          if (earliestRealHitT < 99) {
            // Lethal collision: heavily penalize, but prefer later collision if all options hit
            score -= 500000 - earliestRealHitT * 100000 + Math.sqrt(minRealBulletD2) * 100;
          } else if (minRealBulletD2 < dangerR2) {
            const margin = Math.sqrt(minRealBulletD2) - HIT_R;
            score -= (18 - margin) * 950;
          } else {
            score += Math.min(45, Math.sqrt(minRealBulletD2)) * 2.5;
          }

          // Virtual enemy muzzle threat avoidance
          if (minVirtBulletD2 < lethalR2) {
            score -= 320;
          } else if (minVirtBulletD2 < dangerR2) {
            score -= 95;
          }

          // 2. Tactical positioning & spacing
          const endPos = traj[MPC_STEPS];
          const endDistToTarget = Math.hypot(endPos.x - targetX, endPos.y - targetY);
          const startDistToTarget = Math.hypot(self.x - targetX, self.y - targetY);
          const progress = startDistToTarget - endDistToTarget;

          const endDistEnemy = Math.hypot(endPos.x - enemy.x, endPos.y - enemy.y);

          if (hasLOS) {
            // Maintain optimal combat distance (155..250px) and strafe perpendicular to enemy aim
            const idealDist = 195;
            score -= Math.abs(endDistEnemy - idealDist) * 0.45;
            // Perpendicular velocity to enemy line-of-fire helps dodge high-velocity 380px/s shots
            const losX = (self.x - enemy.x) / (distToEnemy || 1);
            const losY = (self.y - enemy.y) / (distToEnemy || 1);
            const radialSpd = Math.abs(endPos.vx * losX + endPos.vy * losY);
            const tangentSpd = Math.abs(-endPos.vx * losY + endPos.vy * losX);
            score += tangentSpd * 0.25 - radialSpd * 0.1;
          } else {
            // Advance along BFS path toward firing vantage
            score += progress * 2.4;
          }

          // 3. Aim alignment bonus when not dodging lethal bullets
          const desiredAngle =
            bestAimScore > 7
              ? bestAimAngle
              : hasLOS
                ? directToEnemy
                : Math.atan2(targetY - self.y, targetX - self.x);

          const endAimErr = Math.abs(angleDiff(endPos.angle, desiredAngle));
          const midAimErr = Math.abs(angleDiff(traj[6].angle, desiredAngle));
          score -= (midAimErr * 42 + endAimErr * 28);

          // 4. Escape corridor openness & anti-wall-scrape
          const endCell = cache.cellIndex(endPos.x, endPos.y);
          score += cache.openDirs[endCell] * 6;
          score -= wallScrapePenalty;

          // Unstick override if stuck
          if (stuckCounter > 10) {
            if (throttle < 0) score += 80;
          }

          if (score > bestMacroScore) {
            bestMacroScore = score;
            bestMacro = macro;
            bestMacroTraj = traj;
          }
        }

        // Determine movement commands
        const chosenThrottle = bestMacro[0];
        let chosenTurn = bestMacro[1];

        // When safe (no imminent bullet threat), use precision continuous PD turn control towards best aim / waypoint angle
        if (!currentUnderThreat) {
          const desiredAngle =
            bestAimScore > 6.5
              ? bestAimAngle
              : hasLOS
                ? directToEnemy
                : Math.atan2(targetY - self.y, targetX - self.x);
          const diff = angleDiff(self.angle, desiredAngle);
          const omega = self.omega || 0;
          // Time-optimal braking turn controller for turnSpeed=3.4, turnAccel=24.0
          const desiredOmega = clamp(diff * 14.5, -TURN_SPD, TURN_SPD);
          const turnCmd = clamp((desiredOmega - omega) / (TURN_ACCEL * DT), -1, 1);
          chosenTurn = Math.abs(diff) < 0.004 && Math.abs(omega) < 0.08 ? 0 : turnCmd;
        }

        // Final Fire Control Decision:
        // Verify the shot along our current turret angle right now
        let shouldShoot = false;
        const canShootNow =
          (self.cooldown || 0) <= 0.001 &&
          ownActiveBullets < MAX_BULLETS &&
          (self.bullets !== undefined ? self.bullets > 0 : true);

        if (canShootNow) {
          const muzzle = cache.getMuzzle(self);
          if (!muzzle.blocked) {
            const cos = Math.cos(self.angle);
            const sin = Math.sin(self.angle);
            const mySegs = cache.traceBulletSegments(
              muzzle.x,
              muzzle.y,
              cos * BULLET_SPD,
              sin * BULLET_SPD,
              1.6,
              2,
              0
            );
            const nowEval = evaluateCandidateShot(mySegs, enemyHyps, bestMacroTraj, self.x, self.y, true);

            if (!nowEval.selfDanger) {
              const aimErrToBest = Math.abs(angleDiff(self.angle, bestAimAngle));
              const isPointBlank = hasLOS && distToEnemy < 165 && Math.abs(angleDiff(self.angle, directToEnemy)) < 0.22;

              // Case 1: Current angle directly achieves high kill probability across enemy inertia envelope
              if (nowEval.hitProb >= 0.32 && nowEval.earliestHitT < 1.15) {
                shouldShoot = true;
              }
              // Case 2: Aligned with our best swept bank/lead shot
              else if (bestAimScore > 11 && aimErrToBest < 0.045 && nowEval.score > 7.5) {
                shouldShoot = true;
              }
              // Case 3: Point-blank duel reflexes
              else if (isPointBlank && nowEval.hitProb >= 0.16) {
                shouldShoot = true;
              }
              // Case 4: Pincer suppression shot (when we have >=3 spare bullets and enemy is cornered / predictable)
              else if (
                ownActiveBullets <= 4 &&
                now - lastShotTime > 0.16 &&
                nowEval.hitProb >= 0.18 &&
                nowEval.score >= 9.0 &&
                aimErrToBest < 0.06
              ) {
                shouldShoot = true;
              }
            }
          }
        }

        if (shouldShoot) {
          lastShotAngle = self.angle;
          lastShotTime = now;
        }

        return {
          forward: chosenThrottle > 0,
          backward: chosenThrottle < 0,
          turnLeft: chosenTurn < -0.05,
          turnRight: chosenTurn > 0.05,
          turn: clamp(chosenTurn, -1, 1),
          shoot: shouldShoot,
        };
      },
    };
  },
};