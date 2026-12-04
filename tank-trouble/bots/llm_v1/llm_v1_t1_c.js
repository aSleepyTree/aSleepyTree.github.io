const TWO_PI = Math.PI * 2;
const HALF_PI = Math.PI * 0.5;

function nowMs() {
  return typeof performance !== 'undefined' && performance.now ? performance.now() : Date.now();
}

function normalizeAngle(a) {
  while (a > Math.PI) a -= TWO_PI;
  while (a < -Math.PI) a += TWO_PI;
  return a;
}

function angleDiff(from, to) {
  return normalizeAngle(to - from);
}

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function closestPointOnSegment(px, py, x1, y1, x2, y2) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const lenSq = dx * dx + dy * dy;
  if (lenSq < 1e-9) return { x: x1, y: y1 };
  let t = ((px - x1) * dx + (py - y1) * dy) / lenSq;
  if (t < 0) t = 0;
  else if (t > 1) t = 1;
  return { x: x1 + t * dx, y: y1 + t * dy };
}

function pointSegmentDistSq(px, py, x1, y1, x2, y2) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const lenSq = dx * dx + dy * dy;
  if (lenSq < 1e-9) {
    const ex = px - x1;
    const ey = py - y1;
    return ex * ex + ey * ey;
  }
  let t = ((px - x1) * dx + (py - y1) * dy) / lenSq;
  if (t < 0) t = 0;
  else if (t > 1) t = 1;
  const cx = px - (x1 + t * dx);
  const cy = py - (y1 + t * dy);
  return cx * cx + cy * cy;
}

function resolveCircleWalls(x, y, radius, walls, wallThickness) {
  const minDist = radius + wallThickness * 0.5;
  const minDistSq = minDist * minDist;
  let cx = x;
  let cy = y;
  let collided = false;

  for (let pass = 0; pass < 3; pass++) {
    let any = false;
    for (let i = 0; i < walls.length; i++) {
      const w = walls[i];
      // Fast AABB reject
      if (w.orientation === 'H') {
        if (cy < w.y1 - minDist || cy > w.y1 + minDist || cx < w.x1 - minDist || cx > w.x2 + minDist) continue;
      } else {
        if (cx < w.x1 - minDist || cx > w.x1 + minDist || cy < w.y1 - minDist || cy > w.y2 + minDist) continue;
      }
      const cp = closestPointOnSegment(cx, cy, w.x1, w.y1, w.x2, w.y2);
      const dx = cx - cp.x;
      const dy = cy - cp.y;
      const dSq = dx * dx + dy * dy;
      if (dSq < minDistSq) {
        collided = true;
        any = true;
        const d = Math.sqrt(dSq);
        if (d > 1e-6) {
          const push = (minDist - d) / d;
          cx += dx * push;
          cy += dy * push;
        } else if (w.orientation === 'H') {
          cy += minDist;
        } else {
          cx += minDist;
        }
      }
    }
    if (!any) break;
  }
  return { x: cx, y: cy, collided };
}

function intersectRayExpandedSegment(ox, oy, dx, dy, invDx, invDy, w, pad) {
  let minX, maxX, minY, maxY;
  if (w.orientation === 'H') {
    minX = w.x1 - pad;
    maxX = w.x2 + pad;
    minY = w.y1 - pad;
    maxY = w.y1 + pad;
  } else {
    minX = w.x1 - pad;
    maxX = w.x1 + pad;
    minY = w.y1 - pad;
    maxY = w.y2 + pad;
  }
  if (dx >= 0 ? ox > maxX || ox + dx < minX : ox < minX || ox + dx > maxX) return null;
  if (dy >= 0 ? oy > maxY || oy + dy < minY : oy < minY || oy + dy > maxY) return null;

  let tMin = 0;
  let tMax = 1;
  let hitNormalX = 0;
  let hitNormalY = 0;

  if (invDx === 0) {
    if (ox < minX || ox > maxX) return null;
  } else {
    let t1 = (minX - ox) * invDx;
    let t2 = (maxX - ox) * invDx;
    let nx = -1;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
      nx = 1;
    }
    if (t1 > tMin) {
      tMin = t1;
      hitNormalX = nx;
      hitNormalY = 0;
    }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }

  if (invDy === 0) {
    if (oy < minY || oy > maxY) return null;
  } else {
    let t1 = (minY - oy) * invDy;
    let t2 = (maxY - oy) * invDy;
    let ny = -1;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
      ny = 1;
    }
    if (t1 > tMin) {
      tMin = t1;
      hitNormalX = 0;
      hitNormalY = ny;
    }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }

  if (tMin <= 1e-7 || tMin > 1) return null;
  if (dx * hitNormalX + dy * hitNormalY >= 0) return null;
  return { t: tMin, nx: hitNormalX, ny: hitNormalY };
}

function stepBulletPhysics(bullet, dt, walls, wallThickness) {
  let remDt = dt;
  const pad = bullet.radius + wallThickness * 0.5;
  let bounced = 0;

  for (let iter = 0; iter < 5 && remDt > 1e-6; iter++) {
    const dx = bullet.vx * remDt;
    const dy = bullet.vy * remDt;
    const invDx = Math.abs(dx) < 1e-9 ? 0 : 1 / dx;
    const invDy = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;
    let best = null;

    for (let i = 0; i < walls.length; i++) {
      const hit = intersectRayExpandedSegment(bullet.x, bullet.y, dx, dy, invDx, invDy, walls[i], pad);
      if (hit && (!best || hit.t < best.t)) {
        best = hit;
      }
    }

    if (!best) {
      bullet.x += dx;
      bullet.y += dy;
      break;
    }

    const eps = 1e-4;
    bullet.x += dx * Math.max(0, best.t - eps);
    bullet.y += dy * Math.max(0, best.t - eps);
    if (best.nx !== 0) bullet.vx = -bullet.vx;
    if (best.ny !== 0) bullet.vy = -bullet.vy;
    bullet.bounces += 1;
    bounced += 1;
    remDt *= Math.max(0, 1 - best.t);
  }
  return bounced;
}

function segmentCircleHit(x1, y1, x2, y2, cx, cy, r) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const fx = x1 - cx;
  const fy = y1 - cy;
  const a = dx * dx + dy * dy;
  if (a < 1e-9) return fx * fx + fy * fy <= r * r ? 0 : null;
  const b = 2 * (fx * dx + fy * dy);
  const c = fx * fx + fy * fy - r * r;
  let disc = b * b - 4 * a * c;
  if (disc < 0) return null;
  disc = Math.sqrt(disc);
  const t1 = (-b - disc) / (2 * a);
  const t2 = (-b + disc) / (2 * a);
  if (t1 >= 0 && t1 <= 1) return t1;
  if (t2 >= 0 && t2 <= 1) return t2;
  return null;
}

function fastLineOfSight(maze, x1, y1, x2, y2, radius) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const d = Math.hypot(dx, dy);
  if (d < 1e-6) return true;
  const invDx = Math.abs(dx) < 1e-9 ? 0 : 1 / dx;
  const invDy = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;
  const pad = radius + maze.wallThickness * 0.5;
  const walls = maze.walls;
  for (let i = 0; i < walls.length; i++) {
    const hit = intersectRayExpandedSegment(x1, y1, dx, dy, invDx, invDy, walls[i], pad);
    if (hit && hit.t * d < d - 1) return false;
  }
  return true;
}

function computeMuzzlePos(maze, tank, cfg) {
  const cos = Math.cos(tank.angle);
  const sin = Math.sin(tank.angle);
  const mx = tank.x + cos * (cfg.turretLength + 2);
  const my = tank.y + sin * (cfg.turretLength + 2);
  if (!fastLineOfSight(maze, tank.x, tank.y, mx, my, 2.5)) {
    return {
      x: tank.x + cos * (tank.radius * 0.6),
      y: tank.y + sin * (tank.radius * 0.6),
    };
  }
  return { x: mx, y: my };
}

function analyzeMaze(maze) {
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  for (let i = 0; i < maze.walls.length; i++) {
    const w = maze.walls[i];
    if (w.x1 < minX) minX = w.x1;
    if (w.x2 > maxX) maxX = w.x2;
    if (w.y1 < minY) minY = w.y1;
    if (w.y2 > maxY) maxY = w.y2;
  }
  const cols = maze.cols;
  const rows = maze.rows;
  const cellW = (maxX - minX) / cols;
  const cellH = (maxY - minY) / rows;
  const n = cols * rows;

  const exits = new Uint8Array(n);
  const distMatrix = new Int16Array(n * n).fill(-1);
  const nextHop = new Int16Array(n * n).fill(-1);

  const dirs = [
    ['N', 0, -1],
    ['E', 1, 0],
    ['S', 0, 1],
    ['W', -1, 0],
  ];

  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const cell = maze.cells[r][c];
      let openCount = 0;
      for (let d = 0; d < 4; d++) {
        if (!cell[dirs[d][0]]) openCount++;
      }
      exits[r * cols + c] = openCount;
    }
  }

  const queue = new Int32Array(n);
  for (let src = 0; src < n; src++) {
    const base = src * n;
    distMatrix[base + src] = 0;
    nextHop[base + src] = src;
    let head = 0;
    let tail = 0;
    queue[tail++] = src;

    while (head < tail) {
      const cur = queue[head++];
      const curDist = distMatrix[base + cur];
      const r = (cur / cols) | 0;
      const c = cur - r * cols;
      const cell = maze.cells[r][c];
      for (let d = 0; d < 4; d++) {
        const [dirName, dc, dr] = dirs[d];
        if (cell[dirName]) continue;
        const nc = c + dc;
        const nr = r + dr;
        if (nc < 0 || nc >= cols || nr < 0 || nr >= rows) continue;
        const nk = nr * cols + nc;
        if (distMatrix[base + nk] === -1) {
          distMatrix[base + nk] = curDist + 1;
          nextHop[base + nk] = cur === src ? nk : nextHop[base + cur];
          queue[tail++] = nk;
        }
      }
    }
  }

  return {
    mazeRef: maze,
    minX,
    minY,
    maxX,
    maxY,
    cellW,
    cellH,
    cols,
    rows,
    exits,
    distMatrix,
    nextHop,
  };
}

function toCellIdx(info, x, y) {
  const c = clamp(Math.floor((x - info.minX) / info.cellW), 0, info.cols - 1);
  const r = clamp(Math.floor((y - info.minY) / info.cellH), 0, info.rows - 1);
  return r * info.cols + c;
}

function cellCenterCoords(info, idx) {
  const r = (idx / info.cols) | 0;
  const c = idx - r * info.cols;
  return {
    x: info.minX + (c + 0.5) * info.cellW,
    y: info.minY + (r + 0.5) * info.cellH,
  };
}

function simulateBulletForecast(bullets, selfId, maze, cfg, horizonTicks) {
  const dt = cfg.dt;
  const walls = maze.walls;
  const wt = maze.wallThickness;
  const forecasts = [];

  for (let i = 0; i < bullets.length; i++) {
    const b0 = bullets[i];
    const maxLife = b0.age + b0.remainingLife;
    const sim = {
      x: b0.x,
      y: b0.y,
      vx: b0.vx,
      vy: b0.vy,
      radius: b0.radius,
      age: b0.age,
      bounces: b0.bounces,
      owner: b0.owner,
    };
    const steps = [];
    for (let t = 1; t <= horizonTicks; t++) {
      const prevX = sim.x;
      const prevY = sim.y;
      sim.age += dt;
      if (sim.age >= maxLife) break;
      stepBulletPhysics(sim, dt, walls, wt);
      const canHitSelf = sim.owner !== selfId || sim.age >= cfg.selfSafeTime || sim.bounces > 0;
      steps.push({
        x1: prevX,
        y1: prevY,
        x2: sim.x,
        y2: sim.y,
        r: sim.radius,
        canHitSelf,
      });
    }
    forecasts.push(steps);
  }
  return forecasts;
}

function simulateSingleBullet(startX, startY, angle, selfId, maze, cfg, horizonTicks) {
  const dt = cfg.dt;
  const walls = maze.walls;
  const wt = maze.wallThickness;
  const sim = {
    x: startX,
    y: startY,
    vx: Math.cos(angle) * cfg.bulletSpeed,
    vy: Math.sin(angle) * cfg.bulletSpeed,
    radius: cfg.bulletRadius,
    age: 0,
    bounces: 0,
    owner: selfId,
  };
  const steps = [];
  for (let t = 1; t <= horizonTicks; t++) {
    const prevX = sim.x;
    const prevY = sim.y;
    sim.age += dt;
    if (sim.age >= cfg.bulletLifetime) break;
    stepBulletPhysics(sim, dt, walls, wt);
    const canHitSelf = sim.age >= cfg.selfSafeTime || sim.bounces > 0;
    steps.push({
      x1: prevX,
      y1: prevY,
      x2: sim.x,
      y2: sim.y,
      r: sim.radius,
      bounces: sim.bounces,
      canHitSelf,
    });
  }
  return steps;
}

function predictEnemyTrajectory(enemy, enemyTurnVel, enemyMoveDir, maze, cfg, horizonTicks) {
  const dt = cfg.dt;
  const walls = maze.walls;
  const wt = maze.wallThickness;
  const speed = enemyMoveDir > 0 ? cfg.forwardSpeed : enemyMoveDir < 0 ? -cfg.reverseSpeed : 0;
  let x = enemy.x;
  let y = enemy.y;
  let ang = enemy.angle;
  const positions = new Array(horizonTicks + 1);
  positions[0] = { x, y, angle: ang };

  for (let t = 1; t <= horizonTicks; t++) {
    // Dampen predicted turn slightly over time
    const decay = t < 18 ? 1 : t < 35 ? 0.5 : 0;
    ang = normalizeAngle(ang + enemyTurnVel * decay * dt);
    const vx = Math.cos(ang) * speed;
    const vy = Math.sin(ang) * speed;
    const res = resolveCircleWalls(x + vx * dt, y + vy * dt, enemy.radius, walls, wt);
    x = res.x;
    y = res.y;
    positions[t] = { x, y, angle: ang };
  }
  return positions;
}

export default {
  id: 'llm_v1_t1_c',
  name: 'LLM Bot (llm_v1_t1_c)',
  author: 'anonymous-llm',
  create() {
    let mazeInfo = null;
    let prevEnemyAngle = null;
    let prevEnemyAlive = true;
    let seenBulletIds = new Set();
    let estEnemyCooldown = 0;
    let enemyTurnVel = 0;
    let enemyMoveDir = 0;
    let scanPhase = 0;
    let cachedAimAngle = null;
    let cachedAimExpireTick = -1;

    return {
      decide(state, helpers) {
        const startTime = nowMs();
        const self = state.self;
        const enemy = state.enemy;
        const cfg = state.config;
        const maze = state.maze;
        const dt = state.dt;

        if (!self || !self.alive) {
          return { forward: false, backward: false, turnLeft: false, turnRight: false, turn: 0, shoot: false };
        }

        if (!mazeInfo || mazeInfo.mazeRef !== maze || state.tick <= 1) {
          mazeInfo = analyzeMaze(maze);
          prevEnemyAngle = null;
          seenBulletIds = new Set();
          estEnemyCooldown = 0;
          enemyTurnVel = 0;
          enemyMoveDir = 0;
          cachedAimAngle = null;
          cachedAimExpireTick = -1;
        }

        // Track enemy motion & shooting cooldown
        estEnemyCooldown = Math.max(0, estEnemyCooldown - dt);
        let enemyActiveBullets = 0;
        for (let i = 0; i < state.bullets.length; i++) {
          const b = state.bullets[i];
          if (b.owner === enemy.id) {
            enemyActiveBullets++;
            if (!seenBulletIds.has(b.id)) {
              estEnemyCooldown = cfg.shootCooldown;
            }
          }
          seenBulletIds.add(b.id);
        }
        if (state.bullets.length === 0 && seenBulletIds.size > 64) {
          seenBulletIds.clear();
        }

        if (enemy.alive) {
          if (prevEnemyAngle !== null && prevEnemyAlive) {
            const rawTurn = angleDiff(prevEnemyAngle, enemy.angle) / dt;
            enemyTurnVel = enemyTurnVel * 0.55 + clamp(rawTurn, -cfg.turnSpeed, cfg.turnSpeed) * 0.45;
          } else {
            enemyTurnVel = 0;
          }
          const eSpd = Math.hypot(enemy.vx, enemy.vy);
          if (eSpd < 10) {
            enemyMoveDir = 0;
          } else {
            const dot = enemy.vx * Math.cos(enemy.angle) + enemy.vy * Math.sin(enemy.angle);
            enemyMoveDir = dot >= 0 ? 1 : -1;
          }
          prevEnemyAngle = enemy.angle;
          prevEnemyAlive = true;
        } else {
          prevEnemyAlive = false;
        }

        // 1. Exact bullet forecast over 102 ticks (~1.7s, covers postKillGrace = 1.6s)
        const FORECAST_TICKS = 102;
        const bulletForecasts = simulateBulletForecast(state.bullets, self.id, maze, cfg, FORECAST_TICKS);

        // Enemy trajectory predictions (moving, stationary, and reverse)
        const enemyPredMove = enemy.alive
          ? predictEnemyTrajectory(enemy, enemyTurnVel, enemyMoveDir, maze, cfg, 75)
          : null;
        const enemyPredStop = enemy.alive
          ? predictEnemyTrajectory(enemy, 0, 0, maze, cfg, 75)
          : null;
        const enemyPredOpp = enemy.alive
          ? predictEnemyTrajectory(enemy, 0, enemyMoveDir === 0 ? 1 : -enemyMoveDir, maze, cfg, 75)
          : null;

        // Enemy potential threat ray (avoid crossing enemy barrel when enemy can shoot)
        let enemyMuzzleRay = null;
        const enemyCanFireSoon =
          enemy.alive && enemyActiveBullets < cfg.maxActiveBullets && estEnemyCooldown < 0.25;
        if (enemyCanFireSoon) {
          const eMuz = computeMuzzlePos(maze, enemy, cfg);
          const ray = helpers.traceRay(maze, eMuz.x, eMuz.y, enemy.angle, {
            maxDist: 520,
            maxBounces: 1,
            bulletRadius: cfg.bulletRadius,
          });
          enemyMuzzleRay = ray.points;
        }

        // 2. Tactical Positioning Goal
        const selfCell = toCellIdx(mazeInfo, self.x, self.y);
        const enemyCell = enemy.alive ? toCellIdx(mazeInfo, enemy.x, enemy.y) : selfCell;
        const nCells = mazeInfo.cols * mazeInfo.rows;
        const cellDistToEnemy = mazeInfo.distMatrix[selfCell * nCells + enemyCell];
        const directDist = enemy.alive ? Math.hypot(enemy.x - self.x, enemy.y - self.y) : 300;
        const hasLOS = enemy.alive
          ? fastLineOfSight(maze, self.x, self.y, enemy.x, enemy.y, cfg.bulletRadius)
          : false;

        // Desired cell selection
        let goalPoint = { x: self.x, y: self.y };
        if (!enemy.alive) {
          // Post-kill grace: move toward most open neighboring cell away from bullets
          let bestCell = selfCell;
          let bestOpenScore = -1e9;
          for (let idx = 0; idx < nCells; idx++) {
            const d = mazeInfo.distMatrix[selfCell * nCells + idx];
            if (d < 0 || d > 2) continue;
            const cPos = cellCenterCoords(mazeInfo, idx);
            let s = mazeInfo.exits[idx] * 25 - d * 5;
            for (let b = 0; b < state.bullets.length; b++) {
              const bd = Math.hypot(cPos.x - state.bullets[b].x, cPos.y - state.bullets[b].y);
              if (bd < 160) s -= (160 - bd) * 0.8;
            }
            if (s > bestOpenScore) {
              bestOpenScore = s;
              bestCell = idx;
            }
          }
          const nextIdx = mazeInfo.nextHop[selfCell * nCells + bestCell];
          goalPoint = cellCenterCoords(mazeInfo, nextIdx >= 0 ? nextIdx : selfCell);
        } else {
          // Combat cell scoring: balance distance, exits (avoid dead-ends), and pressure
          let idealCellDist = 2.2;
          if (enemyActiveBullets >= 4 && self.activeBullets <= 2) {
            idealCellDist = 1.3; // Push when enemy is out of ammo
          } else if (self.activeBullets >= 4) {
            idealCellDist = 3.2; // Kite while waiting for bullets to return
          } else if (state.time > 25) {
            idealCellDist = 1.5; // Avoid timeout draws late in round
          }

          let targetCell = enemyCell;
          let bestCellScore = -1e9;
          for (let idx = 0; idx < nCells; idx++) {
            const dSelf = mazeInfo.distMatrix[selfCell * nCells + idx];
            const dEnemy = mazeInfo.distMatrix[idx * nCells + enemyCell];
            if (dSelf < 0 || dEnemy < 0 || dSelf > 5) continue;
            const openness = mazeInfo.exits[idx];
            let score = -Math.abs(dEnemy - idealCellDist) * 28 - dSelf * 6 + openness * 14;
            if (openness <= 1) score -= 35; // Avoid dead-ends
            if (dEnemy === 0 && enemyActiveBullets < 5) score -= 45; // Avoid point-blank mutual kills
            if (score > bestCellScore) {
              bestCellScore = score;
              targetCell = idx;
            }
          }

          if (targetCell === selfCell) {
            goalPoint = cellCenterCoords(mazeInfo, selfCell);
          } else {
            const hop1 = mazeInfo.nextHop[selfCell * nCells + targetCell];
            if (hop1 >= 0) {
              const p1 = cellCenterCoords(mazeInfo, hop1);
              // Smooth lookahead to hop2 if visible
              const hop2 = mazeInfo.nextHop[hop1 * nCells + targetCell];
              if (hop2 >= 0 && hop2 !== hop1) {
                const p2 = cellCenterCoords(mazeInfo, hop2);
                if (fastLineOfSight(maze, self.x, self.y, p2.x, p2.y, self.radius + 1)) {
                  goalPoint = p2;
                } else {
                  goalPoint = p1;
                }
              } else {
                goalPoint = p1;
              }
            }
          }
        }

        // 3. Offensive Shot Solver (direct predictive + multi-bounce ricochet)
        const canShootThisTick =
          enemy.alive &&
          self.shootCooldown <= dt + 1e-6 &&
          self.activeBullets < cfg.maxActiveBullets;
        const canShootSoon =
          enemy.alive &&
          self.shootCooldown <= dt * 6 &&
          self.activeBullets < cfg.maxActiveBullets;

        let bestImmediateShot = null; // Reachable within 1 tick of turning
        let bestFutureAim = null; // Best angle to turn toward over next few ticks

        if (enemy.alive && (canShootSoon || state.tick % 2 === 0) && nowMs() - startTime < 1.1) {
          const candidateAngles = [];

          // A. Direct lead angles to enemy (stationary, moving, half-lead)
          const toEnemyAng = Math.atan2(enemy.y - self.y, enemy.x - self.x);
          candidateAngles.push(toEnemyAng);
          if (enemyPredMove) {
            const estTicks = clamp(Math.round(directDist / (cfg.bulletSpeed * dt)), 1, 60);
            const ep1 = enemyPredMove[estTicks];
            candidateAngles.push(Math.atan2(ep1.y - self.y, ep1.x - self.x));
            const epHalf = enemyPredMove[(estTicks * 0.5) | 0];
            candidateAngles.push(Math.atan2(epHalf.y - self.y, epHalf.x - self.x));
          }

          // B. Angles immediately reachable on THIS tick (exact current barrel +- maxSingleTurn)
          const maxStepTurn = cfg.turnSpeed * dt;
          for (let k = -4; k <= 4; k++) {
            candidateAngles.push(normalizeAngle(self.angle + (k * maxStepTurn) / 4));
          }

          // C. Cached good ricochet angle from recent tick
          if (cachedAimAngle !== null && state.tick <= cachedAimExpireTick) {
            candidateAngles.push(cachedAimAngle);
            candidateAngles.push(normalizeAngle(cachedAimAngle + 0.025));
            candidateAngles.push(normalizeAngle(cachedAimAngle - 0.025));
          }

          // D. 360-degree staggered ricochet scan (40 rays/tick shifted by scanPhase -> full fine coverage)
          const NUM_SCAN = 40;
          scanPhase = (scanPhase + 1) % 3;
          const phaseOffset = (scanPhase * TWO_PI) / (NUM_SCAN * 3);
          for (let i = 0; i < NUM_SCAN; i++) {
            candidateAngles.push(normalizeAngle(-Math.PI + phaseOffset + (i * TWO_PI) / NUM_SCAN));
          }

          // Fast filter using traceRay against moving & stationary enemy targets
          const estLeadTicks = clamp(Math.round((directDist * 1.15) / (cfg.bulletSpeed * dt)), 2, 55);
          const leadPos = enemyPredMove ? enemyPredMove[estLeadTicks] : enemy;
          const rayTargets = [
            {
              id: 'enemy_lead',
              x: leadPos.x,
              y: leadPos.y,
              radius: enemy.radius * 0.92,
            },
            {
              id: 'enemy_cur',
              x: enemy.x,
              y: enemy.y,
              radius: enemy.radius * 0.85,
            },
            {
              id: 'self',
              x: self.x,
              y: self.y,
              radius: self.radius + 3,
              ignoreFirstBounce: true,
            },
          ];

          const maxRayDist = self.activeBullets >= 4 ? 360 : self.activeBullets === 3 ? 580 : 820;
          const maxBounces = self.activeBullets >= 4 ? 1 : 2;
          const approxMuzX = self.x + Math.cos(self.angle) * (cfg.turretLength + 2);
          const approxMuzY = self.y + Math.sin(self.angle) * (cfg.turretLength + 2);

          const promising = [];
          for (let i = 0; i < candidateAngles.length; i++) {
            const ang = candidateAngles[i];
            const turnNeeded = Math.abs(angleDiff(self.angle, ang));
            // Compute muzzle for candidate angle
            const testTank = { x: self.x, y: self.y, angle: ang, radius: self.radius };
            const muz = turnNeeded < 0.25
              ? computeMuzzlePos(maze, testTank, cfg)
              : {
                  x: fastLineOfSight(maze, self.x, self.y, self.x + Math.cos(ang) * 20, self.y + Math.sin(ang) * 20, 2.5)
                    ? self.x + Math.cos(ang) * 20
                    : self.x + Math.cos(ang) * (self.radius * 0.6),
                  y: fastLineOfSight(maze, self.x, self.y, self.x + Math.cos(ang) * 20, self.y + Math.sin(ang) * 20, 2.5)
                    ? self.y + Math.sin(ang) * 20
                    : self.y + Math.sin(ang) * (self.radius * 0.6),
                };

            const res = helpers.traceRay(maze, muz.x, muz.y, ang, {
              maxDist: maxRayDist,
              maxBounces,
              bulletRadius: cfg.bulletRadius,
              targets: rayTargets,
            });

            if (res.hitTarget && res.hitTarget.id !== 'self') {
              const hitDist = res.hitTarget.dist;
              const bounces = res.hitTarget.bounces;
              const q = 300 - hitDist * 0.26 - bounces * 28 - turnNeeded * 42;
              promising.push({ ang, q, hitDist, bounces, turnNeeded });
            }
          }

          // Sort promising angles and refine top 3 with exact dynamic bullet vs enemy trajectories
          promising.sort((a, b) => b.q - a.q);
          const checkCount = Math.min(4, promising.length);

          // Add fine angular perturbations around top ray hit
          const evalAngles = [];
          for (let i = 0; i < checkCount; i++) {
            const baseAng = promising[i].ang;
            evalAngles.push(baseAng);
            if (i < 2) {
              evalAngles.push(normalizeAngle(baseAng + 0.018));
              evalAngles.push(normalizeAngle(baseAng - 0.018));
            }
          }

          for (let i = 0; i < evalAngles.length; i++) {
            if (nowMs() - startTime > 1.35) break;
            const ang = evalAngles[i];
            const diff = angleDiff(self.angle, ang);
            const absDiff = Math.abs(diff);
            const reachableNow = absDiff <= maxStepTurn + 0.012;
            const actualAng = reachableNow
              ? normalizeAngle(self.angle + clamp(diff / maxStepTurn, -1, 1) * maxStepTurn)
              : ang;

            const testTank = { x: self.x, y: self.y, angle: actualAng, radius: self.radius };
            const muz = computeMuzzlePos(maze, testTank, cfg);
            const simSteps = simulateSingleBullet(muz.x, muz.y, actualAng, self.id, maze, cfg, 72);

            let hitMoveTick = -1;
            let hitStopTick = -1;
            let hitOppTick = -1;
            let hitBounces = 0;
            let minEnemyDistSq = Infinity;
            const hitR = enemy.radius + cfg.bulletRadius - 0.8;

            for (let t = 0; t < simSteps.length; t++) {
              const st = simSteps[t];
              const tickIdx = t + 1;
              if (hitMoveTick === -1 && enemyPredMove[tickIdx]) {
                const ep = enemyPredMove[tickIdx];
                if (segmentCircleHit(st.x1, st.y1, st.x2, st.y2, ep.x, ep.y, hitR) !== null) {
                  hitMoveTick = tickIdx;
                  hitBounces = st.bounces;
                }
                const dSq = pointSegmentDistSq(ep.x, ep.y, st.x1, st.y1, st.x2, st.y2);
                if (dSq < minEnemyDistSq) minEnemyDistSq = dSq;
              }
              if (hitStopTick === -1 && enemyPredStop[tickIdx]) {
                const ep = enemyPredStop[tickIdx];
                if (segmentCircleHit(st.x1, st.y1, st.x2, st.y2, ep.x, ep.y, hitR) !== null) {
                  hitStopTick = tickIdx;
                  if (hitMoveTick === -1) hitBounces = st.bounces;
                }
              }
              if (hitOppTick === -1 && enemyPredOpp[tickIdx]) {
                const ep = enemyPredOpp[tickIdx];
                if (segmentCircleHit(st.x1, st.y1, st.x2, st.y2, ep.x, ep.y, hitR) !== null) {
                  hitOppTick = tickIdx;
                }
              }
            }

            if (hitMoveTick === -1 && hitStopTick === -1) continue;

            const primaryTick = hitMoveTick !== -1 ? hitMoveTick : hitStopTick;
            // Ammo discipline: reserve last bullet(s) for fast / multi-mode hits
            const multiModeHit =
              (hitMoveTick !== -1 ? 1 : 0) + (hitStopTick !== -1 ? 1 : 0) + (hitOppTick !== -1 ? 1 : 0);
            if (self.activeBullets === 4 && primaryTick > 34 && multiModeHit < 2) continue;
            if (self.activeBullets === 3 && primaryTick > 52 && multiModeHit < 2) continue;

            let shotScore = 500 - primaryTick * 4.5 - hitBounces * 26 + multiModeHit * 65;
            if (hitMoveTick !== -1) shotScore += 55;
            if (hitStopTick !== -1) shotScore += 35;

            if (!bestFutureAim || shotScore - absDiff * 55 > bestFutureAim.aimScore) {
              bestFutureAim = {
                angle: ang,
                aimScore: shotScore - absDiff * 55,
                shotScore,
                primaryTick,
              };
            }

            if (reachableNow && canShootThisTick) {
              const turnCmd = clamp(diff / maxStepTurn, -1, 1);
              if (!bestImmediateShot || shotScore > bestImmediateShot.shotScore) {
                bestImmediateShot = {
                  angle: actualAng,
                  turnCmd,
                  shotScore,
                  primaryTick,
                  hitBounces,
                };
              }
            }
          }

          if (bestFutureAim) {
            cachedAimAngle = bestFutureAim.angle;
            cachedAimExpireTick = state.tick + 6;
          }
        }

        // Desired turret/body orientation when moving
        let desiredHeading = Math.atan2(goalPoint.y - self.y, goalPoint.x - self.x);
        let reverseKite = false;
        if (enemy.alive) {
          if (bestFutureAim && (canShootSoon || bestFutureAim.primaryTick < 40)) {
            desiredHeading = bestFutureAim.angle;
          } else if (hasLOS && directDist < 340 && self.activeBullets < cfg.maxActiveBullets) {
            desiredHeading = Math.atan2(enemy.y - self.y, enemy.x - self.x);
            if (directDist < 175) reverseKite = true;
          }
        }

        // Find nearest threatening bullet to generate perpendicular dodge directions
        let nearestBulletThreat = null;
        let nearestThreatDistSq = Infinity;
        for (let b = 0; b < state.bullets.length; b++) {
          const bul = state.bullets[b];
          const dx = self.x - bul.x;
          const dy = self.y - bul.y;
          const dSq = dx * dx + dy * dy;
          const dot = dx * bul.vx + dy * bul.vy;
          if (dSq < 320 * 320 && (dot > -4000 || dSq < 110 * 110)) {
            if (dSq < nearestThreatDistSq) {
              nearestThreatDistSq = dSq;
              nearestBulletThreat = bul;
            }
          }
        }

        // 4. Rollout Movement Planner (exact physics + bullet collision avoidance)
        const ROLLOUT_TICKS = 36;
        const EXTRA_CHECK_TICKS = 66;
        const candidates = [];

        // Policy 0: Smart tactical goal / aim tracker
        candidates.push({ kind: 'goal', reverse: reverseKite });
        if (!reverseKite) candidates.push({ kind: 'goal', reverse: true });

        // Fixed & two-phase evasion maneuvers
        candidates.push({ kind: 'const', move1: 1, turn1: 0, split: 36, move2: 1, turn2: 0 });
        candidates.push({ kind: 'const', move1: -1, turn1: 0, split: 36, move2: -1, turn2: 0 });
        candidates.push({ kind: 'const', move1: 1, turn1: -1, split: 16, move2: 1, turn2: 0 });
        candidates.push({ kind: 'const', move1: 1, turn1: 1, split: 16, move2: 1, turn2: 0 });
        candidates.push({ kind: 'const', move1: -1, turn1: -1, split: 16, move2: -1, turn2: 0 });
        candidates.push({ kind: 'const', move1: -1, turn1: 1, split: 16, move2: -1, turn2: 0 });
        candidates.push({ kind: 'const', move1: 1, turn1: -1, split: 36, move2: 1, turn2: -1 });
        candidates.push({ kind: 'const', move1: 1, turn1: 1, split: 36, move2: 1, turn2: 1 });
        candidates.push({ kind: 'const', move1: 0, turn1: 0, split: 36, move2: 0, turn2: 0 });
        // Stop-and-reverse juke (beats lead shots & angled corridor bounces)
        candidates.push({ kind: 'const', move1: 1, turn1: 0, split: 11, move2: -1, turn2: 0 });
        candidates.push({ kind: 'const', move1: -1, turn1: 0, split: 11, move2: 1, turn2: 0 });

        // Perpendicular bullet dodge policies
        if (nearestBulletThreat) {
          const bAng = Math.atan2(nearestBulletThreat.vy, nearestBulletThreat.vx);
          candidates.push({ kind: 'heading', targetAng: normalizeAngle(bAng + HALF_PI) });
          candidates.push({ kind: 'heading', targetAng: normalizeAngle(bAng - HALF_PI) });
        }

        // If we have an immediate shot candidate, add dedicated shoot-on-tick-1 policies (move = 0, 1, -1)
        if (bestImmediateShot) {
          candidates.push({ kind: 'shoot1', move1: 0, shot: bestImmediateShot });
          candidates.push({ kind: 'shoot1', move1: -1, shot: bestImmediateShot });
          candidates.push({ kind: 'shoot1', move1: 1, shot: bestImmediateShot });
        }

        function evaluateCandidate(cand) {
          let x = self.x;
          let y = self.y;
          let ang = self.angle;
          let firstMove = 0;
          let firstTurn = 0;
          let extraBulletSteps = null;

          let hitTick = 9999;
          let dangerPenalty = 0;
          let wallScrapeCount = 0;
          let minSelfBulletClearance = Infinity;

          const maxStepTurn = cfg.turnSpeed * dt;
          const walls = maze.walls;
          const wt = maze.wallThickness;

          for (let t = 1; t <= ROLLOUT_TICKS; t++) {
            let moveDir = 0;
            let turnRate = 0;

            if (cand.kind === 'shoot1' && t === 1) {
              turnRate = cand.shot.turnCmd;
              moveDir = cand.move1;
            } else if (cand.kind === 'goal' || (cand.kind === 'shoot1' && t > 1)) {
              const gx = goalPoint.x - x;
              const gy = goalPoint.y - y;
              const gDist = Math.hypot(gx, gy);
              const useRev = cand.kind === 'goal' ? cand.reverse : reverseKite;

              if (bestFutureAim && canShootSoon && t <= 10 && cand.kind !== 'shoot1') {
                const dA = angleDiff(ang, bestFutureAim.angle);
                turnRate = clamp(dA / maxStepTurn, -1, 1);
                moveDir = gDist > 18 ? (Math.cos(angleDiff(ang, Math.atan2(gy, gx))) >= 0 ? 1 : -1) : 0;
              } else if (useRev && enemy.alive) {
                const aimDiff = angleDiff(ang, desiredHeading);
                turnRate = clamp(aimDiff / maxStepTurn, -1, 1);
                moveDir = -1;
              } else if (gDist > 10) {
                const moveAng = Math.atan2(gy, gx);
                const fwdDiff = angleDiff(ang, moveAng);
                const revDiff = angleDiff(normalizeAngle(ang + Math.PI), moveAng);
                if (Math.abs(fwdDiff) <= Math.PI * 0.68) {
                  turnRate = clamp(fwdDiff / maxStepTurn, -1, 1);
                  moveDir = Math.abs(fwdDiff) < 1.15 ? 1 : 0;
                } else {
                  turnRate = clamp(revDiff / maxStepTurn, -1, 1);
                  moveDir = Math.abs(revDiff) < 0.9 ? -1 : 0;
                }
              } else {
                const aimDiff = angleDiff(ang, desiredHeading);
                turnRate = clamp(aimDiff / maxStepTurn, -1, 1);
                moveDir = 0;
              }
            } else if (cand.kind === 'heading') {
              const fwdDiff = angleDiff(ang, cand.targetAng);
              const revDiff = angleDiff(normalizeAngle(ang + Math.PI), cand.targetAng);
              if (Math.abs(fwdDiff) <= Math.abs(revDiff)) {
                turnRate = clamp(fwdDiff / maxStepTurn, -1, 1);
                moveDir = 1;
              } else {
                turnRate = clamp(revDiff / maxStepTurn, -1, 1);
                moveDir = -1;
              }
            } else {
              if (t <= cand.split) {
                moveDir = cand.move1;
                turnRate = cand.turn1;
              } else {
                moveDir = cand.move2;
                turnRate = cand.turn2;
              }
            }

            if (t === 1) {
              firstMove = moveDir;
              firstTurn = turnRate;
            }

            // Exact tank step
            ang = normalizeAngle(ang + turnRate * maxStepTurn);
            const speed = moveDir > 0 ? cfg.forwardSpeed : moveDir < 0 ? -cfg.reverseSpeed : 0;
            const res = resolveCircleWalls(
              x + Math.cos(ang) * speed * dt,
              y + Math.sin(ang) * speed * dt,
              self.radius,
              walls,
              wt
            );
            x = res.x;
            y = res.y;
            if (res.collided && moveDir !== 0) wallScrapeCount++;

            // Tank-vs-tank push parity
            if (enemy.alive && enemyPredMove && enemyPredMove[t]) {
              const ep = enemyPredMove[t];
              const dx = ep.x - x;
              const dy = ep.y - y;
              const d = Math.hypot(dx, dy);
              const minD = self.radius + enemy.radius;
              if (d > 1e-6 && d < minD) {
                const push = (minD - d) * 0.5;
                x -= (dx / d) * push;
                y -= (dy / d) * push;
              }
            }

            // Spawn our own shot on tick 1 after tank move (exact engine order!)
            if (t === 1 && cand.kind === 'shoot1') {
              const muz = computeMuzzlePos(maze, { x, y, angle: ang, radius: self.radius }, cfg);
              extraBulletSteps = simulateSingleBullet(muz.x, muz.y, ang, self.id, maze, cfg, FORECAST_TICKS);
            }

            // Check collisions against all forecasted bullets at tick t
            const idx = t - 1;
            const timeWeight = 1.0 / (1 + t * 0.06);
            for (let b = 0; b < bulletForecasts.length; b++) {
              const steps = bulletForecasts[b];
              if (idx >= steps.length) continue;
              const st = steps[idx];
              if (!st.canHitSelf) continue;
              const hitR = self.radius + st.r;
              if (segmentCircleHit(st.x1, st.y1, st.x2, st.y2, x, y, hitR) !== null) {
                if (t < hitTick) hitTick = t;
              } else {
                const dSq = pointSegmentDistSq(x, y, st.x1, st.y1, st.x2, st.y2);
                const safeR = hitR + 20;
                if (dSq < safeR * safeR) {
                  const pen = safeR - Math.sqrt(dSq);
                  dangerPenalty += pen * pen * 0.9 * timeWeight;
                }
              }
            }

            // Check collision against our own newly fired bullet
            if (extraBulletSteps && idx < extraBulletSteps.length) {
              const st = extraBulletSteps[idx];
              if (st.canHitSelf) {
                const hitR = self.radius + st.r;
                if (segmentCircleHit(st.x1, st.y1, st.x2, st.y2, x, y, hitR) !== null) {
                  if (t < hitTick) hitTick = t;
                  minSelfBulletClearance = 0;
                } else {
                  const d = Math.sqrt(pointSegmentDistSq(x, y, st.x1, st.y1, st.x2, st.y2)) - hitR;
                  if (d < minSelfBulletClearance) minSelfBulletClearance = d;
                  if (d < 16) dangerPenalty += (16 - d) * (16 - d) * 1.4;
                }
              }
            }

            // Penalty for crossing enemy's active muzzle line early
            if (enemyMuzzleRay && t <= 16) {
              for (let s = 0; s < enemyMuzzleRay.length - 1; s++) {
                const p1 = enemyMuzzleRay[s];
                const p2 = enemyMuzzleRay[s + 1];
                const dSq = pointSegmentDistSq(x, y, p1.x, p1.y, p2.x, p2.y);
                const warnR = self.radius + cfg.bulletRadius + 6;
                if (dSq < warnR * warnR) {
                  dangerPenalty += (warnR - Math.sqrt(dSq)) * 2.2 * (s === 0 ? 1.0 : 0.45);
                }
              }
            }
          }

          // Residual stationary horizon check (ticks 37..EXTRA_CHECK_TICKS) to prevent corner traps
          for (let t = ROLLOUT_TICKS + 1; t <= EXTRA_CHECK_TICKS; t++) {
            const idx = t - 1;
            for (let b = 0; b < bulletForecasts.length; b++) {
              const steps = bulletForecasts[b];
              if (idx >= steps.length) continue;
              const st = steps[idx];
              if (!st.canHitSelf) continue;
              const hitR = self.radius + st.r + 1.5;
              if (segmentCircleHit(st.x1, st.y1, st.x2, st.y2, x, y, hitR) !== null) {
                dangerPenalty += 240 / (t - ROLLOUT_TICKS + 4);
              }
            }
            if (extraBulletSteps && idx < extraBulletSteps.length) {
              const st = extraBulletSteps[idx];
              if (st.canHitSelf) {
                const hitR = self.radius + st.r;
                const d = Math.sqrt(pointSegmentDistSq(x, y, st.x1, st.y1, st.x2, st.y2)) - hitR;
                if (d < minSelfBulletClearance) minSelfBulletClearance = d;
                if (d < 6) {
                  if (t < hitTick) hitTick = t;
                }
              }
            }
          }

          // Terminal positional evaluation
          let score = 0;
          if (hitTick < 9999) {
            score -= 1e7 - hitTick * 50000;
          }
          score -= dangerPenalty;
          score -= wallScrapeCount * 1.8;

          const endCell = toCellIdx(mazeInfo, x, y);
          score += mazeInfo.exits[endCell] * 9;

          const distToGoal = Math.hypot(goalPoint.x - x, goalPoint.y - y);
          score -= distToGoal * 0.42;

          if (enemy.alive) {
            const endEnemy = enemyPredMove ? enemyPredMove[ROLLOUT_TICKS] : enemy;
            const endDist = Math.hypot(endEnemy.x - x, endEnemy.y - y);
            // Avoid point-blank mutual destruction when enemy can shoot
            if (endDist < 68 && enemyActiveBullets < cfg.maxActiveBullets) {
              score -= (68 - endDist) * 4.5;
            }
            const aimErr = Math.abs(angleDiff(ang, desiredHeading));
            score -= aimErr * 16;
          }

          // Bonus for safe confirmed shot on tick 1
          let willShoot = false;
          if (cand.kind === 'shoot1') {
            if (hitTick === 9999 && minSelfBulletClearance > 8) {
              score += 180 + cand.shot.shotScore * 0.55;
              willShoot = true;
            } else {
              // Unsafe shot (risk of self-kill or prevents dodging) -> reject shooting
              score -= 50000;
            }
          }

          return {
            score,
            hitTick,
            firstMove,
            firstTurn,
            willShoot,
          };
        }

        let bestEval = null;
        for (let i = 0; i < candidates.length; i++) {
          const ev = evaluateCandidate(candidates[i]);
          if (!bestEval || ev.score > bestEval.score) {
            bestEval = ev;
          }
        }

        // Extra safety check: if bestEval shoots, verify there isn't a non-shooting dodge that avoids imminent danger much better
        let shootCmd = bestEval.willShoot && enemy.alive && canShootThisTick;
        const turnVal = clamp(bestEval.firstTurn, -1, 1);

        return {
          forward: bestEval.firstMove > 0,
          backward: bestEval.firstMove < 0,
          turnLeft: turnVal < -1e-4,
          turnRight: turnVal > 1e-4,
          turn: turnVal,
          shoot: shootCmd,
        };
      },
    };
  },
};