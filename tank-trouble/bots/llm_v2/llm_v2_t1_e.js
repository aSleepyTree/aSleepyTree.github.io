// llm [high] [Agent-10] #0
// Exact-physics kinodynamic rollout evasion + 360-deg multi-branch ricochet crossfire + turn-time duel awareness.

function normalizeAngle(a) {
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}

function angleDiff(from, to) {
  return normalizeAngle(to - from);
}

function closestPointDistSq(px, py, x1, y1, x2, y2) {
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
  const cx = x1 + t * dx - px;
  const cy = y1 + t * dy - py;
  return cx * cx + cy * cy;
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
  const inv2a = 1 / (2 * a);
  const t1 = (-b - disc) * inv2a;
  const t2 = (-b + disc) * inv2a;
  if (t1 >= 0 && t1 <= 1) return t1;
  if (t2 >= 0 && t2 <= 1) return t2;
  return null;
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

function stepBulletExact(b, dt, walls, wallThickness) {
  let remDt = dt;
  const pad = b.radius + wallThickness * 0.5;
  for (let iter = 0; iter < 5 && remDt > 1e-6; iter++) {
    const dx = b.vx * remDt;
    const dy = b.vy * remDt;
    const invDx = Math.abs(dx) < 1e-9 ? 0 : 1 / dx;
    const invDy = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;
    let best = null;
    for (let i = 0; i < walls.length; i++) {
      const hit = intersectRayExpandedSegment(b.x, b.y, dx, dy, invDx, invDy, walls[i], pad);
      if (hit && (!best || hit.t < best.t)) best = hit;
    }
    if (!best) {
      b.x += dx;
      b.y += dy;
      break;
    }
    const eps = 1e-4;
    b.x += dx * Math.max(0, best.t - eps);
    b.y += dy * Math.max(0, best.t - eps);
    if (best.nx !== 0) b.vx = -b.vx;
    if (best.ny !== 0) b.vy = -b.vy;
    b.bounces += 1;
    remDt *= Math.max(0, 1 - best.t);
  }
}

function hasClearRay(walls, wallThickness, x1, y1, x2, y2, radius) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const d = Math.hypot(dx, dy);
  if (d < 1e-6) return true;
  const invDx = Math.abs(dx) < 1e-9 ? 0 : 1 / dx;
  const invDy = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;
  const pad = radius + wallThickness * 0.5;
  for (let i = 0; i < walls.length; i++) {
    const hit = intersectRayExpandedSegment(x1, y1, dx, dy, invDx, invDy, walls[i], pad);
    if (hit && hit.t * d < d - 1.0) return false;
  }
  return true;
}

function getMuzzlePos(maze, x, y, angle, tankRadius, turretLength) {
  const ca = Math.cos(angle);
  const sa = Math.sin(angle);
  const mx = x + ca * (turretLength + 2);
  const my = y + sa * (turretLength + 2);
  if (!hasClearRay(maze.walls, maze.wallThickness, x, y, mx, my, 2.5)) {
    return { x: x + ca * (tankRadius * 0.6), y: y + sa * (tankRadius * 0.6) };
  }
  return { x: mx, y: my };
}

function buildMazeCache(maze) {
  const { cols, rows, cellSize, walls, wallThickness, cells } = maze;
  const pad = 28 + wallThickness * 0.5;
  const cellWalls = new Array(cols * rows);
  const cellExits = new Uint8Array(cols * rows);

  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const idx = r * cols + c;
      const cell = cells[r][c];
      cellExits[idx] = (!cell.N ? 1 : 0) + (!cell.E ? 1 : 0) + (!cell.S ? 1 : 0) + (!cell.W ? 1 : 0);

      const minX = c * cellSize - pad;
      const maxX = (c + 1) * cellSize + pad;
      const minY = r * cellSize - pad;
      const maxY = (r + 1) * cellSize + pad;
      const list = [];
      for (let i = 0; i < walls.length; i++) {
        const w = walls[i];
        const wx1 = Math.min(w.x1, w.x2);
        const wx2 = Math.max(w.x1, w.x2);
        const wy1 = Math.min(w.y1, w.y2);
        const wy2 = Math.max(w.y1, w.y2);
        if (wx2 >= minX && wx1 <= maxX && wy2 >= minY && wy1 <= maxY) {
          list.push(w);
        }
      }
      cellWalls[idx] = list;
    }
  }

  return { cols, rows, cellSize, walls, wallThickness, cells, cellWalls, cellExits };
}

function resolveTankWallsFast(cache, x, y, radius) {
  const minDist = radius + cache.wallThickness * 0.5;
  const minDistSq = minDist * minDist;
  let cx = x;
  let cy = y;
  const c = Math.max(0, Math.min(cache.cols - 1, Math.floor(cx / cache.cellSize)));
  const r = Math.max(0, Math.min(cache.rows - 1, Math.floor(cy / cache.cellSize)));
  const walls = cache.cellWalls[r * cache.cols + c];

  for (let pass = 0; pass < 3; pass++) {
    let any = false;
    for (let i = 0; i < walls.length; i++) {
      const w = walls[i];
      const wx = w.x2 - w.x1;
      const wy = w.y2 - w.y1;
      const lenSq = wx * wx + wy * wy;
      let t = lenSq > 1e-9 ? ((cx - w.x1) * wx + (cy - w.y1) * wy) / lenSq : 0;
      if (t < 0) t = 0;
      else if (t > 1) t = 1;
      const dx = cx - (w.x1 + t * wx);
      const dy = cy - (w.y1 + t * wy);
      const dSq = dx * dx + dy * dy;
      if (dSq < minDistSq) {
        any = true;
        const d = Math.sqrt(dSq);
        if (d > 1e-6) {
          const push = (minDist - d) / d;
          cx += dx * push;
          cy += dy * push;
        } else {
          if (w.orientation === 'H') cy += minDist;
          else cx += minDist;
        }
      }
    }
    if (!any) break;
  }
  return { x: cx, y: cy };
}

function minWallDistFast(cache, x, y) {
  const c = Math.max(0, Math.min(cache.cols - 1, Math.floor(x / cache.cellSize)));
  const r = Math.max(0, Math.min(cache.rows - 1, Math.floor(y / cache.cellSize)));
  const walls = cache.cellWalls[r * cache.cols + c];
  let bestSq = 1e9;
  for (let i = 0; i < walls.length; i++) {
    const w = walls[i];
    const dSq = closestPointDistSq(x, y, w.x1, w.y1, w.x2, w.y2);
    if (dSq < bestSq) bestSq = dSq;
  }
  return Math.sqrt(bestSq) - cache.wallThickness * 0.5;
}

function computeCellDistances(cache, startC, startR) {
  const n = cache.cols * cache.rows;
  const dists = new Int16Array(n).fill(999);
  const startIdx = startR * cache.cols + startC;
  dists[startIdx] = 0;
  const q = new Int16Array(n);
  let head = 0;
  let tail = 0;
  q[tail++] = startIdx;

  while (head < tail) {
    const cur = q[head++];
    const d = dists[cur] + 1;
    const r = Math.floor(cur / cache.cols);
    const c = cur - r * cache.cols;
    const cell = cache.cells[r][c];
    if (!cell.N && r > 0) {
      const ni = (r - 1) * cache.cols + c;
      if (dists[ni] > d) { dists[ni] = d; q[tail++] = ni; }
    }
    if (!cell.E && c + 1 < cache.cols) {
      const ni = r * cache.cols + (c + 1);
      if (dists[ni] > d) { dists[ni] = d; q[tail++] = ni; }
    }
    if (!cell.S && r + 1 < cache.rows) {
      const ni = (r + 1) * cache.cols + c;
      if (dists[ni] > d) { dists[ni] = d; q[tail++] = ni; }
    }
    if (!cell.W && c > 0) {
      const ni = r * cache.cols + (c - 1);
      if (dists[ni] > d) { dists[ni] = d; q[tail++] = ni; }
    }
  }
  return dists;
}

function traceRaySegments(walls, wallThickness, startX, startY, angle, maxDist, maxBounces, bulletRadius) {
  const pad = bulletRadius + wallThickness * 0.5;
  let x = startX;
  let y = startY;
  let vx = Math.cos(angle);
  let vy = Math.sin(angle);
  let traveled = 0;
  const segments = [];

  for (let seg = 0; seg <= maxBounces && traveled < maxDist; seg++) {
    const rem = maxDist - traveled;
    const dx = vx * rem;
    const dy = vy * rem;
    const invDx = Math.abs(dx) < 1e-9 ? 0 : 1 / dx;
    const invDy = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;

    let wallHit = null;
    for (let i = 0; i < walls.length; i++) {
      const hit = intersectRayExpandedSegment(x, y, dx, dy, invDx, invDy, walls[i], pad);
      if (hit && (!wallHit || hit.t < wallHit.t)) wallHit = hit;
    }

    const wallT = wallHit ? wallHit.t : 1;
    const segLen = rem * wallT;
    const endX = x + vx * segLen;
    const endY = y + vy * segLen;

    segments.push({
      x0: x,
      y0: y,
      x1: endX,
      y1: endY,
      vx,
      vy,
      d0: traveled,
      d1: traveled + segLen,
      bounces: seg,
      minX: Math.min(x, endX),
      maxX: Math.max(x, endX),
      minY: Math.min(y, endY),
      maxY: Math.max(y, endY),
    });

    traveled += segLen;
    if (!wallHit) break;

    const backoff = Math.max(0, segLen - 4e-4);
    x = x + vx * backoff;
    y = y + vy * backoff;
    if (wallHit.nx !== 0) vx = -vx;
    if (wallHit.ny !== 0) vy = -vy;
  }

  return segments;
}

export default {
  id: 'llm_v2_t1_e',
  name: 'LLM Bot (llm_v2_t1_e)',
  author: 'anonymous-llm',

  create() {
    let cache = null;
    let cachedMazeRef = null;
    let prevTick = -1;
    let prevEnemyAngle = null;
    let enemyTurnSmooth = 0;
    let seenEnemyBulletIds = new Set();
    let seenOwnBulletIds = new Set();
    let enemyCooldownEst = 0;
    let lastOwnShotTime = 0;
    let cellStagnation = null;

    return {
      decide(state, helpers) {
        const { self, enemy, bullets, maze, config, dt } = state;
        if (!self.alive) {
          return { forward: false, backward: false, turn: 0, shoot: false };
        }

        if (maze !== cachedMazeRef || state.tick <= 1) {
          cache = buildMazeCache(maze);
          cachedMazeRef = maze;
          prevEnemyAngle = null;
          enemyTurnSmooth = 0;
          seenEnemyBulletIds = new Set();
          seenOwnBulletIds = new Set();
          enemyCooldownEst = 0;
          lastOwnShotTime = 0;
          cellStagnation = new Float32Array(cache.cols * cache.rows);
        }

        // Track enemy turn rate & shot cooldowns
        if (prevEnemyAngle !== null && state.tick === prevTick + 1) {
          const rawTurn = angleDiff(prevEnemyAngle, enemy.angle) / dt;
          enemyTurnSmooth = enemyTurnSmooth * 0.55 + rawTurn * 0.45;
        } else {
          enemyTurnSmooth = 0;
        }
        prevEnemyAngle = enemy.angle;
        prevTick = state.tick;

        enemyCooldownEst = Math.max(0, enemyCooldownEst - dt);
        let enemyActiveBullets = 0;
        for (let i = 0; i < bullets.length; i++) {
          const b = bullets[i];
          if (b.owner === enemy.id) {
            enemyActiveBullets++;
            if (!seenEnemyBulletIds.has(b.id)) {
              seenEnemyBulletIds.add(b.id);
              if (b.age <= dt * 2.5) {
                enemyCooldownEst = Math.max(0, config.shootCooldown - b.age);
              }
            }
          } else if (b.owner === self.id) {
            if (!seenOwnBulletIds.has(b.id)) {
              seenOwnBulletIds.add(b.id);
              lastOwnShotTime = state.time;
            }
          }
        }

        // 1. Exact future simulation of all active bullets (up to 135 ticks = 2.25s)
        const SIM_BULLET_TICKS = 135;
        const nCells = cache.cols * cache.rows;
        const cellBulletTraffic = new Uint16Array(nCells);
        const simBullets = [];

        for (let i = 0; i < bullets.length; i++) {
          const src = bullets[i];
          const maxSteps = Math.min(SIM_BULLET_TICKS, Math.max(1, Math.ceil(src.remainingLife / dt)));
          const xs = new Float32Array(maxSteps + 1);
          const ys = new Float32Array(maxSteps + 1);
          const lethal = new Uint8Array(maxSteps + 1);

          const sim = {
            x: src.x,
            y: src.y,
            vx: src.vx,
            vy: src.vy,
            radius: src.radius,
            age: src.age,
            bounces: src.bounces,
          };
          xs[0] = sim.x;
          ys[0] = sim.y;
          lethal[0] = src.owner !== self.id || sim.age >= config.selfSafeTime || sim.bounces > 0 ? 1 : 0;

          for (let t = 1; t <= maxSteps; t++) {
            sim.age += dt;
            stepBulletExact(sim, dt, cache.walls, cache.wallThickness);
            xs[t] = sim.x;
            ys[t] = sim.y;
            lethal[t] = src.owner !== self.id || sim.age >= config.selfSafeTime || sim.bounces > 0 ? 1 : 0;

            if (t <= 75 && (t & 1) === 1) {
              const bc = Math.max(0, Math.min(cache.cols - 1, Math.floor(sim.x / cache.cellSize)));
              const br = Math.max(0, Math.min(cache.rows - 1, Math.floor(sim.y / cache.cellSize)));
              cellBulletTraffic[br * cache.cols + bc] += 1;
            }
          }

          simBullets.push({
            id: src.id,
            owner: src.owner,
            radius: src.radius,
            maxSteps,
            xs,
            ys,
            lethal,
          });
        }

        // Virtual imminent enemy shots (time-delayed by exact enemy turn time + cooldown!)
        const virtualBullets = [];
        const distToEnemy = Math.hypot(enemy.x - self.x, enemy.y - self.y);
        const enemyHasDirectLOSNow = enemy.alive && distToEnemy < 480 &&
          hasClearRay(cache.walls, cache.wallThickness, enemy.x, enemy.y, self.x, self.y, 3.5);

        const maxTurnPerTick = config.turnSpeed * dt;
        const cdDelayTicks = Math.ceil(enemyCooldownEst / dt);

        if (enemy.alive && enemyActiveBullets < config.maxActiveBullets && cdDelayTicks <= 12) {
          const spawnVirtual = (ang, delayTicks, flightTicks, weight) => {
            const totalLen = delayTicks + flightTicks;
            const emuz = getMuzzlePos(maze, enemy.x, enemy.y, ang, enemy.radius, config.turretLength);
            const xs = new Float32Array(totalLen + 1);
            const ys = new Float32Array(totalLen + 1);
            const vsim = {
              x: emuz.x,
              y: emuz.y,
              vx: Math.cos(ang) * config.bulletSpeed,
              vy: Math.sin(ang) * config.bulletSpeed,
              radius: config.bulletRadius,
              bounces: 0,
            };
            for (let t = 0; t <= delayTicks; t++) {
              xs[t] = vsim.x;
              ys[t] = vsim.y;
            }
            for (let t = delayTicks + 1; t <= totalLen; t++) {
              stepBulletExact(vsim, dt, cache.walls, cache.wallThickness);
              xs[t] = vsim.x;
              ys[t] = vsim.y;
            }
            virtualBullets.push({ radius: config.bulletRadius, startStep: delayTicks + 1, maxSteps: totalLen, xs, ys, weight });
          };

          // Ray 1: Current enemy barrel angle (including bounces!)
          spawnVirtual(enemy.angle, cdDelayTicks, 42, 1.25);

          // Ray 2: Enemy turning directly toward our current position & firing as soon as aligned
          if (distToEnemy < 380 && enemyHasDirectLOSNow) {
            const angToSelf = Math.atan2(self.y - enemy.y, self.x - enemy.x);
            const diff = Math.abs(angleDiff(enemy.angle, angToSelf));
            const turnDelay = Math.ceil(diff / maxTurnPerTick);
            if (diff > 0.04 && turnDelay <= 22) {
              const fireTick = Math.max(cdDelayTicks, turnDelay);
              spawnVirtual(angToSelf, fireTick, Math.max(18, 42 - fireTick), Math.max(0.45, 1.15 - turnDelay * 0.035));
            }
          }
        }

        // Immediate real bullet clearance around self
        let minCurrentBulletDist = 999;
        for (let i = 0; i < simBullets.length; i++) {
          const b = simBullets[i];
          const lim = Math.min(b.maxSteps, 36);
          for (let t = 1; t <= lim; t++) {
            if (!b.lethal[t]) continue;
            const d = Math.sqrt(closestPointDistSq(self.x, self.y, b.xs[t - 1], b.ys[t - 1], b.xs[t], b.ys[t])) - (self.radius + b.radius);
            if (d < minCurrentBulletDist) minCurrentBulletDist = d;
          }
        }

        // 2. Enemy 8-Branch Prediction + 360-deg Ricochet Crossfire Search
        let bestAimAngle = null;
        let bestAimScore = 0;
        let bestAimBounces = 0;
        let enemyBranches = null;
        let anyInFlightHitsEnemy = false;

        if (enemy.alive) {
          const PRED_TICKS = 175;
          const enemyFwdDot = enemy.vx * Math.cos(enemy.angle) + enemy.vy * Math.sin(enemy.angle);
          const curMove = enemyFwdDot > 40 ? 1 : enemyFwdDot < -40 ? -1 : 0;
          const clampedTurn = Math.max(-1, Math.min(1, enemyTurnSmooth / config.turnSpeed));

          const branchSpecs = [
            { move: curMove, turn: clampedTurn, turnDecay: 0.93, weight: 0.28 },
            { move: curMove, turn: 0, turnDecay: 1.0, weight: 0.18 },
            { move: 0, turn: 0, turnDecay: 1.0, weight: 0.14 },
            { move: curMove === 1 ? -1 : 1, turn: 0, turnDecay: 1.0, weight: 0.12 },
            { move: 1, turn: 0.85, turnDecay: 0.96, weight: 0.08 },
            { move: 1, turn: -0.85, turnDecay: 0.96, weight: 0.08 },
            { move: -1, turn: 0.85, turnDecay: 0.96, weight: 0.06 },
            { move: -1, turn: -0.85, turnDecay: 0.96, weight: 0.06 },
          ];

          let eMinX = 1e9, eMaxX = -1e9, eMinY = 1e9, eMaxY = -1e9;
          enemyBranches = [];

          for (let k = 0; k < branchSpecs.length; k++) {
            const spec = branchSpecs[k];
            const bx = new Float32Array(PRED_TICKS + 1);
            const by = new Float32Array(PRED_TICKS + 1);
            let ex = enemy.x;
            let ey = enemy.y;
            let ea = enemy.angle;
            let tr = spec.turn;
            bx[0] = ex;
            by[0] = ey;
            let hitByExisting = false;

            for (let t = 1; t <= PRED_TICKS; t++) {
              ea = normalizeAngle(ea + tr * config.turnSpeed * dt);
              tr *= spec.turnDecay;
              const spd = spec.move > 0 ? config.forwardSpeed : spec.move < 0 ? -config.reverseSpeed : 0;
              if (spd !== 0) {
                const res = resolveTankWallsFast(cache, ex + Math.cos(ea) * spd * dt, ey + Math.sin(ea) * spd * dt, enemy.radius);
                ex = res.x;
                ey = res.y;
              }
              const dxS = ex - self.x;
              const dyS = ey - self.y;
              const dS = Math.hypot(dxS, dyS);
              const minTankD = enemy.radius + self.radius;
              if (dS > 1e-6 && dS < minTankD && t <= 24) {
                ex += (dxS / dS) * (minTankD - dS);
                ey += (dyS / dS) * (minTankD - dS);
              }

              bx[t] = ex;
              by[t] = ey;
              if (ex < eMinX) eMinX = ex;
              if (ex > eMaxX) eMaxX = ex;
              if (ey < eMinY) eMinY = ey;
              if (ey > eMaxY) eMaxY = ey;

              if (!hitByExisting && t <= 105) {
                for (let bi = 0; bi < simBullets.length; bi++) {
                  const sb = simBullets[bi];
                  if (t <= sb.maxSteps) {
                    const hr = enemy.radius + sb.radius - 1.2;
                    if (closestPointDistSq(ex, ey, sb.xs[t - 1], sb.ys[t - 1], sb.xs[t], sb.ys[t]) <= hr * hr) {
                      hitByExisting = true;
                      if (k <= 2 && t <= 55) anyInFlightHitsEnemy = true;
                      break;
                    }
                  }
                }
              }
            }

            enemyBranches.push({
              bx,
              by,
              weight: hitByExisting ? spec.weight * 0.06 : spec.weight,
            });
          }

          const padEnemyBox = enemy.radius + config.bulletRadius + 4;
          eMinX -= padEnemyBox;
          eMaxX += padEnemyBox;
          eMinY -= padEnemyBox;
          eMaxY += padEnemyBox;

          const cooldownTicks = Math.ceil(self.shootCooldown / dt);
          const stepDist = config.bulletSpeed * dt;
          const MAX_FLIGHT_TICKS = 148;
          const MAX_RAY_DIST = MAX_FLIGHT_TICKS * stepDist;

          const evaluateRayAngle = (ang) => {
            const turnTicks = Math.ceil(Math.abs(angleDiff(self.angle, ang)) / maxTurnPerTick);
            const delayTicks = Math.max(cooldownTicks, turnTicks);
            const muz = getMuzzlePos(maze, self.x, self.y, ang, self.radius, config.turretLength);
            const segs = traceRaySegments(cache.walls, cache.wallThickness, muz.x, muz.y, ang, MAX_RAY_DIST, 4, config.bulletRadius);

            const closePerpBounce = segs.length > 1 && segs[0].d1 < 60 &&
              (segs[0].vx * segs[1].vx + segs[0].vy * segs[1].vy) < -0.88;

            for (let s = 0; s < segs.length; s++) {
              const seg = segs[s];
              if (seg.bounces === 0 && seg.d1 <= config.bulletSpeed * config.selfSafeTime) continue;
              if (seg.d0 < 310) {
                const dSelfSq = closestPointDistSq(self.x, self.y, seg.x0, seg.y0, seg.x1, seg.y1);
                const safeR = self.radius + config.bulletRadius + (seg.d0 < 110 ? 15 : 10);
                if (dSelfSq < safeR * safeR) return { score: -1, bounces: 0 };
              }
            }

            let totalScore = 0;
            let primaryBounces = 0;
            let bestBranchWeight = -1;
            const hitR = enemy.radius + config.bulletRadius - 0.8;
            const hitRSq = hitR * hitR;
            const coarseRSq = (hitR + stepDist * 2 + 6) * (hitR + stepDist * 2 + 6);

            for (let k = 0; k < enemyBranches.length; k++) {
              const br = enemyBranches[k];
              let hitTau = -1;
              let hitBounces = 0;
              let hitX = 0;
              let hitY = 0;

              const maxSegIdx = closePerpBounce ? 0 : segs.length - 1;
              for (let s = 0; s <= maxSegIdx && hitTau < 0; s++) {
                const seg = segs[s];
                if (seg.maxX < eMinX || seg.minX > eMaxX || seg.maxY < eMinY || seg.minY > eMaxY) continue;
                const fStart = Math.max(1, Math.ceil(seg.d0 / stepDist));
                const fEnd = Math.min(MAX_FLIGHT_TICKS, Math.floor(seg.d1 / stepDist));
                for (let f = fStart; f <= fEnd; f += 2) {
                  const worldT = delayTicks + f;
                  if (worldT > PRED_TICKS) break;
                  const distAlong = f * stepDist - seg.d0;
                  const px = seg.x0 + seg.vx * distAlong;
                  const py = seg.y0 + seg.vy * distAlong;
                  const dx = px - br.bx[worldT];
                  const dy = py - br.by[worldT];
                  if (dx * dx + dy * dy <= coarseRSq) {
                    const checkLo = Math.max(fStart, f - 1);
                    const checkHi = Math.min(fEnd, f + 1);
                    for (let cf = checkLo; cf <= checkHi; cf++) {
                      const wt = delayTicks + cf;
                      if (wt > PRED_TICKS) break;
                      const dA1 = cf * stepDist - seg.d0;
                      const dA0 = Math.max(0, (cf - 1) * stepDist - seg.d0);
                      const sx0 = seg.x0 + seg.vx * dA0;
                      const sy0 = seg.y0 + seg.vy * dA0;
                      const sx1 = seg.x0 + seg.vx * dA1;
                      const sy1 = seg.y0 + seg.vy * dA1;
                      if (closestPointDistSq(br.bx[wt], br.by[wt], sx0, sy0, sx1, sy1) <= hitRSq) {
                        hitTau = wt;
                        hitBounces = seg.bounces;
                        hitX = sx1;
                        hitY = sy1;
                        break;
                      }
                    }
                    if (hitTau >= 0) break;
                  }
                }
              }

              if (hitTau > 0) {
                let redundant = false;
                for (let bi = 0; bi < simBullets.length; bi++) {
                  const sb = simBullets[bi];
                  if (hitTau <= sb.maxSteps) {
                    const rdx = hitX - sb.xs[hitTau];
                    const rdy = hitY - sb.ys[hitTau];
                    if (rdx * rdx + rdy * rdy < 28 * 28) {
                      redundant = true;
                      break;
                    }
                  }
                }
                const stackMult = redundant ? 0.12 : 1.0;
                const timeFactor = 1.0 / (1.0 + Math.pow(hitTau / 24.0, 1.45));
                const bounceFactor = hitBounces === 0
                  ? (enemyHasDirectLOSNow ? 1.0 : 0.98)
                  : (1.03 - 0.045 * hitBounces);
                const contrib = br.weight * timeFactor * bounceFactor * stackMult;
                totalScore += contrib;
                if (contrib > bestBranchWeight) {
                  bestBranchWeight = contrib;
                  primaryBounces = hitBounces;
                }
              }
            }
            return { score: totalScore, bounces: primaryBounces };
          };

          const COARSE_STEPS = 120;
          const candidates = [];
          for (let i = 0; i < COARSE_STEPS; i++) {
            const ang = normalizeAngle(-Math.PI + (Math.PI * 2 * i) / COARSE_STEPS);
            const res = evaluateRayAngle(ang);
            if (res.score > 0.025) candidates.push({ ang, sc: res.score });
          }
          const directAng = Math.atan2(enemy.y - self.y, enemy.x - self.x);
          const directRes = evaluateRayAngle(directAng);
          if (directRes.score > 0.025) candidates.push({ ang: directAng, sc: directRes.score });

          candidates.sort((a, b) => b.sc - a.sc);
          const topCount = Math.min(4, candidates.length);
          for (let idx = 0; idx < topCount; idx++) {
            const baseAng = candidates[idx].ang;
            for (let step = -3; step <= 3; step++) {
              const fineAng = normalizeAngle(baseAng + step * 0.011);
              const res = evaluateRayAngle(fineAng);
              if (res.score > bestAimScore) {
                const resL = evaluateRayAngle(normalizeAngle(fineAng - 0.014));
                const resR = evaluateRayAngle(normalizeAngle(fineAng + 0.014));
                if (resL.score >= 0 && resR.score >= 0) {
                  const robustScore = res.score * 0.72 + Math.min(res.score, (resL.score + resR.score) * 0.5) * 0.28;
                  if (robustScore > bestAimScore) {
                    bestAimScore = robustScore;
                    bestAimAngle = fineAng;
                    bestAimBounces = res.bounces;
                  }
                }
              }
            }
          }
        }

        // Update cell stagnation memory
        const selfC = Math.max(0, Math.min(cache.cols - 1, Math.floor(self.x / cache.cellSize)));
        const selfR = Math.max(0, Math.min(cache.rows - 1, Math.floor(self.y / cache.cellSize)));
        const enemyC = Math.max(0, Math.min(cache.cols - 1, Math.floor(enemy.x / cache.cellSize)));
        const enemyR = Math.max(0, Math.min(cache.rows - 1, Math.floor(enemy.y / cache.cellSize)));

        for (let i = 0; i < cellStagnation.length; i++) cellStagnation[i] *= 0.992;
        if (bestAimScore < 0.045) {
          cellStagnation[selfR * cache.cols + selfC] += 0.44;
        } else {
          cellStagnation[selfR * cache.cols + selfC] *= 0.92;
        }

        // 3. Tactical Navigation Goal Selection
        let navWaypoint = { x: self.x, y: self.y };
        let navUrgency = 1.0;
        const timeSinceOwnShot = state.time - lastOwnShotTime;

        if (!enemy.alive) {
          const selfDists = computeCellDistances(cache, selfC, selfR);
          let bestCellScore = -1e9;
          let bestC = selfC;
          let bestR = selfR;
          for (let r = 0; r < cache.rows; r++) {
            for (let c = 0; c < cache.cols; c++) {
              const idx = r * cache.cols + c;
              let sc = cache.cellExits[idx] * 22 - cellBulletTraffic[idx] * 28 - selfDists[idx] * 8;
              if (cache.cellExits[idx] <= 1) sc -= 90;
              if (sc > bestCellScore) {
                bestCellScore = sc;
                bestC = c;
                bestR = r;
              }
            }
          }
          navWaypoint = { x: (bestC + 0.5) * cache.cellSize, y: (bestR + 0.5) * cache.cellSize };
          navUrgency = 0.65;
        } else {
          const enemyDists = computeCellDistances(cache, enemyC, enemyR);
          const selfDists = computeCellDistances(cache, selfC, selfR);

          let idealDist = 2.0;
          if (enemyActiveBullets >= 5 && self.activeBullets <= 3) {
            idealDist = 0.7;
            navUrgency = 1.6;
          } else if (enemyActiveBullets >= 4 && self.activeBullets <= 2) {
            idealDist = 1.2;
            navUrgency = 1.3;
          } else if (self.activeBullets >= 4 && enemyActiveBullets <= 2) {
            idealDist = 3.5;
            navUrgency = 1.25;
          } else if (anyInFlightHitsEnemy || (self.shootCooldown > 0.03 && enemyHasDirectLOSNow)) {
            idealDist = 2.6;
            navUrgency = 1.3;
          } else {
            const dryPush = Math.max(0, Math.min(1.2, (timeSinceOwnShot - 3.0) / 5.2));
            const clockPush = state.time > 14 ? Math.min(1.25, (state.time - 14) / 14) : 0;
            const totalPush = Math.max(dryPush, clockPush);
            idealDist = Math.max(0.85, 2.0 - totalPush * 1.05);
            navUrgency = 1.0 + totalPush * 0.55;
          }

          let bestCellScore = -1e9;
          let bestC = selfC;
          let bestR = selfR;

          for (let r = 0; r < cache.rows; r++) {
            for (let c = 0; c < cache.cols; c++) {
              const idx = r * cache.cols + c;
              const dE = enemyDists[idx];
              const dS = selfDists[idx];
              if (dE > 500 || dS > 500) continue;

              let sc = -Math.abs(dE - idealDist) * 30 - dS * 7.0 - cellBulletTraffic[idx] * 11 - cellStagnation[idx];
              const exits = cache.cellExits[idx];
              if (exits <= 1) sc -= 85;
              else if (exits >= 3) sc += 14;

              if (dE === 0 && enemyActiveBullets < 5) sc -= 60;

              const cx = (c + 0.5) * cache.cellSize;
              const cy = (r + 0.5) * cache.cellSize;
              const cellDirectLOS = dE <= 4 && hasClearRay(cache.walls, cache.wallThickness, cx, cy, enemy.x, enemy.y, 4.0);
              if (cellDirectLOS) {
                if (anyInFlightHitsEnemy || self.activeBullets >= 4) {
                  sc -= 38;
                } else if (timeSinceOwnShot > 5.0 || enemyActiveBullets >= 5 || state.time > 21) {
                  sc += 24;
                } else {
                  const angEtoCell = Math.atan2(cy - enemy.y, cx - enemy.x);
                  if (Math.abs(angleDiff(enemy.angle, angEtoCell)) < 0.55) sc -= 24;
                  else sc += 10;
                }
              } else if (dE >= 1 && dE <= 3) {
                sc += 8;
              }

              if (sc > bestCellScore) {
                bestCellScore = sc;
                bestC = c;
                bestR = r;
              }
            }
          }

          const goalX = (bestC + 0.5) * cache.cellSize;
          const goalY = (bestR + 0.5) * cache.cellSize;
          const path = helpers.findMazePath(maze, self.x, self.y, goalX, goalY);
          navWaypoint = path[0] || { x: goalX, y: goalY };
          for (let pi = Math.min(path.length - 1, 2); pi >= 1; pi--) {
            if (hasClearRay(cache.walls, cache.wallThickness, self.x, self.y, path[pi].x, path[pi].y, self.radius + 2.5)) {
              navWaypoint = path[pi];
              break;
            }
          }
        }

        // 4. Multi-Step Kinodynamic Rollouts (H = 42 ticks = 0.70s)
        const ROLLOUT_TICKS = 42;
        const plans = [];

        for (let dirIdx = 0; dirIdx < 8; dirIdx++) {
          const targetDir = -Math.PI + (Math.PI * 2 * dirIdx) / 8;
          plans.push({ kind: 'dir_fwd', targetAngle: targetDir, cone: 0.45 });
          plans.push({ kind: 'dir_fwd', targetAngle: targetDir, cone: 1.15 });
          plans.push({ kind: 'dir_rev', targetAngle: normalizeAngle(targetDir + Math.PI), cone: 0.55 });
        }

        const wpDist = Math.hypot(navWaypoint.x - self.x, navWaypoint.y - self.y);
        if (wpDist > 6) {
          const wpAng = Math.atan2(navWaypoint.y - self.y, navWaypoint.x - self.x);
          plans.push({ kind: 'dir_fwd', targetAngle: wpAng, cone: 0.45 });
          plans.push({ kind: 'dir_fwd', targetAngle: wpAng, cone: 1.15 });
          plans.push({ kind: 'dir_rev', targetAngle: normalizeAngle(wpAng + Math.PI), cone: 0.65 });
        }

        plans.push({ kind: 'const', turn: 0, move: 0 });
        plans.push({ kind: 'const', turn: 0, move: 1 });
        plans.push({ kind: 'const', turn: 0, move: -1 });
        plans.push({ kind: 'const', turn: 1, move: 1 });
        plans.push({ kind: 'const', turn: -1, move: 1 });
        plans.push({ kind: 'const', turn: 1, move: -1 });
        plans.push({ kind: 'const', turn: -1, move: -1 });
        plans.push({ kind: 'juke', turn1: 0, move1: 1, split: 11, turn2: 0, move2: 0 });
        plans.push({ kind: 'juke', turn1: 0, move1: 1, split: 21, turn2: 0, move2: 0 });
        plans.push({ kind: 'juke', turn1: 0, move1: -1, split: 11, turn2: 0, move2: 0 });
        plans.push({ kind: 'juke', turn1: 0, move1: -1, split: 21, turn2: 0, move2: 0 });
        plans.push({ kind: 'juke', turn1: 1, move1: -1, split: 15, turn2: -0.5, move2: 1 });
        plans.push({ kind: 'juke', turn1: -1, move1: -1, split: 15, turn2: 0.5, move2: 1 });
        plans.push({ kind: 'juke', turn1: 1, move1: 0, split: 12, turn2: 0, move2: 1 });
        plans.push({ kind: 'juke', turn1: -1, move1: 0, split: 12, turn2: 0, move2: 1 });

        const shotTriggerThreshold =
          self.activeBullets === 0 ? 0.055 :
          self.activeBullets === 1 ? 0.072 :
          self.activeBullets === 2 ? 0.095 :
          self.activeBullets === 3 ? 0.145 : 0.27;

        if (bestAimAngle !== null && bestAimScore >= shotTriggerThreshold * 0.7) {
          plans.push({ kind: 'aim', targetAngle: bestAimAngle, move: 0 });
          plans.push({ kind: 'aim', targetAngle: bestAimAngle, move: 1 });
          plans.push({ kind: 'aim', targetAngle: bestAimAngle, move: -1 });
        }

        let bestPlanScore = -1e15;
        let bestFirstCmd = { turn: 0, move: 0 };
        let bestRolloutX = null;
        let bestRolloutY = null;

        const rxs = new Float32Array(ROLLOUT_TICKS + 1);
        const rys = new Float32Array(ROLLOUT_TICKS + 1);

        const wantToDuck = enemy.alive && enemyActiveBullets < 5 &&
          (anyInFlightHitsEnemy || self.shootCooldown > 0.04 || self.activeBullets >= 4);

        for (let pi = 0; pi < plans.length; pi++) {
          const p = plans[pi];
          let tx = self.x;
          let ty = self.y;
          let ta = self.angle;
          rxs[0] = tx;
          rys[0] = ty;

          let firstTurn = 0;
          let firstMove = 0;
          let score = 0;
          let wallScrapes = 0;

          for (let t = 1; t <= ROLLOUT_TICKS; t++) {
            let turnCmd = 0;
            let moveCmd = 0;

            if (p.kind === 'const') {
              turnCmd = p.turn;
              moveCmd = p.move;
            } else if (p.kind === 'juke') {
              if (t <= p.split) {
                turnCmd = p.turn1;
                moveCmd = p.move1;
              } else {
                turnCmd = p.turn2;
                moveCmd = p.move2;
              }
            } else if (p.kind === 'dir_fwd') {
              const diff = angleDiff(ta, p.targetAngle);
              turnCmd = Math.max(-1, Math.min(1, diff / maxTurnPerTick));
              moveCmd = Math.abs(diff) < p.cone ? 1 : 0;
            } else if (p.kind === 'dir_rev') {
              const diff = angleDiff(ta, p.targetAngle);
              turnCmd = Math.max(-1, Math.min(1, diff / maxTurnPerTick));
              moveCmd = Math.abs(diff) < p.cone ? -1 : 0;
            } else if (p.kind === 'aim') {
              const diff = angleDiff(ta, p.targetAngle);
              turnCmd = Math.max(-1, Math.min(1, diff / maxTurnPerTick));
              moveCmd = p.move;
            }

            if (t === 1) {
              firstTurn = turnCmd;
              firstMove = moveCmd;
            }

            ta = normalizeAngle(ta + turnCmd * maxTurnPerTick);
            const spd = moveCmd > 0 ? config.forwardSpeed : moveCmd < 0 ? -config.reverseSpeed : 0;
            if (spd !== 0) {
              const rawX = tx + Math.cos(ta) * spd * dt;
              const rawY = ty + Math.sin(ta) * spd * dt;
              const res = resolveTankWallsFast(cache, rawX, rawY, self.radius);
              if (Math.abs(res.x - rawX) + Math.abs(res.y - rawY) > 0.25) wallScrapes++;
              tx = res.x;
              ty = res.y;
            }

            if (enemy.alive && t <= 16) {
              const ex = enemy.x + enemy.vx * (t * dt * 0.6);
              const ey = enemy.y + enemy.vy * (t * dt * 0.6);
              const dxE = tx - ex;
              const dyE = ty - ey;
              const dE = Math.hypot(dxE, dyE);
              const minTD = self.radius + enemy.radius;
              if (dE > 1e-6 && dE < minTD) {
                const push = (minTD - dE) * 0.5;
                tx += (dxE / dE) * push;
                ty += (dyE / dE) * push;
              }
            }

            rxs[t] = tx;
            rys[t] = ty;

            // Real bullet collision & proximity scoring
            for (let bi = 0; bi < simBullets.length; bi++) {
              const sb = simBullets[bi];
              if (t > sb.maxSteps || !sb.lethal[t]) continue;
              const hitR = self.radius + sb.radius;
              const nearR = hitR + 23;
              const dSq = closestPointDistSq(tx, ty, sb.xs[t - 1], sb.ys[t - 1], sb.xs[t], sb.ys[t]);
              if (dSq <= (hitR + 0.8) * (hitR + 0.8)) {
                score -= 1e7 + (ROLLOUT_TICKS - t) * 8e4;
              } else if (dSq < nearR * nearR) {
                const d = Math.sqrt(dSq);
                const pen = (nearR - d) / 23;
                score -= (11000 * pen * pen) / (1 + t * 0.04);
              } else if (dSq < (hitR + 42) * (hitR + 42)) {
                const d = Math.sqrt(dSq);
                const pen = (hitR + 42 - d) / 19;
                score -= (350 * pen * pen) / (1 + t * 0.08);
              }
            }

            // Virtual imminent enemy shot avoidance (time-synchronized!)
            if (t <= 40) {
              for (let vi = 0; vi < virtualBullets.length; vi++) {
                const vb = virtualBullets[vi];
                if (t < vb.startStep || t > vb.maxSteps) continue;
                const hitR = self.radius + vb.radius;
                const nearR = hitR + 14;
                const dSq = closestPointDistSq(tx, ty, vb.xs[t - 1], vb.ys[t - 1], vb.xs[t], vb.ys[t]);
                if (dSq < nearR * nearR) {
                  const d = Math.sqrt(dSq);
                  const pen = (nearR - d) / 14;
                  score -= (2350 * vb.weight * pen * pen) / (1 + t * 0.07);
                }
              }
            }

            // Turn-time & flight-time duel physics in direct LOS (sampled at t = 8, 18, 30, 42)
            if (enemy.alive && enemyActiveBullets < 5 && (t === 8 || t === 18 || t === 30 || t === 42)) {
              const dxE = tx - enemy.x;
              const dyE = ty - enemy.y;
              const dE = Math.hypot(dxE, dyE);
              if (dE < 410 && hasClearRay(cache.walls, cache.wallThickness, enemy.x, enemy.y, tx, ty, 3.5)) {
                const angEtoMe = Math.atan2(dyE, dxE);
                const enemyTurnRem = Math.max(0, Math.abs(angleDiff(enemy.angle, angEtoMe)) - t * maxTurnPerTick);
                const enemyHitTime = Math.max(cdDelayTicks - t, Math.ceil(enemyTurnRem / maxTurnPerTick)) + dE / (config.bulletSpeed * dt);

                const myAngToE = normalizeAngle(angEtoMe + Math.PI);
                const myTurnTicks = Math.ceil(Math.abs(angleDiff(ta, myAngToE)) / maxTurnPerTick);
                const myCdRem = Math.max(0, Math.ceil(self.shootCooldown / dt) - t);
                const myHitTime = (self.activeBullets >= 5 ? 60 : Math.max(myCdRem, myTurnTicks)) + dE / (config.bulletSpeed * dt);

                if (wantToDuck) {
                  score -= (220 * (1.2 - Math.min(0.9, enemyTurnRem * 0.5))) * (1 - dE / 520);
                } else if (enemyHitTime < myHitTime - 3 && enemyHitTime < 34 && timeSinceOwnShot < 6.5) {
                  // Enemy mathematically shoots & kills us before our bullet can reach them -> stay behind corner!
                  const disadvantage = Math.min(25, myHitTime - enemyHitTime);
                  score -= (22 * disadvantage) * (1 - dE / 480);
                }
              }
            }
          }

          // Exact EVERY-tick beyond-horizon lookahead (t = 43..115) against rollout endpoint
          for (let bi = 0; bi < simBullets.length; bi++) {
            const sb = simBullets[bi];
            const lim = Math.min(sb.maxSteps, 115);
            for (let t = ROLLOUT_TICKS + 1; t <= lim; t++) {
              if (!sb.lethal[t]) continue;
              const dSq = closestPointDistSq(tx, ty, sb.xs[t - 1], sb.ys[t - 1], sb.xs[t], sb.ys[t]);
              const hitR = self.radius + sb.radius;
              const dangerR = hitR + 17;
              if (dSq <= (hitR + 1.0) * (hitR + 1.0)) {
                score -= 65000 / (1 + (t - ROLLOUT_TICKS) * 0.08);
              } else if (dSq < dangerR * dangerR) {
                const d = Math.sqrt(dSq);
                const pen = (dangerR - d) / 17;
                score -= (3200 * pen * pen) / (1 + (t - ROLLOUT_TICKS) * 0.05);
              }
            }
          }

          // Wall clearance & anti-scrape
          const endClearance = minWallDistFast(cache, tx, ty);
          if (endClearance < self.radius + 8) {
            const cPen = self.radius + 8 - endClearance;
            score -= cPen * cPen * 3.8;
          }
          score -= wallScrapes * 6.0;

          // Navigation progress toward tactical waypoint
          const endWpDist = Math.hypot(navWaypoint.x - tx, navWaypoint.y - ty);
          score += (wpDist - endWpDist) * 2.5 * navUrgency;

          // Aiming alignment bonus
          if (enemy.alive && bestAimAngle !== null && bestAimScore >= shotTriggerThreshold * 0.78 && minCurrentBulletDist > 22) {
            if (bestAimBounces >= 1 || !wantToDuck || bestAimScore > 0.25) {
              const angErrEnd = Math.abs(angleDiff(ta, bestAimAngle));
              const angAfter1 = normalizeAngle(self.angle + firstTurn * maxTurnPerTick);
              const angErr1 = Math.abs(angleDiff(angAfter1, bestAimAngle));
              const aimWeight = Math.min(600, bestAimScore * 1850);
              score += aimWeight * (1.0 - angErrEnd / Math.PI) * 0.45;
              score += aimWeight * (1.0 - angErr1 / Math.PI) * 0.55;
            }
          }

          if (score > bestPlanScore) {
            bestPlanScore = score;
            bestFirstCmd = { turn: firstTurn, move: firstMove };
            bestRolloutX = new Float32Array(rxs);
            bestRolloutY = new Float32Array(rys);
          }
        }

        // 5. Exact Trigger Verification & 1-Tick Micro-Snap
        let shootCmd = false;
        let finalTurn = bestFirstCmd.turn;
        const finalMove = bestFirstCmd.move;

        if (enemy.alive && self.canShoot && enemyBranches !== null) {
          const turnCandidates = [finalTurn];
          if (bestAimAngle !== null) {
            const snapTurn = Math.max(-1, Math.min(1, angleDiff(self.angle, bestAimAngle) / maxTurnPerTick));
            if (Math.abs(snapTurn - finalTurn) < 0.75 || minCurrentBulletDist > 34) {
              turnCandidates.push(snapTurn);
              turnCandidates.push(Math.max(-1, Math.min(1, snapTurn - 0.16)));
              turnCandidates.push(Math.max(-1, Math.min(1, snapTurn + 0.16)));
            }
          }
          if (minCurrentBulletDist > 40) {
            turnCandidates.push(-1, -0.5, 0, 0.5, 1);
          }

          let bestVerifiedShotScore = -1;
          let bestVerifiedTurn = finalTurn;

          for (let ci = 0; ci < turnCandidates.length; ci++) {
            const tCand = turnCandidates[ci];
            const nextAng = normalizeAngle(self.angle + tCand * maxTurnPerTick);
            const spd = finalMove > 0 ? config.forwardSpeed : finalMove < 0 ? -config.reverseSpeed : 0;
            const nextPos = spd !== 0
              ? resolveTankWallsFast(cache, self.x + Math.cos(nextAng) * spd * dt, self.y + Math.sin(nextAng) * spd * dt, self.radius)
              : { x: self.x, y: self.y };

            if (Math.abs(tCand - finalTurn) > 0.05) {
              let unsafeMicro = false;
              for (let bi = 0; bi < simBullets.length; bi++) {
                const sb = simBullets[bi];
                if (sb.maxSteps >= 2 && (sb.lethal[1] || sb.lethal[2])) {
                  const dSq1 = closestPointDistSq(nextPos.x, nextPos.y, sb.xs[0], sb.ys[0], sb.xs[1], sb.ys[1]);
                  if (dSq1 < (self.radius + sb.radius + 17) * (self.radius + sb.radius + 17)) {
                    unsafeMicro = true;
                    break;
                  }
                }
              }
              if (unsafeMicro) continue;
            }

            const muz = getMuzzlePos(maze, nextPos.x, nextPos.y, nextAng, self.radius, config.turretLength);
            const initVx = Math.cos(nextAng) * config.bulletSpeed;
            const initVy = Math.sin(nextAng) * config.bulletSpeed;
            const bSim = {
              x: muz.x,
              y: muz.y,
              vx: initVx,
              vy: initVy,
              radius: config.bulletRadius,
              age: 0,
              bounces: 0,
            };

            let selfSafe = true;
            let perpCloseBounceTick = 999;
            const VERIFY_TICKS = 148;
            const bxs = new Float32Array(VERIFY_TICKS + 1);
            const bys = new Float32Array(VERIFY_TICKS + 1);
            const bbounces = new Uint8Array(VERIFY_TICKS + 1);
            bxs[0] = bSim.x;
            bys[0] = bSim.y;

            for (let t = 1; t <= VERIFY_TICKS; t++) {
              const prevX = bSim.x;
              const prevY = bSim.y;
              const prevB = bSim.bounces;
              bSim.age += dt;
              stepBulletExact(bSim, dt, cache.walls, cache.wallThickness);
              bxs[t] = bSim.x;
              bys[t] = bSim.y;
              bbounces[t] = bSim.bounces;

              if (prevB === 0 && bSim.bounces > 0 && t <= 15) {
                const dot = (initVx * bSim.vx + initVy * bSim.vy) / (config.bulletSpeed * config.bulletSpeed);
                if (dot < -0.88) perpCloseBounceTick = t;
              }

              const canHitMe = bSim.age >= config.selfSafeTime || bSim.bounces > 0;
              if (canHitMe && t <= 95) {
                const refX = t === 1 ? nextPos.x : t <= ROLLOUT_TICKS ? bestRolloutX[t] : bestRolloutX[ROLLOUT_TICKS];
                const refY = t === 1 ? nextPos.y : t <= ROLLOUT_TICKS ? bestRolloutY[t] : bestRolloutY[ROLLOUT_TICKS];
                const safeMargin = t <= ROLLOUT_TICKS ? self.radius + bSim.radius + 11.5 : self.radius + bSim.radius + 5.5;
                if (closestPointDistSq(refX, refY, prevX, prevY, bSim.x, bSim.y) < safeMargin * safeMargin) {
                  selfSafe = false;
                  break;
                }
              }
            }

            if (!selfSafe) continue;

            let shotScore = 0;
            const hitR = enemy.radius + config.bulletRadius - 0.5;
            const maxAllowedT = perpCloseBounceTick < 999 ? perpCloseBounceTick - 1 : VERIFY_TICKS;

            for (let k = 0; k < enemyBranches.length; k++) {
              const br = enemyBranches[k];
              for (let t = 1; t <= maxAllowedT; t++) {
                if (segmentCircleHit(bxs[t - 1], bys[t - 1], bxs[t], bys[t], br.bx[t], br.by[t], hitR) !== null) {
                  let redundant = false;
                  for (let bi = 0; bi < simBullets.length; bi++) {
                    const sb = simBullets[bi];
                    if (t <= sb.maxSteps) {
                      const rdx = bxs[t] - sb.xs[t];
                      const rdy = bys[t] - sb.ys[t];
                      if (rdx * rdx + rdy * rdy < 28 * 28) {
                        redundant = true;
                        break;
                      }
                    }
                  }
                  const stackMult = redundant ? 0.12 : 1.0;
                  const timeFactor = 1.0 / (1.0 + Math.pow(t / 24.0, 1.45));
                  const bCount = bbounces[t];
                  const bounceFactor = bCount === 0
                    ? (enemyHasDirectLOSNow ? 1.0 : 0.98)
                    : (1.03 - 0.045 * Math.min(4, bCount));
                  shotScore += br.weight * timeFactor * bounceFactor * stackMult;
                  break;
                }
              }
            }

            if (shotScore > bestVerifiedShotScore) {
              bestVerifiedShotScore = shotScore;
              bestVerifiedTurn = tCand;
            }
          }

          if (bestVerifiedShotScore >= shotTriggerThreshold) {
            shootCmd = true;
            finalTurn = bestVerifiedTurn;
          }
        }

        return {
          forward: finalMove > 0,
          backward: finalMove < 0,
          turn: finalTurn,
          turnLeft: finalTurn < -0.05,
          turnRight: finalTurn > 0.05,
          shoot: shootCmd,
        };
      },
    };
  },
};