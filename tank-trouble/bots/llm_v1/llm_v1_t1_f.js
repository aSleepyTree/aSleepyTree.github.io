// Exact physics replicas and high-speed tactical solver for TankTrouble-Bench v1.0

function normalizeAngle(a) {
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}

function angleDiff(from, to) {
  return normalizeAngle(to - from);
}

function closestPointOnSegment(px, py, x1, y1, x2, y2) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const lenSq = dx * dx + dy * dy;
  if (lenSq < 1e-9) return { x: x1, y: y1, t: 0 };
  let t = ((px - x1) * dx + (py - y1) * dy) / lenSq;
  if (t < 0) t = 0;
  else if (t > 1) t = 1;
  return { x: x1 + t * dx, y: y1 + t * dy, t };
}

function resolveCircleWalls(x, y, radius, walls, wallThickness) {
  const minDist = radius + wallThickness * 0.5;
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
      if (dSq < minDist * minDist) {
        const d = Math.sqrt(dSq);
        collided = true;
        any = true;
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
  return { x: cx, y: cy, collided };
}

function intersectRayExpandedSegment(ox, oy, dx, dy, invDx, invDy, w, pad) {
  let minX, maxX, minY, maxY;
  if (w.orientation === 'H') {
    minX = w.x1 - pad; maxX = w.x2 + pad;
    minY = w.y1 - pad; maxY = w.y1 + pad;
  } else {
    minX = w.x1 - pad; maxX = w.x1 + pad;
    minY = w.y1 - pad; maxY = w.y2 + pad;
  }
  if (dx >= 0 ? (ox > maxX || ox + dx < minX) : (ox < minX || ox + dx > maxX)) return null;
  if (dy >= 0 ? (oy > maxY || oy + dy < minY) : (oy < minY || oy + dy > maxY)) return null;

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
    if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; nx = 1; }
    if (t1 > tMin) { tMin = t1; hitNormalX = nx; hitNormalY = 0; }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }

  if (invDy === 0) {
    if (oy < minY || oy > maxY) return null;
  } else {
    let t1 = (minY - oy) * invDy;
    let t2 = (maxY - oy) * invDy;
    let ny = -1;
    if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; ny = 1; }
    if (t1 > tMin) { tMin = t1; hitNormalX = 0; hitNormalY = ny; }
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

function segmentCircleDistSq(x1, y1, x2, y2, cx, cy) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const lenSq = dx * dx + dy * dy;
  if (lenSq < 1e-9) {
    const ex = cx - x1;
    const ey = cy - y1;
    return ex * ex + ey * ey;
  }
  let t = ((cx - x1) * dx + (cy - y1) * dy) / lenSq;
  if (t < 0) t = 0;
  else if (t > 1) t = 1;
  const px = x1 + t * dx - cx;
  const py = y1 + t * dy - cy;
  return px * px + py * py;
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

function getMuzzlePos(maze, tank, config, helpers) {
  const mx = tank.x + Math.cos(tank.angle) * (config.turretLength + 2);
  const my = tank.y + Math.sin(tank.angle) * (config.turretLength + 2);
  if (!helpers.hasLineOfSight(maze, tank.x, tank.y, mx, my, 2.5)) {
    return {
      x: tank.x + Math.cos(tank.angle) * (tank.radius * 0.6),
      y: tank.y + Math.sin(tank.angle) * (tank.radius * 0.6),
    };
  }
  return { x: mx, y: my };
}

export default {
  id: 'llm_v1_t1_f',
  name: 'LLM Bot (llm_v1_t1_f)',
  author: 'anonymous-llm',
  create() {
    let lastEnemyPos = null;
    let enemyVelSmooth = { vx: 0, vy: 0 };
    let cachedAim = null;

    return {
      decide(state, helpers) {
        const { self, enemy, bullets, maze, config, dt } = state;
        if (!self.alive) {
          return { forward: false, backward: false, turnLeft: false, turnRight: false, shoot: false };
        }

        // Track smoothed enemy velocity
        if (lastEnemyPos && enemy.alive) {
          const evx = (enemy.x - lastEnemyPos.x) / dt;
          const evy = (enemy.y - lastEnemyPos.y) / dt;
          enemyVelSmooth.vx = enemyVelSmooth.vx * 0.6 + evx * 0.4;
          enemyVelSmooth.vy = enemyVelSmooth.vy * 0.6 + evy * 0.4;
        } else {
          enemyVelSmooth.vx = enemy.vx || 0;
          enemyVelSmooth.vy = enemy.vy || 0;
        }
        lastEnemyPos = { x: enemy.x, y: enemy.y };

        // 1. Pre-simulate all active bullets + phantom enemy bullet if enemy might shoot soon
        const simHorizon = 72; // 1.2s ahead at 60Hz
        const allBullets = bullets.map((b) => ({
          id: b.id,
          owner: b.owner,
          x: b.x,
          y: b.y,
          vx: b.vx,
          vy: b.vy,
          radius: b.radius,
          age: b.age,
          maxLife: b.age + b.remainingLife,
          bounces: b.bounces,
        }));

        // Add virtual bullet from enemy if enemy is alive and facing roughly toward us or has LoS
        const distToEnemy = Math.hypot(enemy.x - self.x, enemy.y - self.y);
        const hasLoS = enemy.alive && helpers.hasLineOfSight(maze, self.x, self.y, enemy.x, enemy.y, 3.5);
        if (enemy.alive && distToEnemy < 420) {
          const eAngleToSelf = Math.atan2(self.y - enemy.y, self.x - enemy.x);
          const eDiff = Math.abs(angleDiff(enemy.angle, eAngleToSelf));
          if (eDiff < 0.45 && hasLoS) {
            const em = getMuzzlePos(maze, enemy, config, helpers);
            allBullets.push({
              id: -999,
              owner: enemy.id,
              x: em.x,
              y: em.y,
              vx: Math.cos(enemy.angle) * config.bulletSpeed,
              vy: Math.sin(enemy.angle) * config.bulletSpeed,
              radius: config.bulletRadius,
              age: 0,
              maxLife: 1.4,
              bounces: 0,
              isVirtual: true,
            });
          }
        }

        // Precompute bullet trajectories for each step t = 1..simHorizon
        const bulletTraces = [];
        for (let i = 0; i < allBullets.length; i++) {
          const b = allBullets[i];
          const trace = new Array(simHorizon);
          const sb = {
            x: b.x,
            y: b.y,
            vx: b.vx,
            vy: b.vy,
            radius: b.radius,
            age: b.age,
            maxLife: b.maxLife,
            bounces: b.bounces,
            owner: b.owner,
            isVirtual: !!b.isVirtual,
          };
          for (let t = 0; t < simHorizon; t++) {
            const px = sb.x;
            const py = sb.y;
            sb.age += dt;
            if (sb.age >= sb.maxLife) {
              trace[t] = null;
              break;
            }
            stepBulletPhysics(sb, dt, maze.walls, maze.wallThickness);
            const canHit = sb.owner !== self.id || sb.age >= config.selfSafeTime || sb.bounces > 0;
            trace[t] = {
              x1: px,
              y1: py,
              x2: sb.x,
              y2: sb.y,
              r: sb.radius,
              canHit,
              isVirtual: sb.isVirtual,
            };
          }
          bulletTraces.push(trace);
        }

        // 2. Offense & Ricochet Raycast Search
        let bestShot = null;
        if (enemy.alive) {
          // Check if current angle or nearby angles can hit enemy or predicted enemy
          const maxRayDist = 850;
          const maxBounces = 2;

          // Build candidate targets: current enemy pos + predicted enemy pos
          const predTime = Math.min(0.8, distToEnemy / config.bulletSpeed);
          const predEnemy = resolveCircleWalls(
            enemy.x + enemyVelSmooth.vx * predTime * 0.65,
            enemy.y + enemyVelSmooth.vy * predTime * 0.65,
            enemy.radius,
            maze.walls,
            maze.wallThickness
          );

          const evaluateAimAngle = (ang, isDirectCheck) => {
            const fakeTank = { x: self.x, y: self.y, angle: ang, radius: self.radius };
            const muzzle = getMuzzlePos(maze, fakeTank, config, helpers);

            // Check against both static enemy and velocity-predicted enemy
            const targets = [
              { id: self.id, x: self.x, y: self.y, radius: self.radius + 4, ignoreFirstBounce: true },
              { id: 'enemy_now', x: enemy.x, y: enemy.y, radius: enemy.radius * 0.88 },
              { id: 'enemy_pred', x: predEnemy.x, y: predEnemy.y, radius: enemy.radius * 0.85 },
            ];

            const res = helpers.traceRay(maze, muzzle.x, muzzle.y, ang, {
              maxDist: maxRayDist,
              maxBounces,
              bulletRadius: config.bulletRadius,
              targets,
            });

            if (!res.hitTarget || res.hitTarget.id === self.id) return null;

            // Verify self-safety for a bit longer along that ray
            const selfCheck = helpers.traceRay(maze, muzzle.x, muzzle.y, ang, {
              maxDist: Math.min(900, res.totalDist + 220),
              maxBounces: 3,
              bulletRadius: config.bulletRadius,
              targets: [
                { id: self.id, x: self.x, y: self.y, radius: self.radius + 7, ignoreFirstBounce: true },
                { id: enemy.id, x: enemy.x, y: enemy.y, radius: enemy.radius * 0.7 },
              ],
            });
            if (selfCheck.hitTarget && selfCheck.hitTarget.id === self.id) return null;

            const turnNeeded = Math.abs(angleDiff(self.angle, ang));
            const turnTime = turnNeeded / config.turnSpeed;
            const flightTime = res.totalDist / config.bulletSpeed;

            // Prefer 0-bounce direct shots and short travel times
            let score = 1000 - res.totalDist * 0.9 - res.bounces * 160 - turnTime * 280;
            if (res.hitTarget.id === 'enemy_pred' && res.bounces === 0) score += 80;
            if (res.bounces > 0 && res.totalDist > 560) score -= 250;
            if (self.activeBullets >= 4 && res.bounces > 0 && res.totalDist > 380) return null;

            return {
              angle: ang,
              dist: res.totalDist,
              bounces: res.bounces,
              score,
              turnNeeded,
              flightTime,
            };
          };

          // Direct angles to enemy & predicted enemy
          const directAngNow = Math.atan2(enemy.y - self.y, enemy.x - self.x);
          const directAngPred = Math.atan2(predEnemy.y - self.y, predEnemy.x - self.x);
          const candidateAngles = [
            self.angle,
            directAngNow,
            directAngPred,
            directAngNow + 0.04,
            directAngNow - 0.04,
            directAngPred + 0.04,
            directAngPred - 0.04,
          ];

          if (cachedAim !== null) {
            candidateAngles.push(cachedAim, cachedAim + 0.03, cachedAim - 0.03);
          }

          // Sample 54 directions around circle for bounce shots
          const numSamples = 54;
          for (let i = 0; i < numSamples; i++) {
            candidateAngles.push(-Math.PI + (i * 2 * Math.PI) / numSamples);
          }

          for (let i = 0; i < candidateAngles.length; i++) {
            const hit = evaluateAimAngle(candidateAngles[i]);
            if (hit && (!bestShot || hit.score > bestShot.score)) {
              bestShot = hit;
            }
          }

          // Fine-tune around bestShot
          if (bestShot) {
            const baseA = bestShot.angle;
            for (const delta of [-0.035, -0.018, -0.008, 0.008, 0.018, 0.035]) {
              const hit = evaluateAimAngle(baseA + delta);
              if (hit && hit.score > bestShot.score) {
                bestShot = hit;
              }
            }
            cachedAim = bestShot.angle;
          } else {
            cachedAim = null;
          }
        }

        // 3. Navigation target via BFS pathfinding
        let navTargetAngle = self.angle;
        let desiredDist = 175;
        if (self.activeBullets >= 4) desiredDist = 240; // Back off if out of ammo

        if (enemy.alive) {
          const waypoints = helpers.findMazePath(maze, self.x, self.y, enemy.x, enemy.y);
          let wp = waypoints[0] || { x: enemy.x, y: enemy.y };
          if (waypoints.length > 1 && Math.hypot(wp.x - self.x, wp.y - self.y) < 26) {
            wp = waypoints[1];
          }
          navTargetAngle = Math.atan2(wp.y - self.y, wp.x - self.x);
        }

        // 4. Evaluate Movement Trajectories (Rollout simulation over 1.2s)
        // Each candidate specifies (moveDir, targetHeadingMode)
        const desiredHeading = bestShot
          ? bestShot.angle
          : hasLoS
          ? Math.atan2(enemy.y - self.y, enemy.x - self.x)
          : navTargetAngle;

        const perpLeft = normalizeAngle(navTargetAngle + Math.PI * 0.5);
        const perpRight = normalizeAngle(navTargetAngle - Math.PI * 0.5);

        const candidatePlans = [
          // Track desired aim while moving or stationary
          { move: 1, goalAngle: desiredHeading, label: 'fwd_aim' },
          { move: -1, goalAngle: desiredHeading, label: 'rev_aim' },
          { move: 0, goalAngle: desiredHeading, label: 'stop_aim' },
          // Navigate along path
          { move: 1, goalAngle: navTargetAngle, label: 'fwd_nav' },
          { move: -1, goalAngle: normalizeAngle(navTargetAngle + Math.PI), label: 'rev_nav' },
          // Evasive maneuvers (hard turns + forward/reverse)
          { move: 1, goalAngle: perpLeft, label: 'fwd_left' },
          { move: 1, goalAngle: perpRight, label: 'fwd_right' },
          { move: -1, goalAngle: perpLeft, label: 'rev_left' },
          { move: -1, goalAngle: perpRight, label: 'rev_right' },
          { move: 1, fixedTurn: -1, label: 'hard_left_fwd' },
          { move: 1, fixedTurn: 1, label: 'hard_right_fwd' },
          { move: -1, fixedTurn: -1, label: 'hard_left_rev' },
          { move: -1, fixedTurn: 1, label: 'hard_right_rev' },
          // Two-phase juke plans (switch direction after 14 ticks)
          { move: 1, switchTick: 14, move2: -1, goalAngle: desiredHeading, label: 'juke_fwd_rev' },
          { move: -1, switchTick: 14, move2: 1, goalAngle: desiredHeading, label: 'juke_rev_fwd' },
        ];

        let bestPlan = null;
        let bestPlanScore = -1e15;

        for (let pIdx = 0; pIdx < candidatePlans.length; pIdx++) {
          const plan = candidatePlans[pIdx];
          let sx = self.x;
          let sy = self.y;
          let sAngle = self.angle;
          let firstTurn = 0;
          let firstMove = plan.move;

          let hitTick = 999;
          let virtualHitTick = 999;
          let minClearanceSq = 1e12;
          let wallCollidedTicks = 0;

          for (let t = 0; t < simHorizon; t++) {
            const curMove = plan.switchTick && t >= plan.switchTick ? plan.move2 : plan.move;
            let turnRate = 0;
            if (typeof plan.fixedTurn === 'number') {
              turnRate = plan.fixedTurn;
            } else {
              const diff = angleDiff(sAngle, plan.goalAngle);
              turnRate = Math.max(-1, Math.min(1, diff / (config.turnSpeed * dt)));
            }
            if (t === 0) {
              firstTurn = turnRate;
              firstMove = curMove;
            }

            sAngle = normalizeAngle(sAngle + turnRate * config.turnSpeed * dt);
            const speed = curMove > 0 ? config.forwardSpeed : curMove < 0 ? -config.reverseSpeed : 0;
            const nx = sx + Math.cos(sAngle) * speed * dt;
            const ny = sy + Math.sin(sAngle) * speed * dt;

            const resolved = resolveCircleWalls(nx, ny, self.radius, maze.walls, maze.wallThickness);
            sx = resolved.x;
            sy = resolved.y;
            if (resolved.collided && curMove !== 0) wallCollidedTicks++;

            // Check against all bullet traces at step t
            for (let bIdx = 0; bIdx < bulletTraces.length; bIdx++) {
              const seg = bulletTraces[bIdx][t];
              if (!seg || !seg.canHit) continue;

              const hitR = self.radius + seg.r;
              const safetyPad = seg.isVirtual ? 3.0 : 5.5;
              const dSq = segmentCircleDistSq(seg.x1, seg.y1, seg.x2, seg.y2, sx, sy);

              if (!seg.isVirtual && dSq < minClearanceSq) {
                minClearanceSq = dSq;
              }

              if (dSq <= (hitR + 0.6) * (hitR + 0.6)) {
                if (seg.isVirtual) {
                  if (t < virtualHitTick) virtualHitTick = t;
                } else {
                  if (t < hitTick) hitTick = t;
                }
              } else if (!seg.isVirtual && t < 35 && dSq <= (hitR + safetyPad) * (hitR + safetyPad)) {
                // Near-hit penalty zone
                if (t + 25 < hitTick) hitTick = Math.min(hitTick, t + 45);
              }
            }
          }

          let score = 0;

          // Primary priority: Never get hit by real bullets
          if (hitTick < 999) {
            score -= 5000000 - hitTick * 40000;
          }
          // Secondary priority: Avoid virtual enemy line-of-fire
          if (virtualHitTick < 999) {
            score -= 18000 - virtualHitTick * 200;
          }

          // Reward clearance from bullets
          const minClearance = Math.sqrt(minClearanceSq);
          if (minClearance < 65) {
            score += minClearance * 140;
          } else {
            score += 65 * 140;
          }

          // Tactical positioning and aim scoring
          const finalAimDiff = Math.abs(angleDiff(sAngle, desiredHeading));
          score -= finalAimDiff * 320;

          // If we have a prime shot ready right now, strongly reward aiming accurately at it
          if (bestShot && self.canShoot) {
            const firstStepAngle = normalizeAngle(self.angle + firstTurn * config.turnSpeed * dt);
            const firstAimErr = Math.abs(angleDiff(firstStepAngle, bestShot.angle));
            score -= firstAimErr * 900;
          }

          // Distance management & path following
          const endDistToEnemy = Math.hypot(sx - enemy.x, sy - enemy.y);
          if (hasLoS) {
            const distErr = Math.abs(endDistToEnemy - desiredDist);
            score -= distErr * 2.2;
            // Slight preference for lateral/angelic movement when in LoS so we aren't a static target
            if (firstMove !== 0) score += 45;
          } else if (enemy.alive) {
            // Move along BFS waypoint
            const wp = helpers.findMazePath(maze, self.x, self.y, enemy.x, enemy.y)[0] || enemy;
            const dBefore = Math.hypot(self.x - wp.x, self.y - wp.y);
            const dAfter = Math.hypot(sx - wp.x, sy - wp.y);
            score += (dBefore - dAfter) * 14;
          }

          // Penalize grinding against walls
          score -= wallCollidedTicks * 18;

          // Keep center of cells slightly preferred over hugging walls
          const wallCheck = resolveCircleWalls(sx, sy, self.radius + 5, maze.walls, maze.wallThickness);
          if (wallCheck.collided) score -= 55;

          if (score > bestPlanScore) {
            bestPlanScore = score;
            bestPlan = {
              move: firstMove,
              turn: firstTurn,
              hitTick,
            };
          }
        }

        const chosenMove = bestPlan ? bestPlan.move : 0;
        const chosenTurn = bestPlan ? bestPlan.turn : 0;

        // 5. Exact Shooting Decision
        // Note: In engine/game.js, tank turns & moves BEFORE shooting on the same tick!
        let shouldShoot = false;
        if (self.canShoot && enemy.alive) {
          const nextAngle = normalizeAngle(self.angle + chosenTurn * config.turnSpeed * dt);
          const nextSpeed = chosenMove > 0 ? config.forwardSpeed : chosenMove < 0 ? -config.reverseSpeed : 0;
          const nextPos = resolveCircleWalls(
            self.x + Math.cos(nextAngle) * nextSpeed * dt,
            self.y + Math.sin(nextAngle) * nextSpeed * dt,
            self.radius,
            maze.walls,
            maze.wallThickness
          );

          const nextTank = {
            x: nextPos.x,
            y: nextPos.y,
            angle: nextAngle,
            radius: self.radius,
          };
          const muzzle = getMuzzlePos(maze, nextTank, config, helpers);

          // Predict enemy position at time of impact
          const leadT = Math.min(0.65, distToEnemy / config.bulletSpeed);
          const predE = resolveCircleWalls(
            enemy.x + enemyVelSmooth.vx * leadT * 0.65,
            enemy.y + enemyVelSmooth.vy * leadT * 0.65,
            enemy.radius,
            maze.walls,
            maze.wallThickness
          );

          const hitTolerance = distToEnemy < 160 ? enemy.radius * 0.98 : enemy.radius * 0.85;

          const rayCheck = helpers.traceRay(maze, muzzle.x, muzzle.y, nextAngle, {
            maxDist: 860,
            maxBounces: 2,
            bulletRadius: config.bulletRadius,
            targets: [
              { id: self.id, x: nextTank.x, y: nextTank.y, radius: self.radius + 5, ignoreFirstBounce: true },
              { id: 'enemy_now', x: enemy.x, y: enemy.y, radius: hitTolerance },
              { id: 'enemy_pred', x: predE.x, y: predE.y, radius: hitTolerance * 0.92 },
            ],
          });

          if (rayCheck.hitTarget && rayCheck.hitTarget.id !== self.id) {
            // Double-check that firing this bullet does not bounce back into our planned path
            let safeToFire = true;

            const selfRay = helpers.traceRay(maze, muzzle.x, muzzle.y, nextAngle, {
              maxDist: Math.min(920, rayCheck.totalDist + 240),
              maxBounces: 3,
              bulletRadius: config.bulletRadius,
              targets: [
                { id: self.id, x: nextTank.x, y: nextTank.y, radius: self.radius + 8, ignoreFirstBounce: true },
                { id: enemy.id, x: enemy.x, y: enemy.y, radius: enemy.radius * 0.65 },
              ],
            });
            if (selfRay.hitTarget && selfRay.hitTarget.id === self.id) {
              safeToFire = false;
            }

            // Simulate our own new bullet for 35 ticks along our chosen movement direction to ensure we don't drive into it
            if (safeToFire) {
              const testBullet = {
                x: muzzle.x,
                y: muzzle.y,
                vx: Math.cos(nextAngle) * config.bulletSpeed,
                vy: Math.sin(nextAngle) * config.bulletSpeed,
                radius: config.bulletRadius,
                age: 0,
                bounces: 0,
              };
              let tx = nextTank.x;
              let ty = nextTank.y;
              for (let t = 0; t < 35; t++) {
                const bx1 = testBullet.x;
                const by1 = testBullet.y;
                testBullet.age += dt;
                stepBulletPhysics(testBullet, dt, maze.walls, maze.wallThickness);

                const spd = chosenMove > 0 ? config.forwardSpeed : chosenMove < 0 ? -config.reverseSpeed : 0;
                const rPos = resolveCircleWalls(
                  tx + Math.cos(nextAngle) * spd * dt,
                  ty + Math.sin(nextAngle) * spd * dt,
                  self.radius,
                  maze.walls,
                  maze.wallThickness
                );
                tx = rPos.x;
                ty = rPos.y;

                if (testBullet.age >= config.selfSafeTime || testBullet.bounces > 0) {
                  // Check if bullet hits enemy first
                  if (segmentCircleHit(bx1, by1, testBullet.x, testBullet.y, enemy.x, enemy.y, enemy.radius + testBullet.radius) !== null) {
                    break;
                  }
                  const dSq = segmentCircleDistSq(bx1, by1, testBullet.x, testBullet.y, tx, ty);
                  if (dSq < (self.radius + testBullet.radius + 4) ** 2) {
                    safeToFire = false;
                    break;
                  }
                }
              }
            }

            // Bullet conservation: keep 1 reserve bullet for point-blank defense unless it's a fast direct shot
            if (
              self.activeBullets >= config.maxActiveBullets - 1 &&
              (rayCheck.bounces > 0 || rayCheck.totalDist > 300)
            ) {
              safeToFire = false;
            }

            if (safeToFire) {
              shouldShoot = true;
            }
          }
        }

        return {
          forward: chosenMove > 0,
          backward: chosenMove < 0,
          turnLeft: chosenTurn < -0.05,
          turnRight: chosenTurn > 0.05,
          turn: chosenTurn,
          shoot: shouldShoot,
        };
      },
    };
  },
};