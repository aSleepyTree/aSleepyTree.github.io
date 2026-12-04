function normalizeAngle(a) {
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}

function angleDiff(from, to) {
  return normalizeAngle(to - from);
}

function distSq(x1, y1, x2, y2) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  return dx * dx + dy * dy;
}

function dist(x1, y1, x2, y2) {
  return Math.hypot(x2 - x1, y2 - y1);
}

function closestPointOnSegment(px, py, x1, y1, x2, y2) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const lenSq = dx * dx + dy * dy;
  if (lenSq < 1e-9) return { x: x1, y: y1, t: 0 };
  const t = Math.max(0, Math.min(1, ((px - x1) * dx + (py - y1) * dy) / lenSq));
  return { x: x1 + t * dx, y: y1 + t * dy, t };
}

export default {
  id: 'llm_v1_t2_b',
  name: 'LLM Bot (llm_v1_t2_b)',
  author: 'anonymous-llm',

  create() {
    let lastMazeRef = null;
    let wallBoxes = [];
    let ricochetCache = { tick: -1, angle: 0, valid: false };

    function updateWallBoxes(maze) {
      if (maze === lastMazeRef && wallBoxes.length > 0) return;
      lastMazeRef = maze;
      const pad = 13 + maze.wallThickness * 0.5;
      wallBoxes = maze.walls.map((w) => {
        let minX, maxX, minY, maxY;
        if (w.orientation === 'H') {
          minX = w.x1; maxX = w.x2; minY = w.y1; maxY = w.y1;
        } else {
          minX = w.x1; maxX = w.x1; minY = w.y1; maxY = w.y2;
        }
        return {
          w,
          minX: minX - pad,
          maxX: maxX + pad,
          minY: minY - pad,
          maxY: maxY + pad,
        };
      });
    }

    function resolveWalls(x, y, radius, wallThickness) {
      const minDist = radius + wallThickness * 0.5;
      let cx = x;
      let cy = y;
      for (let pass = 0; pass < 2; pass++) {
        let any = false;
        for (let i = 0; i < wallBoxes.length; i++) {
          const wb = wallBoxes[i];
          if (cx < wb.minX || cx > wb.maxX || cy < wb.minY || cy > wb.maxY) continue;
          const cp = closestPointOnSegment(cx, cy, wb.w.x1, wb.w.y1, wb.w.x2, wb.w.y2);
          const dx = cx - cp.x;
          const dy = cy - cp.y;
          const d = Math.hypot(dx, dy);
          if (d < minDist) {
            any = true;
            if (d > 1e-5) {
              const push = minDist - d;
              cx += (dx / d) * push;
              cy += (dy / d) * push;
            } else {
              if (wb.w.orientation === 'H') cy += minDist;
              else cx += minDist;
            }
          }
        }
        if (!any) break;
      }
      return { x: cx, y: cy };
    }

    function distToClosestWall(x, y) {
      let minD = 999;
      for (let i = 0; i < wallBoxes.length; i++) {
        const wb = wallBoxes[i];
        if (x < wb.minX - minD || x > wb.maxX + minD || y < wb.minY - minD || y > wb.maxY + minD) continue;
        const cp = closestPointOnSegment(x, y, wb.w.x1, wb.w.y1, wb.w.x2, wb.w.y2);
        const d = Math.hypot(x - cp.x, y - cp.y);
        if (d < minD) minD = d;
      }
      return minD;
    }

    function getMuzzlePos(maze, helpers, tank) {
      const mx = tank.x + Math.cos(tank.angle) * 20;
      const my = tank.y + Math.sin(tank.angle) * 20;
      if (!helpers.hasLineOfSight(maze, tank.x, tank.y, mx, my, 2.5)) {
        return {
          x: tank.x + Math.cos(tank.angle) * (tank.radius * 0.6),
          y: tank.y + Math.sin(tank.angle) * (tank.radius * 0.6),
        };
      }
      return { x: mx, y: my };
    }

    return {
      decide(state, helpers) {
        const { self, enemy, maze, bullets } = state;
        updateWallBoxes(maze);

        const dt = state.dt || (1 / 60);
        const turnSpeed = state.config.turnSpeed || 3.3;
        const forwardSpeed = state.config.forwardSpeed || 135;
        const reverseSpeed = state.config.reverseSpeed || 95;

        // 1. Gather Threatening Bullet Trajectories
        const bulletSegments = [];
        for (let i = 0; i < bullets.length; i++) {
          const b = bullets[i];
          if (b.remainingLife <= 0.04) continue;
          const spd = Math.hypot(b.vx, b.vy) || 245;
          const maxLook = Math.min(spd * b.remainingLife, spd * 1.8);
          if (maxLook < 5) continue;

          const ang = Math.atan2(b.vy, b.vx);
          const tr = helpers.traceRay(maze, b.x, b.y, ang, {
            maxDist: maxLook,
            maxBounces: 3,
            bulletRadius: b.radius,
          });

          let segTime = 0;
          for (let s = 0; s < tr.points.length - 1; s++) {
            const p0 = tr.points[s];
            const p1 = tr.points[s + 1];
            const segDist = dist(p0.x, p0.y, p1.x, p1.y);
            const duration = segDist / spd;
            const bounceTotal = b.bounces + s;
            const canHitMe = b.owner !== self.id || b.age + segTime >= 0.14 || bounceTotal > 0;

            if (canHitMe) {
              bulletSegments.push({
                x0: p0.x, y0: p0.y,
                x1: p1.x, y1: p1.y,
                t0: segTime,
                t1: segTime + duration,
                spd,
                radius: b.radius,
              });
            }
            segTime += duration;
          }
        }

        // 2. High-Level Pathfinding to Enemy
        const path = helpers.findMazePath(maze, self.x, self.y, enemy.x, enemy.y);
        let targetWp = { x: enemy.x, y: enemy.y };
        if (path && path.length > 0) {
          for (let i = path.length - 1; i >= 0; i--) {
            const wp = path[i];
            if (helpers.hasLineOfSight(maze, self.x, self.y, wp.x, wp.y, self.radius + 1.5)) {
              if (dist(self.x, self.y, wp.x, wp.y) > 12 || i === path.length - 1) {
                targetWp = wp;
                break;
              }
            }
          }
        }

        const navAngle = Math.atan2(targetWp.y - self.y, targetWp.x - self.x);
        const enemyDist = dist(self.x, self.y, enemy.x, enemy.y);
        const muzzle = getMuzzlePos(maze, helpers, self);

        // 3. Firing & Aiming Calculation
        let bestAimAngle = navAngle;
        let hasKillShot = false;

        // 3a. Direct Shot Check (with predictive lead)
        const leadTimes = [0, 0.08, 0.16, 0.25];
        for (let l = 0; l < leadTimes.length; l++) {
          const lt = leadTimes[l];
          const ex = enemy.x + (enemy.vx || 0) * lt;
          const ey = enemy.y + (enemy.vy || 0) * lt;
          const dirAng = Math.atan2(ey - muzzle.y, ex - muzzle.x);
          const dToPred = dist(muzzle.x, muzzle.y, ex, ey);

          const directRay = helpers.traceRay(maze, muzzle.x, muzzle.y, dirAng, {
            maxDist: dToPred + 25,
            maxBounces: 0,
            bulletRadius: 3.5,
            targets: [{ id: enemy.id, x: ex, y: ey, radius: enemy.radius }],
          });

          if (directRay.hitTarget && directRay.hitTarget.id === enemy.id) {
            bestAimAngle = dirAng;
            hasKillShot = true;
            break;
          }
        }

        // 3b. Safe Ricochet Scan (if no direct shot)
        if (!hasKillShot && (self.canShoot || self.shootCooldown <= 0.08)) {
          if (ricochetCache.valid && state.tick - ricochetCache.tick < 3) {
            bestAimAngle = ricochetCache.angle;
            hasKillShot = true;
          } else {
            const numAngles = 32;
            let bestScore = -999999;
            for (let a = 0; a < numAngles; a++) {
              const testAng = normalizeAngle((a * Math.PI * 2) / numAngles);
              const testRay = helpers.traceRay(maze, muzzle.x, muzzle.y, testAng, {
                maxDist: 720,
                maxBounces: 2,
                bulletRadius: 3.5,
                targets: [
                  { id: self.id, x: self.x, y: self.y, radius: self.radius, ignoreWithinDist: 35 },
                  { id: enemy.id, x: enemy.x, y: enemy.y, radius: enemy.radius },
                ],
              });

              if (testRay.hitTarget && testRay.hitTarget.id === enemy.id) {
                const score = 1000 - testRay.bounces * 200 - testRay.totalDist * 0.4;
                if (score > bestScore) {
                  bestScore = score;
                  bestAimAngle = testAng;
                  hasKillShot = true;
                }
              }
            }
            if (hasKillShot) {
              ricochetCache = { tick: state.tick, angle: bestAimAngle, valid: true };
            } else {
              ricochetCache.valid = false;
            }
          }
        }

        // 4. Candidate Action Rollouts for Dodging & Maneuvering
        const horizon = 20; // 20 ticks (~0.33s)
        const candidates = [
          { move: 1, turnType: 'aim' },
          { move: -1, turnType: 'aim' },
          { move: 0, turnType: 'aim' },
          { move: 1, turnType: 'nav' },
          { move: -1, turnType: 'nav' },
          { move: 1, turnRate: 1 },
          { move: 1, turnRate: -1 },
          { move: -1, turnRate: 1 },
          { move: -1, turnRate: -1 },
          { move: 0, turnRate: 1 },
          { move: 0, turnRate: -1 },
          { move: 0, turnRate: 0 },
        ];

        let bestScore = -Infinity;
        let chosenAction = { forward: false, backward: false, turnRate: 0 };

        for (let c = 0; c < candidates.length; c++) {
          const cand = candidates[c];
          let simX = self.x;
          let simY = self.y;
          let simAngle = self.angle;
          let penalty = 0;
          let firstTurnRate = 0;

          for (let step = 1; step <= horizon; step++) {
            let tr = 0;
            if (cand.turnType === 'aim') {
              const diff = angleDiff(simAngle, bestAimAngle);
              tr = Math.max(-1, Math.min(1, diff / (turnSpeed * dt)));
            } else if (cand.turnType === 'nav') {
              const diff = angleDiff(simAngle, navAngle);
              tr = Math.max(-1, Math.min(1, diff / (turnSpeed * dt)));
            } else {
              tr = cand.turnRate;
            }
            if (step === 1) firstTurnRate = tr;

            simAngle = normalizeAngle(simAngle + tr * turnSpeed * dt);
            const spd = cand.move > 0 ? forwardSpeed : cand.move < 0 ? -reverseSpeed : 0;
            simX += Math.cos(simAngle) * spd * dt;
            simY += Math.sin(simAngle) * spd * dt;

            const res = resolveWalls(simX, simY, self.radius, maze.wallThickness);
            simX = res.x;
            simY = res.y;

            // Bullet Collision & Proximity Sampling
            const tSim = step * dt;
            for (let b = 0; b < bulletSegments.length; b++) {
              const bs = bulletSegments[b];
              if (tSim >= bs.t0 - 0.03 && tSim <= bs.t1 + 0.03) {
                const frac = Math.max(0, Math.min(1, (tSim - bs.t0) / Math.max(1e-5, bs.t1 - bs.t0)));
                const bx = bs.x0 + (bs.x1 - bs.x0) * frac;
                const by = bs.y0 + (bs.y1 - bs.y0) * frac;
                const d = Math.hypot(simX - bx, simY - by);
                const hitLimit = self.radius + bs.radius + 1.5;
                const warnLimit = hitLimit + 13.0;

                if (d < hitLimit) {
                  penalty -= 80000 / (tSim + 0.1);
                } else if (d < warnLimit) {
                  penalty -= (warnLimit - d) * 350;
                }
              }
            }
          }

          // Wall Clearance Penalty
          const wallClear = distToClosestWall(simX, simY);
          if (wallClear < 16.5) {
            penalty -= (16.5 - wallClear) * 25;
          }

          // Strategic Tactical Distance (Aim for 120-170 px)
          const finalEnemyDist = dist(simX, simY, enemy.x, enemy.y);
          const targetDist = 145;
          const distScore = -Math.abs(finalEnemyDist - targetDist) * 1.2;

          // Aim Alignment Reward
          const aimDiff = Math.abs(angleDiff(simAngle, bestAimAngle));
          const aimScore = (Math.PI - aimDiff) * 35;

          // Progress towards Next Waypoint
          const wpDist = dist(simX, simY, targetWp.x, targetWp.y);
          const navScore = -wpDist * 0.8;

          const totalScore = penalty + distScore + aimScore + navScore;

          if (totalScore > bestScore) {
            bestScore = totalScore;
            chosenAction = {
              forward: cand.move > 0,
              backward: cand.move < 0,
              turnRate: firstTurnRate,
            };
          }
        }

        // 5. Fire Command Decision
        let shootNow = false;
        if (self.canShoot && hasKillShot) {
          const aimError = Math.abs(angleDiff(self.angle, bestAimAngle));
          if (aimError < 0.055) {
            // Safety confirmation raycast: Ensure bullet doesn't hit self on rebound
            const confirmRay = helpers.traceRay(maze, muzzle.x, muzzle.y, self.angle, {
              maxDist: 800,
              maxBounces: 3,
              bulletRadius: 3.5,
              targets: [
                { id: self.id, x: self.x, y: self.y, radius: self.radius, ignoreWithinDist: 35 },
                { id: enemy.id, x: enemy.x, y: enemy.y, radius: enemy.radius },
              ],
            });

            if (confirmRay.hitTarget && confirmRay.hitTarget.id === enemy.id) {
              shootNow = true;
            }
          }
        }

        // Point-blank defensive fire
        if (!shootNow && self.canShoot && enemyDist < 38) {
          const toEnemyAng = Math.atan2(enemy.y - muzzle.y, enemy.x - muzzle.x);
          if (Math.abs(angleDiff(self.angle, toEnemyAng)) < 0.2) {
            shootNow = true;
          }
        }

        return {
          forward: chosenAction.forward,
          backward: chosenAction.backward,
          turnLeft: chosenAction.turnRate < -0.01,
          turnRight: chosenAction.turnRate > 0.01,
          turn: chosenAction.turnRate,
          shoot: shootNow,
        };
      },
    };
  },
};