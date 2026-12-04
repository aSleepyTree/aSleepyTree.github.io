export default {
  id: 'llm_v1_t2_a',
  name: 'LLM Bot (llm_v1_t2_a)',
  author: 'anonymous-llm',
  create() {
    let cachedShot = null;
    let cachedPath = null;
    let cachedPathTick = -100;

    return {
      decide(state, helpers) {
        try {
          const { self, enemy, bullets, maze, config, tick } = state;
          const dt = state.dt || config.dt || 1 / 60;
          const turnSpeed = config.turnSpeed || 3.3;
          const bulletSpeed = config.bulletSpeed || 245;
          const bulletRadius = config.bulletRadius || 3.5;
          const wallThickness = maze.wallThickness || 10;

          const horizonSec = 0.5;
          const horizonTicks = Math.ceil(horizonSec / dt);

          const controls = {
            forward: false,
            backward: false,
            turnLeft: false,
            turnRight: false,
            shoot: false,
            turn: 0
          };

          if (!self.alive) return controls;

          // If enemy is already dead, avoid self-kills and idle.
          if (!enemy.alive) {
            if (bullets.length > 0 && hasThreat(bullets, self, maze, config, helpers, horizonSec)) {
              const threatByTick = precomputeThreats(
                bullets, self, maze, config, horizonTicks, dt
              );
              const best = chooseEvasionControl(
                threatByTick, self, maze, config, dt, horizonTicks,
                null, null, helpers
              );
              if (best) {
                controls.turn = best.turn;
                controls.forward = best.forward;
                controls.backward = best.backward;
              }
            }
            return controls;
          }

          // Try to use cached shot if it is still valid.
          let shot = null;
          if (cachedShot && cachedShot.angle !== undefined) {
            const muzzle = getMuzzle(self, cachedShot.angle, maze, config, helpers);
            const res = helpers.traceRay(maze, muzzle.x, muzzle.y, cachedShot.angle, {
              maxDist: 1200,
              maxBounces: 2,
              bulletRadius,
              targets: [
                { id: 'enemy', x: enemy.x, y: enemy.y, radius: enemy.radius },
                { id: 'self', x: self.x, y: self.y, radius: self.radius, ignoreFirstBounce: true }
              ]
            });
            if (res.hitTarget && res.hitTarget.id === 'enemy') {
              shot = {
                angle: cachedShot.angle,
                bounces: res.hitTarget.bounces,
                dist: res.totalDist
              };
            } else {
              cachedShot = null;
            }
          }

          if (!shot && self.canShoot) {
            shot = searchShot(self, enemy, maze, config, helpers);
            if (shot) {
              cachedShot = { angle: shot.angle, tick };
            }
          }

          let desiredAngle = self.angle;
          let targetWaypoint = null;
          let isAiming = false;

          if (shot && self.canShoot) {
            desiredAngle = shot.angle;
            isAiming = true;
          } else {
            if (!cachedPath || tick - cachedPathTick > 5 || cachedPath.length === 0) {
              cachedPath = helpers.findMazePath(
                maze, self.x, self.y, enemy.x, enemy.y
              );
              cachedPathTick = tick;
            }
            if (cachedPath && cachedPath.length > 0) {
              while (
                cachedPath.length > 1 &&
                dist(self.x, self.y, cachedPath[0].x, cachedPath[0].y) < 18
              ) {
                cachedPath.shift();
              }
              targetWaypoint = cachedPath[0];
              desiredAngle = Math.atan2(
                targetWaypoint.y - self.y,
                targetWaypoint.x - self.x
              );
            } else {
              desiredAngle = Math.atan2(
                enemy.y - self.y,
                enemy.x - self.x
              );
            }
          }

          const threat =
            bullets.length > 0 &&
            hasThreat(bullets, self, maze, config, helpers, horizonSec);

          if (threat) {
            const threatByTick = precomputeThreats(
              bullets, self, maze, config, horizonTicks, dt
            );
            const best = chooseEvasionControl(
              threatByTick, self, maze, config, dt, horizonTicks,
              desiredAngle, targetWaypoint, helpers
            );
            if (best) {
              controls.turn = best.turn;
              controls.forward = best.forward;
              controls.backward = best.backward;

              if (
                best.safe &&
                shot &&
                self.canShoot &&
                !best.forward &&
                !best.backward
              ) {
                const diff = Math.abs(
                  helpers.angleDiff(self.angle, shot.angle)
                );
                if (diff < 0.03) {
                  controls.shoot = true;
                }
              }
            }
          } else {
            if (isAiming) {
              const diff = helpers.angleDiff(self.angle, shot.angle);
              const turn = Math.max(
                -1,
                Math.min(1, diff / (turnSpeed * dt))
              );
              controls.turn = turn;
              controls.forward = false;
              controls.backward = false;
              if (Math.abs(diff) < 0.03) {
                controls.shoot = true;
              }
            } else {
              if (targetWaypoint) {
                const diff = helpers.angleDiff(self.angle, desiredAngle);
                const turn = Math.max(
                  -1,
                  Math.min(1, diff / (turnSpeed * dt))
                );
                controls.turn = turn;
                if (Math.abs(diff) < 0.6) {
                  controls.forward = true;
                }
              } else {
                const diff = helpers.angleDiff(self.angle, desiredAngle);
                const turn = Math.max(
                  -1,
                  Math.min(1, diff / (turnSpeed * dt))
                );
                controls.turn = turn;
                if (Math.abs(diff) < 0.3) {
                  controls.forward = true;
                }
              }
            }
          }

          return controls;
        } catch (e) {
          return {
            forward: false,
            backward: false,
            turnLeft: false,
            turnRight: false,
            shoot: false,
            turn: 0
          };
        }
      }
    };
  }
};

// ---------------------------------------------------------------------------
// Local helper functions (self-contained, no imports)
// ---------------------------------------------------------------------------

function normalizeAngle(a) {
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}

function angleDiff(from, to) {
  return normalizeAngle(to - from);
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

function resolveCircleWalls(x, y, radius, walls, wallThickness) {
  const minDist = radius + wallThickness * 0.5;
  let cx = x;
  let cy = y;
  let collided = false;

  for (let pass = 0; pass < 3; pass++) {
    let any = false;
    for (let i = 0; i < walls.length; i++) {
      const w = walls[i];
      const cp = closestPointOnSegment(cx, cy, w.x1, w.y1, w.x2, w.y2);
      const dx = cx - cp.x;
      const dy = cy - cp.y;
      const d = Math.hypot(dx, dy);
      if (d < minDist) {
        collided = true;
        any = true;
        if (d > 1e-6) {
          const push = minDist - d;
          cx += (dx / d) * push;
          cy += (dy / d) * push;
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
      const hit = intersectRayExpandedSegment(
        bullet.x, bullet.y, dx, dy, invDx, invDy, walls[i], pad
      );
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

function getMuzzle(self, angle, maze, config, helpers) {
  const turretLength = config.turretLength || 18;
  const mx = self.x + Math.cos(angle) * (turretLength + 2);
  const my = self.y + Math.sin(angle) * (turretLength + 2);
  if (!helpers.hasLineOfSight(maze, self.x, self.y, mx, my, 2.5)) {
    const r = self.radius * 0.6;
    return {
      x: self.x + Math.cos(angle) * r,
      y: self.y + Math.sin(angle) * r
    };
  }
  return { x: mx, y: my };
}

function searchShot(self, enemy, maze, config, helpers) {
  const bulletRadius = config.bulletRadius || 3.5;
  const bulletSpeed = config.bulletSpeed || 245;
  const targetsBase = [
    { id: 'enemy', x: enemy.x, y: enemy.y, radius: enemy.radius },
    { id: 'self', x: self.x, y: self.y, radius: self.radius, ignoreFirstBounce: true }
  ];
  let best = null;
  const coarseSteps = 48;
  for (let i = 0; i < coarseSteps; i++) {
    const angle = (i * Math.PI * 2) / coarseSteps;
    const res = helpers.traceRay(maze, self.x, self.y, angle, {
      maxDist: 1200,
      maxBounces: 2,
      bulletRadius,
      targets: targetsBase
    });
    if (res.hitTarget && res.hitTarget.id === 'enemy') {
      const diff = Math.abs(helpers.angleDiff(self.angle, angle));
      const score = res.hitTarget.bounces * 1000 + res.totalDist + diff * 150;
      if (!best || score < best.score) {
        best = {
          angle,
          score,
          bounces: res.hitTarget.bounces,
          dist: res.totalDist
        };
      }
    }
  }
  if (!best) return null;

  const time = best.dist / bulletSpeed;
  const predEnemy = {
    x: enemy.x + enemy.vx * time,
    y: enemy.y + enemy.vy * time,
    radius: enemy.radius
  };
  const targetsPred = [
    { id: 'enemy', x: predEnemy.x, y: predEnemy.y, radius: predEnemy.radius },
    { id: 'self', x: self.x, y: self.y, radius: self.radius, ignoreFirstBounce: true }
  ];

  let bestPred = null;
  const refineSteps = 12;
  const refineDelta = 0.02;
  for (let i = -refineSteps; i <= refineSteps; i++) {
    const angle = best.angle + i * refineDelta;
    const res = helpers.traceRay(maze, self.x, self.y, angle, {
      maxDist: 1200,
      maxBounces: 2,
      bulletRadius,
      targets: targetsPred
    });
    if (res.hitTarget && res.hitTarget.id === 'enemy') {
      const diff = Math.abs(helpers.angleDiff(self.angle, angle));
      const score = res.hitTarget.bounces * 1000 + res.totalDist + diff * 150;
      if (!bestPred || score < bestPred.score) {
        bestPred = {
          angle,
          score,
          bounces: res.hitTarget.bounces,
          dist: res.totalDist
        };
      }
    }
  }
  if (!bestPred) {
    for (let i = -refineSteps; i <= refineSteps; i++) {
      const angle = best.angle + i * refineDelta;
      const res = helpers.traceRay(maze, self.x, self.y, angle, {
        maxDist: 1200,
        maxBounces: 2,
        bulletRadius,
        targets: targetsBase
      });
      if (res.hitTarget && res.hitTarget.id === 'enemy') {
        const diff = Math.abs(helpers.angleDiff(self.angle, angle));
        const score = res.hitTarget.bounces * 1000 + res.totalDist + diff * 150;
        if (!bestPred || score < bestPred.score) {
          bestPred = {
            angle,
            score,
            bounces: res.hitTarget.bounces,
            dist: res.totalDist
          };
        }
      }
    }
  }
  if (bestPred) best = bestPred;

  const muzzle = getMuzzle(self, best.angle, maze, config, helpers);
  let resMuzzle = helpers.traceRay(maze, muzzle.x, muzzle.y, best.angle, {
    maxDist: 1200,
    maxBounces: 2,
    bulletRadius,
    targets: targetsBase
  });
  if (!(resMuzzle.hitTarget && resMuzzle.hitTarget.id === 'enemy')) {
    resMuzzle = helpers.traceRay(maze, muzzle.x, muzzle.y, best.angle, {
      maxDist: 1200,
      maxBounces: 2,
      bulletRadius,
      targets: targetsPred
    });
  }
  if (resMuzzle.hitTarget && resMuzzle.hitTarget.id === 'enemy') {
    best.bounces = resMuzzle.hitTarget.bounces;
    best.dist = resMuzzle.totalDist;
    return best;
  }

  let bestMuzzle = null;
  const muzzleSearchSteps = 10;
  const muzzleDelta = 0.015;
  for (let i = -muzzleSearchSteps; i <= muzzleSearchSteps; i++) {
    const angle = best.angle + i * muzzleDelta;
    const m = getMuzzle(self, angle, maze, config, helpers);
    const r = helpers.traceRay(maze, m.x, m.y, angle, {
      maxDist: 1200,
      maxBounces: 2,
      bulletRadius,
      targets: targetsBase
    });
    if (r.hitTarget && r.hitTarget.id === 'enemy') {
      const diff = Math.abs(helpers.angleDiff(self.angle, angle));
      const score = r.hitTarget.bounces * 1000 + r.totalDist + diff * 150;
      if (!bestMuzzle || score < bestMuzzle.score) {
        bestMuzzle = {
          angle,
          score,
          bounces: r.hitTarget.bounces,
          dist: r.totalDist
        };
      }
    }
  }
  if (bestMuzzle) return bestMuzzle;
  return null;
}

function hasThreat(bullets, self, maze, config, helpers, horizonSec) {
  const bulletSpeedDefault = config.bulletSpeed || 245;
  const selfSafeTime = config.selfSafeTime || 0.14;
  for (const b of bullets) {
    if (b.owner === self.id && !b.canHitSelf) {
      if (b.age + horizonSec < selfSafeTime && b.bounces === 0) continue;
    }
    const speed = Math.hypot(b.vx, b.vy) || bulletSpeedDefault;
    const maxDist = speed * horizonSec;
    const angle = Math.atan2(b.vy, b.vx);
    const res = helpers.traceRay(maze, b.x, b.y, angle, {
      maxDist,
      maxBounces: 3,
      bulletRadius: b.radius,
      targets: [{ id: 'self', x: self.x, y: self.y, radius: self.radius }]
    });
    if (res.hitTarget) {
      const hitTime = res.totalDist / speed;
      if (hitTime < horizonSec) return true;
    }
  }
  return false;
}

function precomputeThreats(bullets, self, maze, config, horizonTicks, dt) {
  const byTick = Array.from({ length: horizonTicks }, () => []);
  const wallThickness = maze.wallThickness || 10;
  const selfSafeTime = config.selfSafeTime || 0.14;
  for (const b of bullets) {
    let simB = {
      x: b.x,
      y: b.y,
      vx: b.vx,
      vy: b.vy,
      radius: b.radius,
      age: b.age,
      maxLife: b.maxLife,
      bounces: b.bounces
    };
    for (let t = 0; t < horizonTicks; t++) {
      simB.age += dt;
      if (simB.age >= simB.maxLife) break;
      const prevX = simB.x;
      const prevY = simB.y;
      stepBulletPhysics(simB, dt, maze.walls, wallThickness);
      const canHit =
        b.owner !== self.id ||
        simB.age >= selfSafeTime ||
        simB.bounces > 0;
      if (canHit) {
        byTick[t].push({
          prevX,
          prevY,
          newX: simB.x,
          newY: simB.y,
          radius: simB.radius
        });
      }
    }
  }
  return byTick;
}

function chooseEvasionControl(
  threatByTick,
  self,
  maze,
  config,
  dt,
  horizonTicks,
  desiredAngle,
  targetWaypoint,
  helpers
) {
  const turnSpeed = config.turnSpeed || 3.3;
  const forwardSpeed = config.forwardSpeed || 135;
  const reverseSpeed = config.reverseSpeed || 95;
  const turnValues = [-1, -0.5, 0, 0.5, 1];
  const moves = [
    { forward: true, backward: false },
    { forward: false, backward: false },
    { forward: false, backward: true }
  ];
  let best = null;
  let bestScore = Infinity;

  function simulate(control) {
    let x = self.x;
    let y = self.y;
    let angle = self.angle;
    const radius = self.radius;
    for (let t = 0; t < horizonTicks; t++) {
      angle = normalizeAngle(
        angle + control.turn * turnSpeed * dt
      );
      const moveDir = control.forward ? 1 : control.backward ? -1 : 0;
      const speed =
        moveDir > 0 ? forwardSpeed : moveDir < 0 ? -reverseSpeed : 0;
      const vx = Math.cos(angle) * speed;
      const vy = Math.sin(angle) * speed;
      const resolved = resolveCircleWalls(
        x + vx * dt,
        y + vy * dt,
        radius,
        maze.walls,
        maze.wallThickness || 10
      );
      x = resolved.x;
      y = resolved.y;
      const segs = threatByTick[t];
      if (segs) {
        for (const seg of segs) {
          const hitT = segmentCircleHit(
            seg.prevX, seg.prevY, seg.newX, seg.newY,
            x, y, radius + seg.radius
          );
          if (hitT !== null) {
            return { hit: true, time: t, x, y, angle };
          }
        }
      }
    }
    return { hit: false, time: horizonTicks, x, y, angle };
  }

  if (desiredAngle !== null && desiredAngle !== undefined) {
    const diff = helpers.angleDiff(self.angle, desiredAngle);
    const exactTurn = Math.max(
      -1,
      Math.min(1, diff / (turnSpeed * dt))
    );
    const control = { turn: exactTurn, forward: false, backward: false };
    const res = simulate(control);
    let score = 0;
    if (res.hit) {
      score = 10000 + (horizonTicks - res.time) * 100;
    } else {
      const angleErr = Math.abs(
        helpers.angleDiff(res.angle, desiredAngle)
      );
      score = angleErr * 100;
      if (targetWaypoint) {
        score +=
          dist(res.x, res.y, targetWaypoint.x, targetWaypoint.y) * 0.5;
      }
    }
    bestScore = score;
    best = {
      turn: exactTurn,
      forward: false,
      backward: false,
      safe: !res.hit,
      res
    };
  }

  for (const turn of turnValues) {
    for (const move of moves) {
      const control = {
        turn,
        forward: move.forward,
        backward: move.backward
      };
      const res = simulate(control);
      let score = 0;
      if (res.hit) {
        score = 10000 + (horizonTicks - res.time) * 100;
      } else {
        let angleErr = 0;
        if (desiredAngle !== null && desiredAngle !== undefined) {
          angleErr = Math.abs(
            helpers.angleDiff(res.angle, desiredAngle)
          );
        }
        score = angleErr * 100;
        if (targetWaypoint) {
          score +=
            dist(res.x, res.y, targetWaypoint.x, targetWaypoint.y) * 0.5;
        }
        if (
          desiredAngle !== null &&
          desiredAngle !== undefined &&
          angleErr < 0.05 &&
          (control.forward || control.backward)
        ) {
          score += 10;
        }
      }
      if (score < bestScore) {
        bestScore = score;
        best = {
          turn,
          forward: move.forward,
          backward: move.backward,
          safe: !res.hit,
          res
        };
      }
    }
  }

  return best;
}