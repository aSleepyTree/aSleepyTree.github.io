export default {
  id: 'llm_v2_t2_d',
  name: 'LLM Bot (llm_v2_t2_d)',
  author: 'anonymous-llm',
  create() {
    const S = {
      mazeRef: null,
      cellSize: 72,
      cols: 0,
      rows: 0,
      walls: null,
      lastShot: -1,
      aimJitter: 0,
      enemyHistory: [],
      tick: 0,
      targetAngle: 0,
      mode: 'hunt',
      dodgeTimer: 0,
    };

    const TWO_PI = Math.PI * 2;

    function buildMazeCache(maze) {
      if (!maze || S.mazeRef === maze) return;
      S.mazeRef = maze;
      S.cellSize = maze.cellSize || 72;
      S.cols = maze.cols || (maze.grid && maze.grid[0] ? maze.grid[0].length : 0);
      S.rows = maze.rows || (maze.grid ? maze.grid.length : 0);
      S.walls = maze.grid || maze.walls || null;
    }

    function wallAt(col, row) {
      if (!S.walls) return false;
      if (row < 0 || row >= S.rows || col < 0 || col >= S.cols) return true;
      const r = S.walls[row];
      if (!r) return false;
      const v = r[col];
      return v === 1 || v === true;
    }

    function cellOf(x, y) {
      return { c: Math.floor(x / S.cellSize), r: Math.floor(y / S.cellSize) };
    }

    // Fast approximate line-of-sight using cell stepping (cheap).
    function fastLOS(x1, y1, x2, y2) {
      if (!S.walls) return true;
      const dx = x2 - x1, dy = y2 - y1;
      const dist = Math.hypot(dx, dy);
      if (dist < 1) return true;
      const steps = Math.min(24, Math.ceil(dist / (S.cellSize * 0.4)));
      const sx = dx / steps, sy = dy / steps;
      let x = x1, y = y1;
      for (let i = 0; i < steps; i++) {
        x += sx; y += sy;
        const { c, r } = cellOf(x, y);
        if (wallAt(c, r)) return false;
      }
      return true;
    }

    function predictEnemy(enemy, ticksAhead) {
      const h = S.enemyHistory;
      let vx = enemy.vx || 0, vy = enemy.vy || 0;
      // Blend provided velocity with history-derived velocity
      if (h.length >= 2) {
        const a = h[h.length - 1];
        const b = h[h.length - 2];
        const dt = a.t - b.t;
        if (dt > 0.0001) {
          vx = 0.6 * vx + 0.4 * ((a.x - b.x) / dt);
          vy = 0.6 * vy + 0.4 * ((a.y - b.y) / dt);
        }
      }
      const dt = ticksAhead / 60;
      return { x: enemy.x + vx * dt, y: enemy.y + vy * dt, vx, vy };
    }

    // Inertia-aware braking distance prediction
    function predictSelfBrake(speed, targetSpd) {
      // If we need to reverse/stop, distance is speed^2 / (2*accel)
      const accel = 450;
      if (targetSpd === 0 || speed * targetSpd < 0) {
        const brake = 540;
        return (speed * speed) / (2 * brake);
      }
      const dv = Math.abs(targetSpd - speed);
      return (dv * dv) / (2 * accel) + 1;
    }

    function angleToMuzzle(self) {
      return self.angle + (self.turretAngle !== undefined ? self.turretAngle : 0);
    }

    function tryShoot(state, helpers, aimAngle) {
      const self = state.self;
      const muzzleX = self.x + Math.cos(aimAngle) * 20;
      const muzzleY = self.y + Math.sin(aimAngle) * 20;
      // Self-safety: ensure our own bullet leaving muzzle won't immediately hit us
      // (safe since muzzle > radius). Just check we aren't inside a wall.
      const { c, r } = cellOf(muzzleX, muzzleY);
      if (wallAt(c, r)) return false;
      return true;
    }

    function findBestShot(state, helpers) {
      const self = state.self;
      const enemy = state.enemy;
      if (!self || !enemy) return null;

      const candidates = [];
      // Test multiple lead times
      const leadTimes = [0, 2, 4, 6, 8, 12, 16];
      for (const lt of leadTimes) {
        const pred = predictEnemy(enemy, lt);
        const dx = pred.x - self.x, dy = pred.y - self.y;
        const ang = Math.atan2(dy, dx);
        const dist = Math.hypot(dx, dy);
        if (dist > 800) continue;

        // Direct shot check
        if (fastLOS(self.x, self.y, pred.x, pred.y)) {
          const score = 100 - Math.abs(lt - 4) * 3 - dist * 0.01;
          candidates.push({ angle: ang, score, type: 'direct', target: pred });
        }

        // Bank shot via ray trace (only occasionally to save time)
        if (lt === 4 || lt === 6) {
          for (let bounceAng = -0.35; bounceAng <= 0.35; bounceAng += 0.175) {
            const testAng = helpers.normalizeAngle(ang + bounceAng);
            const ray = helpers.traceRay(state.maze, self.x, self.y, testAng, {
              maxDist: 700, maxBounces: 2, bulletRadius: 3.5,
            });
            if (ray && ray.bounces >= 1) {
              const ex = ray.endX, ey = ray.endY;
              const ed = Math.hypot(ex - pred.x, ey - pred.y);
              if (ed < 45) {
                const score = 70 - ed * 0.5 - ray.bounces * 8;
                candidates.push({ angle: testAng, score, type: 'bank', bounces: ray.bounces });
              }
            }
          }
        }
      }

      if (candidates.length === 0) return null;
      candidates.sort((a, b) => b.score - a.score);
      return candidates[0];
    }

    function checkBulletThreat(state) {
      const self = state.self;
      const bullets = state.bullets || [];
      const threats = [];
      const selfR = 13;
      for (const b of bullets) {
        if (b.owner === (state.self.id || 'self')) continue;
        const bs = b.speed !== undefined ? b.speed : 380;
        const bvx = Math.cos(b.angle) * bs;
        const bvy = Math.sin(b.angle) * bs;
        // Predict bullet position over next ~0.35s
        let closest = Infinity, closestT = 0;
        for (let t = 0; t <= 0.35; t += 0.05) {
          const bx = b.x + bvx * t;
          const by = b.y + bvy * t;
          // Predict self position with inertia
          const selfAhead = predictSelfPosition(self, t);
          const d = Math.hypot(bx - selfAhead.x, by - selfAhead.y);
          if (d < closest) { closest = d; closestT = t; }
        }
        if (closest < selfR + 8) {
          threats.push({ bullet: b, closest, t: closestT, bvx, bvy });
        }
      }
      return threats;
    }

    function predictSelfPosition(self, t) {
      // Approximate: if accelerating, use half accel
      const spd = self.speed || 0;
      const ang = self.angle || 0;
      const dx = Math.cos(ang) * spd * t;
      const dy = Math.sin(ang) * spd * t;
      return { x: self.x + dx, y: self.y + dy };
    }

    function dodge(threats, self) {
      if (threats.length === 0) return null;
      // Determine best dodge direction
      let bestDir = 0;
      let bestSafety = -Infinity;
      const dirs = [-1, 1];
      for (const d of dirs) {
        let minD = Infinity;
        for (const th of threats) {
          // Predict self with turning
          let simX = self.x, simY = self.y;
          let spd = self.speed || 0;
          let ang = self.angle || 0;
          for (let step = 0; step < 8; step++) {
            ang += d * 3.4 * (1/60);
            spd = Math.min(spd + 450 * (1/60), 145);
            simX += Math.cos(ang) * spd * (1/60);
            simY += Math.sin(ang) * spd * (1/60);
            const bx = th.bullet.x + th.bvx * (step + 1) / 60;
            const by = th.bullet.y + th.bvy * (step + 1) / 60;
            const dist = Math.hypot(simX - bx, simY - by);
            if (dist < minD) minD = dist;
          }
        }
        if (minD > bestSafety) { bestSafety = minD; bestDir = d; }
      }
      return bestDir;
    }

    return {
      decide(state, helpers) {
        S.tick++;
        buildMazeCache(state.maze);
        const self = state.self;
        const enemy = state.enemy;
        const out = { forward: false, backward: false, turnLeft: false, turnRight: false, turn: 0, shoot: false };
        if (!self || !enemy) return out;

        // Track enemy history
        S.enemyHistory.push({ x: enemy.x, y: enemy.y, t: S.tick });
        if (S.enemyHistory.length > 8) S.enemyHistory.shift();

        // === 1. Bullet threat assessment & dodging ===
        const threats = checkBulletThreat(state);
        let dodgeDir = null;
        if (threats.length > 0) {
          dodgeDir = dodge(threats, self);
          S.dodgeTimer = 15;
        } else if (S.dodgeTimer > 0) {
          S.dodgeTimer--;
        }

        // === 2. Find best shot ===
        const shot = findBestShot(state, helpers);

        // === 3. Aim turret ===
        let desiredAim = null;
        if (shot) {
          desiredAim = shot.angle;
        } else {
          // Predictive tracking: lead enemy based on distance
          const dist = Math.hypot(enemy.x - self.x, enemy.y - self.y);
          const flightTime = dist / 380;
          const pred = predictEnemy(enemy, Math.round(flightTime * 60));
          desiredAim = Math.atan2(pred.y - self.y, pred.x - self.x);
        }

        const currentTurretAngle = (self.turretAngle !== undefined ? self.turretAngle : 0) + (self.angle || 0);
        const aimDiff = helpers.angleDiff(currentTurretAngle, desiredAim);

        // === 4. Movement logic ===
        const enemyDist = Math.hypot(enemy.x - self.x, enemy.y - self.y);
        const hasLOS = fastLOS(self.x, self.y, enemy.x, enemy.y);

        let wantForward = false;
        let wantBackward = false;
        let wantTurn = 0;

        if (S.dodgeTimer > 0 && dodgeDir !== null) {
          // Evasive maneuvers
          wantTurn = dodgeDir;
          wantForward = true;
        } else if (hasLOS && enemyDist < 400) {
          // Combat positioning: strafe, maintain distance
          if (enemyDist < 100) {
            wantBackward = true;
          } else if (enemyDist > 250) {
            wantForward = true;
          }
          // Strafe based on relative angle
          const angToEnemy = Math.atan2(enemy.y - self.y, enemy.x - self.x);
          const rel = helpers.angleDiff(self.angle, angToEnemy);
          if (Math.abs(rel) < 0.3) {
            wantTurn = rel > 0 ? 1 : -1;
          }
        } else {
          // Pursue via path
          if (S.tick % 6 === 0 || !S.pathTarget) {
            try {
              const path = helpers.findMazePath(state.maze, self.x, self.y, enemy.x, enemy.y);
              if (path && path.length > 1) {
                S.pathTarget = path[1];
                S.pathGoal = path[path.length - 1];
              }
            } catch (e) { /* ignore */ }
          }
          const target = S.pathTarget || enemy;
          const angToT = Math.atan2(target.y - self.y, target.x - self.x);
          const rel = helpers.angleDiff(self.angle, angToT);
          if (Math.abs(rel) > 0.15) {
            wantTurn = rel > 0 ? 1 : -1;
          } else {
            wantForward = true;
          }
          // If stuck, reverse
          const spd = self.speed || 0;
          if (Math.abs(spd) < 5 && Math.abs(rel) < 0.3) {
            const { c, r } = cellOf(self.x + Math.cos(self.angle) * 25, self.y + Math.sin(self.angle) * 25);
            if (wallAt(c, r)) wantBackward = true;
          }
        }

        // === 5. Inertia-aware braking ===
        const spd = self.speed || 0;
        if (wantForward && spd < 0) {
          // Need to brake first
          out.backward = false;
          out.forward = false;
          // Just brake via targetSpd=0 — represented by no input if already moving opposite
          if (wantTurn) { out.turn = wantTurn; }
        } else if (wantBackward && spd > 0) {
          out.forward = false;
          out.backward = false;
          if (wantTurn) { out.turn = wantTurn; }
        } else {
          out.forward = wantForward;
          out.backward = wantBackward;
          if (wantTurn) {
            if (wantTurn > 0) out.turnRight = true;
            else out.turnLeft = true;
            out.turn = wantTurn;
          }
        }

        // === 6. Aim & shoot ===
        // We can't rotate turret directly, but aiming is coupled to tank angle.
        // Strategy: rotate tank body toward aim when possible, but also shoot when aligned.
        // Use tank rotation as turret guidance
        const bodyToAim = helpers.angleDiff(self.angle, desiredAim);
        if (Math.abs(bodyToAim) > 0.1 && !out.turn && !wantForward) {
          // Small correction nudge
          if (bodyToAim > 0) { out.turnRight = true; out.turn = 1; }
          else { out.turnLeft = true; out.turn = -1; }
        }

        // === 7. Shooting decision (suppression) ===
        if (shot && Math.abs(aimDiff) < 0.08) {
          // Check cooldown
          const now = S.tick / 60;
          const last = (self.lastShotTime !== undefined ? self.lastShotTime : -10);
          const cd = 0.12;
          if (now - last >= cd - 0.001) {
            // Safety: ensure muzzle clears self
            if (tryShoot(state, helpers, desiredAim)) {
              out.shoot = true;
              S.lastShot = S.tick;
            }
          }
        } else if (!shot && Math.abs(aimDiff) < 0.05 && enemyDist < 350 && hasLOS) {
          // Suppressive fire when roughly aimed
          const now = S.tick / 60;
          const last = (self.lastShotTime !== undefined ? self.lastShotTime : -10);
          if (now - last >= 0.13) {
            if (tryShoot(state, helpers, desiredAim)) {
              out.shoot = true;
              S.lastShot = S.tick;
            }
          }
        }

        // Suppression burst: keep shooting if enemy is nearby and we have line of sight
        if (!out.shoot && hasLOS && enemyDist < 300) {
          const now = S.tick / 60;
          const last = (self.lastShotTime !== undefined ? self.lastShotTime : -10);
          if (now - last >= 0.14 && Math.abs(aimDiff) < 0.12) {
            if (tryShoot(state, helpers, desiredAim)) {
              out.shoot = true;
              S.lastShot = S.tick;
            }
          }
        }

        return out;
      },
    };
  },
};