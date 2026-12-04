export default {
  id: 'llm_v2_t2_b',
  name: 'LLM Bot (llm_v2_t2_b)',
  author: 'anonymous-llm',
  create() {
    const SCAN_N = 48;
    const angles = new Float32Array(SCAN_N);
    for (let i = 0; i < SCAN_N; i++) angles[i] = (i / SCAN_N) * Math.PI * 2;

    let repathTimer = 0;
    let waypoints = [];
    let currentTarget = null;
    let dodgeDir = 1;
    let dodgeTimer = 0;

    function angleDiff(from, to) {
      let d = to - from;
      while (d > Math.PI) d -= Math.PI * 2;
      while (d < -Math.PI) d += Math.PI * 2;
      return d;
    }

    return {
      decide(state, helpers) {
        const { self, enemy, bullets, maze, config } = state;
        const cmd = { turnLeft: false, turnRight: false, forward: false, backward: false, shoot: false };
        if (!self.alive) return cmd;

        // --- Threat detection: find bullet that will hit us soon ---
        let threat = null;
        let threatT = 999;
        let threatB = null;
        for (const b of bullets) {
          if (!b.canHitSelf) continue;
          const dx = self.x - b.x;
          const dy = self.y - b.y;
          const d = Math.hypot(dx, dy);
          if (d > 240) continue;
          const speed = Math.hypot(b.vx, b.vy);
          if (speed < 1) continue;
          // Closest approach time
          const t = -(dx * b.vx + dy * b.vy) / (speed * speed);
          if (t < 0 || t > 1.0) continue;
          const cx = b.x + b.vx * t;
          const cy = b.y + b.vy * t;
          const cd = Math.hypot(cx - self.x, cy - self.y);
          if (cd < self.radius + b.radius + 14 && t < threatT) {
            threatT = t;
            threatB = b;
          }
        }

        if (threatB && threatT < 0.45) {
          // Dodge perpendicular to bullet travel
          const bAng = Math.atan2(threatB.vy, threatB.vx);
          dodgeTimer -= state.dt;
          if (dodgeTimer <= 0) {
            dodgeTimer = 0.7;
            // Pick dodge direction: check which side has more room by raycasting
            const leftA = bAng + Math.PI / 2;
            const rightA = bAng - Math.PI / 2;
            const leftRes = helpers.traceRay(maze, self.x, self.y, leftA, { maxDist: 60, maxBounces: 0, bulletRadius: 14 });
            const rightRes = helpers.traceRay(maze, self.x, self.y, rightA, { maxDist: 60, maxBounces: 0, bulletRadius: 14 });
            dodgeDir = leftRes.totalDist > rightRes.totalDist ? 1 : -1;
          }
          const dodgeA = bAng + dodgeDir * Math.PI / 2;
          const diff = angleDiff(self.angle, dodgeA);
          if (Math.abs(diff) > 0.2) {
            if (diff > 0) cmd.turnRight = true;
            else cmd.turnLeft = true;
          } else {
            cmd.forward = true;
          }
          return cmd;
        }

        // --- Shot search ---
        const targets = [{ id: enemy.id, x: enemy.x, y: enemy.y, radius: enemy.radius }];
        let bestShot = null;
        let bestScore = -1;

        for (let i = 0; i < SCAN_N; i++) {
          const ang = angles[i];
          const res = helpers.traceRay(maze, self.x, self.y, ang, {
            maxDist: 700, maxBounces: 3, bulletRadius: config.bulletRadius, targets,
          });
          if (res.hitTarget) {
            const score = 10 - res.hitTarget.bounces * 2.5 - res.hitTarget.dist * 0.004;
            if (score > bestScore) {
              bestScore = score;
              bestShot = { angle: ang, bounces: res.hitTarget.bounces, dist: res.hitTarget.dist };
            }
          }
        }

        // Fine scan around direct angle
        if (!bestShot || bestScore < 4) {
          const directAng = Math.atan2(enemy.y - self.y, enemy.x - self.x);
          for (let k = -6; k <= 6; k++) {
            const ang = directAng + k * 0.05;
            const res = helpers.traceRay(maze, self.x, self.y, ang, {
              maxDist: 700, maxBounces: 3, bulletRadius: config.bulletRadius, targets,
            });
            if (res.hitTarget) {
              const score = 10 - res.hitTarget.bounces * 2.5 - res.hitTarget.dist * 0.004;
              if (score > bestScore) {
                bestScore = score;
                bestShot = { angle: ang, bounces: res.hitTarget.bounces, dist: res.hitTarget.dist };
              }
            }
          }
        }

        if (bestShot) {
          const diff = angleDiff(self.angle, bestShot.angle);
          if (Math.abs(diff) > 0.06) {
            if (diff > 0) cmd.turnRight = true;
            else cmd.turnLeft = true;
          } else {
            if (self.canShoot) cmd.shoot = true;
          }

          const distE = Math.hypot(enemy.x - self.x, enemy.y - self.y);
          if (distE < 90) {
            if (Math.abs(diff) < 0.4) cmd.backward = true;
          } else if (distE > 300) {
            if (Math.abs(diff) < 0.5) cmd.forward = true;
          } else {
            // Medium range: small strafe to avoid being an easy target
            // Only wiggle when not ready to shoot
            if (!self.canShoot && Math.abs(diff) < 0.15) {
              // Small alternating turn
              dodgeTimer -= state.dt;
              if (dodgeTimer <= 0) {
                dodgeTimer = 0.4 + Math.random() * 0.5;
                dodgeDir = -dodgeDir;
              }
              if (dodgeDir > 0) cmd.turnRight = true;
              else cmd.turnLeft = true;
              cmd.forward = true;
            }
          }
        } else {
          // No shot: BFS navigate
          repathTimer -= state.dt;
          const targetChanged = !currentTarget ||
            Math.hypot(enemy.x - currentTarget.x, enemy.y - currentTarget.y) > 70;
          if (repathTimer <= 0 || targetChanged || waypoints.length === 0) {
            repathTimer = 0.45;
            currentTarget = { x: enemy.x, y: enemy.y };
            waypoints = helpers.findMazePath(maze, self.x, self.y, enemy.x, enemy.y);
          }
          if (waypoints.length > 0) {
            const wp = waypoints[0];
            const d = Math.hypot(wp.x - self.x, wp.y - self.y);
            if (d < 22) {
              waypoints.shift();
            } else {
              const desired = Math.atan2(wp.y - self.y, wp.x - self.x);
              const diff = angleDiff(self.angle, desired);
              if (Math.abs(diff) > 0.25) {
                if (diff > 0) cmd.turnRight = true;
                else cmd.turnLeft = true;
              } else {
                cmd.forward = true;
              }
            }
          }
        }

        return cmd;
      }
    };
  }
};