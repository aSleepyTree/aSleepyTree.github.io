export default {
  id: 'llm_v1_t2_e',
  name: 'LLM Bot (llm_v1_t2_e)',
  author: 'anonymous-llm',
  create() {
    let path = [];
    let pathTick = -100;
    let pathIndex = 0;

    return {
      decide(state, helpers) {
        const { self, enemy, config } = state;
        const dt = config.dt;
        const maxTurn = config.turnSpeed * dt;

        let forward = false;
        let backward = false;
        let turn = 0;
        let shoot = false;

        try {
          // --- Dodge / Threat evaluation ---
          let dodgeAngle = null;
          let threatMag = 0;
          {
            let sx = 0;
            let sy = 0;
            for (const b of state.bullets) {
              if (!b.canHitSelf) continue;
              const vx = b.vx;
              const vy = b.vy;
              const speedSq = vx * vx + vy * vy;
              if (speedSq < 1) continue;
              const dx = self.x - b.x;
              const dy = self.y - b.y;
              const t = -(dx * vx + dy * vy) / speedSq;
              if (t < -0.05 || t > 0.7) continue;
              const cx = b.x + vx * t;
              const cy = b.y + vy * t;
              const d = helpers.dist(self.x, self.y, cx, cy);
              const danger = self.radius + b.radius + 26;
              if (d < danger) {
                const urgency = ((danger - d) / danger) * (1 / (t + 0.08));
                const cross = vx * dy - vy * dx;
                const nx = cross > 0 ? -vy : vy;
                const ny = cross > 0 ? vx : -vx;
                const nlen = Math.hypot(nx, ny);
                if (nlen > 0) {
                  sx += (nx / nlen) * urgency;
                  sy += (ny / nlen) * urgency;
                }
              }
            }
            // Repel from enemy if too close
            const edx = self.x - enemy.x;
            const edy = self.y - enemy.y;
            const ed = Math.hypot(edx, edy);
            if (ed < 55) {
              const u = ((55 - ed) / 55) * 2.5;
              sx += (edx / (ed || 1)) * u;
              sy += (edy / (ed || 1)) * u;
            }
            threatMag = Math.hypot(sx, sy);
            if (threatMag > 0.3) {
              dodgeAngle = Math.atan2(sy, sx);
            }
          }

          // --- Aiming ---
          let aimAngle = null;
          let aimReady = false;
          if (enemy.alive) {
            const baseAngle = Math.atan2(enemy.y - self.y, enemy.x - self.x);

            // Direct line-of-sight shot
            if (helpers.hasLineOfSight(state.maze, self.x, self.y, enemy.x, enemy.y, config.bulletRadius)) {
              aimAngle = baseAngle;
              aimReady = true;
            } else {
              const targets = [
                { id: 'enemy', x: enemy.x, y: enemy.y, radius: enemy.radius },
                { id: 'self', x: self.x, y: self.y, radius: self.radius, ignoreFirstBounce: true },
              ];
              const maxDist = config.bulletSpeed * 2.0;
              let best = null;
              const samples = 40;
              const testAngles = [baseAngle];
              for (let i = 0; i < samples; i++) {
                testAngles.push((Math.PI * 2 * i) / samples);
              }
              for (const a of testAngles) {
                const res = helpers.traceRay(state.maze, self.x, self.y, a, {
                  maxDist,
                  maxBounces: 2,
                  bulletRadius: config.bulletRadius,
                  targets,
                });
                if (res.hitTarget && res.hitTarget.id === 'enemy') {
                  const time = res.totalDist / config.bulletSpeed;
                  const turnDiff = Math.abs(helpers.angleDiff(self.angle, a));
                  const score = 10000 - time * 400 - res.bounces * 1000 - turnDiff * 150;
                  if (!best || score > best.score) {
                    best = { angle: a, score, time, bounces: res.bounces };
                  }
                }
              }
              if (best) {
                aimAngle = best.angle;
                aimReady = best.time < 1.6 && Math.abs(helpers.angleDiff(self.angle, best.angle)) < 0.16;
              } else {
                aimAngle = baseAngle;
              }
            }
          }

          // --- Movement ---
          let moveAngle = null;
          if (threatMag > 1.2 && dodgeAngle !== null) {
            moveAngle = dodgeAngle;
          } else if (enemy.alive) {
            const distE = helpers.dist(self.x, self.y, enemy.x, enemy.y);
            const angleE = Math.atan2(enemy.y - self.y, enemy.x - self.x);

            if (distE > 200) {
              // Approach with pathfinding when far
              if (state.tick - pathTick > 10) {
                path = helpers.findMazePath(state.maze, self.x, self.y, enemy.x, enemy.y);
                pathTick = state.tick;
                pathIndex = 0;
              }
              if (path && path.length > pathIndex) {
                const wp = path[pathIndex];
                if (helpers.dist(self.x, self.y, wp.x, wp.y) < 18 && pathIndex < path.length - 1) {
                  pathIndex++;
                }
                moveAngle = Math.atan2(path[pathIndex].y - self.y, path[pathIndex].x - self.x);
              } else {
                moveAngle = angleE;
              }
            } else if (distE < 85) {
              moveAngle = angleE + Math.PI;
            } else {
              // Strafe
              const strafeDir = Math.sin(state.time * 2.5) > 0 ? 1 : -1;
              moveAngle = angleE + strafeDir * (Math.PI / 2);
            }
          }

          // --- Turning ---
          if (aimAngle !== null) {
            const diff = helpers.angleDiff(self.angle, aimAngle);
            turn = Math.max(-1, Math.min(1, diff / maxTurn));
          } else if (moveAngle !== null) {
            const diff = helpers.angleDiff(self.angle, moveAngle);
            turn = Math.max(-1, Math.min(1, diff / maxTurn));
          }

          // --- Driving ---
          if (moveAngle !== null) {
            const diff = helpers.angleDiff(self.angle, moveAngle);
            if (Math.abs(diff) < Math.PI / 2) {
              forward = true;
            } else {
              backward = true;
            }
          }

          // --- Shooting ---
          if (self.canShoot && aimReady && aimAngle !== null) {
            const diff = Math.abs(helpers.angleDiff(self.angle, aimAngle));
            if (diff < 0.12) {
              shoot = true;
            }
          }
        } catch (e) {
          // fail-safe: return neutral on error
        }

        return {
          forward,
          backward,
          turnLeft: false,
          turnRight: false,
          turn,
          shoot,
        };
      },
    };
  },
};