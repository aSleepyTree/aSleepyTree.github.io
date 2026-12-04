export default {
  id: 'llm_v1_t2_c',
  name: 'LLM Bot (llm_v1_t2_c)',
  author: 'anonymous-llm',

  create() {
    let aimCache = null;
    let aimCooldown = 0;
    let pathCache = [];
    let pathCooldown = 0;
    let lastEscapeAngle = null;

    const clamp = (v, a, b) => (v < a ? a : v > b ? b : v);
    const normAngle = (a) => {
      while (a > Math.PI) a -= Math.PI * 2;
      while (a < -Math.PI) a += Math.PI * 2;
      return a;
    };
    const dist = (x1, y1, x2, y2) => Math.hypot(x2 - x1, y2 - y1);

    return {
      decide(state, helpers) {
        const h = helpers || {};
        const self = state.self;
        const enemy = state.enemy;
        const maze = state.maze;

        const idle = {
          forward: false,
          backward: false,
          turn: 0,
          shoot: false,
        };

        if (!self.alive) return idle;

        aimCooldown = Math.max(0, aimCooldown - state.dt);
        pathCooldown = Math.max(0, pathCooldown - state.dt);

        // ----------------------------
        // Bullet threat detection
        // ----------------------------
        let escapeX = 0;
        let escapeY = 0;
        let threatLevel = 0;

        for (const b of state.bullets) {
          if (!b.canHitSelf || b.remainingLife < 0.05) continue;

          const bs = Math.hypot(b.vx, b.vy) || 245;
          const ux = b.vx / bs;
          const uy = b.vy / bs;
          const rx = self.x - b.x;
          const ry = self.y - b.y;

          const projection = rx * ux + ry * uy;
          const cross = ux * ry - uy * rx;

          // Direct-path danger: bullet is approaching and near our line.
          if (projection > 0 && projection < 360 &&
              Math.abs(cross) < self.radius + b.radius + 24) {
            const time = projection / bs;
            if (time < 1.1) {
              const w = (1.1 - time / 1.1) * 2.6;
              // Escape perpendicular to the bullet direction.
              const ex = cross > 0 ? -uy : uy;
              const ey = cross > 0 ? ux : -ux;
              escapeX += ex * w;
              escapeY += ey * w;
              threatLevel += w;
            }
          }

          // Close-range repulsion.
          const dSq = rx * rx + ry * ry;
          if (dSq < 115 * 115) {
            const d = Math.sqrt(dSq) || 1;
            const w = (1 - d / 115) * 1.1;
            escapeX += (rx / d) * w;
            escapeY += (ry / d) * w;
            threatLevel += w * 0.7;
          }
        }

        const urgent = threatLevel > 1.35;
        let escapeAngle = null;
        if (urgent && Math.abs(escapeX) + Math.abs(escapeY) > 0.1) {
          escapeAngle = Math.atan2(escapeY, escapeX);
          lastEscapeAngle = escapeAngle;
        } else if (urgent) {
          escapeAngle = lastEscapeAngle;
        }

        // ----------------------------
        // Aim / ricochet search
        // ----------------------------
        if (aimCooldown <= 0) {
          aimCooldown = 0.13;
          aimCache = null;

          if (enemy.alive) {
            let best = null;
            let bestScore = 1e9;

            const dE = dist(self.x, self.y, enemy.x, enemy.y);
            const leadTime = dE / 245;
            const predX = enemy.x + enemy.vx * leadTime * 0.5;
            const predY = enemy.y + enemy.vy * leadTime * 0.5;

            const tryAngle = (a, tx, ty, bouncePenalty) => {
              const res = h.traceRay(maze, self.x, self.y, a, {
                maxDist: 1100,
                maxBounces: 3,
                bulletRadius: 3.5,
                targets: [
                  { id: 'enemy', x: tx, y: ty, radius: enemy.radius },
                  {
                    id: 'self',
                    x: self.x,
                    y: self.y,
                    radius: self.radius,
                    ignoreFirstBounce: true,
                  },
                ],
              });

              if (res.hitTarget && res.hitTarget.id === 'enemy') {
                const score =
                  res.totalDist +
                  res.bounces * bouncePenalty +
                  Math.abs(normAngle(a - self.angle)) * 60;
                if (score < bestScore) {
                  bestScore = score;
                  best = a;
                }
              }
            };

            // Leading direct shot.
            tryAngle(
              Math.atan2(predY - self.y, predX - self.x),
              predX,
              predY,
              40
            );

            // Unled direct shot.
            tryAngle(
              Math.atan2(enemy.y - self.y, enemy.x - self.x),
              enemy.x,
              enemy.y,
              180
            );

            // Full-circle ricochet scan.
            for (let i = 0; i < 36; i++) {
              const a = (i * Math.PI * 2) / 36;
              tryAngle(a, enemy.x, enemy.y, 260);
            }

            aimCache = best;
          }
        }

        const aim = aimCache;

        // ----------------------------
        // Navigation / path following
        // ----------------------------
        if (pathCooldown <= 0) {
          pathCooldown = 8;
          if (enemy.alive && h.findMazePath) {
            pathCache = h.findMazePath(
              maze,
              self.x,
              self.y,
              enemy.x,
              enemy.y
            );
          } else {
            pathCache = [];
          }
        }

        let navTarget = null;
        for (const wp of pathCache) {
          if (dist(self.x, self.y, wp.x, wp.y) > 35) {
            navTarget = wp;
            break;
          }
        }
        if (!navTarget) navTarget = { x: enemy.x, y: enemy.y };

        const navAngle = Math.atan2(
          navTarget.y - self.y,
          navTarget.x - self.x
        );

        const dE = dist(self.x, self.y, enemy.x, enemy.y);

        // ----------------------------
        // Choose desired heading
        // ----------------------------
        let desiredAngle;

        if (urgent && escapeAngle !== null) {
          desiredAngle = escapeAngle;
        } else if (aim !== null) {
          desiredAngle = aim;
        } else if (dE < 170) {
          // Back away if too close and no firing solution yet.
          desiredAngle = Math.atan2(
            self.y - enemy.y,
            self.x - enemy.x
          );
        } else {
          desiredAngle = navAngle;
        }

        const diff = normAngle(desiredAngle - self.angle);
        const turn = clamp(diff * 4, -1, 1);

        let forward = false;
        let backward = false;
        let shoot = false;

        if (urgent && escapeAngle !== null) {
          forward = Math.abs(diff) < 1.7;
          backward = Math.abs(diff) > 2.5;
        } else if (aim !== null) {
          // Stop to aim steadily.
          forward = false;
          backward = false;
        } else {
          // Only drive when roughly facing the waypoint.
          forward = Math.abs(diff) < 0.75;
          backward = false;
        }

        if (
          aim !== null &&
          self.canShoot &&
          Math.abs(normAngle(self.angle - aim)) < 0.08
        ) {
          shoot = true;
        }

        return { forward, backward, turn, shoot };
      },
    };
  },
};