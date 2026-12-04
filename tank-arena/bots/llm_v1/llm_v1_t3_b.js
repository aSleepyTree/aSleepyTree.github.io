export default {
  id: 'llm_v1_t3_b',
  name: 'LLM Bot (llm_v1_t3_b)',
  author: 'anonymous-llm',
  create() {
    const norm = (a) => {
      while (a > Math.PI) a -= Math.PI * 2;
      while (a < -Math.PI) a += Math.PI * 2;
      return a;
    };

    return {
      decide(state, helpers) {
        const self = state.self;
        const enemy = state.enemy;
        const maze = state.maze;
        if (!self || !self.alive || !enemy || !enemy.alive) {
          return { forward: false, backward: false, turnLeft: false, turnRight: false, shoot: false };
        }

        let aimAngle = Math.atan2(enemy.y - self.y, enemy.x - self.x);
        let bestShot = null;

        if (helpers && typeof helpers.traceRay === 'function') {
          const samples = 256;
          const step = Math.PI * 2 / samples;
          const muzzleX = self.x + Math.cos(self.angle) * 20;
          const muzzleY = self.y + Math.sin(self.angle) * 20;

          for (let i = 0; i < samples; i++) {
            const angle = -Math.PI + i * step;
            let tx = enemy.x;
            let ty = enemy.y;
            let res = null;

            for (let k = 0; k < 2; k++) {
              const travel = Math.min(0.75, Math.hypot(tx - muzzleX, ty - muzzleY) / 245);
              tx = enemy.x + (enemy.vx || 0) * travel;
              ty = enemy.y + (enemy.vy || 0) * travel;
              res = helpers.traceRay(maze, muzzleX, muzzleY, angle, {
                maxDist: 1200,
                maxBounces: 3,
                bulletRadius: 3.5,
                targets: [{ id: enemy.id, x: tx, y: ty, radius: enemy.radius }],
              });
            }

            if (res && res.hitTarget) {
              const score = res.hitTarget.dist + res.hitTarget.bounces * 90;
              if (!bestShot || score < bestShot.score) {
                bestShot = { angle, score };
              }
            }
          }

          if (bestShot) {
            let center = bestShot.angle;
            let width = step;
            for (let pass = 0; pass < 3; pass++) {
              let chosen = null;
              for (let j = -4; j <= 4; j++) {
                const angle = norm(center + j * width / 4);
                let tx = enemy.x;
                let ty = enemy.y;
                let res = null;

                for (let k = 0; k < 2; k++) {
                  const travel = Math.min(0.75, Math.hypot(tx - muzzleX, ty - muzzleY) / 245);
                  tx = enemy.x + (enemy.vx || 0) * travel;
                  ty = enemy.y + (enemy.vy || 0) * travel;
                  res = helpers.traceRay(maze, muzzleX, muzzleY, angle, {
                    maxDist: 1200,
                    maxBounces: 3,
                    bulletRadius: 3.5,
                    targets: [{ id: enemy.id, x: tx, y: ty, radius: enemy.radius }],
                  });
                }

                if (res && res.hitTarget) {
                  const score = res.hitTarget.dist + res.hitTarget.bounces * 90;
                  if (!chosen || score < chosen.score) chosen = { angle, score };
                }
              }
              if (chosen) {
                bestShot = chosen;
                center = chosen.angle;
              }
              width *= 0.25;
            }
            aimAngle = bestShot.angle;
          }
        }

        let waypoint = { x: enemy.x, y: enemy.y };
        if (helpers && typeof helpers.findMazePath === 'function') {
          const path = helpers.findMazePath(maze, self.x, self.y, enemy.x, enemy.y);
          if (path && path.length) waypoint = path[0];
        }

        let escape = null;
        let escapeUrgency = 0;
        for (const b of state.bullets || []) {
          if (b.owner === self.id && !b.canHitSelf) continue;
          const rx = self.x - b.x;
          const ry = self.y - b.y;
          const vx = (self.vx || 0) - b.vx;
          const vy = (self.vy || 0) - b.vy;
          const vv = vx * vx + vy * vy;
          const t = vv > 1e-6 ? Math.max(0, Math.min(0.8, -(rx * vx + ry * vy) / vv)) : 0;
          const cx = rx + vx * t;
          const cy = ry + vy * t;
          const d = Math.hypot(cx, cy);
          const dangerRadius = self.radius + (b.radius || 3.5) + 18;
          if (d < dangerRadius) {
            const urgency = (dangerRadius - d) / dangerRadius * (1 - t / 1.6);
            if (urgency > escapeUrgency) {
              escapeUrgency = urgency;
              escape = Math.atan2(cy, cx);
            }
          }
        }

        let targetAngle = bestShot ? aimAngle : Math.atan2(waypoint.y - self.y, waypoint.x - self.x);
        let forward = false;
        let backward = false;

        if (escape && escapeUrgency > 0.18) {
          targetAngle = escape;
          forward = true;
        } else {
          const pathAngle = Math.atan2(waypoint.y - self.y, waypoint.x - self.x);
          const alignment = Math.cos(norm(pathAngle - self.angle));
          if (alignment > 0.55) forward = true;
          else if (alignment < -0.72) backward = true;
        }

        const turnAmount = norm(targetAngle - self.angle) / (3.3 / 60);
        const turn = Math.max(-1, Math.min(1, turnAmount));
        return {
          forward,
          backward,
          turn,
          turnLeft: false,
          turnRight: false,
          shoot: !!bestShot && !!self.canShoot,
        };
      },
    };
  },
};