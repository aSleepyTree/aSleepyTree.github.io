export default {
  id: 'llm_v1_t3_c',
  name: 'LLM Bot (llm_v1_t3_c)',
  author: 'anonymous-llm',
  create() {
    let lastAimTick = 0;
    let currentAimAngle = 0;
    let jitterPhase = 0;

    return {
      decide(state, helpers) {
        jitterPhase = (jitterPhase + 1) % 24;

        // Update optimal aim angle every 10 ticks (~0.167s)
        if (state.tick - lastAimTick >= 10) {
          lastAimTick = state.tick;
          const { self, enemy, maze } = state;
          const dirToEnemy = Math.atan2(enemy.y - self.y, enemy.x - self.x);

          const targets = [
            { x: self.x, y: self.y, radius: self.radius, id: 'self' },
            { x: enemy.x, y: enemy.y, radius: enemy.radius, id: 'enemy' }
          ];

          let bestShot = null;
          let bestScore = Infinity;

          // Rough pass: sample full 360 degrees at 0.15 radian intervals
          for (let a = 0; a < Math.PI * 2; a += 0.15) {
            const startX = self.x + Math.cos(a) * (self.radius + 2);
            const startY = self.y + Math.sin(a) * (self.radius + 2);
            const res = helpers.traceRay(maze, startX, startY, a, {
              maxDist: 1000,
              maxBounces: 2,
              targets
            });
            if (res.hitTarget && res.hitTarget.id === 'enemy') {
              const score = res.hitTarget.bounces * 1000 + res.totalDist;
              if (score < bestScore) {
                bestScore = score;
                bestShot = { angle: a, ...res.hitTarget };
              }
            }
          }

          // Refine best shot angle with fine 0.03 radian steps
          if (bestShot) {
            for (let dAngle = -0.15; dAngle <= 0.15; dAngle += 0.03) {
              const a = helpers.normalizeAngle(bestShot.angle + dAngle);
              const startX = self.x + Math.cos(a) * (self.radius + 2);
              const startY = self.y + Math.sin(a) * (self.radius + 2);
              const res = helpers.traceRay(maze, startX, startY, a, {
                maxDist: 1000,
                maxBounces: 2,
                targets
              });
              if (res.hitTarget && res.hitTarget.id === 'enemy') {
                const score = res.hitTarget.bounces * 1000 + res.totalDist;
                if (score < bestScore) {
                  bestScore = score;
                  bestShot.angle = a;
                  bestShot.bounces = res.hitTarget.bounces;
                  bestShot.dist = res.totalDist;
                }
              }
            }
            currentAimAngle = bestShot.angle;
          } else {
            // No valid ricochet shot: face enemy to reposition into firing position
            currentAimAngle = dirToEnemy;
          }
        }

        // Smooth proportional turning for precise aiming
        const deltaAim = helpers.angleDiff(state.self.angle, currentAimAngle);
        const turn = Math.max(-1, Math.min(1, deltaAim * 5));
        const aligned = Math.abs(deltaAim) < 0.08;

        return {
          forward: aligned ? (jitterPhase < 12) : true,
          backward: aligned ? (jitterPhase >= 12) : false,
          turnLeft: false,
          turnRight: false,
          turn,
          shoot: aligned && state.self.canShoot,
        };
      },
    };
  },
};