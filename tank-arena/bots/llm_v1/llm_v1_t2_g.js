export default {
  id: 'llm_v1_t2_g',
  name: 'LLM Bot (llm_v1_t2_g)',
  author: 'anonymous-llm',
  create() {
    // Persistent internal bot state
    let lastX = null;
    let lastY = null;
    let stuckTimer = 0;
    let stuckCount = 0;
    let wiggleTimer = 0;
    let wiggleForward = true;

    return {
      decide(state, helpers) {
        const self = state.self;
        const enemy = state.enemy;
        const maze = state.maze;
        const CONFIG = state.config;
        const dt = state.dt;
        const { normalizeAngle, angleDiff, dist, traceRay, findMazePath, hasLineOfSight } = helpers;

        const controls = {
          forward: false,
          backward: false,
          turnLeft: false,
          turnRight: false,
          turn: 0,
          shoot: false,
        };

        if (!self.alive) return controls;

        // Update stuck timer
        if (stuckTimer > 0) stuckTimer -= dt;

        // Calculate muzzle position
        const mx = self.x + Math.cos(self.angle) * (CONFIG.turretLength + 2);
        const my = self.y + Math.sin(self.angle) * (CONFIG.turretLength + 2);
        const bulletSpeed = CONFIG.bulletSpeed;

        // --------------------------
        // Step 1: Detect incoming threats
        // --------------------------
        let threat = null;
        for (const b of state.bullets) {
          if (!b.canHitSelf) continue;
          const bAng = Math.atan2(b.vy, b.vx);
          const bSpeed = Math.hypot(b.vx, b.vy);
          const maxDist = bSpeed * 0.4;
          const res = traceRay(maze, b.x, b.y, bAng, {
            maxDist,
            maxBounces: 1,
            bulletRadius: b.radius,
            targets: [{
              id: 'self',
              x: self.x,
              y: self.y,
              radius: self.radius + 2,
              ignoreWithinDist: 0,
            }],
          });
          if (res.hitTarget && res.hitTarget.id === 'self') {
            const tth = res.totalDist / bSpeed;
            if (tth < 0.35 && (!threat || tth < threat.timeToHit)) {
              threat = { timeToHit: tth, bulletAngle: bAng };
            }
          }
        }

        // --------------------------
        // Step 2: Immediate threat evasion
        // --------------------------
        if (threat) {
          if (threat.timeToHit < 0.2) {
            // Too close, back up first
            controls.backward = true;
            const perpAng1 = threat.bulletAngle + Math.PI / 2;
            const perpAng2 = threat.bulletAngle - Math.PI / 2;
            const d1 = Math.abs(angleDiff(self.angle, perpAng1));
            const d2 = Math.abs(angleDiff(self.angle, perpAng2));
            const targetAng = d1 < d2 ? perpAng1 : perpAng2;
            const delta = angleDiff(self.angle, targetAng);
            controls.turn = Math.max(-1, Math.min(1, delta * 3));
          } else {
            // Turn to perpendicular and dodge forward
            const perpAng1 = threat.bulletAngle + Math.PI / 2;
            const perpAng2 = threat.bulletAngle - Math.PI / 2;
            const d1 = Math.abs(angleDiff(self.angle, perpAng1));
            const d2 = Math.abs(angleDiff(self.angle, perpAng2));
            const targetAng = d1 < d2 ? perpAng1 : perpAng2;
            const delta = angleDiff(self.angle, targetAng);
            controls.turn = Math.max(-1, Math.min(1, delta * 3));
            controls.forward = Math.abs(delta) < 0.4;
          }

          // Handle stuck state
          if (stuckTimer > 0) {
            controls.forward = false;
            controls.backward = true;
          }

          // Wall collision checks for evasion movement
          if (controls.forward) {
            const forwardCheck = traceRay(maze, self.x, self.y, self.angle, {
              maxDist: self.radius + 8,
              maxBounces: 0,
              bulletRadius: 0,
              targets: [],
            });
            if (forwardCheck.totalDist < self.radius + 5) {
              controls.forward = false;
              controls.backward = true;
            }
          }
          if (controls.backward) {
            const backCheck = traceRay(maze, self.x, self.y, self.angle + Math.PI, {
              maxDist: self.radius + 8,
              maxBounces: 0,
              bulletRadius: 0,
              targets: [],
            });
            if (backCheck.totalDist < self.radius + 5) {
              controls.backward = false;
              controls.forward = true;
            }
          }

          // Update stuck tracking
          if (lastX !== null) {
            const moved = dist(self.x, self.y, lastX, lastY);
            stuckCount = moved < 0.3 ? stuckCount + 1 : Math.max(0, stuckCount - 1);
            if (stuckCount > 12) {
              stuckTimer = 0.4;
              stuckCount = 0;
            }
          }
          lastX = self.x;
          lastY = self.y;
          return controls;
        }

        // --------------------------
        // Step 3: Find best firing solution
        // --------------------------
        let bestShot = null;
        const distToEnemy = dist(self.x, self.y, enemy.x, enemy.y);
        const directTime = distToEnemy / bulletSpeed;
        // Lead target by 70% to account for enemy movement
        const predX = enemy.x + enemy.vx * directTime * 0.7;
        const predY = enemy.y + enemy.vy * directTime * 0.7;
        const directAng = Math.atan2(predY - my, predX - mx);

        const targets = [
          { id: 'enemy', x: predX, y: predY, radius: enemy.radius, ignoreWithinDist: 0 },
          { id: 'self', x: self.x, y: self.y, radius: self.radius, ignoreWithinDist: 35 },
        ];

        // Check direct shot first
        const directRes = traceRay(maze, mx, my, directAng, {
          maxDist: 1000,
          maxBounces: 2,
          bulletRadius: CONFIG.bulletRadius,
          targets,
        });
        if (directRes.hitTarget && directRes.hitTarget.id === 'enemy') {
          bestShot = {
            angle: directAng,
            bounces: directRes.hitTarget.bounces,
            dist: directRes.totalDist,
            score: -directRes.hitTarget.bounces * 1000 - directRes.totalDist * 0.1,
          };
        }

        // Sweep angles for bounce shots if no perfect direct hit
        if (!bestShot || bestShot.bounces > 0) {
          const sweepStep = 0.09;
          const sweepRange = 1.2;
          for (let offset = -sweepRange; offset <= sweepRange; offset += sweepStep) {
            if (Math.abs(offset) < 0.05) continue; // Skip direct angle, already checked
            const testAng = directAng + offset;
            const res = traceRay(maze, mx, my, testAng, {
              maxDist: 900,
              maxBounces: 2,
              bulletRadius: CONFIG.bulletRadius,
              targets,
            });
            if (res.hitTarget && res.hitTarget.id === 'enemy') {
              const score = -res.hitTarget.bounces * 1000 - res.totalDist * 0.1;
              if (!bestShot || score > bestShot.score) {
                bestShot = {
                  angle: testAng,
                  bounces: res.hitTarget.bounces,
                  dist: res.totalDist,
                  score,
                };
                if (res.hitTarget.bounces === 0) break; // Can't get better than 0 bounces
              }
            }
          }
        }

        // --------------------------
        // Step 4: Aim at target
        // --------------------------
        let targetAngle;
        if (bestShot) {
          targetAngle = bestShot.angle;
        } else {
          // No shot available, pathfind to enemy predicted position
          const path = findMazePath(maze, self.x, self.y, predX, predY);
          const wp = path[0];
          targetAngle = Math.atan2(wp.y - self.y, wp.x - self.x);
        }
        const aimDelta = angleDiff(self.angle, targetAngle);
        controls.turn = Math.max(-1, Math.min(1, aimDelta * 3));

        // --------------------------
        // Step 5: Movement logic
        // --------------------------
        // Update stuck tracking
        if (lastX !== null) {
          const moved = dist(self.x, self.y, lastX, lastY);
          if (moved < 0.3 && controls.forward) {
            stuckCount++;
          } else {
            stuckCount = Math.max(0, stuckCount - 1);
          }
          if (stuckCount > 12) {
            stuckTimer = 0.4;
            stuckCount = 0;
          }
        }

        if (stuckTimer > 0) {
          controls.forward = false;
          controls.backward = true;
        } else {
          if (distToEnemy < 160) {
            // Too close, back up to safe range
            controls.backward = true;
            controls.forward = false;
          } else if (distToEnemy > 360) {
            // Too far, advance when aligned
            if (Math.abs(aimDelta) < 0.3) {
              controls.forward = true;
              controls.backward = false;
            }
          } else {
            // Medium range: wiggle to avoid being stationary target
            wiggleTimer += dt;
            if (wiggleTimer > 0.6) {
              wiggleTimer = 0;
              wiggleForward = !wiggleForward;
            }
            if (Math.abs(aimDelta) < 0.2) {
              controls.forward = wiggleForward;
              controls.backward = !wiggleForward;
            }
          }
        }

        // Wall collision checks
        if (controls.forward) {
          const forwardCheck = traceRay(maze, self.x, self.y, self.angle, {
            maxDist: self.radius + 8,
            maxBounces: 0,
            bulletRadius: 0,
            targets: [],
          });
          if (forwardCheck.totalDist < self.radius + 5) {
            controls.forward = false;
            controls.backward = true;
          }
        }
        if (controls.backward) {
          const backCheck = traceRay(maze, self.x, self.y, self.angle + Math.PI, {
            maxDist: self.radius + 8,
            maxBounces: 0,
            bulletRadius: 0,
            targets: [],
          });
          if (backCheck.totalDist < self.radius + 5) {
            controls.backward = false;
            controls.forward = true;
          }
        }

        // --------------------------
        // Step 6: Shooting
        // --------------------------
        controls.shoot = !!(self.canShoot && bestShot && Math.abs(aimDelta) < 0.08);

        // Update position tracking
        lastX = self.x;
        lastY = self.y;

        return controls;
      },
    };
  },
};