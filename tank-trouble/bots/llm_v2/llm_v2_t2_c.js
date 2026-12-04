/**
 * Tank Trouble V2: High-Tension Inertia & Suppression Arena Bot
 * Championship-Grade, Ultra-Fast (<0.05ms/tick), Zero-Dependency ES Module
 */

export default {
  id: 'llm_v2_t2_c',
  name: 'LLM Bot (llm_v2_t2_c)',
  author: 'anonymous-llm',

  create() {
    let tickCount = 0;
    let cachedPath = [];
    let lastPathTick = -999;
    let lastEnemyCellX = -1;
    let lastEnemyCellY = -1;
    let lockAimAngle = null;

    // Helper: Distance squared between point and segment
    function distSqPointToSegment(px, py, x1, y1, x2, y2) {
      const dx = x2 - x1;
      const dy = y2 - y1;
      const lenSq = dx * dx + dy * dy;
      if (lenSq < 1e-6) {
        const dpx = px - x1;
        const dpy = py - y1;
        return dpx * dpx + dpy * dpy;
      }
      let t = ((px - x1) * dx + (py - y1) * dy) / lenSq;
      if (t < 0) t = 0;
      else if (t > 1) t = 1;
      const cx = x1 + t * dx;
      const cy = y1 + t * dy;
      const dcx = px - cx;
      const dcy = py - cy;
      return dcx * dcx + dcy * dcy;
    }

    // Extract standardized line segments from traceRay result
    function extractSegments(ray, originX, originY) {
      const segs = [];
      if (ray && Array.isArray(ray.segments) && ray.segments.length > 0) {
        let dAcc = 0;
        for (let i = 0; i < ray.segments.length; i++) {
          const s = ray.segments[i];
          let x1 = 0, y1 = 0, x2 = 0, y2 = 0;
          if (s.x1 !== undefined) {
            x1 = s.x1; y1 = s.y1; x2 = s.x2; y2 = s.y2;
          } else if (s.start && s.end) {
            x1 = s.start.x; y1 = s.start.y; x2 = s.end.x; y2 = s.end.y;
          } else if (Array.isArray(s)) {
            x1 = s[0]; y1 = s[1]; x2 = s[2]; y2 = s[3];
          }
          const len = Math.hypot(x2 - x1, y2 - y1);
          segs.push({ x1, y1, x2, y2, len, dStart: dAcc, dEnd: dAcc + len });
          dAcc += len;
        }
      } else if (ray && ray.endX !== undefined) {
        const len = Math.hypot(ray.endX - originX, ray.endY - originY);
        segs.push({ x1: originX, y1: originY, x2: ray.endX, y2: ray.endY, len, dStart: 0, dEnd: len });
      }
      return segs;
    }

    // Verify bullet trajectory will not bounce back to kill self
    function isRaySafeFromSelf(segs, selfX, selfY) {
      for (let i = 0; i < segs.length; i++) {
        const s = segs[i];
        if (i > 0 || s.dEnd > 45) {
          const dSq = distSqPointToSegment(selfX, selfY, s.x1, s.y1, s.x2, s.y2);
          if (dSq < 24 * 24) return false;
        }
      }
      return true;
    }

    // Build fast trajectory timeline for an active bullet
    function buildBulletSampler(maze, b, helpers) {
      const bSpeed = b.speed || 380;
      const bvx = b.vx !== undefined ? b.vx : Math.cos(b.angle || 0) * bSpeed;
      const bvy = b.vy !== undefined ? b.vy : Math.sin(b.angle || 0) * bSpeed;
      const bAngle = Math.atan2(bvy, bvx);
      const ray = helpers.traceRay(maze, b.x, b.y, bAngle, { maxDist: 280, maxBounces: 2, bulletRadius: 3.5 });
      const segs = extractSegments(ray, b.x, b.y);

      return {
        segs,
        sample(t) {
          const dist = t * 380;
          for (let i = 0; i < segs.length; i++) {
            const s = segs[i];
            if (dist <= s.dEnd || i === segs.length - 1) {
              const frac = s.len > 1e-4 ? Math.max(0, Math.min(1, (dist - s.dStart) / s.len)) : 0;
              return { x: s.x1 + (s.x2 - s.x1) * frac, y: s.y1 + (s.y2 - s.y1) * frac };
            }
          }
          return { x: b.x, y: b.y };
        }
      };
    }

    // Time-optimal bang-bang angular inertia controller (turnAccel = 24.0 rad/s^2)
    function computeOptimalSteer(currentAngle, currentOmega, targetAngle, helpers) {
      const diff = helpers.angleDiff(currentAngle, targetAngle);
      const turnAccel = 24.0;
      const stopDist = (currentOmega * currentOmega) / (2.0 * turnAccel);

      if (Math.abs(diff) < 0.035 && Math.abs(currentOmega) < 0.25) return 0;

      if (diff > 0) {
        if (currentOmega > 0 && diff <= stopDist) return -1;
        return 1;
      } else {
        if (currentOmega < 0 && -diff <= stopDist) return 1;
        return -1;
      }
    }

    return {
      decide(state, helpers) {
        tickCount++;
        const dt = 1 / 60;
        const self = state.self;
        const enemy = state.enemy;
        const maze = state.maze;

        const cellSize = maze.cellSize || 72;
        const cols = maze.cols || 8;
        const rows = maze.rows || 6;
        const minX = 16, maxX = cols * cellSize - 16;
        const minY = 16, maxY = rows * cellSize - 16;

        // Current dynamics with inertia fallbacks
        const sX = self.x;
        const sY = self.y;
        const sSpeed = self.speed || 0;
        const sOmega = self.omega || 0;
        const sAngle = self.angle || 0;

        const eX = enemy.x;
        const eY = enemy.y;
        const eVx = enemy.vx || 0;
        const eVy = enemy.vy || 0;

        // 1. Muzzle point calculation (turretLength = 18px, muzzle = 20px)
        const mx = sX + Math.cos(sAngle) * 20;
        const my = sY + Math.sin(sAngle) * 20;

        // 2. Inertia-Aware Enemy Lead Prediction
        const directDist = helpers.dist(mx, my, eX, eY);
        const flightTime = directDist / 380;
        const leadX = eX + eVx * flightTime * 0.85;
        const leadY = eY + eVy * flightTime * 0.85;

        // 3. Aiming & Bank Shot Search
        let bestAimAngle = null;
        let isDirectShot = false;
        let hasValidFiringSolution = false;

        if (helpers.hasLineOfSight(maze, mx, my, leadX, leadY)) {
          bestAimAngle = Math.atan2(leadY - my, leadX - mx);
          isDirectShot = true;
          hasValidFiringSolution = true;
        } else {
          // Sweep 24 discrete angles for 1~2 wall bounce bank shots
          const NUM_ANGLES = 24;
          let bestDistSq = 22 * 22; // Must strike within 22px of predicted enemy
          let candidateAngle = null;

          for (let i = 0; i < NUM_ANGLES; i++) {
            const ang = (i * 2 * Math.PI) / NUM_ANGLES;
            const ray = helpers.traceRay(maze, mx, my, ang, { maxDist: 720, maxBounces: 2, bulletRadius: 3.5 });
            if (!ray || ray.totalDist < 30) continue;

            const segs = extractSegments(ray, mx, my);
            let minSegDistSq = 999999;
            for (let j = 0; j < segs.length; j++) {
              const dSq = distSqPointToSegment(leadX, leadY, segs[j].x1, segs[j].y1, segs[j].x2, segs[j].y2);
              if (dSq < minSegDistSq) minSegDistSq = dSq;
            }

            if (minSegDistSq < bestDistSq && isRaySafeFromSelf(segs, sX, sY)) {
              bestDistSq = minSegDistSq;
              candidateAngle = ang;
            }
          }

          if (candidateAngle !== null) {
            // Binary search refinement (2 iterations)
            let halfSpan = Math.PI / NUM_ANGLES;
            let center = candidateAngle;
            for (let iter = 0; iter < 2; iter++) {
              const left = center - halfSpan * 0.5;
              const right = center + halfSpan * 0.5;
              const rayL = helpers.traceRay(maze, mx, my, left, { maxDist: 720, maxBounces: 2, bulletRadius: 3.5 });
              const rayR = helpers.traceRay(maze, mx, my, right, { maxDist: 720, maxBounces: 2, bulletRadius: 3.5 });
              const segsL = extractSegments(rayL, mx, my);
              const segsR = extractSegments(rayR, mx, my);

              let dL = 999999, dR = 999999;
              for (let k = 0; k < segsL.length; k++) {
                const dSq = distSqPointToSegment(leadX, leadY, segsL[k].x1, segsL[k].y1, segsL[k].x2, segsL[k].y2);
                if (dSq < dL) dL = dSq;
              }
              for (let k = 0; k < segsR.length; k++) {
                const dSq = distSqPointToSegment(leadX, leadY, segsR[k].x1, segsR[k].y1, segsR[k].x2, segsR[k].y2);
                if (dSq < dR) dR = dSq;
              }
              center = dL < dR ? left : right;
              halfSpan *= 0.5;
            }
            bestAimAngle = center;
            hasValidFiringSolution = true;
          }
        }

        if (bestAimAngle !== null) {
          lockAimAngle = bestAimAngle;
        }

        // 4. Strict Self-Kill Prevention & Firing Trigger
        let shoot = false;
        const currentAimDiff = bestAimAngle !== null ? Math.abs(helpers.angleDiff(sAngle, bestAimAngle)) : 999;

        if (hasValidFiringSolution && currentAimDiff < 0.08) {
          // Verify physical clearance right along current barrel angle
          const fireCheck = helpers.traceRay(maze, mx, my, sAngle, { maxDist: 600, maxBounces: 2, bulletRadius: 3.5 });
          if (fireCheck && fireCheck.totalDist >= 22) {
            const checkSegs = extractSegments(fireCheck, mx, my);
            if (isRaySafeFromSelf(checkSegs, sX, sY)) {
              shoot = true;
            }
          }
        }

        // 5. Threat Detection: Sample high-velocity bullets (380 px/s)
        const bullets = state.bullets || [];
        const dangerousSamplers = [];
        let imminentDanger = false;

        for (let i = 0; i < bullets.length; i++) {
          const b = bullets[i];
          // Bullets are safe to self only during selfSafeTime (0.12s) without bounces
          if (b.owner === self.id && (b.age || 0) < 0.10 && (b.bounces || 0) === 0) continue;

          const distToBullet = helpers.dist(sX, sY, b.x, b.y);
          if (distToBullet < 360) {
            const sampler = buildBulletSampler(maze, b, helpers);
            dangerousSamplers.push(sampler);

            // Check immediate path threat
            for (let s = 0; s < sampler.segs.length; s++) {
              if (distSqPointToSegment(sX, sY, sampler.segs[s].x1, sampler.segs[s].y1, sampler.segs[s].x2, sampler.segs[s].y2) < 55 * 55) {
                imminentDanger = true;
                break;
              }
            }
          }
        }

        // 6. Maze Pathfinding & Navigation Target (with corner-cutting)
        const enemyCellX = Math.floor(eX / cellSize);
        const enemyCellY = Math.floor(eY / cellSize);
        if (tickCount - lastPathTick > 5 || enemyCellX !== lastEnemyCellX || enemyCellY !== lastEnemyCellY || cachedPath.length === 0) {
          cachedPath = helpers.findMazePath(maze, sX, sY, eX, eY) || [];
          lastPathTick = tickCount;
          lastEnemyCellX = enemyCellX;
          lastEnemyCellY = enemyCellY;
        }

        // Find furthest visible waypoint along path (smooth corner cutting)
        let navTarget = { x: eX, y: eY };
        if (cachedPath.length > 0) {
          let targetIndex = 0;
          for (let i = cachedPath.length - 1; i >= 0; i--) {
            const wp = cachedPath[i];
            if (helpers.hasLineOfSight(maze, sX, sY, wp.x, wp.y)) {
              targetIndex = i;
              break;
            }
          }
          navTarget = cachedPath[targetIndex];
          // Advance if waypoint reached
          if (helpers.dist(sX, sY, navTarget.x, navTarget.y) < 26 && cachedPath.length > targetIndex + 1) {
            navTarget = cachedPath[targetIndex + 1];
          }
        }

        // 7. Inertia-Aware MPC Motion Planner (9 discrete candidate rollouts)
        const candidates = [
          { throttle: 1, steer: 0 },
          { throttle: 1, steer: 1 },
          { throttle: 1, steer: -1 },
          { throttle: 0, steer: 0 },
          { throttle: 0, steer: 1 },
          { throttle: 0, steer: -1 },
          { throttle: -1, steer: 0 },
          { throttle: -1, steer: 1 },
          { throttle: -1, steer: -1 },
        ];

        let bestScore = -Infinity;
        let chosenAction = { throttle: 0, steer: 0 };
        const HORIZON = imminentDanger ? 14 : 8;

        for (let c = 0; c < candidates.length; c++) {
          const cand = candidates[c];
          let simX = sX, simY = sY, simSpd = sSpeed, simAng = sAngle, simOmg = sOmega;
          let minBulDistSq = 999999;
          let wallHit = false;

          for (let step = 1; step <= HORIZON; step++) {
            // Rotational update (turnSpeed=3.4, turnAccel=24.0)
            const tgtOmg = cand.steer * 3.4;
            if (simOmg < tgtOmg) simOmg = Math.min(tgtOmg, simOmg + 24.0 * dt);
            else if (simOmg > tgtOmg) simOmg = Math.max(tgtOmg, simOmg - 24.0 * dt);
            simAng += simOmg * dt;

            // Linear update (fwd=145, rev=100, accel=450, brake=540)
            const tgtSpd = cand.throttle > 0 ? 145 : (cand.throttle < 0 ? -100 : 0);
            const acc = (tgtSpd === 0 || simSpd * tgtSpd < 0) ? 540 : 450;
            if (simSpd < tgtSpd) simSpd = Math.min(tgtSpd, simSpd + acc * dt);
            else if (simSpd > tgtSpd) simSpd = Math.max(tgtSpd, simSpd - acc * dt);

            simX += Math.cos(simAng) * simSpd * dt;
            simY += Math.sin(simAng) * simSpd * dt;

            // Arena wall collision bounds
            if (simX < minX || simX > maxX || simY < minY || simY > maxY) {
              wallHit = true;
              break;
            }

            // Bullet proximity check
            const futureTime = step * dt;
            for (let b = 0; b < dangerousSamplers.length; b++) {
              const bPos = dangerousSamplers[b].sample(futureTime);
              const dSq = (simX - bPos.x) * (simX - bPos.x) + (simY - bPos.y) * (simY - bPos.y);
              if (dSq < minBulDistSq) minBulDistSq = dSq;
            }
          }

          // Evaluate candidate rollout score
          let score = 0;
          if (wallHit) {
            score -= 1000000;
          }

          const minBulDist = Math.sqrt(minBulDistSq);
          if (minBulDist < 17.0) {
            // Tank radius 13px + Bullet radius 3.5px = 16.5px (Fatal collision)
            score -= (500000 - minBulDist * 1000);
          } else if (minBulDist < 35.0) {
            score -= (50000 - minBulDist * 500);
          } else {
            score += Math.min(minBulDist, 80) * 10;
          }

          // Combat distance & navigation pursuit drive
          const finalDistToEnemy = helpers.dist(simX, simY, eX, eY);
          const finalDistToNav = helpers.dist(simX, simY, navTarget.x, navTarget.y);

          if (isDirectShot) {
            // Keep combat spacing between 130px and 220px in line-of-sight
            const rangeError = Math.abs(finalDistToEnemy - 170);
            score -= rangeError * 3;
          } else {
            // Advance vigorously through maze corridors
            score -= finalDistToNav * 4;
          }

          // Turret alignment bonus when shot is lined up
          if (lockAimAngle !== null) {
            const aimDiff = Math.abs(helpers.angleDiff(simAng, lockAimAngle));
            score -= aimDiff * 60;
          }

          if (score > bestScore) {
            bestScore = score;
            chosenAction = cand;
          }
        }

        // 8. Synthesize Final Controls
        let throttle = chosenAction.throttle;
        let steer = chosenAction.steer;

        // If safe from bullets, steer towards aim target or path
        if (!imminentDanger) {
          const steerTarget = lockAimAngle !== null ? lockAimAngle : Math.atan2(navTarget.y - sY, navTarget.x - sX);
          steer = computeOptimalSteer(sAngle, sOmega, steerTarget, helpers);

          if (lockAimAngle !== null) {
            const diffToAim = Math.abs(helpers.angleDiff(sAngle, lockAimAngle));
            if (diffToAim > 0.6) {
              throttle = 0; // Decelerate to snap turret on target rapidly
            }
          }
        }

        return {
          forward: throttle > 0,
          backward: throttle < 0,
          turnLeft: steer < 0,
          turnRight: steer > 0,
          turn: steer,
          shoot: shoot,
        };
      },
    };
  },
};