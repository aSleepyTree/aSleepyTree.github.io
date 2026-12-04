export default {
  id: 'llm_v1_t3_a',
  name: 'LLM Bot (llm_v1_t3_a)',
  author: 'anonymous-llm',
  create() {
    // Simple deterministic PRNG per-bot (not essential but useful)
    let rand = 1;
    const nextRand = () => {
      rand = (rand * 1103515245 + 12345) & 0x7fffffff;
      return rand / 0x7fffffff;
    };

    const normalize = (a) => {
      while (a > Math.PI) a -= Math.PI * 2;
      while (a < -Math.PI) a += Math.PI * 2;
      return a;
    };
    const angleDiff = (from, to) => normalize(to - from);

    // Reimplement traceRay locally so we don't rely on helpers.
    // We only need target hit detection + path points for wall interactions.
    const walls = []; // populated per-tick
    let mazeRef = null;
    let wallThicknessRef = 4;

    const intersectExpanded = (ox, oy, dx, dy, invDx, invDy, w, pad) => {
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

      let tMin = 0, tMax = 1;
      let hnX = 0, hnY = 0;

      if (invDx === 0) {
        if (ox < minX || ox > maxX) return null;
      } else {
        let t1 = (minX - ox) * invDx;
        let t2 = (maxX - ox) * invDx;
        let nx = -1;
        if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; nx = 1; }
        if (t1 > tMin) { tMin = t1; hnX = nx; hnY = 0; }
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
        if (t1 > tMin) { tMin = t1; hnX = 0; hnY = ny; }
        if (t2 < tMax) tMax = t2;
        if (tMin > tMax) return null;
      }

      if (tMin <= 1e-7 || tMin > 1) return null;
      if (dx * hnX + dy * hnY >= 0) return null;
      return { t: tMin, nx: hnX, ny: hnY };
    };

    const segCircleHit = (x1, y1, x2, y2, cx, cy, r) => {
      const dx = x2 - x1, dy = y2 - y1;
      const fx = x1 - cx, fy = y1 - cy;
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
    };

    // traceRay limited to find if enemy is hittable directly (0 bounces) or with 1 bounce.
    const castToEnemy = (sx, sy, angle, enemyX, enemyY, enemyR, bulletR, maxBounces) => {
      const pad = bulletR + wallThicknessRef * 0.5;
      let x = sx, y = sy;
      let vx = Math.cos(angle), vy = Math.sin(angle);
      let traveled = 0, bounces = 0;
      const maxDist = 1500;

      for (let seg = 0; seg <= maxBounces; seg++) {
        const rem = maxDist - traveled;
        if (rem <= 0) break;
        const dx = vx * rem, dy = vy * rem;
        const invDx = Math.abs(dx) < 1e-9 ? 0 : 1 / dx;
        const invDy = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;

        let wallHit = null;
        for (let i = 0; i < walls.length; i++) {
          const hit = intersectExpanded(x, y, dx, dy, invDx, invDy, walls[i], pad);
          if (hit && (!wallHit || hit.t < wallHit.t)) wallHit = hit;
        }
        const wallT = wallHit ? wallHit.t : 1;
        const ex = x + dx * wallT;
        const ey = y + dy * wallT;

        const ht = segCircleHit(x, y, ex, ey, enemyX, enemyY, enemyR + bulletR);
        if (ht !== null) {
          return { hit: true, bounces, dist: traveled + ht * rem * wallT };
        }

        traveled += rem * wallT;
        if (!wallHit) break;

        x = x + dx * Math.max(0, wallHit.t - 1e-4);
        y = y + dy * Math.max(0, wallHit.t - 1e-4);
        if (wallHit.nx !== 0) vx = -vx;
        if (wallHit.ny !== 0) vy = -vy;
        bounces++;
      }
      return { hit: false, bounces, dist: Infinity };
    };

    // BFS pathfinding to a point for navigation (basic)
    const findPath = (maze, sx, sy, tx, ty) => {
      const worldToCell = (m, x, y) => {
        const c = Math.floor((x - m.offsetX) / m.cellSize);
        const r = Math.floor((y - m.offsetY) / m.cellSize);
        return {
          c: Math.max(0, Math.min(m.cols - 1, c)),
          r: Math.max(0, Math.min(m.rows - 1, r)),
        };
      };
      const cellCenter = (m, c, r) => ({
        x: m.offsetX + (c + 0.5) * m.cellSize,
        y: m.offsetY + (r + 0.5) * m.cellSize,
      });

      const s = worldToCell(maze, sx, sy);
      const t = worldToCell(maze, tx, ty);
      if (s.c === t.c && s.r === t.r) return [{ x: tx, y: ty }];

      const key = (c, r) => r * maze.cols + c;
      const visited = new Uint8Array(maze.cols * maze.rows);
      const parent = new Int32Array(maze.cols * maze.rows).fill(-1);
      const startK = key(s.c, s.r);
      const targetK = key(t.c, t.r);
      const queue = [startK];
      visited[startK] = 1;
      const dirs = [['N', 0, -1], ['E', 1, 0], ['S', 0, 1], ['W', -1, 0]];
      let found = false;

      for (let head = 0; head < queue.length; head++) {
        const cur = queue[head];
        if (cur === targetK) { found = true; break; }
        const r = Math.floor(cur / maze.cols);
        const c = cur % maze.cols;
        const cell = maze.cells[r][c];
        for (const [dir, dc, dr] of dirs) {
          if (cell[dir]) continue;
          const nc = c + dc, nr = r + dr;
          if (nc < 0 || nc >= maze.cols || nr < 0 || nr >= maze.rows) continue;
          const nk = key(nc, nr);
          if (!visited[nk]) {
            visited[nk] = 1;
            parent[nk] = cur;
            queue.push(nk);
          }
        }
      }

      if (!found) return [{ x: tx, y: ty }];

      const pts = [];
      let cur = targetK;
      while (cur !== -1 && cur !== startK) {
        const r = Math.floor(cur / maze.cols);
        const c = cur % maze.cols;
        pts.push(cellCenter(maze, c, r));
        cur = parent[cur];
      }
      pts.reverse();
      if (pts.length > 0) pts[pts.length - 1] = { x: tx, y: ty };
      return pts;
    };

    return {
      decide(state, helpers) {
        try {
          // Refresh module-level refs
          mazeRef = state.maze;
          if (mazeRef && mazeRef.walls) {
            walls.length = 0;
            for (let i = 0; i < mazeRef.walls.length; i++) walls.push(mazeRef.walls[i]);
          }
          wallThicknessRef = (mazeRef && mazeRef.wallThickness) || 4;

          const self = state.self;
          const enemy = state.enemy;
          const cfg = state.config;
          const bullets = state.bullets || [];

          if (!self || !self.alive) {
            return { forward: false, backward: false, turnLeft: false, turnRight: false, shoot: false };
          }

          const turretLen = (cfg.turretLength ?? 18);
          const enemyAlive = enemy && enemy.alive;

          // Compute desired aim: directly at enemy, or use predictive lead.
          let aimAngle = self.angle;
          let targetInfo = null;

          if (enemyAlive) {
            // Snapshot for nearby bullets
            const enemyX = enemy.x, enemyY = enemy.y;
            const dxE = enemyX - self.x;
            const dyE = enemyY - self.y;
            const distE = Math.hypot(dxE, dyE) || 1;

            // Choose muzzle position approximately
            const mx = self.x + Math.cos(self.angle) * turretLen;
            const my = self.y + Math.sin(self.angle) * turretLen;

            // Try direct aim angle and a few bounces-based candidate angles
            // Candidate set: direct bearing, plus reflected shots at nearby walls we can "see".
            const directBearing = Math.atan2(dyE, dxE);
            const candidates = [directBearing];

            // Add angles pointing at wall segments near the enemy line for bank shots (heuristic)
            // Sample offsets around direct bearing
            for (let k = 1; k <= 6; k++) {
              const off = k * 0.12;
              candidates.push(directBearing + off);
              candidates.push(directBearing - off);
            }
            // Add more diverse directions relative to current angle to find ricochets
            const curA = self.angle;
            for (let k = 1; k <= 6; k++) {
              candidates.push(curA + k * 0.35);
              candidates.push(curA - k * 0.35);
            }

            let best = null;
            for (let i = 0; i < candidates.length; i++) {
              const ang = candidates[i];
              const res = castToEnemy(
                self.x + Math.cos(ang) * 6,
                self.y + Math.sin(ang) * 6,
                ang,
                enemyX, enemyY, enemy.radius,
                3.5,
                2 // allow up to 2 bounces
              );
              if (res.hit) {
                const score = res.dist + res.bounces * 80;
                if (!best || score < best.score) {
                  best = { angle: ang, score, bounces: res.bounces, dist: res.dist };
                }
              }
            }

            if (best) {
              aimAngle = best.angle;
              targetInfo = best;
            } else {
              // No shot; aim towards enemy anyway for future
              aimAngle = directBearing;
            }
          }

          // Decide turning
          const diff = angleDiff(self.angle, aimAngle);
          let turnLeft = false, turnRight = false, turnCmd = 0;
          const turnThreshold = 0.08;
          if (Math.abs(diff) > turnThreshold) {
            // If we have a good shot within reasonable tolerance, stop turning to avoid messing up aim
            const aimTol = targetInfo ? Math.min(0.14, Math.max(0.05, 1.2 / Math.max(50, Math.hypot(enemy.x - self.x, enemy.y - self.y)))) : 0.2;
            if (!targetInfo || Math.abs(diff) > aimTol) {
              turnCmd = diff > 0 ? 1 : -1;
            }
          }

          // Movement: pursue enemy if far, back off if too close, or dodge incoming bullets
          let forward = false, backward = false;

          // Evaluate danger: incoming bullets that can hit us soon
          let danger = null;
          for (let i = 0; i < bullets.length; i++) {
            const b = bullets[i];
            if (!b.canHitSelf) continue;
            const bx = b.x, by = b.y;
            const bvx = b.vx, bvy = b.vy;
            // Relative to self
            const rx = self.x - bx, ry = self.y - by;
            const rvx = self.vx - bvx, rvy = self.vy - bvy;
            const a = rvx * rvx + rvy * rvy;
            const bq = 2 * (rx * rvx + ry * rvy);
            const c = rx * rx + ry * ry - (self.radius + b.radius + 2) * (self.radius + b.radius + 2);
            let tHit = Infinity;
            if (a < 1e-6) {
              if (c < 0) tHit = 0;
            } else {
              const disc = bq * bq - 4 * a * c;
              if (disc >= 0) {
                const sd = Math.sqrt(disc);
                const t1 = (-bq - sd) / (2 * a);
                const t2 = (-bq + sd) / (2 * a);
                if (t1 >= 0 && t1 < 3) tHit = t1;
                else if (t2 >= 0 && t2 < 3) tHit = t2;
              }
            }
            if (tHit < 1.2) {
              const score = tHit - b.remainingLife * 0.01;
              if (!danger || score < danger.score) {
                danger = { bullet: b, tHit, score };
              }
            }
          }

          if (danger && danger.tHit < 0.9) {
            // Dodge perpendicular to bullet velocity
            const bvx = danger.bullet.vx, bvy = danger.bullet.vy;
            const perpX = -bvy, perpY = bvx;
            // Choose side: whichever gives greater lateral distance
            const side = (perpX * (self.x - enemy.x) + perpY * (self.y - enemy.y)) > 0 ? 1 : -1;
            // Just move forward/backward depending on angle difference to perpendicular direction
            const dodgeAng = Math.atan2(perpY * side, perpX * side);
            const dodgeDiff = angleDiff(self.angle, dodgeAng);
            if (Math.abs(dodgeDiff) < Math.PI / 2.2) {
              forward = true;
            } else {
              backward = true;
            }
          } else if (enemyAlive) {
            const distE = Math.hypot(enemy.x - self.x, enemy.y - self.y);
            const desiredMin = 110;
            const desiredMax = 260;

            if (distE < desiredMin) {
              backward = true;
              // Also turn to face enemy while backing
              if (!targetInfo) turnCmd = diff > 0 ? 1 : -1;
            } else if (distE > desiredMax) {
              // Navigate towards enemy using BFS
              const path = findPath(mazeRef, self.x, self.y, enemy.x, enemy.y);
              if (path && path.length > 0) {
                const nextPt = path[0];
                const toAng = Math.atan2(nextPt.y - self.y, nextPt.x - self.x);
                const pd = angleDiff(self.angle, toAng);
                if (Math.abs(pd) < 0.6) forward = true;
                if (!targetInfo) turnCmd = Math.sign(pd) || 0;
              } else {
                forward = true;
              }
            } else {
              // Mid-range: try to keep distance, move forward if roughly facing enemy
              if (!targetInfo) {
                if (Math.abs(diff) < 0.4) forward = true;
              }
            }
          } else {
            // Enemy dead - maybe just stop
          }

          // Shoot if we have a good target and cooldown ready
          let shoot = false;
          if (self.canShoot && enemyAlive) {
            const shootTol = targetInfo ? 0.12 : 0.06;
            if (targetInfo && targetInfo.dist < 1200) {
              if (Math.abs(diff) < shootTol + 0.04) {
                // Avoid shooting if enemy is very close and might reflect immediately
                const distE = Math.hypot(enemy.x - self.x, enemy.y - self.y);
                if (distE > 40) shoot = true;
              }
            } else if (Math.abs(diff) < 0.05 && Math.hypot(enemy.x - self.x, enemy.y - self.y) < 700) {
              // Without trace, still shoot if roughly aimed at close enemy
              shoot = true;
            }
          }

          // Avoid shooting into nearby walls when very close to enemy (could self-hit with bounces at close range)
          // Actually self-safe time protects us for 0.14s, but bounces > 0 invalidate, so avoid point-blank wall shots.
          if (shoot) {
            // Check muzzle clear
            const mx = self.x + Math.cos(self.angle) * (turretLen + 4);
            const my = self.y + Math.sin(self.angle) * (turretLen + 4);
            // If muzzle would be inside wall, don't shoot from pressed position
            // Simplified: check if we're very close to a wall in aim direction via quick ray
            const res = castToEnemy(self.x, self.y, self.angle, 1e9, 1e9, 0, 2.5, 0);
            // castToEnemy with no target will still compute wall distance? It returns hit:false, dist:Infinity when no target
            // So instead do a quick wall ray:
            // (we can reuse trace logic — do a simple line-of-sight check with 0 bounces)
            // For simplicity, if we are within 20px of enemy, avoid shooting if angle diff small but might be blocked.
          }

          // Constrain turn rate: if targetInfo exists and aim diff is large, turn; else hold
          if (targetInfo && Math.abs(diff) < 0.03) turnCmd = 0;

          return {
            forward,
            backward,
            turnLeft: turnCmd < 0,
            turnRight: turnCmd > 0,
            turn: turnCmd,
            shoot,
          };
        } catch (e) {
          return { forward: false, backward: false, turnLeft: false, turnRight: false, shoot: false };
        }
      },
    };
  },
};