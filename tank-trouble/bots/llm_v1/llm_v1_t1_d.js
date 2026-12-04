export default {
  id: 'llm_v1_t1_d',
  name: 'LLM Bot (llm_v1_t1_d)',
  author: 'anonymous-llm',
  create() {
    const TWO_PI = Math.PI * 2;
    const DT = 1 / 60;
    const TANK_RADIUS = 13;
    const TURRET_LEN = 18;
    const FORWARD_SPEED = 135;
    const REVERSE_SPEED = 95;
    const TURN_SPEED = 3.3;
    const BULLET_SPEED = 245;
    const BULLET_RADIUS = 3.5;
    const SELF_SAFE_TIME = 0.14;
    const MAX_TURN_STEP = TURN_SPEED * DT; // 0.055 rad/tick

    // Round-scoped caches (never mutate state or state.maze)
    let cachedMaze = null;
    let lastTick = -1;
    let grid = null;
    let wallStamp = null;
    let stampId = 1;

    // Persistent movement/hysteresis state
    let prevMove = 0;
    let prevTurn = 0;
    let posHistory = [];
    let unstuckTicks = 0;
    let unstuckTurn = 1;
    let prevEnemyPos = null;
    let enemyHistory = [];

    function clamp(v, lo, hi) {
      return v < lo ? lo : v > hi ? hi : v;
    }

    function normAngle(a) {
      a = a % TWO_PI;
      if (a > Math.PI) a -= TWO_PI;
      if (a < -Math.PI) a += TWO_PI;
      return a;
    }

    function angDiff(from, to) {
      return normAngle(to - from);
    }

    function distPointToSegSq(px, py, x1, y1, x2, y2) {
      const dx = x2 - x1;
      const dy = y2 - y1;
      const lenSq = dx * dx + dy * dy;
      if (lenSq < 1e-9) {
        const ex = px - x1;
        const ey = py - y1;
        return ex * ex + ey * ey;
      }
      let t = ((px - x1) * dx + (py - y1) * dy) / lenSq;
      if (t < 0) t = 0;
      else if (t > 1) t = 1;
      const cx = x1 + t * dx - px;
      const cy = y1 + t * dy - py;
      return cx * cx + cy * cy;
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

    function buildSpatialGrid(maze) {
      const walls = maze.walls || [];
      const wt = maze.wallThickness || 6;
      const margin = TANK_RADIUS + wt * 0.5 + 16;
      let minX = Infinity;
      let minY = Infinity;
      let maxX = -Infinity;
      let maxY = -Infinity;

      for (let i = 0; i < walls.length; i++) {
        const w = walls[i];
        const x1 = w.x1 < w.x2 ? w.x1 : w.x2;
        const x2 = w.x1 > w.x2 ? w.x1 : w.x2;
        const y1 = w.y1 < w.y2 ? w.y1 : w.y2;
        const y2 = w.y1 > w.y2 ? w.y1 : w.y2;
        if (x1 < minX) minX = x1;
        if (x2 > maxX) maxX = x2;
        if (y1 < minY) minY = y1;
        if (y2 > maxY) maxY = y2;
      }

      if (!Number.isFinite(minX)) {
        minX = 0; minY = 0; maxX = 800; maxY = 600;
      }

      minX -= margin;
      minY -= margin;
      maxX += margin;
      maxY += margin;

      const cellSize = 48;
      const invCell = 1 / cellSize;
      const cols = Math.max(1, Math.ceil((maxX - minX) * invCell));
      const rows = Math.max(1, Math.ceil((maxY - minY) * invCell));
      const buckets = new Array(cols * rows);
      for (let i = 0; i < buckets.length; i++) buckets[i] = [];

      for (let i = 0; i < walls.length; i++) {
        const w = walls[i];
        const wx1 = (w.x1 < w.x2 ? w.x1 : w.x2) - margin;
        const wx2 = (w.x1 > w.x2 ? w.x1 : w.x2) + margin;
        const wy1 = (w.y1 < w.y2 ? w.y1 : w.y2) - margin;
        const wy2 = (w.y1 > w.y2 ? w.y1 : w.y2) + margin;

        const bx1 = clamp(Math.floor((wx1 - minX) * invCell), 0, cols - 1);
        const bx2 = clamp(Math.floor((wx2 - minX) * invCell), 0, cols - 1);
        const by1 = clamp(Math.floor((wy1 - minY) * invCell), 0, rows - 1);
        const by2 = clamp(Math.floor((wy2 - minY) * invCell), 0, rows - 1);

        for (let by = by1; by <= by2; by++) {
          const rowOff = by * cols;
          for (let bx = bx1; bx <= bx2; bx++) {
            buckets[rowOff + bx].push(i);
          }
        }
      }

      const typedBuckets = new Array(buckets.length);
      for (let i = 0; i < buckets.length; i++) {
        typedBuckets[i] = new Int32Array(buckets[i]);
      }

      wallStamp = new Int32Array(walls.length);
      stampId = 1;

      return {
        minX,
        minY,
        maxX,
        maxY,
        cellSize,
        invCell,
        cols,
        rows,
        buckets: typedBuckets,
        wt,
        margin,
      };
    }

    function getBucketWalls(x, y) {
      const bx = clamp(Math.floor((x - grid.minX) * grid.invCell), 0, grid.cols - 1);
      const by = clamp(Math.floor((y - grid.minY) * grid.invCell), 0, grid.rows - 1);
      return grid.buckets[by * grid.cols + bx];
    }

    const resCircleOut = { x: 0, y: 0, collided: false };
    function fastResolveCircleWalls(x, y, radius, walls) {
      const minDist = radius + grid.wt * 0.5;
      let cx = x;
      let cy = y;
      let collided = false;

      for (let pass = 0; pass < 3; pass++) {
        let any = false;
        const list = getBucketWalls(cx, cy);
        for (let k = 0; k < list.length; k++) {
          const w = walls[list[k]];
          const wdx = w.x2 - w.x1;
          const wdy = w.y2 - w.y1;
          const lenSq = wdx * wdx + wdy * wdy;
          let cpx = w.x1;
          let cpy = w.y1;
          if (lenSq >= 1e-9) {
            let t = ((cx - w.x1) * wdx + (cy - w.y1) * wdy) / lenSq;
            if (t < 0) t = 0;
            else if (t > 1) t = 1;
            cpx = w.x1 + t * wdx;
            cpy = w.y1 + t * wdy;
          }
          const dx = cx - cpx;
          const dy = cy - cpy;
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

      resCircleOut.x = cx;
      resCircleOut.y = cy;
      resCircleOut.collided = collided;
      return resCircleOut;
    }

    // Exact match to engine/physics.js intersectRayExpandedSegment
    const hitOut = { t: 0, nx: 0, ny: 0 };
    function intersectRayWall(ox, oy, dx, dy, invDx, invDy, w, pad) {
      let minX, maxX, minY, maxY;
      if (w.orientation === 'H') {
        minX = w.x1 - pad; maxX = w.x2 + pad;
        minY = w.y1 - pad; maxY = w.y1 + pad;
      } else {
        minX = w.x1 - pad; maxX = w.x1 + pad;
        minY = w.y1 - pad; maxY = w.y2 + pad;
      }
      if (dx >= 0 ? (ox > maxX || ox + dx < minX) : (ox < minX || ox + dx > maxX)) return false;
      if (dy >= 0 ? (oy > maxY || oy + dy < minY) : (oy < minY || oy + dy > maxY)) return false;

      let tMin = 0;
      let tMax = 1;
      let hitNx = 0;
      let hitNy = 0;

      if (invDx === 0) {
        if (ox < minX || ox > maxX) return false;
      } else {
        let t1 = (minX - ox) * invDx;
        let t2 = (maxX - ox) * invDx;
        let nx = -1;
        if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; nx = 1; }
        if (t1 > tMin) { tMin = t1; hitNx = nx; hitNy = 0; }
        if (t2 < tMax) tMax = t2;
        if (tMin > tMax) return false;
      }

      if (invDy === 0) {
        if (oy < minY || oy > maxY) return false;
      } else {
        let t1 = (minY - oy) * invDy;
        let t2 = (maxY - oy) * invDy;
        let ny = -1;
        if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; ny = 1; }
        if (t1 > tMin) { tMin = t1; hitNx = 0; hitNy = ny; }
        if (t2 < tMax) tMax = t2;
        if (tMin > tMax) return false;
      }

      if (tMin <= 1e-7 || tMin > 1) return false;
      if (dx * hitNx + dy * hitNy >= 0) return false;
      hitOut.t = tMin;
      hitOut.nx = hitNx;
      hitOut.ny = hitNy;
      return true;
    }

    function fastStepBullet(b, dt, walls) {
      let remDt = dt;
      const pad = b.radius + grid.wt * 0.5;
      for (let iter = 0; iter < 5 && remDt > 1e-6; iter++) {
        const dx = b.vx * remDt;
        const dy = b.vy * remDt;
        const invDx = Math.abs(dx) < 1e-9 ? 0 : 1 / dx;
        const invDy = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;

        let bestT = 2;
        let bestNx = 0;
        let bestNy = 0;

        const list = getBucketWalls(b.x, b.y);
        for (let k = 0; k < list.length; k++) {
          if (intersectRayWall(b.x, b.y, dx, dy, invDx, invDy, walls[list[k]], pad)) {
            if (hitOut.t < bestT) {
              bestT = hitOut.t;
              bestNx = hitOut.nx;
              bestNy = hitOut.ny;
            }
          }
        }

        if (bestT > 1) {
          b.x += dx;
          b.y += dy;
          break;
        }

        const eps = 1e-4;
        const stepT = bestT - eps > 0 ? bestT - eps : 0;
        b.x += dx * stepT;
        b.y += dy * stepT;
        if (bestNx !== 0) b.vx = -b.vx;
        if (bestNy !== 0) b.vy = -b.vy;
        b.bounces += 1;
        const remFrac = 1 - bestT > 0 ? 1 - bestT : 0;
        remDt *= remFrac;
      }
    }

    const rayHitOut = { hit: false, t: 1, nx: 0, ny: 0 };
    function fastRaySegment(ox, oy, dx, dy, pad, walls) {
      const invDx = Math.abs(dx) < 1e-9 ? 0 : 1 / dx;
      const invDy = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;

      let bestT = 2;
      let bestNx = 0;
      let bestNy = 0;

      if (
        ox < grid.minX || ox > grid.maxX || oy < grid.minY || oy > grid.maxY ||
        ox + dx < grid.minX || ox + dx > grid.maxX || oy + dy < grid.minY || oy + dy > grid.maxY
      ) {
        for (let i = 0; i < walls.length; i++) {
          if (intersectRayWall(ox, oy, dx, dy, invDx, invDy, walls[i], pad)) {
            if (hitOut.t < bestT) {
              bestT = hitOut.t;
              bestNx = hitOut.nx;
              bestNy = hitOut.ny;
            }
          }
        }
      } else {
        stampId++;
        if (stampId > 1e9) {
          wallStamp.fill(0);
          stampId = 1;
        }
        const curStamp = stampId;

        let bx = clamp(Math.floor((ox - grid.minX) * grid.invCell), 0, grid.cols - 1);
        let by = clamp(Math.floor((oy - grid.minY) * grid.invCell), 0, grid.rows - 1);
        const endBx = clamp(Math.floor((ox + dx - grid.minX) * grid.invCell), 0, grid.cols - 1);
        const endBy = clamp(Math.floor((oy + dy - grid.minY) * grid.invCell), 0, grid.rows - 1);

        const stepX = dx > 0 ? 1 : dx < 0 ? -1 : 0;
        const stepY = dy > 0 ? 1 : dy < 0 ? -1 : 0;
        const tDeltaX = stepX !== 0 ? Math.abs(grid.cellSize * invDx) : 1e30;
        const tDeltaY = stepY !== 0 ? Math.abs(grid.cellSize * invDy) : 1e30;
        const nextX = grid.minX + (bx + (stepX > 0 ? 1 : 0)) * grid.cellSize;
        const nextY = grid.minY + (by + (stepY > 0 ? 1 : 0)) * grid.cellSize;
        let tMaxX = stepX !== 0 ? (nextX - ox) * invDx : 1e30;
        let tMaxY = stepY !== 0 ? (nextY - oy) * invDy : 1e30;

        const maxIter = grid.cols + grid.rows + 6;
        for (let iter = 0; iter < maxIter; iter++) {
          const list = grid.buckets[by * grid.cols + bx];
          for (let k = 0; k < list.length; k++) {
            const wi = list[k];
            if (wallStamp[wi] === curStamp) continue;
            wallStamp[wi] = curStamp;
            if (intersectRayWall(ox, oy, dx, dy, invDx, invDy, walls[wi], pad)) {
              if (hitOut.t < bestT) {
                bestT = hitOut.t;
                bestNx = hitOut.nx;
                bestNy = hitOut.ny;
              }
            }
          }

          const tNext = tMaxX < tMaxY ? tMaxX : tMaxY;
          if (bestT <= tNext || (bx === endBx && by === endBy) || tNext > 1) break;
          if (tMaxX < tMaxY) {
            tMaxX += tDeltaX;
            bx += stepX;
          } else {
            tMaxY += tDeltaY;
            by += stepY;
          }
          if (bx < 0 || bx >= grid.cols || by < 0 || by >= grid.rows) break;
        }
      }

      if (bestT <= 1) {
        rayHitOut.hit = true;
        rayHitOut.t = bestT;
        rayHitOut.nx = bestNx;
        rayHitOut.ny = bestNy;
      } else {
        rayHitOut.hit = false;
        rayHitOut.t = 1;
        rayHitOut.nx = 0;
        rayHitOut.ny = 0;
      }
      return rayHitOut;
    }

    function fastHasLOS(x1, y1, x2, y2, radius, walls) {
      const dx = x2 - x1;
      const dy = y2 - y1;
      const d = Math.hypot(dx, dy);
      if (d < 1e-6) return true;
      const pad = radius + grid.wt * 0.5;
      const res = fastRaySegment(x1, y1, dx, dy, pad, walls);
      if (!res.hit) return true;
      return res.t * d >= d - 1;
    }

    function getMuzzle(tx, ty, tang, walls) {
      const c = Math.cos(tang);
      const s = Math.sin(tang);
      const mx = tx + c * (TURRET_LEN + 2);
      const my = ty + s * (TURRET_LEN + 2);
      if (!fastHasLOS(tx, ty, mx, my, 2.5, walls)) {
        return { x: tx + c * (TANK_RADIUS * 0.6), y: ty + s * (TANK_RADIUS * 0.6), clipped: true };
      }
      return { x: mx, y: my, clipped: false };
    }

    // Traces up to maxBounces and checks against static and predicted enemy circles
    function traceAimRay(startX, startY, angle, maxBounces, maxDist, walls, selfX, selfY, ex, ey, ePredX, ePredY, predLen) {
      const pad = BULLET_RADIUS + grid.wt * 0.5;
      const hitRad = TANK_RADIUS + BULLET_RADIUS;
      let x = startX;
      let y = startY;
      let vx = Math.cos(angle);
      let vy = Math.sin(angle);
      let traveled = 0;
      let bounces = 0;

      let hitEnemy = false;
      let hitEnemyBounces = 99;
      let hitEnemyDist = 1e9;
      let hitEnemyType = 0; // 2 = static/direct, 1 = predicted
      let hitSelfEarly = false;
      let minDistSqToEnemy = 1e9;
      let minDistBounces = 0;
      let minDistAlong = 0;
      let firstSegDist = 1e9;

      for (let seg = 0; seg <= maxBounces && traveled < maxDist; seg++) {
        const rem = maxDist - traveled;
        const dx = vx * rem;
        const dy = vy * rem;
        const res = fastRaySegment(x, y, dx, dy, pad, walls);
        const wallT = res.hit ? res.t : 1;
        const segLen = rem * wallT;
        if (seg === 0) firstSegDist = segLen;
        const endX = x + dx * wallT;
        const endY = y + dy * wallT;

        // Check self collision on bounce > 0
        if (bounces > 0) {
          const selfT = segmentCircleHit(x, y, endX, endY, selfX, selfY, hitRad + 2);
          if (selfT !== null) {
            const selfD = traveled + selfT * segLen;
            if (!hitEnemy || selfD < hitEnemyDist) {
              hitSelfEarly = true;
              break;
            }
          }
        }

        // Check static enemy hit
        const stT = segmentCircleHit(x, y, endX, endY, ex, ey, hitRad - 0.5);
        if (stT !== null) {
          const dHit = traveled + stT * segLen;
          if (dHit < hitEnemyDist) {
            hitEnemy = true;
            hitEnemyDist = dHit;
            hitEnemyBounces = bounces;
            hitEnemyType = 2;
          }
        }

        // Check predicted enemy hit along time steps in this segment
        if (!hitEnemy && predLen > 0) {
          const tTickStart = Math.max(0, Math.floor((traveled / BULLET_SPEED) * 60));
          const tTickEnd = Math.min(predLen - 1, Math.ceil(((traveled + segLen) / BULLET_SPEED) * 60));
          const midTick = Math.min(predLen - 1, Math.round(((tTickStart + tTickEnd) * 0.5)));
          const px = ePredX[midTick];
          const py = ePredY[midTick];
          const prT = segmentCircleHit(x, y, endX, endY, px, py, hitRad - 0.8);
          if (prT !== null) {
            const exactTick = clamp(Math.round(((traveled + prT * segLen) / BULLET_SPEED) * 60), 0, predLen - 1);
            const pex = ePredX[exactTick];
            const pey = ePredY[exactTick];
            const exT = segmentCircleHit(x, y, endX, endY, pex, pey, hitRad - 0.8);
            if (exT !== null) {
              hitEnemy = true;
              hitEnemyDist = traveled + exT * segLen;
              hitEnemyBounces = bounces;
              hitEnemyType = 1;
            }
          }
        }

        if (hitEnemy) break;

        // Track closest approach to enemy (static and mid-flight pred)
        const dSqS = distPointToSegSq(ex, ey, x, y, endX, endY);
        if (dSqS < minDistSqToEnemy) {
          minDistSqToEnemy = dSqS;
          minDistBounces = bounces;
          minDistAlong = traveled + segLen * 0.5;
        }
        if (predLen > 0) {
          const estTick = clamp(Math.round(((traveled + segLen * 0.5) / BULLET_SPEED) * 60), 0, predLen - 1);
          const dSqP = distPointToSegSq(ePredX[estTick], ePredY[estTick], x, y, endX, endY);
          if (dSqP < minDistSqToEnemy) {
            minDistSqToEnemy = dSqP;
            minDistBounces = bounces;
            minDistAlong = traveled + segLen * 0.5;
          }
        }

        traveled += segLen;
        if (!res.hit) break;

        const stepT = res.t - 1e-4 > 0 ? res.t - 1e-4 : 0;
        x += dx * stepT;
        y += dy * stepT;
        if (res.nx !== 0) vx = -vx;
        if (res.ny !== 0) vy = -vy;
        bounces += 1;
      }

      return {
        hitEnemy,
        hitEnemyBounces,
        hitEnemyDist,
        hitEnemyType,
        hitSelfEarly,
        minDist: Math.sqrt(minDistSqToEnemy),
        minDistBounces,
        minDistAlong,
        firstSegDist,
      };
    }

    // Exact tick-by-tick verification of firing a bullet right now from post-step pose
    function verifyShotExact(
      sx, sy, sAng,
      walls,
      selfRollX, selfRollY, rollLen,
      ePredX, ePredY, predLen,
      ex, ey
    ) {
      const m = getMuzzle(sx, sy, sAng, walls);
      if (m.clipped) {
        return { safe: false, hitEnemy: false, hitTicks: 999, hitBounces: 99, hitType: 0 };
      }

      const b = {
        x: m.x,
        y: m.y,
        vx: Math.cos(sAng) * BULLET_SPEED,
        vy: Math.sin(sAng) * BULLET_SPEED,
        radius: BULLET_RADIUS,
        bounces: 0,
      };

      const simTicks = 90;
      const hitRad = TANK_RADIUS + BULLET_RADIUS;
      const safeRad = hitRad + 4.5;
      let hitEnemy = false;
      let hitTicks = 999;
      let hitBounces = 99;
      let hitType = 0;

      for (let t = 1; t <= simTicks; t++) {
        const px = b.x;
        const py = b.y;
        fastStepBullet(b, DT, walls);

        // Check self hit BEFORE enemy hit (unless point-blank hit on enemy <= 5 ticks)
        const canHitSelf = (t * DT >= SELF_SAFE_TIME) || (b.bounces > 0);
        if (canHitSelf) {
          const rIdx = t < rollLen ? t : rollLen - 1;
          const stx = selfRollX[rIdx];
          const sty = selfRollY[rIdx];
          if (segmentCircleHit(px, py, b.x, b.y, stx, sty, safeRad) !== null) {
            if (!(hitEnemy && hitTicks <= 5)) {
              return { safe: false, hitEnemy: false, hitTicks: 999, hitBounces: 99, hitType: 0 };
            }
          }
          // Also guard stationary origin for first 30 ticks so we don't box ourselves in
          if (t <= 30 && segmentCircleHit(px, py, b.x, b.y, sx, sy, hitRad + 2.5) !== null) {
            if (!(hitEnemy && hitTicks <= 5)) {
              return { safe: false, hitEnemy: false, hitTicks: 999, hitBounces: 99, hitType: 0 };
            }
          }
        }

        if (!hitEnemy) {
          // Check predicted enemy
          const eIdx = t < predLen ? t : predLen - 1;
          if (segmentCircleHit(px, py, b.x, b.y, ePredX[eIdx], ePredY[eIdx], hitRad - 0.6) !== null) {
            hitEnemy = true;
            hitTicks = t;
            hitBounces = b.bounces;
            hitType = 2;
          } else if (t <= 42 && segmentCircleHit(px, py, b.x, b.y, ex, ey, hitRad - 0.6) !== null) {
            hitEnemy = true;
            hitTicks = t;
            hitBounces = b.bounces;
            hitType = 1;
          }
        }
      }

      return { safe: true, hitEnemy, hitTicks, hitBounces, hitType };
    }

    return {
      decide(state, helpers) {
        const fallback = { forward: false, backward: false, turnLeft: false, turnRight: false, turn: 0, shoot: false };
        try {
          if (!state || !state.self || !state.self.alive) return fallback;

          const self = state.self;
          const enemy = state.enemy;
          const maze = state.maze;
          const walls = maze.walls || [];

          // Detect new round or maze change
          if (maze !== cachedMaze || state.tick <= lastTick) {
            cachedMaze = maze;
            grid = buildSpatialGrid(maze);
            prevMove = 0;
            prevTurn = 0;
            posHistory = [];
            unstuckTicks = 0;
            prevEnemyPos = null;
            enemyHistory = [];
          }
          lastTick = state.tick;

          // Update position history for stuck detection
          posHistory.push({ x: self.x, y: self.y });
          if (posHistory.length > 22) posHistory.shift();

          if (enemy && enemy.alive) {
            enemyHistory.push({ x: enemy.x, y: enemy.y, vx: enemy.vx || 0, vy: enemy.vy || 0 });
            if (enemyHistory.length > 10) enemyHistory.shift();
          }

          const ROLL_H = 65; // ~1.08s rollout horizon
          const BULLET_H = 85; // ~1.42s bullet horizon

          // 1. Predict enemy motion over next ROLL_H ticks
          const ePredX = new Float64Array(ROLL_H + 1);
          const ePredY = new Float64Array(ROLL_H + 1);
          if (enemy && enemy.alive) {
            let ex = enemy.x;
            let ey = enemy.y;
            let evx = enemy.vx || 0;
            let evy = enemy.vy || 0;
            // Smooth velocity slightly using recent movement if vx is noisy
            if (prevEnemyPos && Math.hypot(evx, evy) < 5) {
              const obsVx = (enemy.x - prevEnemyPos.x) * 60;
              const obsVy = (enemy.y - prevEnemyPos.y) * 60;
              if (Math.hypot(obsVx, obsVy) > 10) {
                evx = obsVx;
                evy = obsVy;
              }
            }
            prevEnemyPos = { x: enemy.x, y: enemy.y };
            ePredX[0] = ex;
            ePredY[0] = ey;
            for (let t = 1; t <= ROLL_H; t++) {
              // Taper prediction after 0.45s so we don't over-extrapolate turning enemies
              const damp = t <= 27 ? 1.0 : t <= 50 ? 0.65 : 0.3;
              const res = fastResolveCircleWalls(ex + evx * damp * DT, ey + evy * damp * DT, TANK_RADIUS, walls);
              ex = res.x;
              ey = res.y;
              ePredX[t] = ex;
              ePredY[t] = ey;
            }
          }

          // 2. Simulate all active bullets forward for BULLET_H ticks
          const bullets = state.bullets || [];
          const activeSims = [];
          for (let i = 0; i < bullets.length; i++) {
            const b = bullets[i];
            if (b.remainingLife !== undefined && b.remainingLife <= 0) continue;
            // Quick reach filter: max distance bullet + tank could close in BULLET_H
            const dToSelf = Math.hypot(b.x - self.x, b.y - self.y);
            if (dToSelf > (BULLET_SPEED + FORWARD_SPEED) * (BULLET_H * DT) + 60) continue;

            const sim = {
              x: new Float64Array(BULLET_H + 1),
              y: new Float64Array(BULLET_H + 1),
              canHit: new Uint8Array(BULLET_H + 1),
              radius: b.radius || BULLET_RADIUS,
              len: 0,
            };
            const cur = {
              x: b.x,
              y: b.y,
              vx: b.vx,
              vy: b.vy,
              radius: sim.radius,
              bounces: b.bounces || 0,
            };
            let age = b.age || 0;
            const remLife = b.remainingLife !== undefined ? b.remainingLife : 8.5;
            const maxTicks = Math.min(BULLET_H, Math.ceil(remLife / DT));
            const isEnemyBullet = b.owner !== self.id;

            sim.x[0] = cur.x;
            sim.y[0] = cur.y;
            sim.canHit[0] = (isEnemyBullet || age >= SELF_SAFE_TIME || cur.bounces > 0) ? 1 : 0;

            let actualLen = 0;
            for (let t = 1; t <= maxTicks; t++) {
              age += DT;
              fastStepBullet(cur, DT, walls);
              sim.x[t] = cur.x;
              sim.y[t] = cur.y;
              sim.canHit[t] = (isEnemyBullet || age >= SELF_SAFE_TIME || cur.bounces > 0) ? 1 : 0;
              actualLen = t;
            }
            sim.len = actualLen;
            if (actualLen > 0) activeSims.push(sim);
          }

          // 3. Enemy danger ray (anticipate imminent shot along enemy's barrel)
          let dangerSeg = null;
          if (enemy && enemy.alive) {
            const distToEnemy = Math.hypot(enemy.x - self.x, enemy.y - self.y);
            if (distToEnemy < 420) {
              const em = getMuzzle(enemy.x, enemy.y, enemy.angle, walls);
              if (!em.clipped) {
                const maxD = 420;
                const edx = Math.cos(enemy.angle) * maxD;
                const edy = Math.sin(enemy.angle) * maxD;
                const er = fastRaySegment(em.x, em.y, edx, edy, BULLET_RADIUS + grid.wt * 0.5, walls);
                const tEnd = er.hit ? er.t : 1;
                dangerSeg = { x1: em.x, y1: em.y, x2: em.x + edx * tEnd, y2: em.y + edy * tEnd };
              }
            }
          }

          // 4. Navigation & Pathfinding
          let navTarget = { x: self.x, y: self.y };
          let pathDist = 9999;
          let directEnemyLOS = false;
          let distEnemy = 9999;

          if (enemy && enemy.alive) {
            distEnemy = Math.hypot(enemy.x - self.x, enemy.y - self.y);
            directEnemyLOS = fastHasLOS(self.x, self.y, enemy.x, enemy.y, BULLET_RADIUS, walls);
            const waypoints = helpers.findMazePath(maze, self.x, self.y, enemy.x, enemy.y);
            if (waypoints && waypoints.length > 0) {
              pathDist = 0;
              let px = self.x;
              let py = self.y;
              for (let i = 0; i < waypoints.length; i++) {
                pathDist += Math.hypot(waypoints[i].x - px, waypoints[i].y - py);
                px = waypoints[i].x;
                py = waypoints[i].y;
              }
              // String-pull furthest LOS waypoint with tank-clearance radius
              navTarget = waypoints[0];
              for (let i = waypoints.length - 1; i >= 1; i--) {
                if (fastHasLOS(self.x, self.y, waypoints[i].x, waypoints[i].y, TANK_RADIUS + 2.5, walls)) {
                  navTarget = waypoints[i];
                  break;
                }
              }
            } else {
              navTarget = { x: enemy.x, y: enemy.y };
              pathDist = distEnemy;
            }
          } else {
            // Grace survival mode: target current cell or open space away from walls
            let bestOpenScore = -1e9;
            for (let a = 0; a < 8; a++) {
              const ang = (a * TWO_PI) / 8;
              const rx = self.x + Math.cos(ang) * 90;
              const ry = self.y + Math.sin(ang) * 90;
              if (fastHasLOS(self.x, self.y, rx, ry, TANK_RADIUS + 2, walls)) {
                let bMin = 1e9;
                for (let bi = 0; bi < activeSims.length; bi++) {
                  const s = activeSims[bi];
                  const d = Math.hypot(s.x[Math.min(15, s.len)] - rx, s.y[Math.min(15, s.len)] - ry);
                  if (d < bMin) bMin = d;
                }
                if (bMin > bestOpenScore) {
                  bestOpenScore = bMin;
                  navTarget = { x: rx, y: ry };
                }
              }
            }
          }

          // 5. Aim Finder (Direct + Lead + 1-Bounce Mirror + 2-Bounce Sweep)
          let bestAim = null; // { angle, score, isKill, isSpeculative, bounces, dist }
          if (enemy && enemy.alive) {
            const candidateAngles = [];
            const baseDirect = Math.atan2(enemy.y - self.y, enemy.x - self.x);
            candidateAngles.push(baseDirect);

            // Lead angles (2-iteration time-of-flight solve)
            for (const leadFrac of [1.0, 0.55]) {
              let tEst = distEnemy / BULLET_SPEED;
              for (let it = 0; it < 2; it++) {
                const tickIdx = clamp(Math.round(tEst * 60 * leadFrac), 0, ROLL_H);
                const lx = ePredX[tickIdx];
                const ly = ePredY[tickIdx];
                tEst = Math.hypot(lx - self.x, ly - self.y) / BULLET_SPEED;
              }
              const tickIdx = clamp(Math.round(tEst * 60 * leadFrac), 0, ROLL_H);
              candidateAngles.push(Math.atan2(ePredY[tickIdx] - self.y, ePredX[tickIdx] - self.x));
            }

            // Mirror-image 1-bounce bank shots across nearby walls
            const bankPad = BULLET_RADIUS + grid.wt * 0.5;
            const midX = (self.x + enemy.x) * 0.5;
            const midY = (self.y + enemy.y) * 0.5;
            const leadMidTick = clamp(Math.round((distEnemy / BULLET_SPEED) * 60), 0, ROLL_H);
            const lex = ePredX[leadMidTick];
            const ley = ePredY[leadMidTick];

            for (let i = 0; i < walls.length; i++) {
              const w = walls[i];
              const wmx = (w.x1 + w.x2) * 0.5;
              const wmy = (w.y1 + w.y2) * 0.5;
              if (Math.abs(wmx - midX) > 300 || Math.abs(wmy - midY) > 300) continue;
              if (w.orientation === 'H') {
                const plane = self.y < w.y1 ? w.y1 - bankPad : w.y1 + bankPad;
                if ((self.y < plane && enemy.y < plane) || (self.y > plane && enemy.y > plane)) {
                  const ry = 2 * plane - enemy.y;
                  candidateAngles.push(Math.atan2(ry - self.y, enemy.x - self.x));
                  const lry = 2 * plane - ley;
                  candidateAngles.push(Math.atan2(lry - self.y, lex - self.x));
                }
              } else {
                const plane = self.x < w.x1 ? w.x1 - bankPad : w.x1 + bankPad;
                if ((self.x < plane && enemy.x < plane) || (self.x > plane && enemy.x > plane)) {
                  const rx = 2 * plane - enemy.x;
                  candidateAngles.push(Math.atan2(enemy.y - self.y, rx - self.x));
                  const lrx = 2 * plane - lex;
                  candidateAngles.push(Math.atan2(ley - self.y, lrx - self.x));
                }
              }
            }

            // Coarse 36-ray sweep for 2-bounce trick shots + near-miss refinement
            const nearMisses = [];
            for (let k = 0; k < 36; k++) {
              const a = -Math.PI + (k * TWO_PI) / 36;
              const m = getMuzzle(self.x, self.y, a, walls);
              if (m.clipped) continue;
              const tr = traceAimRay(m.x, m.y, a, 2, 650, walls, self.x, self.y, enemy.x, enemy.y, ePredX, ePredY, ROLL_H + 1);
              if (tr.hitEnemy && !tr.hitSelfEarly) {
                candidateAngles.push(a);
              } else if (!tr.hitSelfEarly && tr.minDist < 55) {
                nearMisses.push({ a, d: tr.minDist });
              }
            }

            nearMisses.sort((a, b) => a.d - b.d);
            const refineCount = Math.min(3, nearMisses.length);
            for (let i = 0; i < refineCount; i++) {
              let center = nearMisses[i].a;
              let bestD = nearMisses[i].d;
              for (const step of [0.087, 0.035, 0.012]) {
                for (const dir of [-1, 1]) {
                  const ta = normAngle(center + dir * step);
                  const m = getMuzzle(self.x, self.y, ta, walls);
                  if (m.clipped) continue;
                  const tr = traceAimRay(m.x, m.y, ta, 2, 650, walls, self.x, self.y, enemy.x, enemy.y, ePredX, ePredY, ROLL_H + 1);
                  if (tr.hitEnemy && !tr.hitSelfEarly) {
                    candidateAngles.push(ta);
                    bestD = 0;
                    center = ta;
                  } else if (!tr.hitSelfEarly && tr.minDist < bestD) {
                    bestD = tr.minDist;
                    center = ta;
                  }
                }
              }
              candidateAngles.push(center);
            }

            // Evaluate all collected unique angles
            candidateAngles.push(self.angle);
            let bestAimScore = -1e9;
            for (let i = 0; i < candidateAngles.length; i++) {
              const a = normAngle(candidateAngles[i]);
              const m = getMuzzle(self.x, self.y, a, walls);
              if (m.clipped) continue;
              const tr = traceAimRay(m.x, m.y, a, 2, 650, walls, self.x, self.y, enemy.x, enemy.y, ePredX, ePredY, ROLL_H + 1);
              if (tr.hitSelfEarly) continue;

              const turnNeeded = Math.abs(angDiff(self.angle, a));
              const turnTicks = turnNeeded / MAX_TURN_STEP;
              let sc = -1e9;
              let isKill = false;
              let isSpeculative = false;

              if (tr.hitEnemy) {
                const flightTicks = tr.hitEnemyDist / BULLET_SPEED * 60;
                if (tr.hitEnemyBounces === 0 && flightTicks <= 55) isKill = true;
                else if (tr.hitEnemyBounces === 1 && flightTicks <= 65) isKill = true;
                else if (tr.hitEnemyBounces === 2 && flightTicks <= 80) isKill = true;

                sc = 1000
                  - tr.hitEnemyBounces * 190
                  - tr.hitEnemyDist * 0.45
                  - turnTicks * 6.5
                  + (tr.hitEnemyType === 1 ? 25 : 0);
              } else if (tr.minDist < 42 && tr.minDistAlong < 420) {
                isSpeculative = true;
                sc = 220
                  - tr.minDist * 4.5
                  - tr.minDistBounces * 70
                  - tr.minDistAlong * 0.25
                  - turnTicks * 5.0;
              }

              if (sc > bestAimScore) {
                bestAimScore = sc;
                bestAim = {
                  angle: a,
                  score: sc,
                  isKill,
                  isSpeculative,
                  bounces: tr.hitEnemy ? tr.hitEnemyBounces : tr.minDistBounces,
                  dist: tr.hitEnemy ? tr.hitEnemyDist : tr.minDistAlong,
                };
              }
            }
          }

          // 6. Stuck detection
          if (posHistory.length >= 20 && prevMove !== 0) {
            const old = posHistory[0];
            const moved = Math.hypot(self.x - old.x, self.y - old.y);
            if (moved < 4.5 && unstuckTicks <= 0) {
              unstuckTicks = 18;
              const toNav = Math.atan2(navTarget.y - self.y, navTarget.x - self.x);
              unstuckTurn = angDiff(self.angle, toNav) >= 0 ? 1 : -1;
            }
          }
          if (unstuckTicks > 0) unstuckTicks--;

          // 7. Build Candidate Macro-Action Rollouts
          const navAngle = Math.atan2(navTarget.y - self.y, navTarget.x - self.x);
          const navTailAngle = normAngle(navAngle + Math.PI);
          const navDiff = Math.abs(angDiff(self.angle, navAngle));
          const aimAng = bestAim ? bestAim.angle : navAngle;

          // Modes: 0=nav_fwd, 1=nav_bwd, 2=aim_fwd, 3=aim_bwd, 4=aim_stop, 5=fixed_schedule
          const candidates = [
            { mode: 0, move0: 1, turn0: clamp(angDiff(self.angle, navAngle) / MAX_TURN_STEP, -1, 1) },
            { mode: 1, move0: -1, turn0: clamp(angDiff(self.angle, navTailAngle) / MAX_TURN_STEP, -1, 1) },
            { mode: 5, m1: 1, t1: 0, d1: ROLL_H, m2: 1, t2: 0 },
            { mode: 5, m1: 1, t1: -1, d1: 10, m2: 1, t2: 0 },
            { mode: 5, m1: 1, t1: 1, d1: 10, m2: 1, t2: 0 },
            { mode: 5, m1: 1, t1: -1, d1: 22, m2: 1, t2: 0 },
            { mode: 5, m1: 1, t1: 1, d1: 22, m2: 1, t2: 0 },
            { mode: 5, m1: 1, t1: -1, d1: 34, m2: 1, t2: 0 },
            { mode: 5, m1: 1, t1: 1, d1: 34, m2: 1, t2: 0 },
            { mode: 5, m1: -1, t1: 0, d1: ROLL_H, m2: -1, t2: 0 },
            { mode: 5, m1: -1, t1: -1, d1: 14, m2: -1, t2: 0 },
            { mode: 5, m1: -1, t1: 1, d1: 14, m2: -1, t2: 0 },
            { mode: 5, m1: -1, t1: -1, d1: 28, m2: -1, t2: 0 },
            { mode: 5, m1: -1, t1: 1, d1: 28, m2: -1, t2: 0 },
            { mode: 5, m1: 0, t1: 0, d1: ROLL_H, m2: 0, t2: 0 },
            { mode: 5, m1: 0, t1: -1, d1: 16, m2: 1, t2: 0 },
            { mode: 5, m1: 0, t1: 1, d1: 16, m2: 1, t2: 0 },
            { mode: 5, m1: -1, t1: 0, d1: 14, m2: 1, t2: -1, d2: 32, m3: 1, t3: 0 },
            { mode: 5, m1: -1, t1: 0, d1: 14, m2: 1, t2: 1, d2: 32, m3: 1, t3: 0 },
          ];

          if (bestAim) {
            const aTurn0 = clamp(angDiff(self.angle, aimAng) / MAX_TURN_STEP, -1, 1);
            candidates.push({ mode: 2, move0: 1, turn0: aTurn0 });
            candidates.push({ mode: 3, move0: -1, turn0: aTurn0 });
            candidates.push({ mode: 4, move0: 0, turn0: aTurn0 });
          }

          const anyCloseBullets = activeSims.length > 0;
          const timeAggression = state.time > 20 ? 1.35 : 1.0;

          let bestCand = null;
          let bestScore = -1e12;
          const tmpRollX = new Float64Array(ROLL_H + 1);
          const tmpRollY = new Float64Array(ROLL_H + 1);
          const bestRollX = new Float64Array(ROLL_H + 1);
          const bestRollY = new Float64Array(ROLL_H + 1);

          for (let ci = 0; ci < candidates.length; ci++) {
            const c = candidates[ci];
            let tx = self.x;
            let ty = self.y;
            let tang = self.angle;
            let move0 = 0;
            let turn0 = 0;
            let wallHits = 0;
            let score = 0;
            let died = false;
            let minClearance = 1e9;

            tmpRollX[0] = tx;
            tmpRollY[0] = ty;

            for (let t = 1; t <= ROLL_H; t++) {
              let mv = 0;
              let trn = 0;
              if (c.mode === 0) {
                mv = 1;
                trn = clamp(angDiff(tang, Math.atan2(navTarget.y - ty, navTarget.x - tx)) / MAX_TURN_STEP, -1, 1);
              } else if (c.mode === 1) {
                mv = -1;
                const tail = normAngle(Math.atan2(navTarget.y - ty, navTarget.x - tx) + Math.PI);
                trn = clamp(angDiff(tang, tail) / MAX_TURN_STEP, -1, 1);
              } else if (c.mode === 2) {
                mv = 1;
                trn = clamp(angDiff(tang, aimAng) / MAX_TURN_STEP, -1, 1);
              } else if (c.mode === 3) {
                mv = -1;
                trn = clamp(angDiff(tang, aimAng) / MAX_TURN_STEP, -1, 1);
              } else if (c.mode === 4) {
                mv = 0;
                trn = clamp(angDiff(tang, aimAng) / MAX_TURN_STEP, -1, 1);
              } else {
                if (t <= c.d1) {
                  mv = c.m1;
                  trn = c.t1;
                } else if (c.d2 && t <= c.d2) {
                  mv = c.m2;
                  trn = c.t2;
                } else {
                  mv = c.m3 !== undefined ? c.m3 : c.m2;
                  trn = c.t3 !== undefined ? c.t3 : c.t2;
                }
              }

              if (t === 1) {
                move0 = mv;
                turn0 = trn;
              }

              tang = normAngle(tang + trn * TURN_SPEED * DT);
              const spd = mv > 0 ? FORWARD_SPEED : mv < 0 ? -REVERSE_SPEED : 0;
              const nx = tx + Math.cos(tang) * spd * DT;
              const ny = ty + Math.sin(tang) * spd * DT;
              const res = fastResolveCircleWalls(nx, ny, TANK_RADIUS, walls);
              tx = res.x;
              ty = res.y;
              if (res.collided) wallHits++;

              // Resolve approximate tank-vs-tank overlap if enemy alive
              if (enemy && enemy.alive) {
                const ex = ePredX[t];
                const ey = ePredY[t];
                const edx = tx - ex;
                const edy = ty - ey;
                const ed = Math.hypot(edx, edy);
                const minD = TANK_RADIUS * 2;
                if (ed > 1e-6 && ed < minD) {
                  tx += (edx / ed) * (minD - ed) * 0.5;
                  ty += (edy / ed) * (minD - ed) * 0.5;
                }
              }

              tmpRollX[t] = tx;
              tmpRollY[t] = ty;

              // Bullet collision and clearance check
              for (let bi = 0; bi < activeSims.length; bi++) {
                const sim = activeSims[bi];
                if (t > sim.len || !sim.canHit[t]) continue;
                const bx0 = sim.x[t - 1];
                const by0 = sim.y[t - 1];
                const bx1 = sim.x[t];
                const by1 = sim.y[t];
                const hitR = TANK_RADIUS + sim.radius;

                if (segmentCircleHit(bx0, by0, bx1, by1, tx, ty, hitR) !== null) {
                  score -= 1000000 - t * 2500;
                  died = true;
                  break;
                }
                const d = Math.hypot(tx - bx1, ty - by1) - hitR;
                if (d < minClearance) minClearance = d;
                if (d < 15) {
                  const pen = (15 - d) / 15;
                  score -= 2200 * pen * pen * (1 / (1 + 0.04 * t));
                }
              }
              if (died) break;

              // Hypothetical enemy shot avoidance
              if (dangerSeg && t <= 36) {
                const dLine = Math.sqrt(distPointToSegSq(tx, ty, dangerSeg.x1, dangerSeg.y1, dangerSeg.x2, dangerSeg.y2));
                if (dLine < TANK_RADIUS + BULLET_RADIUS + 4) {
                  score -= (140 / (1 + 0.05 * t));
                }
              }
            }

            if (!died) {
              // Tactical positioning evaluation
              if (enemy && enemy.alive) {
                const endDistNav = Math.hypot(tx - navTarget.x, ty - navTarget.y);
                const startDistNav = Math.hypot(self.x - navTarget.x, self.y - navTarget.y);
                const navProgress = startDistNav - endDistNav;

                if (directEnemyLOS && distEnemy < 280) {
                  // Duel micro: keep ~165px spacing, strafe perpendicular, stay ready to aim
                  const endDistEnemy = Math.hypot(tx - ePredX[ROLL_H], ty - ePredY[ROLL_H]);
                  const optDist = 165;
                  score -= Math.abs(endDistEnemy - optDist) * 0.55;
                  if (endDistEnemy < 85) score -= (85 - endDistEnemy) * 2.5;

                  // Reward perpendicular movement relative to enemy
                  const toEnX = enemy.x - self.x;
                  const toEnY = enemy.y - self.y;
                  const toEnLen = Math.hypot(toEnX, toEnY) || 1;
                  const moveX = tx - self.x;
                  const moveY = ty - self.y;
                  const perpMove = Math.abs((moveX * -toEnY + moveY * toEnX) / toEnLen);
                  score += perpMove * 0.45;
                } else {
                  // Approach enemy along maze path
                  score += navProgress * 1.65 * timeAggression;
                  // Bonus for reaching line of sight to enemy
                  if (fastHasLOS(tx, ty, enemy.x, enemy.y, BULLET_RADIUS, walls)) {
                    score += 35 * timeAggression;
                  }
                }

                // Aiming alignment bonus if we have a good shot and can shoot soon
                if (bestAim && (self.canShoot || self.shootCooldown <= 0.1)) {
                  const endAimErr = Math.abs(angDiff(tang, bestAim.angle));
                  const startAimErr = Math.abs(angDiff(self.angle, bestAim.angle));
                  if (bestAim.isKill && startAimErr < 0.35) {
                    score += (0.35 - endAimErr) * 180;
                    if (c.mode === 2 || c.mode === 3 || c.mode === 4) score += 45;
                  }
                }

                // Prefer driving forward when path is far
                if (pathDist > 180 && navDiff < 1.8 && move0 > 0) score += 12;
              } else {
                // Grace survival: reward distance from walls & bullets
                score += Math.hypot(tx - navTarget.x, ty - navTarget.y) < 120 ? 30 : 0;
                if (anyCloseBullets) score += Math.min(minClearance, 40) * 3;
              }

              // Penalize wall scraping
              score -= wallHits * (anyCloseBullets ? 1.2 : 2.5);

              // Unstuck override preference
              if (unstuckTicks > 0 && move0 < 0 && Math.abs(turn0 - unstuckTurn) < 0.3) {
                score += 120;
              }

              // Mild hysteresis for smooth movement
              if (move0 === prevMove) score += 6;
              if (Math.abs(turn0 - prevTurn) < 0.25) score += 4;
            }

            if (score > bestScore) {
              bestScore = score;
              bestCand = { move0, turn0, died };
              bestRollX.set(tmpRollX);
              bestRollY.set(tmpRollY);
            }
          }

          let outMove = bestCand ? bestCand.move0 : 1;
          let outTurn = bestCand ? bestCand.turn0 : 0;

          // 8. Aim Snap & Exact Shot Verification
          let shouldShoot = false;
          if (enemy && enemy.alive && self.canShoot && bestAim) {
            const aimErr = angDiff(self.angle, bestAim.angle);
            const canSnapInOneTick = Math.abs(aimErr) <= MAX_TURN_STEP;

            // If we can snap directly onto bestAim in 1 tick and we aren't about to die from changing 1 tick of turn
            let testTurn = outTurn;
            if (canSnapInOneTick && (bestAim.isKill || (bestAim.isSpeculative && self.activeBullets <= 2))) {
              const snapTurn = clamp(aimErr / MAX_TURN_STEP, -1, 1);
              // Verify 1-tick snap doesn't compromise safety
              let snapSafe = true;
              if (activeSims.length > 0 && !bestCand.died) {
                const sAng = normAngle(self.angle + snapTurn * MAX_TURN_STEP);
                const spd = outMove > 0 ? FORWARD_SPEED : outMove < 0 ? -REVERSE_SPEED : 0;
                const r1 = fastResolveCircleWalls(self.x + Math.cos(sAng) * spd * DT, self.y + Math.sin(sAng) * spd * DT, TANK_RADIUS, walls);
                for (let bi = 0; bi < activeSims.length; bi++) {
                  const sim = activeSims[bi];
                  if (1 > sim.len || !sim.canHit[1]) continue;
                  if (segmentCircleHit(sim.x[0], sim.y[0], sim.x[1], sim.y[1], r1.x, r1.y, TANK_RADIUS + sim.radius + 3) !== null) {
                    snapSafe = false;
                    break;
                  }
                }
              }
              if (snapSafe) testTurn = snapTurn;
            }

            // Compute exact post-move, post-turn pose for THIS tick
            const postAng = normAngle(self.angle + testTurn * MAX_TURN_STEP);
            const postSpd = outMove > 0 ? FORWARD_SPEED : outMove < 0 ? -REVERSE_SPEED : 0;
            const postRes = fastResolveCircleWalls(
              self.x + Math.cos(postAng) * postSpd * DT,
              self.y + Math.sin(postAng) * postSpd * DT,
              TANK_RADIUS,
              walls
            );
            bestRollX[1] = postRes.x;
            bestRollY[1] = postRes.y;

            const ver = verifyShotExact(
              postRes.x, postRes.y, postAng,
              walls,
              bestRollX, bestRollY, ROLL_H + 1,
              ePredX, ePredY, ROLL_H + 1,
              enemy.x, enemy.y
            );

            if (ver.safe) {
              if (ver.hitEnemy) {
                // High-confidence hit! Reserve 5th bullet only for fast 0-1 bounce shots
                const okSlot = self.activeBullets < 4 || (ver.hitBounces <= 1 && ver.hitTicks <= 38);
                if (okSlot && ver.hitTicks <= 82) {
                  shouldShoot = true;
                  outTurn = testTurn;
                }
              } else if (self.activeBullets <= 1 && distEnemy < 380 && bestAim.isSpeculative) {
                // Check if our current post-turn angle is very close to the speculative bank shot
                if (Math.abs(angDiff(postAng, bestAim.angle)) < 0.08) {
                  shouldShoot = true;
                  outTurn = testTurn;
                }
              }
            }
          }

          if (!Number.isFinite(outTurn)) outTurn = 0;
          outTurn = clamp(outTurn, -1, 1);

          prevMove = outMove;
          prevTurn = outTurn;

          return {
            forward: outMove > 0,
            backward: outMove < 0,
            turnLeft: outTurn < -0.05,
            turnRight: outTurn > 0.05,
            turn: outTurn,
            shoot: shouldShoot,
          };
        } catch (_err) {
          return fallback;
        }
      },
    };
  },
};