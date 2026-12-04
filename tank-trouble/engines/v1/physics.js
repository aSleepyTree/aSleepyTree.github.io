// Exact 2D geometry, circle-wall collision, swept bullet reflection, raycasting, and BFS pathfinding.

import { cellCenter, worldToCell } from './maze.js';

export function normalizeAngle(a) {
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}

export function angleDiff(from, to) {
  return normalizeAngle(to - from);
}

export function distSq(x1, y1, x2, y2) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  return dx * dx + dy * dy;
}

export function dist(x1, y1, x2, y2) {
  return Math.hypot(x2 - x1, y2 - y1);
}

export function closestPointOnSegment(px, py, x1, y1, x2, y2) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const lenSq = dx * dx + dy * dy;
  if (lenSq < 1e-9) return { x: x1, y: y1, t: 0 };
  const t = Math.max(0, Math.min(1, ((px - x1) * dx + (py - y1) * dy) / lenSq));
  return { x: x1 + t * dx, y: y1 + t * dy, t };
}

// Resolves a moving circle against all thick wall segments cleanly (allows smooth wall sliding).
export function resolveCircleWalls(x, y, radius, walls, wallThickness) {
  const minDist = radius + wallThickness * 0.5;
  let cx = x;
  let cy = y;
  let collided = false;

  for (let pass = 0; pass < 3; pass++) {
    let any = false;
    for (let i = 0; i < walls.length; i++) {
      const w = walls[i];
      const cp = closestPointOnSegment(cx, cy, w.x1, w.y1, w.x2, w.y2);
      const dx = cx - cp.x;
      const dy = cy - cp.y;
      const d = Math.hypot(dx, dy);
      if (d < minDist) {
        collided = true;
        any = true;
        if (d > 1e-6) {
          const push = minDist - d;
          cx += (dx / d) * push;
          cy += (dy / d) * push;
        } else {
          // Exact center on wall: push perpendicular
          if (w.orientation === 'H') cy += minDist;
          else cx += minDist;
        }
      }
    }
    if (!any) break;
  }
  return { x: cx, y: cy, collided };
}

// Fast axis-aligned wall-segment intersection (exact slab test specialized for H/V segments).
function intersectRayExpandedSegment(ox, oy, dx, dy, invDx, invDy, w, pad) {
  let minX, maxX, minY, maxY;
  if (w.orientation === 'H') {
    minX = w.x1 - pad; maxX = w.x2 + pad;
    minY = w.y1 - pad; maxY = w.y1 + pad;
  } else {
    minX = w.x1 - pad; maxX = w.x1 + pad;
    minY = w.y1 - pad; maxY = w.y2 + pad;
  }
  // Quick directional reject before division
  if (dx >= 0 ? (ox > maxX || ox + dx < minX) : (ox < minX || ox + dx > maxX)) return null;
  if (dy >= 0 ? (oy > maxY || oy + dy < minY) : (oy < minY || oy + dy > maxY)) return null;

  let tMin = 0;
  let tMax = 1;
  let hitNormalX = 0;
  let hitNormalY = 0;

  if (invDx === 0) {
    if (ox < minX || ox > maxX) return null;
  } else {
    let t1 = (minX - ox) * invDx;
    let t2 = (maxX - ox) * invDx;
    let nx = -1;
    if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; nx = 1; }
    if (t1 > tMin) { tMin = t1; hitNormalX = nx; hitNormalY = 0; }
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
    if (t1 > tMin) { tMin = t1; hitNormalX = 0; hitNormalY = ny; }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return null;
  }

  if (tMin <= 1e-7 || tMin > 1) return null;
  if (dx * hitNormalX + dy * hitNormalY >= 0) return null;
  return { t: tMin, nx: hitNormalX, ny: hitNormalY };
}

// Advances a bullet with swept exact wall reflections over dt seconds.
export function stepBulletPhysics(bullet, dt, walls, wallThickness) {
  let remDt = dt;
  const pad = bullet.radius + wallThickness * 0.5;
  let bounced = 0;

  for (let iter = 0; iter < 5 && remDt > 1e-6; iter++) {
    const dx = bullet.vx * remDt;
    const dy = bullet.vy * remDt;
    const invDx = Math.abs(dx) < 1e-9 ? 0 : 1 / dx;
    const invDy = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;
    let best = null;

    for (let i = 0; i < walls.length; i++) {
      const hit = intersectRayExpandedSegment(bullet.x, bullet.y, dx, dy, invDx, invDy, walls[i], pad);
      if (hit && (!best || hit.t < best.t)) {
        best = hit;
      }
    }

    if (!best) {
      bullet.x += dx;
      bullet.y += dy;
      break;
    }

    const eps = 1e-4;
    bullet.x += dx * Math.max(0, best.t - eps);
    bullet.y += dy * Math.max(0, best.t - eps);
    if (best.nx !== 0) bullet.vx = -bullet.vx;
    if (best.ny !== 0) bullet.vy = -bullet.vy;
    bullet.bounces += 1;
    bounced += 1;
    remDt *= Math.max(0, 1 - best.t);
  }
  return bounced;
}

// Segment vs Circle intersection returning earliest t in [0, 1] or null.
export function segmentCircleHit(x1, y1, x2, y2, cx, cy, r) {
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
  if (t2 < 0 || t1 > 1) return null;
  return t1 > 0 ? t1 : 0;
}

// Multi-bounce raycast used by Laser weapon AND bots calculating ricochet shots.
export function traceRay(maze, startX, startY, angle, options = {}) {
  const maxDist = options.maxDist ?? 1200;
  const maxBounces = options.maxBounces ?? 3;
  const bulletRadius = options.bulletRadius ?? 3.5;
  const targets = options.targets ?? []; // [{ id, x, y, radius, ignoreFirstDist }]
  const pad = bulletRadius + maze.wallThickness * 0.5;

  let x = startX;
  let y = startY;
  let vx = Math.cos(angle);
  let vy = Math.sin(angle);
  let traveled = 0;
  let bounces = 0;
  const points = [{ x, y }];

  for (let seg = 0; seg <= maxBounces && traveled < maxDist; seg++) {
    const rem = maxDist - traveled;
    const dx = vx * rem;
    const dy = vy * rem;
    const invDx = Math.abs(dx) < 1e-9 ? 0 : 1 / dx;
    const invDy = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;

    let wallHit = null;
    for (let i = 0; i < maze.walls.length; i++) {
      const hit = intersectRayExpandedSegment(x, y, dx, dy, invDx, invDy, maze.walls[i], pad);
      if (hit && (!wallHit || hit.t < wallHit.t)) wallHit = hit;
    }

    const wallT = wallHit ? wallHit.t : 1;
    const segEndX = x + dx * wallT;
    const segEndY = y + dy * wallT;

    // Check target hits before wall hit
    let targetHit = null;
    for (const tgt of targets) {
      if (tgt.ignoreFirstBounce && bounces === 0) continue;
      const hitT = segmentCircleHit(x, y, segEndX, segEndY, tgt.x, tgt.y, tgt.radius + bulletRadius);
      if (hitT !== null) {
        const hitDist = traveled + hitT * rem * wallT;
        if (tgt.ignoreWithinDist && hitDist < tgt.ignoreWithinDist) continue;
        if (!targetHit || hitT < targetHit.t) {
          targetHit = {
            t: hitT,
            id: tgt.id,
            x: x + (segEndX - x) * hitT,
            y: y + (segEndY - y) * hitT,
            dist: hitDist,
            bounces,
          };
        }
      }
    }

    if (targetHit) {
      points.push({ x: targetHit.x, y: targetHit.y });
      return { hitTarget: targetHit, points, bounces, totalDist: targetHit.dist };
    }

    points.push({ x: segEndX, y: segEndY });
    traveled += rem * wallT;
    if (!wallHit) break;

    x = x + dx * Math.max(0, wallHit.t - 1e-4);
    y = y + dy * Math.max(0, wallHit.t - 1e-4);
    if (wallHit.nx !== 0) vx = -vx;
    if (wallHit.ny !== 0) vy = -vy;
    bounces += 1;
  }

  return { hitTarget: null, points, bounces, totalDist: traveled };
}

// Fast BFS shortest path over maze cells, returning world-space waypoints.
export function findMazePath(maze, startX, startY, targetX, targetY) {
  const s = worldToCell(maze, startX, startY);
  const t = worldToCell(maze, targetX, targetY);
  if (s.c === t.c && s.r === t.r) {
    return [{ x: targetX, y: targetY }];
  }

  const key = (c, r) => r * maze.cols + c;
  const visited = new Uint8Array(maze.cols * maze.rows);
  const parent = new Int32Array(maze.cols * maze.rows).fill(-1);
  const queue = [key(s.c, s.r)];
  visited[key(s.c, s.r)] = 1;
  const targetK = key(t.c, t.r);

  const dirs = [
    ['N', 0, -1],
    ['E', 1, 0],
    ['S', 0, 1],
    ['W', -1, 0],
  ];

  let found = false;
  for (let head = 0; head < queue.length; head++) {
    const cur = queue[head];
    if (cur === targetK) {
      found = true;
      break;
    }
    const r = Math.floor(cur / maze.cols);
    const c = cur % maze.cols;
    const cell = maze.cells[r][c];
    for (const [dir, dc, dr] of dirs) {
      if (cell[dir]) continue;
      const nc = c + dc;
      const nr = r + dr;
      if (nc < 0 || nc >= maze.cols || nr < 0 || nr >= maze.rows) continue;
      const nk = key(nc, nr);
      if (!visited[nk]) {
        visited[nk] = 1;
        parent[nk] = cur;
        queue.push(nk);
      }
    }
  }

  if (!found) return [{ x: targetX, y: targetY }];

  const waypoints = [];
  let cur = targetK;
  while (cur !== -1 && cur !== key(s.c, s.r)) {
    const r = Math.floor(cur / maze.cols);
    const c = cur % maze.cols;
    waypoints.push(cellCenter(maze, c, r));
    cur = parent[cur];
  }
  waypoints.reverse();
  if (waypoints.length > 0) {
    waypoints[waypoints.length - 1] = { x: targetX, y: targetY };
  }
  return waypoints;
}

export function hasLineOfSight(maze, x1, y1, x2, y2, radius = 3.5) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const d = Math.hypot(dx, dy);
  if (d < 1e-6) return true;
  const res = traceRay(maze, x1, y1, Math.atan2(dy, dx), {
    maxDist: d,
    maxBounces: 0,
    bulletRadius: radius,
  });
  return res.totalDist >= d - 1;
}

export function getMuzzlePosition(maze, tank, barrelLength, projectileRadius) {
  // Keep the projectile center outside its expanded wall boundary. The
  // line-of-sight helper allows a one-pixel tolerance at the endpoint.
  const clearance = 0.01;
  const wallDistance = traceRay(maze, tank.x, tank.y, tank.angle, {
    maxDist: barrelLength + clearance,
    maxBounces: 0,
    bulletRadius: projectileRadius,
  }).totalDist;
  const distance = wallDistance > barrelLength ? barrelLength
    : Math.min(tank.radius * 0.6, Math.max(0, wallDistance - clearance));
  return { x: tank.x + Math.cos(tank.angle) * distance, y: tank.y + Math.sin(tank.angle) * distance };
}
