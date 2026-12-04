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

const CONTACT_EPSILON = 1e-7;

function circleEntry(x, y, dx, dy, cx, cy, radius, limit) {
  const ox = x - cx, oy = y - cy;
  const a = dx * dx + dy * dy;
  const b = ox * dx + oy * dy;
  if (a === 0 || b >= 0) return null;
  const disc = b * b - a * (ox * ox + oy * oy - radius * radius);
  if (disc <= 0) return null;
  const t = (-b - Math.sqrt(disc)) / a;
  if (t < -CONTACT_EPSILON || t > limit) return null;
  const time = Math.max(0, t);
  return { t: time, nx: (ox + dx * time) / radius, ny: (oy + dy * time) / radius, depth: 0 };
}

export function resolveTankOverlaps(tanks, walls, wallThickness) {
  for (let pass = 0; pass < 6; pass++) {
    let separated = false;
    for (let i = 0; i < tanks.length; i++) {
      const a = tanks[i];
      if (!a.alive) continue;
      for (let j = i + 1; j < tanks.length; j++) {
        const b = tanks[j];
        if (!b.alive) continue;
        const dx = b.x - a.x, dy = b.y - a.y;
        const distance = Math.hypot(dx, dy);
        const overlap = a.radius + b.radius - distance;
        if (overlap <= 0.001) continue;
        const nx = distance > CONTACT_EPSILON ? dx / distance : 1;
        const ny = distance > CONTACT_EPSILON ? dy / distance : 0;
        const initial = overlap / 2;
        const apos = resolveCircleWalls(a.x - nx * initial, a.y - ny * initial, a.radius, walls, wallThickness);
        const apush = Math.min(overlap, Math.max(0, (a.x - apos.x) * nx + (a.y - apos.y) * ny));
        const bpos = resolveCircleWalls(b.x + nx * (overlap - apush), b.y + ny * (overlap - apush), b.radius, walls, wallThickness);
        const bpush = Math.max(0, (bpos.x - b.x) * nx + (bpos.y - b.y) * ny);
        const remaining = Math.max(0, overlap - apush - bpush);
        const afinal = resolveCircleWalls(apos.x - nx * remaining, apos.y - ny * remaining, a.radius, walls, wallThickness);
        a.x = afinal.x; a.y = afinal.y;
        b.x = bpos.x; b.y = bpos.y;
        separated = true;
      }
    }
    if (!separated) break;
  }
}

// An exact distance tie leaves the item available until one tank gets closer.
export function closestPowerupTank(tanks, powerup) {
  let closest = null, distance = Infinity;
  for (const tank of tanks) {
    if (!tank.alive || tank.weapon !== 'normal') continue;
    const d = distSq(tank.x, tank.y, powerup.x, powerup.y);
    if (d > (tank.radius + powerup.radius) ** 2) continue;
    if (d < distance - CONTACT_EPSILON) {
      closest = tank;
      distance = d;
    } else if (Math.abs(d - distance) <= CONTACT_EPSILON) {
      closest = null;
    }
  }
  return closest;
}

// Sweeps a circle against a wall with rounded caps. dx/dy is the full displacement.
export function sweepWall(x, y, dx, dy, wall, radius, limit = 1) {
  if (Math.max(x, x + dx * limit) < wall.x1 - radius ||
      Math.min(x, x + dx * limit) > wall.x2 + radius ||
      Math.max(y, y + dy * limit) < wall.y1 - radius ||
      Math.min(y, y + dy * limit) > wall.y2 + radius) return null;

  const horizontal = wall.orientation === 'H';
  const along = horizontal ? x : y;
  const across = horizontal ? y : x;
  const start = horizontal ? wall.x1 : wall.y1;
  const end = horizontal ? wall.x2 : wall.y2;
  const center = horizontal ? wall.y1 : wall.x1;
  const alongDelta = horizontal ? dx : dy;
  const acrossDelta = horizontal ? dy : dx;

  const cp = Math.max(start, Math.min(end, along));
  const da = along - cp, dc = across - center;
  const distanceSquared = da * da + dc * dc;
  if (distanceSquared < radius * radius) {
    const distance = Math.sqrt(distanceSquared);
    const na = distance ? da / distance : 0;
    const nc = distance ? dc / distance : (acrossDelta > 0 ? -1 : 1);
    if (alongDelta * na + acrossDelta * nc >= 0) return null;
    return { t: 0, nx: horizontal ? na : nc, ny: horizontal ? nc : na, depth: radius - distance };
  }

  let hit = null;
  if (acrossDelta !== 0) {
    const normal = acrossDelta > 0 ? -1 : 1;
    const t = (center + normal * radius - across) / acrossDelta;
    const contact = along + alongDelta * t;
    if (t >= -CONTACT_EPSILON && t <= limit && contact >= start && contact <= end) {
      hit = { t: Math.max(0, t), nx: horizontal ? 0 : normal, ny: horizontal ? normal : 0, depth: 0 };
    }
  }
  const firstCap = circleEntry(x, y, dx, dy, wall.x1, wall.y1, radius, hit?.t ?? limit);
  if (firstCap && (!hit || firstCap.t < hit.t)) hit = firstCap;
  const secondCap = circleEntry(x, y, dx, dy, wall.x2, wall.y2, radius, hit?.t ?? limit);
  if (secondCap && (!hit || secondCap.t < hit.t)) hit = secondCap;
  return hit;
}

// Invokes the visitor for each visible leg, before any wall reflection at its end.
export function stepBulletPhysics(bullet, dt, walls, wallThickness, options = {}) {
  const { visitSegment, findWall, wallMode = 'reflect', bounceSpeedMul = 1,
    bulletMinSpeed = 0, bulletMaxSpeed = Infinity } = options;
  let remaining = dt;
  const radius = (bullet.radius ?? bullet.r) + wallThickness * 0.5;
  let bounced = 0;

  for (let iter = 0; iter < 8 && remaining > 1e-8; iter++) {
    if (bullet.phaseWall) {
      const { x, y } = closestPointOnSegment(bullet.x, bullet.y,
        bullet.phaseWall.x1, bullet.phaseWall.y1, bullet.phaseWall.x2, bullet.phaseWall.y2);
      if (distSq(bullet.x, bullet.y, x, y) > (radius + CONTACT_EPSILON) ** 2) delete bullet.phaseWall;
    }
    const dx = bullet.vx * remaining, dy = bullet.vy * remaining;
    let best = null, wallHit = null;
    if (findWall) {
      best = findWall(bullet.x, bullet.y, dx, dy, radius);
    } else {
      for (const wall of walls) {
        if (wall === bullet.phaseWall) continue;
        const hit = sweepWall(bullet.x, bullet.y, dx, dy, wall, radius, best?.t ?? 1);
        if (hit && (!best || hit.t < best.t)) {
          best = hit;
          wallHit = wall;
        }
      }
    }

    const t = best?.t ?? 1;
    const x = bullet.x + dx * t, y = bullet.y + dy * t;
    const stop = visitSegment?.(bullet.x, bullet.y, x, y, best !== null);
    if (stop !== null && stop !== undefined) {
      bullet.x += dx * t * stop;
      bullet.y += dy * t * stop;
      break;
    }
    bullet.x = x;
    bullet.y = y;
    if (!best) break;

    remaining *= 1 - t;
    if (wallMode === 'absorb') {
      bullet.absorbed = true;
      break;
    }
    if (wallMode === 'phase1' && !bullet.phasedWall) {
      bullet.phasedWall = true;
      bullet.phaseWall = wallHit;
      continue;
    }
    const retreat = best.depth + 0.0001;
    bullet.x += best.nx * retreat;
    bullet.y += best.ny * retreat;
    const dot = bullet.vx * best.nx + bullet.vy * best.ny;
    bullet.vx -= 2 * dot * best.nx;
    bullet.vy -= 2 * dot * best.ny;
    if (bounceSpeedMul !== 1) {
      const speed = Math.hypot(bullet.vx, bullet.vy);
      if (speed > 0) {
        const scale = Math.max(bulletMinSpeed, Math.min(bulletMaxSpeed, speed * bounceSpeedMul)) / speed;
        bullet.vx *= scale;
        bullet.vy *= scale;
      }
    }
    bullet.bounces++;
    bounced++;
  }
  return bounced;
}

export function trackTankImpact(tanks, bullet, selfSafeTime) {
  const hits = [];
  function visitSegment(x1, y1, x2, y2, endsAtWall) {
    let first = Infinity;
    for (const tank of tanks) {
      if (!tank.alive ||
          (tank.id === bullet.owner && bullet.age < selfSafeTime && bullet.bounces === 0)) continue;
      const hit = segmentCircleHit(x1, y1, x2, y2, tank.x, tank.y, tank.radius + bullet.radius);
      if (hit === null || (endsAtWall && hit >= 1 - CONTACT_EPSILON)) continue;
      if (hit < first - CONTACT_EPSILON) {
        first = hit;
        hits.length = 0;
      }
      if (Math.abs(hit - first) <= CONTACT_EPSILON) hits.push(tank);
    }
    return hits.length ? first : null;
  }
  return { visitSegment, hits };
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
  const findWall = options.findWall;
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
    let wallHit = null;
    if (findWall) {
      wallHit = findWall(x, y, dx, dy, pad);
    } else {
      for (let i = 0; i < maze.walls.length; i++) {
        const hit = sweepWall(x, y, dx, dy, maze.walls[i], pad, wallHit?.t ?? 1);
        if (hit && (!wallHit || hit.t < wallHit.t)) wallHit = hit;
      }
    }

    const wallT = wallHit ? wallHit.t : 1;
    const segEndX = x + dx * wallT;
    const segEndY = y + dy * wallT;

    // Check target hits before wall hit
    let targetHit = null;
    const ties = options.allTargetTies ? [] : null;
    for (const tgt of targets) {
      if (tgt.ignoreFirstBounce && bounces === 0) continue;
      const hitT = segmentCircleHit(x, y, segEndX, segEndY, tgt.x, tgt.y, tgt.radius + bulletRadius);
      if (hitT !== null && (!wallHit || hitT < 1 - CONTACT_EPSILON)) {
        const hitDist = traveled + hitT * rem * wallT;
        if (tgt.ignoreWithinDist && hitDist < tgt.ignoreWithinDist) continue;
        if (!targetHit || hitT < targetHit.t - CONTACT_EPSILON) {
          targetHit = {
            t: hitT,
            id: tgt.id,
            x: x + (segEndX - x) * hitT,
            y: y + (segEndY - y) * hitT,
            dist: hitDist,
            bounces,
          };
          if (ties) ties.length = 0;
        }
        if (ties && Math.abs(hitT - targetHit.t) <= CONTACT_EPSILON) ties.push(tgt.id);
      }
    }

    if (targetHit) {
      points.push({ x: targetHit.x, y: targetHit.y });
      return { hitTarget: targetHit, targetIds: ties, points, bounces, totalDist: targetHit.dist };
    }

    points.push({ x: segEndX, y: segEndY });
    traveled += rem * wallT;
    if (!wallHit) break;

    const retreat = wallHit.depth + 0.0001;
    x = segEndX + wallHit.nx * retreat;
    y = segEndY + wallHit.ny * retreat;
    const dot = vx * wallHit.nx + vy * wallHit.ny;
    vx -= 2 * dot * wallHit.nx;
    vy -= 2 * dot * wallHit.ny;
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

export function getMuzzlePosition(maze, tank, barrelLength, projectileRadius, findWall) {
  // Keep the projectile center outside its expanded wall boundary. The
  // line-of-sight helper allows a one-pixel tolerance at the endpoint.
  const clearance = 0.01;
  const wallDistance = traceRay(maze, tank.x, tank.y, tank.angle, {
    maxDist: barrelLength + clearance,
    maxBounces: 0,
    bulletRadius: projectileRadius,
    findWall,
  }).totalDist;
  const distance = wallDistance > barrelLength ? barrelLength
    : Math.min(tank.radius * 0.6, Math.max(0, wallDistance - clearance));
  return { x: tank.x + Math.cos(tank.angle) * distance, y: tank.y + Math.sin(tank.angle) * distance };
}
