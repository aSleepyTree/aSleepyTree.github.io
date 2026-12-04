// Exact deterministic V1 physics mirror for Test-Time Compute Scaling search.
// Pure geometry & kinematics (zero heuristics, zero strategy weights).

export const PI = Math.PI;
export const TWO_PI = Math.PI * 2;
export const HALF_PI = Math.PI * 0.5;

export const V1_CFG = {
  dt: 1 / 60,
  tankRadius: 13,
  turretLength: 18,
  forwardSpeed: 135,
  reverseSpeed: 95,
  turnSpeed: 3.3,
  bulletSpeed: 245,
  bulletRadius: 3.5,
  bulletLifetime: 8.5,
  maxActiveBullets: 5,
  shootCooldown: 0.16,
  selfSafeTime: 0.14,
};

export const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);
export const norm = (a) => {
  a = (a + PI) % TWO_PI;
  return a < 0 ? a + PI : a - PI;
};
export const angleDiff = (from, to) => norm(to - from);
export const sq = (v) => v * v;

// Both engines increment absolute age before comparing it to the lifetime.
// Repeated subtraction from remainingLife can disagree on the final frame.
export function liveBulletTicks60(age, remainingLife, limit) {
  const dt = 1 / 60;
  if (remainingLife > (limit + 1) * dt) return limit;
  const maxLife = age + remainingLife;
  let ticks = 0;
  while (ticks < limit) {
    age += dt;
    if (age >= maxLife) break;
    ticks++;
  }
  return ticks;
}

// Only tank waypoints use this clearance. Projectile LOS keeps its own radius.
export function tankWaypointClear(world, sx, sy, tx, ty, tankRadius, navPad = world.tankNavClearance) {
  if (navPad == null) return world.los(sx, sy, tx, ty, tankRadius + 0.5);
  return world.los(sx, sy, tx, ty, navPad) && world.los(tx, ty, sx, sy, navPad);
}

export function pointSegDistSq(px, py, x1, y1, x2, y2) {
  const dx = x2 - x1, dy = y2 - y1, len2 = dx * dx + dy * dy;
  if (len2 < 1e-9) return sq(px - x1) + sq(py - y1);
  const t = clamp(((px - x1) * dx + (py - y1) * dy) / len2, 0, 1);
  return sq(px - (x1 + t * dx)) + sq(py - (y1 + t * dy));
}

// The shot origin is already at the shooter's post-movement position. The
// enemy can still translate and both tanks can separate before impact.
export function firstTickTargetRadiusSq(sx, sy, enemy, bulletRadius, cfg) {
  const step = cfg.forwardSpeed * cfg.dt;
  const separation = Math.hypot(sx - enemy.x, sy - enemy.y);
  const push = Math.max(0, cfg.tankRadius + enemy.radius - separation + step) / 2;
  const radius = enemy.radius + bulletRadius - step - push;
  return radius > 0 ? radius * radius : -1;
}

// Bound when this round must have hit a live target under every legal movement.
function movementImpact(world, sx, sy, enemy, flight, cfg) {
  const { x1, y1, x2, y2, bounces, r } = flight;
  const hitR = enemy.radius + r, pad = enemy.radius + world.half;
  const maxStep = cfg.forwardSpeed * cfg.dt;
  const separation = Math.hypot(sx - enemy.x, sy - enemy.y);
  let speed = cfg.tankAccel && Number.isFinite(enemy.speed) ? Math.abs(enemy.speed) : cfg.forwardSpeed;
  let omega = cfg.turnAccel && Number.isFinite(enemy.omega) ? Math.abs(enemy.omega) : cfg.turnSpeed;
  const knownHeading = Number.isFinite(enemy.angle);
  const toX = knownHeading ? Math.acos(Math.abs(Math.cos(enemy.angle))) : 0;
  const toY = knownHeading ? Math.acos(Math.abs(Math.sin(enemy.angle))) : 0;
  let travel = 0, turn = 0, xReach = 0, yReach = 0;
  for (let i = 0; i < flight.n && !bounces[i]; i++) {
    // Braking can reverse the sign. A speed envelope covers every heading,
    // including a turn into or away from the shot followed by a hard brake.
    if (cfg.tankAccel) speed = Math.min(cfg.forwardSpeed, speed + Math.max(cfg.tankAccel, cfg.tankBrake) * cfg.dt);
    if (cfg.turnAccel) omega = Math.min(cfg.turnSpeed, omega + cfg.turnAccel * cfg.dt);
    turn += omega * cfg.dt;
    const step = speed * cfg.dt;
    travel += step;
    xReach += step * Math.cos(Math.max(0, toX - turn));
    yReach += step * Math.cos(Math.max(0, toY - turn));
    if (travel > hitR + Math.hypot(x2[i] - x1[i], y2[i] - y1[i]) / 2) break;
    const gap = separation - i * maxStep - travel;
    if (i && gap <= cfg.tankRadius + enemy.radius) break;
    const push = Math.max(0, cfg.tankRadius + enemy.radius - gap) / 2;
    const safeR = hitR - push, diskR = safeR - travel;
    const distAt = (x, y) => pointSegDistSq(x, y, x1[i], y1[i], x2[i], y2[i]);
    if (!(diskR > 0 && distAt(enemy.x, enemy.y) <= diskR * diskR)) {
      // The swept hit region is convex. Bounding the four corners bounds every
      // heading (and either throttle sign) in the reachable Cartesian rectangle.
      if (safeR <= 0 || Math.max(
        distAt(enemy.x - xReach, enemy.y - yReach), distAt(enemy.x - xReach, enemy.y + yReach),
        distAt(enemy.x + xReach, enemy.y - yReach), distAt(enemy.x + xReach, enemy.y + yReach),
      ) > safeR * safeR) continue;
    }
    // On a flat face, wall resolution clamps only the normal component.
    // A reachable rounded corner or pre-existing penetration needs its own proof.
    const planarAt = (w, x, y, radius, reach) => pointSegDistSq(x, y, w.x1, w.y1, w.x2, w.y2) >= radius * radius &&
      Math.min(sq(x - w.x1) + sq(y - w.y1), sq(x - w.x2) + sq(y - w.y2)) > sq(radius + reach);
    const planar = world.mazeRef.walls.every(w => planarAt(w, enemy.x, enemy.y, pad, travel) &&
      (i === 0 || planarAt(w, sx, sy, cfg.tankRadius + world.half, i * maxStep)));
    if (planar) return i;
    break;
  }

  // For a straight shot into a three-sided corridor, the target can move along
  // the corridor or brake at the back wall. To pass behind the shot it must cross
  // the ray, within the lateral clearance of the two continuous side walls.
  if (!flight.n) return Infinity;
  const dx = x2[0] - x1[0], dy = y2[0] - y1[0];
  if (Math.min(Math.abs(dx), Math.abs(dy)) > 1e-12 || Math.hypot(dx, dy) <= maxStep) return Infinity;
  const horizontal = Math.abs(dx) > Math.abs(dy);
  const sign = Math.sign(horizontal ? dx : dy);
  const along = horizontal ? 'x' : 'y', across = horizontal ? 'y' : 'x';
  const muzzle = sign * (horizontal ? x1[0] : y1[0]), ray = horizontal ? y1[0] : x1[0];
  const shooter = sign * (horizontal ? sx : sy), target = sign * enemy[along];
  if (target <= muzzle) return Infinity;
  let low = -Infinity, high = Infinity, endLow = -Infinity, endHigh = -Infinity;
  const walls = world.mazeRef.walls, side = horizontal ? 'H' : 'V';
  for (const w of walls) {
    if (w.orientation !== side) continue;
    const a = sign * w[along + '1'], b = sign * w[along + '2'];
    if (Math.min(a, b) > shooter - pad - maxStep || Math.max(a, b) < target) continue;
    const edge = w[across + '1'];
    if (edge <= ray && edge > low) { low = edge; endLow = Math.max(a, b); }
    if (edge >= ray && edge < high) { high = edge; endHigh = Math.max(a, b); }
  }
  const lateral = Math.max(ray - (low + pad), high - pad - ray);
  const shooterSide = horizontal ? sy : sx, shooterPad = cfg.tankRadius + world.half;
  if (low + pad > high - pad || enemy[across] < low + pad || enemy[across] > high - pad ||
      shooterSide < low + shooterPad || shooterSide > high - shooterPad ||
      lateral * lateral + maxStep * maxStep >= hitR * hitR) return Infinity;
  let back = Infinity;
  for (const w of walls) {
    if (w.orientation === side) continue;
    const at = sign * w[along + '1'];
    const a = w[across + '1'], b = w[across + '2'];
    if (at >= target + pad - 1e-9 && Math.min(a, b) <= low && Math.max(a, b) >= high) back = Math.min(back, at);
  }
  if (!Number.isFinite(back) || back > Math.min(endLow, endHigh)) return Infinity;
  // Interior wall ends could push a tank into the lane from an oblique direction.
  for (const w of walls) {
    const a = sign * w[along + '1'], b = sign * w[along + '2'];
    const c = w[across + '1'], d = w[across + '2'];
    if (Math.max(a, b) > shooter - pad - maxStep && Math.min(a, b) < back &&
        Math.max(c, d) > low && Math.min(c, d) < high) return Infinity;
  }
  for (let i = 0; i < flight.n && !bounces[i]; i++) {
    const prev = sign * (horizontal ? x1[i] : y1[i]), next = sign * (horizontal ? x2[i] : y2[i]);
    // Before the first crossing, the target was in front of the preceding
    // endpoint. Exclude tank separation and allow one full step across that point.
    const nearest = Math.max(target - i * maxStep, prev) - maxStep;
    if (nearest - (shooter + i * maxStep) <= cfg.tankRadius + enemy.radius) return Infinity;
    if (next >= back - pad) return i;
  }
  return Infinity;
}

// A target aiming into a wall can disappear through its own newly fired round.
// Bound the outbound path of every legal launch before our impact. A possible
// bounce drops the live-target credit; the caller still checks the missed shot.
function canShootIntoWall(world, sx, sy, enemy, cfg, rounds, impact, oldestFirst) {
  const firstWinsTie = enemy.id == null || enemy.id === (oldestFirst ? 'red' : 'green');
  const firstDeadline = impact + Number(firstWinsTie), laterDeadline = impact + Number(!oldestFirst);
  // A laser resolves in the tank action phase, before ordinary projectiles.
  const special = enemy.weapon && enemy.weapon !== 'normal';
  const last = special ? impact + 1 : Math.max(firstDeadline, laterDeadline >= 2 ? laterDeadline : 0);
  if (!last) return false;
  const { dt, forwardSpeed, bulletSpeed, bulletRadius } = cfg;
  let ready = Math.max(1, Math.ceil((enemy.shootCooldown || 0) / dt - 1e-9));
  for (const b of rounds) {
    if (enemy.id != null && b.owner === enemy.id && b.kind === 'normal' && Number.isFinite(b.age))
      ready = Math.max(ready, Math.ceil((cfg.shootCooldown - b.age) / dt - 1e-9) + 1);
  }
  if (ready > last) return false;
  if (special) return true;
  const step = forwardSpeed * dt;
  const gap = Math.hypot(sx - enemy.x, sy - enemy.y);
  // d bounds the target's travel; pair separation also moves it if the
  // shooter can close the initial separation before this tick.
  const reach = (d,t) => d + Math.max(0, cfg.tankRadius + enemy.radius + (t-1)*step + d - gap)/2;
  const speed0 = cfg.tankAccel && Number.isFinite(enemy.speed) ? Math.abs(enemy.speed) : forwardSpeed;
  const accel = cfg.tankAccel ? Math.max(cfg.tankAccel,cfg.tankBrake) : 0;
  const travelAt = t => Math.min(t * step, t * speed0 * dt + t * (t+1) / 2 * accel * dt * dt);
  const omega0 = cfg.turnAccel && Number.isFinite(enemy.omega) ? Math.abs(enemy.omega) : cfg.turnSpeed;
  // Shots are spawned before this tick's bullet collisions/expirations. A
  // full magazine whose rounds cannot disappear through last-1 blocks all launches.
  if (rounds.length >= cfg.maxActiveBullets && enemy.id != null) {
    const t = last - 1, tankReach = reach(t * step,t);
    let retained = 0;
    for (const b of rounds) {
      if (b.owner !== enemy.id || b.kind !== 'normal' || (b.remainingLife ?? (b.maxLife-b.age)) <= t * dt + 1e-9) continue;
      const r = t * dt * Math.hypot(b.vx,b.vy) + tankReach + b.radius;
      if (Math.hypot(b.x-sx,b.y-sy) > r + cfg.tankRadius && Math.hypot(b.x-enemy.x,b.y-enemy.y) > r + enemy.radius)
        retained++;
    }
    if (retained >= cfg.maxActiveBullets) return false;
  }
  const muzzle = cfg.turretLength + 2, shortMuzzle = enemy.radius * 0.6;
  const cos = Math.cos(enemy.angle || 0), sin = Math.sin(enemy.angle || 0);
  const wallPad = world.half + bulletRadius;
  for (let launch = ready; launch <= last; launch++) {
    const deadline = launch === 1 ? firstDeadline : laterDeadline;
    if (launch > deadline) continue;
    const dist = bulletSpeed * dt * (deadline - launch + 1), end = muzzle + dist;
    const turn = Number.isFinite(enemy.angle) ? Math.min(PI, launch * cfg.turnSpeed * dt,
      launch * omega0 * dt + launch * (launch+1) / 2 * (cfg.turnAccel || 0) * dt * dt) : PI;
    const travel = reach(travelAt(launch),launch);
    // Every possible centerline is within this distance of the original line
    // segment, including either engine muzzle offset and all legal turns.
    const pad = travel + 2 * end * Math.sin(turn / 2) + wallPad;
    const x1 = enemy.x + cos * shortMuzzle, x2 = enemy.x + cos * end;
    const y1 = enemy.y + sin * shortMuzzle, y2 = enemy.y + sin * end;
    for (const w of world.mazeRef.walls) {
      if (Math.max(w.x1,w.x2) < Math.min(x1,x2)-pad || Math.min(w.x1,w.x2) > Math.max(x1,x2)+pad ||
          Math.max(w.y1,w.y2) < Math.min(y1,y2)-pad || Math.min(w.y1,w.y2) > Math.max(y1,y2)+pad) continue;
      // Expanded wall rectangles include their square end caps.
      const dx = Math.max(0, Math.min(w.x1,w.x2)-wallPad-enemy.x, enemy.x-Math.max(w.x1,w.x2)-wallPad);
      const dy = Math.max(0, Math.min(w.y1,w.y2)-wallPad-enemy.y, enemy.y-Math.max(w.y1,w.y2)-wallPad);
      const d = Math.hypot(dx,dy);
      // On the bounce tick the engine arms against the owner over the entire
      // endpoint chord, which can include the pre-bounce part of the step.
      const returnDist = d - reach(travelAt(deadline),deadline) - enemy.radius - bulletRadius - bulletSpeed * dt;
      if (Math.max(0,d-travel-muzzle) + Math.max(0,returnDist) <= dist + 1e-8)
        return true;
    }
  }
  return false;
}

// The movement proof assumes a live target. Trace nearby pre-existing rounds
// until that deadline. V1 visits the newly appended round first on a tie,
// whereas V2 visits the existing rounds first.
export function unavoidableDirectImpact(world, sx, sy, enemy, flight, cfg, existingRounds = [], existingFirst = false) {
  const impact = movementImpact(world, sx, sy, enemy, flight, cfg);
  if (!Number.isFinite(impact) || canShootIntoWall(world, sx, sy, enemy, cfg, existingRounds, impact, existingFirst))
    return Infinity;
  const ticks = impact + Number(existingFirst);
  if (!ticks || !existingRounds.length) return impact;
  const step = cfg.forwardSpeed * cfg.dt;
  const push = Math.max(0, cfg.tankRadius + enemy.radius + step - Math.hypot(enemy.x - sx, enemy.y - sy)) / 2;
  for (const b of existingRounds) {
    const speed = Math.hypot(b.vx, b.vy);
    const maxLife = b.maxLife ?? (b.age + b.remainingLife);
    const frag = b.kind === 'frag' && b.age + ticks * cfg.dt >= maxLife - 1e-9;
    const maxSpeed = frag ? Math.max(speed, cfg.bulletSpeed * 1.05) : speed;
    const radius = enemy.radius + b.radius + push;
    if (Math.hypot(enemy.x - b.x, enemy.y - b.y) > radius + (step + maxSpeed * cfg.dt) * ticks + 1e-8) continue;
    // Expiring frags release shards with random directions.
    if (frag) return Infinity;
    const disk = { x: b.x, y: b.y, vx: b.vx, vy: b.vy, r: b.radius,
      bounces: b.bounces || 0, age: b.age, rem: maxLife - b.age };
    for (let t = 1; t <= ticks && disk.age + cfg.dt < maxLife; t++) {
      const ox = disk.x, oy = disk.y;
      world.stepBulletExact(disk, cfg.dt);
      if (enemy.id != null && b.owner === enemy.id && !disk.bounces && disk.age < cfg.selfSafeTime) continue;
      if (pointSegDistSq(enemy.x, enemy.y, ox, oy, disk.x, disk.y) <= sq(radius + step * t) + 1e-8) return Infinity;
    }
  }
  return impact;
}

// Tokens are local to one projection. 0 = alive, 1 = hit by an anonymous
// segment (e.g. a caller's six-value fixture), 2+ = index in state.bullets + 2.
export function projectedKiller(frame, x, y, newestFirst, legacyRisk, consumedToken = 0) {
  const tokens = frame.projectileTokens;
  if (!tokens) return legacyRisk(frame, x, y, false) < 0 ? 1 : 0;
  const count = frame.length / 6;
  for (let i = newestFirst ? count - 1 : 0; i >= 0 && i < count; i += newestFirst ? -1 : 1) {
    if (consumedToken && tokens[i] === consumedToken) continue;
    const j = 6 * i;
    const dx = frame[j + 2], dy = frame[j + 3];
    const px = x - frame[j], py = y - frame[j + 1];
    const t = clamp((px * dx + py * dy) * frame[j + 4], 0, 1);
    if (sq(px - dx * t) + sq(py - dy * t) <= frame[j + 5]) return tokens[i] || 1;
  }
  return 0;
}

// When the first tank dies, the engine still advances the other rounds this
// tick. Only a different round can also remove the other tank.
export function otherKillerAfterSelfHit(selfFrame, sx, sy, otherFrame, ex, ey, newestFirst, risk) {
  if (!selfFrame.projectileTokens || !otherFrame?.projectileTokens || !otherFrame.length) return 0;
  const selfKiller = projectedKiller(selfFrame, sx, sy, newestFirst, risk);
  return selfKiller > 1 ? projectedKiller(otherFrame, ex, ey, newestFirst, risk, selfKiller) : 0;
}

// L1 has no chosen opponent action. Only shorten the path when every legal
// first move gets hit and another shot cannot remove the target first.
export function guaranteedFirstTickImpact(world, state, self, enemy, b, x2, y2, bounces, cfg) {
  const step = cfg.forwardSpeed * cfg.dt;
  const hitRadius = enemy.radius + b.radius - step;
  if (hitRadius <= 0 || pointSegDistSq(enemy.x, enemy.y, b.x, b.y, x2, y2) > hitRadius ** 2) return false;
  if (b.owner === enemy.id && bounces === 0 && b.age + cfg.dt < cfg.selfSafeTime) return false;
  if (Math.hypot(self.x - enemy.x, self.y - enemy.y) < 64 ||
      self.weapon === 'laser' || enemy.weapon === 'laser') return false;
  // Exclude wall resolution, tank separation, and a new point-blank rebound.
  const clearance = 40 + world.half;
  for (const w of world.mazeRef.walls) {
    if (pointSegDistSq(enemy.x, enemy.y, w.x1, w.y1, w.x2, w.y2) <= clearance ** 2 ||
        pointSegDistSq(self.x, self.y, w.x1, w.y1, w.x2, w.y2) <= (self.radius + world.half + step) ** 2) return false;
  }
  for (const other of state.bullets) {
    if (other === b) continue;
    const reach = enemy.radius + other.radius + step + Math.hypot(other.vx, other.vy) * cfg.dt;
    if (Math.hypot(other.x - enemy.x, other.y - enemy.y) <= reach) return false;
  }
  return true;
}

export function segCircleHit(x1, y1, x2, y2, cx, cy, r) {
  const dx = x2 - x1, dy = y2 - y1, fx = x1 - cx, fy = y1 - cy;
  const a = dx * dx + dy * dy;
  if (a < 1e-9) return fx * fx + fy * fy <= r * r ? 0 : null;
  const b = 2 * (fx * dx + fy * dy);
  const c = fx * fx + fy * fy - r * r;
  let disc = b * b - 4 * a * c;
  if (disc < 0) return null;
  disc = Math.sqrt(disc);
  const t1 = (-b - disc) / (2 * a);
  if (t1 >= 0 && t1 <= 1) return t1;
  const t2 = (-b + disc) / (2 * a);
  if (t2 >= 0 && t2 <= 1) return t2;
  return null;
}

// Engine-exact swept segment-circle hit matching engine/physics.js (handles start-inside-circle <36px CQB!)
export function segCircleHitExact(x1, y1, x2, y2, cx, cy, r) {
  const dx = x2 - x1, dy = y2 - y1, fx = x1 - cx, fy = y1 - cy;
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

// Classify the shadow of an expanded wall viewed from a fixed portal. A wall
// outside the convex hull of the portal and tile cannot block any query there.
// A wall cutting all four corner rays shadows the entire tile (a convex cone).
function portalWallShadow(px, py, cx, cy, hx, hy, wall) {
  const dx = cx - px, dy = cy - py, wx = wall.x - px, wy = wall.y - py;
  const x0 = dx - hx, x1 = dx + hx, y0 = dy - hy, y1 = dy + hy;
  if (wx + wall.hx < Math.min(0, x0) || wx - wall.hx > Math.max(0, x1) ||
      wy + wall.hy < Math.min(0, y0) || wy - wall.hy > Math.max(0, y1)) return 0;
  // The remaining separating axes of the hull are normals to its portal edges.
  let hits = 0;
  for (let k = 0; k < 4; k++) {
    const vx = (k & 1) ? x1 : x0, vy = (k & 2) ? y1 : y0;
    const tileMid = vx * dy - vy * dx, tileHalf = Math.abs(vx) * hy + Math.abs(vy) * hx;
    const wallMid = vx * wy - vy * wx, wallHalf = Math.abs(vx) * wall.hy + Math.abs(vy) * wall.hx;
    if ((tileMid >= tileHalf && wallMid < -wallHalf - 1e-7) ||
        (tileMid <= -tileHalf && wallMid > wallHalf + 1e-7)) return 0;
    let enter = 0, exit = 1;
    if (vx === 0) { if (Math.abs(wx) > wall.hx) continue; }
    else {
      const a = wx / vx, h = wall.hx / Math.abs(vx);
      enter = Math.max(enter, a - h); exit = Math.min(exit, a + h);
    }
    if (vy === 0) { if (Math.abs(wy) > wall.hy) continue; }
    else {
      const a = wy / vy, h = wall.hy / Math.abs(vy);
      enter = Math.max(enter, a - h); exit = Math.min(exit, a + h);
    }
    if (enter < exit - 1e-8) hits++;
  }
  // Match los()'s endpoint slack and its convention for rays starting in a wall.
  if (hits === 4 &&
      (Math.abs(wx) > wall.hx + 1.001 || Math.abs(wy) > wall.hy + 1.001) &&
      (Math.abs(cx - wall.x) > hx + wall.hx + 0.001 || Math.abs(cy - wall.y) > hy + wall.hy + 0.001)) return 2;
  return 1;
}

function portalCandidates(world, pg, x, y) {
  const width = world.cellW / 2, height = world.cellH / 2;
  const col = Math.floor((x - world.minX) / width), row = Math.floor((y - world.minY) / height);
  if (col < 0 || col >= 2 * world.cols || row < 0 || row >= 2 * world.rows) return pg.all;
  const idx = row * 2 * world.cols + col;
  if (pg.tiles[idx]) return pg.tiles[idx];
  const cx = world.minX + (col + 0.5) * width, cy = world.minY + (row + 0.5) * height;
  const candidates = [];
  for (let p = 0; p < pg.P; p++) {
    let hidden = false;
    const checks = [];
    for (const wall of pg.walls) {
      const shadow = portalWallShadow(pg.px[p], pg.py[p], cx, cy, width / 2, height / 2, wall);
      if (shadow === 2) { hidden = true; break; }
      if (shadow === 1) checks.push(wall);
    }
    if (!hidden) candidates.push({ p, checks });
  }
  pg.tiles[idx] = candidates;
  return candidates;
}

// Same segment/expanded-box entry test and endpoint tolerances as world.los
// for radius zero. The tile index already excluded every other wall.
function portalLeg(world, pg, x, y, candidate) {
  const { p, checks } = candidate;
  const dx = pg.px[p] - x, dy = pg.py[p] - y;
  const d = Math.sqrt(dx * dx + dy * dy);
  if (!checks) return world.los(x, y, pg.px[p], pg.py[p], 0) ? d : -1;
  if (!checks.length || d <= 1) return d;
  const ix = Math.abs(dx) > 1e-12 * d ? 1 / dx : 0;
  const iy = Math.abs(dy) > 1e-12 * d ? 1 / dy : 0;
  for (const wall of checks) {
    let enter = -Infinity, exit = Infinity;
    if (ix) {
      enter = ((ix > 0 ? wall.left : wall.right) - x) * ix;
      exit = ((ix > 0 ? wall.right : wall.left) - x) * ix;
    } else if (x < wall.left || x > wall.right) continue;
    if (iy) {
      enter = Math.max(enter, ((iy > 0 ? wall.top : wall.bottom) - y) * iy);
      exit = Math.min(exit, ((iy > 0 ? wall.bottom : wall.top) - y) * iy);
    } else if (y < wall.top || y > wall.bottom) continue;
    // A corner tangent can change sides by one ULP when normalizing the ray.
    // Let the engine-order calculation decide these exact boundary cases.
    const distance = enter * d;
    if (enter >= 0 && enter <= 1 && (Math.abs(enter - exit) < 1e-12 ||
        Math.abs(distance - 1e-7) < 1e-10 || Math.abs(distance - (d - 1)) < 1e-10)) {
      return world.los(x, y, pg.px[p], pg.py[p], 0) ? d : -1;
    }
    if (distance > 1e-7 && enter <= exit && distance < d - 1) return -1;
  }
  return d;
}

// All-pairs shortest paths between the midpoints of open doors.
function ensurePortalGraph(world) {
  if (world._portalGraph) return world._portalGraph;
  const { mazeRef: maze, cols, rows, nCells, cxArr, cyArr } = world;
  const cellPortals = Array.from({ length: nCells }, () => []);
  const px = [], py = [];
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const idx = r * cols + c;
      const cell = maze.cells[r][c];
      if (!cell.E && c + 1 < cols) {
        const nb = idx + 1;
        const pid = px.length;
        px.push(0.5 * (cxArr[idx] + cxArr[nb]));
        py.push(0.5 * (cyArr[idx] + cyArr[nb]));
        cellPortals[idx].push(pid);
        cellPortals[nb].push(pid);
      }
      if (!cell.S && r + 1 < rows) {
        const nb = idx + cols;
        const pid = px.length;
        px.push(0.5 * (cxArr[idx] + cxArr[nb]));
        py.push(0.5 * (cyArr[idx] + cyArr[nb]));
        cellPortals[idx].push(pid);
        cellPortals[nb].push(pid);
      }
    }
  }
  const P = px.length;
  const adj = Array.from({ length: P }, () => []);
  for (let idx = 0; idx < nCells; idx++) {
    const ps = cellPortals[idx];
    for (let i = 0; i < ps.length; i++) {
      for (let j = i + 1; j < ps.length; j++) {
        const a = ps[i], b = ps[j];
        const w = Math.hypot(px[a] - px[b], py[a] - py[b]);
        adj[a].push(b, w);
        adj[b].push(a, w);
      }
    }
  }
  const dist = new Float32Array(P * P);
  dist.fill(1e9);
  const visited = new Uint8Array(P);
  for (let src = 0; src < P; src++) {
    const base = src * P;
    dist[base + src] = 0;
    visited.fill(0);
    for (let it = 0; it < P; it++) {
      let u = -1, best = 1e9;
      for (let k = 0; k < P; k++) {
        if (!visited[k] && dist[base + k] < best) { best = dist[base + k]; u = k; }
      }
      if (u < 0) break;
      visited[u] = 1;
      const au = adj[u];
      for (let ei = 0; ei < au.length; ei += 2) {
        const v = au[ei], nd = best + au[ei + 1];
        if (nd < dist[base + v]) dist[base + v] = nd;
      }
    }
  }
  const pg = {
    P,
    px: Float64Array.from(px),
    py: Float64Array.from(py),
    dist,
    tiles: [],
    walls: maze.walls.map(w => ({
      x: (w.x1 + w.x2) / 2, y: (w.y1 + w.y2) / 2,
      hx: Math.abs(w.x1 - w.x2) / 2 + world.half, hy: Math.abs(w.y1 - w.y2) / 2 + world.half,
      left: Math.min(w.x1, w.x2) - world.half, right: Math.max(w.x1, w.x2) + world.half,
      top: Math.min(w.y1, w.y2) - world.half, bottom: Math.max(w.y1, w.y2) + world.half,
    })),
    all: Array.from({ length: P }, (_, p) => ({ p, checks: null })),
    visE: new Int32Array(P), visEd: new Float64Array(P),
  };
  world._portalGraph = pg;
  return pg;
}

export function continuousMazePathDist(world, sx, sy, ex, ey, hasDirectLos) {
  const euclid = Math.hypot(ex - sx, ey - sy);
  if (hasDirectLos) return euclid;
  const c1 = world.cellIdx(sx, sy), c2 = world.cellIdx(ex, ey);
  if (c1 === c2) return euclid;
  const pg = ensurePortalGraph(world);
  const { dist, P, visE, visEd } = pg;
  let nE = 0;
  for (const candidate of portalCandidates(world, pg, ex, ey)) {
    const d = portalLeg(world, pg, ex, ey, candidate);
    if (d < 0) continue;
    visE[nE] = candidate.p;
    visEd[nE++] = d;
  }
  let best = Infinity;
  for (const candidate of portalCandidates(world, pg, sx, sy)) {
    const dp = portalLeg(world, pg, sx, sy, candidate);
    if (dp < 0) continue;
    const pBase = candidate.p * P;
    for (let j = 0; j < nE; j++) {
      const tot = dp + dist[pBase + visE[j]] + visEd[j];
      if (tot < best) best = tot;
    }
  }
  return best < 1e8 ? best : euclid;
}

export function buildWorld(maze) {
  const half = (maze.wallThickness || 4) * 0.5;
  const cols = maze.cols, rows = maze.rows, nWalls = maze.walls.length;
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  const wx1 = new Float64Array(nWalls), wy1 = new Float64Array(nWalls);
  const wx2 = new Float64Array(nWalls), wy2 = new Float64Array(nWalls);
  const wh = new Uint8Array(nWalls);
  const fxSet = new Set(), fySet = new Set();

  for (let i = 0; i < nWalls; i++) {
    const w = maze.walls[i];
    const x1 = Math.min(w.x1, w.x2), x2 = Math.max(w.x1, w.x2);
    const y1 = Math.min(w.y1, w.y2), y2 = Math.max(w.y1, w.y2);
    wx1[i] = x1; wx2[i] = x2; wy1[i] = y1; wy2[i] = y2;
    wh[i] = w.orientation === 'H' ? 1 : 0;
    if (x1 < minX) minX = x1; if (x2 > maxX) maxX = x2;
    if (y1 < minY) minY = y1; if (y2 > maxY) maxY = y2;
    if (wh[i]) fySet.add(y1); else fxSet.add(x1);
  }
  if (!nWalls) { minX = minY = 0; maxX = cols * (maze.cellSize || 90); maxY = rows * (maze.cellSize || 90); }
  const cellW = (maxX - minX) / cols, cellH = (maxY - minY) / rows;

  const bSize = 48;
  const gCols = Math.ceil((maxX - minX) / bSize) + 2;
  const gRows = Math.ceil((maxY - minY) / bSize) + 2;
  const grid = Array.from({ length: gCols * gRows }, () => []);
  const padM = half + 18;
  for (let i = 0; i < nWalls; i++) {
    const c0 = clamp(Math.floor((wx1[i] - minX - padM) / bSize), 0, gCols - 1);
    const c1 = clamp(Math.floor((wx2[i] - minX + padM) / bSize), 0, gCols - 1);
    const r0 = clamp(Math.floor((wy1[i] - minY - padM) / bSize), 0, gRows - 1);
    const r1 = clamp(Math.floor((wy2[i] - minY + padM) / bSize), 0, gRows - 1);
    for (let r = r0; r <= r1; r++) for (let c = c0; c <= c1; c++) grid[r * gCols + c].push(i);
  }
  const bins = grid.map((a) => Int32Array.from(a));

  const nCells = cols * rows;
  const exits = new Uint8Array(nCells);
  const distMatrix = new Int16Array(nCells * nCells).fill(-1);
  const nextHop = new Int16Array(nCells * nCells).fill(-1);
  const dirs = [['N', 0, -1], ['E', 1, 0], ['S', 0, 1], ['W', -1, 0]];
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const cell = maze.cells[r][c];
      let open = 0;
      for (let d = 0; d < 4; d++) if (!cell[dirs[d][0]]) open++;
      exits[r * cols + c] = open;
    }
  }
  const queue = new Int32Array(nCells);
  for (let src = 0; src < nCells; src++) {
    const base = src * nCells;
    distMatrix[base + src] = 0;
    nextHop[base + src] = src;
    let head = 0, tail = 0;
    queue[tail++] = src;
    while (head < tail) {
      const cur = queue[head++], curD = distMatrix[base + cur];
      const r = (cur / cols) | 0, c = cur - r * cols;
      const cell = maze.cells[r][c];
      for (let d = 0; d < 4; d++) {
        if (cell[dirs[d][0]]) continue;
        const nc = c + dirs[d][1], nr = r + dirs[d][2];
        if (nc < 0 || nc >= cols || nr < 0 || nr >= rows) continue;
        const nk = nr * cols + nc;
        if (distMatrix[base + nk] === -1) {
          distMatrix[base + nk] = curD + 1;
          nextHop[base + nk] = cur === src ? nk : nextHop[base + cur];
          queue[tail++] = nk;
        }
      }
    }
  }

  const cxArr = new Float64Array(nCells), cyArr = new Float64Array(nCells);
  for (let idx = 0; idx < nCells; idx++) {
    const r = (idx / cols) | 0, c = idx - r * cols;
    cxArr[idx] = minX + (c + 0.5) * cellW;
    cyArr[idx] = minY + (r + 0.5) * cellH;
  }

  const world = {
    mazeRef: maze, half, minX, minY, maxX, maxY, cellW, cellH, cols, rows, nCells,
    exits, distMatrix, nextHop, cxArr, cyArr,
    facesX: [...fxSet], facesY: [...fySet],
    x: 0, y: 0, collided: false, axis: 0,

    cellIdx(x, y) {
      const c = clamp(Math.floor((x - minX) / cellW), 0, cols - 1);
      const r = clamp(Math.floor((y - minY) / cellH), 0, rows - 1);
      return r * cols + c;
    },

    resolve(x, y, radius) {
      const minDist = radius + half, minDist2 = minDist * minDist;
      let cx = x, cy = y, col = false;
      for (let pass = 0; pass < 3; pass++) {
        const c = clamp(Math.floor((cx - minX) / bSize), 0, gCols - 1);
        const r = clamp(Math.floor((cy - minY) / bSize), 0, gRows - 1);
        const list = bins[r * gCols + c];
        let any = false;
        for (let i = 0; i < list.length; i++) {
          const j = list[i];
          const dx = cx - clamp(cx, wx1[j], wx2[j]);
          const dy = cy - clamp(cy, wy1[j], wy2[j]);
          const d2 = dx * dx + dy * dy;
          if (d2 >= minDist2) continue;
          col = true; any = true;
          if (d2 > 1e-12) {
            const d = Math.sqrt(d2), p = (minDist - d) / d;
            cx += dx * p; cy += dy * p;
          } else if (wh[j]) cy += minDist;
          else cx += minDist;
        }
        if (!any) break;
      }
      world.x = clamp(cx, minX + minDist, maxX - minDist);
      world.y = clamp(cy, minY + minDist, maxY - minDist);
      world.collided = col;
    },

    ray(x, y, dx, dy, lim, pad) {
      let c = clamp(Math.floor((x - minX) / bSize), 0, gCols - 1);
      let r = clamp(Math.floor((y - minY) / bSize), 0, gRows - 1);
      const ix = Math.abs(dx) > 1e-12 ? 1 / dx : 0;
      const iy = Math.abs(dy) > 1e-12 ? 1 / dy : 0;
      const sx = dx >= 0 ? 1 : -1, sy = dy >= 0 ? 1 : -1;
      let tx = ix ? (minX + (c + (sx > 0 ? 1 : 0)) * bSize - x) * ix : Infinity;
      let ty = iy ? (minY + (r + (sy > 0 ? 1 : 0)) * bSize - y) * iy : Infinity;
      const dtx = ix ? bSize * Math.abs(ix) : Infinity;
      const dty = iy ? bSize * Math.abs(iy) : Infinity;
      let best = lim, bestW = 1e9, axis = 0;
      const tiny = 1e-7 / Math.max(1e-12, Math.hypot(dx, dy));
      while (c >= 0 && c < gCols && r >= 0 && r < gRows) {
        const list = bins[r * gCols + c];
        for (let i = 0; i < list.length; i++) {
          const j = list[i];
          const x1 = wx1[j] - pad, x2 = wx2[j] + pad, y1 = wy1[j] - pad, y2 = wy2[j] + pad;
          let t = -Infinity, u = Infinity, ax0 = 0;
          if (ix) {
            t = ((ix > 0 ? x1 : x2) - x) * ix;
            u = ((ix > 0 ? x2 : x1) - x) * ix;
            ax0 = 1;
            if (u < 0 || t > best) continue;
          } else if (x < x1 || x > x2) continue;
          if (iy) {
            const a = ((iy > 0 ? y1 : y2) - y) * iy;
            if (a > t) { t = a; ax0 = 2; }
            u = Math.min(u, ((iy > 0 ? y2 : y1) - y) * iy);
          } else if (y < y1 || y > y2) continue;
          if (t > tiny && t <= u && (t < best || (t === best && j < bestW))) { best = t; bestW = j; axis = ax0; }
        }
        if (best <= Math.min(tx, ty)) break;
        if (tx <= ty) { c += sx; tx += dtx; } else { r += sy; ty += dty; }
      }
      world.axis = axis;
      return best;
    },

    los(x1, y1, x2, y2, radius) {
      const dx = x2 - x1, dy = y2 - y1, d = Math.hypot(dx, dy);
      if (d < 1e-6) return true;
      const ux = dx / d, uy = dy / d;
      if (world._cleanGeom && radius > 0) {
        if (world.ray(x1, y1, ux, uy, d, half) < d - 1.0) return false;
        // Catch wall-touching diagonal paths that dive into wall padding (world.ray skips tMin<=0)
        const padCheck = radius + half - 0.35, padCheck2 = padCheck * padCheck;
        for (let k = 0; k < 2; k++) {
          const tS = k === 0 ? Math.min(d * 0.5, 2.0) : d * 0.5;
          const qx = x1 + ux * tS, qy = y1 + uy * tS;
          const qc = clamp(Math.floor((qx - minX) / bSize), 0, gCols - 1);
          const qr = clamp(Math.floor((qy - minY) / bSize), 0, gRows - 1);
          const qlist = bins[qr * gCols + qc];
          for (let i = 0; i < qlist.length; i++) {
            const j = qlist[i];
            const ddx = qx - clamp(qx, wx1[j], wx2[j]);
            const ddy = qy - clamp(qy, wy1[j], wy2[j]);
            if (ddx * ddx + ddy * ddy < padCheck2) return false;
          }
        }
      }
      return world.ray(x1, y1, ux, uy, d, radius + half) >= d - 1.0;
    },

    muzzle(x, y, ang, radius = V1_CFG.tankRadius, turretLen = V1_CFG.turretLength) {
      const ux = Math.cos(ang), uy = Math.sin(ang);
      const len = turretLen + 2;
      const off = world.ray(x, y, ux, uy, len, 2.5 + half) < len - 1.0 ? radius * 0.6 : len;
      return { x: x + ux * off, y: y + uy * off };
    },

    // Exact 1-tick bullet advance matching engine/physics.js
    stepBullet(sim, dt) {
      let remDt = dt;
      const pad = sim.r + half;
      for (let bounce = 0; bounce < 5 && remDt > 1e-6; bounce++) {
        const sp = Math.hypot(sim.vx, sim.vy);
        if (sp < 1e-6) break;
        const ux = sim.vx / sp, uy = sim.vy / sp;
        const lim = sp * remDt;
        const d = world.ray(sim.x, sim.y, ux, uy, lim, pad);
        // ray returns lim both on a miss and on contact at the endpoint.
        if (world.axis !== 0) {
          const adv = Math.max(0, d - lim * 1e-4);
          sim.x += ux * adv;
          sim.y += uy * adv;
          if (world.axis === 1) sim.vx = -sim.vx;
          else sim.vy = -sim.vy;
          sim.bounces++;
          remDt -= d / sp;
        } else {
          sim.x += sim.vx * remDt;
          sim.y += sim.vy * remDt;
          break;
        }
      }
      sim.age += dt;
      sim.rem -= dt;
    },

    // Fast multi-bounce raycast against a list of target circles
    traceTargets(sx, sy, ang, maxDist, maxBounces, bulRadius, targets) {
      let x = sx, y = sy, ux = Math.cos(ang), uy = Math.sin(ang);
      let trav = 0;
      const pad = bulRadius + half;
      for (let b = 0; b <= maxBounces && trav < maxDist; b++) {
        const rem = maxDist - trav;
        const d = world.ray(x, y, ux, uy, rem, pad);
        const ex = x + ux * d, ey = y + uy * d;
        let bestT = 2, bestTarget = null;
        for (let i = 0; i < targets.length; i++) {
          const tg = targets[i];
          if (tg.ignoreFirstBounce && b === 0) continue;
          const ht = world._cleanGeom
            ? segCircleHitExact(x, y, ex, ey, tg.x, tg.y, tg.radius + bulRadius)
            : segCircleHit(x, y, ex, ey, tg.x, tg.y, tg.radius + bulRadius);
          if (ht !== null && ht < bestT) { bestT = ht; bestTarget = tg; }
        }
        if (bestTarget) return { hitTarget: bestTarget, dist: trav + d * bestT, bounces: b };
        trav += d;
        if (d >= rem - 1e-6 || world.axis === 0) break;
        const adv = Math.max(0, d - 1e-3);
        x += ux * adv; y += uy * adv;
        if (world.axis === 1) ux = -ux; else uy = -uy;
      }
      return null;
    },
  };
  return world;
}

// Simulate a bullet forward for `maxTicks` into compact typed arrays for ultra-fast collision checks.
export function forecastBullet(world, x, y, vx, vy, r, age, remLife, ownerId, selfId, maxTicks, weight = 1.0, delayTicks = 0) {
  const n = Math.min(maxTicks, delayTicks + Math.ceil(Math.max(0, remLife) / V1_CFG.dt) + 1);
  const x1 = new Float64Array(n), y1 = new Float64Array(n);
  const x2 = new Float64Array(n), y2 = new Float64Array(n);
  const active = new Uint8Array(n);
  const bounces = new Uint8Array(n);
  const sim = { x, y, vx, vy, r, age, rem: remLife, bounces: 0 };
  const isOwn = ownerId === selfId;
  for (let t = 0; t < n; t++) {
    if (t < delayTicks) continue;
    if (sim.rem <= 0) break;
    const ox = sim.x, oy = sim.y;
    world.stepBullet(sim, V1_CFG.dt);
    x1[t] = ox; y1[t] = oy; x2[t] = sim.x; y2[t] = sim.y;
    bounces[t] = sim.bounces;
    const canHit = !isOwn || sim.bounces > 0 || sim.age >= V1_CFG.selfSafeTime;
    active[t] = canHit ? 1 : 0;
  }
  return { n, x1, y1, x2, y2, active, bounces, r, isOwn, weight };
}

export function stepTank(world, x, y, ang, moveDir, turnRate, dt = V1_CFG.dt) {
  const nAng = norm(ang + clamp(turnRate, -1, 1) * V1_CFG.turnSpeed * dt);
  const sp = moveDir > 0 ? V1_CFG.forwardSpeed : moveDir < 0 ? -V1_CFG.reverseSpeed : 0;
  if (sp === 0) return { x, y, ang: nAng, col: false };
  world.resolve(x + Math.cos(nAng) * sp * dt, y + Math.sin(nAng) * sp * dt, V1_CFG.tankRadius);
  return { x: world.x, y: world.y, ang: nAng, col: world.collided };
}
