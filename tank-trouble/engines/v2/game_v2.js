// Tank Trouble V2 "High-Tension Inertia & Suppression" 60Hz Deterministic Engine
// Completely isolated from classic engine/game.js (zero side effects on 101K benchmarks).
// Key physics upgrades for superhuman-AI long-range sniping & multi-bullet lockdown:
//   - Tank linear inertia: accel=450 px/s^2, brake=520 px/s^2 (full reversal ~0.30s -> no 1-frame teleport dodging!)
//   - Tank angular inertia: turnAccel=24 rad/s^2 (crisp ~0.14s spin-up)
//   - High-velocity bullets: 380 px/s (1.55x faster -> 1~2 bounce snipes actually punish greedy movement!)
//   - Suppression mag: maxActiveBullets=8, shootCooldown=0.12s (multi-bullet crossfire traps!)
//   - Clean bullet lifetime: 4.2s (3~4 bounces without 8.5s stale trash mines)

import { SeededRNG } from '../v1/rng.js';
import { generateMaze, cellCenter } from '../v1/maze.js';
import {
  normalizeAngle, angleDiff, dist,
  resolveCircleWalls, stepBulletPhysics, segmentCircleHit,
  traceRay, findMazePath, hasLineOfSight,
} from '../v1/physics.js';

export const CONFIG_V2 = {
  dt: 1 / 60,
  tankRadius: 13,
  turretLength: 18,
  forwardSpeed: 145,
  reverseSpeed: 100,
  tankAccel: 450,      // px/s^2 linear acceleration
  tankBrake: 540,      // px/s^2 braking / counter-thrust
  turnSpeed: 3.4,      // rad/s max angular velocity
  turnAccel: 24.0,     // rad/s^2 angular acceleration
  bulletSpeed: 380,    // px/s (1.55x classic!)
  bulletRadius: 3.5,
  bulletLifetime: 4.2, // s (short & clean!)
  maxActiveBullets: 8, // suppression & pincer mag!
  shootCooldown: 0.12, // rapid follow-up shots!
  selfSafeTime: 0.12,
  postKillGrace: 1.4,
  maxRoundTime: 40,
};

export const BOT_HELPERS_V2 = {
  normalizeAngle,
  angleDiff,
  dist,
  traceRay,
  findMazePath,
  hasLineOfSight,
};

export class TankTroubleV2Game {
  constructor(options = {}) {
    this.seed = options.seed ?? 1;
    this.maxRoundTime = options.maxRoundTime ?? CONFIG_V2.maxRoundTime;
    this.rng = new SeededRNG(this.seed);
    const cols = options.cols ?? this.rng.int(7, 10);
    const rows = options.rows ?? this.rng.int(5, 7);
    this.maze = generateMaze(this.rng, { cols, rows });
    this.tick = 0;
    this.time = 0;
    this.bullets = [];
    this.nextBulletId = 1;
    this.roundOver = false;
    this.winner = null;
    this.endReason = null;
    this.killGraceTimer = null;
    this.stats = {
      red:   { shots: 0, kills: 0, selfKilled: false, bounceKills: 0 },
      green: { shots: 0, kills: 0, selfKilled: false, bounceKills: 0 },
    };
    this.tanks = this._spawnTanks();
  }

  _spawnTanks() {
    const { cols, rows } = this.maze;
    const cells = [];
    for (let r = 0; r < rows; r++) for (let c = 0; c < cols; c++) cells.push({ c, r });
    const pick = (arr) => arr[this.rng.int(0, arr.length - 1)];
    const c1 = pick(cells);
    const far = cells.filter((k) => Math.abs(k.c - c1.c) + Math.abs(k.r - c1.r) >= 4);
    const c2 = pick(far.length ? far : cells.filter((k) => k !== c1));
    const p1 = cellCenter(this.maze, c1.c, c1.r);
    const p2 = cellCenter(this.maze, c2.c, c2.r);
    const mk = (id, p) => ({
      id, x: p.x, y: p.y,
      angle: this.rng.float(-Math.PI, Math.PI),
      speed: 0, omega: 0, vx: 0, vy: 0,
      radius: CONFIG_V2.tankRadius,
      alive: true, shootCooldown: 0, weapon: 'normal', weaponAmmo: 0, deathInfo: null,
    });
    return [mk('red', p1), mk('green', p2)];
  }

  getTank(id) { return this.tanks[0].id === id ? this.tanks[0] : this.tanks[1]; }
  countActiveBullets(ownerId) {
    let n = 0;
    for (let i = 0; i < this.bullets.length; i++) if (this.bullets[i].owner === ownerId) n++;
    return n;
  }

  getBotState(id) {
    const self = this.getTank(id);
    const enemy = this.tanks[0].id === id ? this.tanks[1] : this.tanks[0];
    const activeBullets = this.countActiveBullets(id);
    return {
      tick: this.tick,
      time: this.time,
      dt: CONFIG_V2.dt,
      config: CONFIG_V2,
      maze: this.maze,
      self: {
        id: self.id, x: self.x, y: self.y, angle: self.angle,
        speed: self.speed, omega: self.omega, vx: self.vx, vy: self.vy,
        radius: self.radius, alive: self.alive,
        shootCooldown: self.shootCooldown, activeBullets,
        canShoot: self.alive && self.shootCooldown <= 0 && activeBullets < CONFIG_V2.maxActiveBullets,
        weapon: 'normal', weaponAmmo: 0,
      },
      enemy: {
        id: enemy.id, x: enemy.x, y: enemy.y, angle: enemy.angle,
        speed: enemy.speed, omega: enemy.omega, vx: enemy.vx, vy: enemy.vy,
        radius: enemy.radius, alive: enemy.alive, weapon: 'normal',
      },
      bullets: this.bullets.map((b) => ({
        id: b.id, owner: b.owner, x: b.x, y: b.y, vx: b.vx, vy: b.vy,
        radius: b.radius, age: b.age, remainingLife: Math.max(0, b.maxLife - b.age),
        bounces: b.bounces, kind: 'normal',
        canHitSelf: b.owner !== id || b.age >= CONFIG_V2.selfSafeTime || b.bounces > 0,
      })),
      powerups: [],
    };
  }

  step(controls = {}) {
    if (this.roundOver) return;
    const dt = CONFIG_V2.dt;
    this.tick += 1;
    this.time = this.tick * dt;

    for (const tank of this.tanks) {
      if (!tank.alive) continue;
      const cmd = controls[tank.id] || {};
      const turnRaw = (cmd.turnRight ? 1 : 0) - (cmd.turnLeft ? 1 : 0);
      const turnRate = typeof cmd.turn === 'number' ? Math.max(-1, Math.min(1, cmd.turn)) : turnRaw;
      const targetOmega = turnRate * CONFIG_V2.turnSpeed;
      const maxDOmega = CONFIG_V2.turnAccel * dt;
      const dOmega = targetOmega - tank.omega;
      tank.omega += Math.max(-maxDOmega, Math.min(maxDOmega, dOmega));
      tank.angle = normalizeAngle(tank.angle + tank.omega * dt);

      const moveDir = (cmd.forward ? 1 : 0) - (cmd.backward ? 1 : 0);
      const targetSpd = moveDir > 0 ? CONFIG_V2.forwardSpeed : moveDir < 0 ? -CONFIG_V2.reverseSpeed : 0;
      const isBraking = (targetSpd === 0) || (tank.speed * targetSpd < 0);
      const maxDSpd = (isBraking ? CONFIG_V2.tankBrake : CONFIG_V2.tankAccel) * dt;
      const dSpd = targetSpd - tank.speed;
      tank.speed += Math.max(-maxDSpd, Math.min(maxDSpd, dSpd));

      tank.vx = Math.cos(tank.angle) * tank.speed;
      tank.vy = Math.sin(tank.angle) * tank.speed;
      const resolved = resolveCircleWalls(
        tank.x + tank.vx * dt, tank.y + tank.vy * dt,
        tank.radius, this.maze.walls, this.maze.wallThickness
      );
      if (resolved.collided) {
        // Wall contact damps speed slightly so tank doesn't carry fake momentum into a wall
        const moved = Math.hypot(resolved.x - tank.x, resolved.y - tank.y) / dt;
        if (Math.abs(tank.speed) > moved + 1) tank.speed = Math.sign(tank.speed) * moved;
      }
      tank.x = resolved.x;
      tank.y = resolved.y;

      tank.shootCooldown = Math.max(0, tank.shootCooldown - dt);
      if (cmd.shoot && tank.shootCooldown <= 0 && this.countActiveBullets(tank.id) < CONFIG_V2.maxActiveBullets) {
        const ux = Math.cos(tank.angle), uy = Math.sin(tank.angle);
        const len = CONFIG_V2.turretLength + 2;
        const rayCheck = traceRay(this.maze, tank.x, tank.y, tank.angle, { maxDist: len, maxBounces: 0, bulletRadius: 2.5 });
        const off = rayCheck.totalDist < len - 1 ? tank.radius * 0.6 : len;
        this.bullets.push({
          id: this.nextBulletId++, owner: tank.id,
          x: tank.x + ux * off, y: tank.y + uy * off,
          vx: ux * CONFIG_V2.bulletSpeed, vy: uy * CONFIG_V2.bulletSpeed,
          radius: CONFIG_V2.bulletRadius, age: 0, maxLife: CONFIG_V2.bulletLifetime, bounces: 0,
        });
        tank.shootCooldown = CONFIG_V2.shootCooldown;
        this.stats[tank.id].shots += 1;
      }
    }

    // Tank-tank separation
    if (this.tanks[0].alive && this.tanks[1].alive) {
      const a = this.tanks[0], b = this.tanks[1];
      const dx = b.x - a.x, dy = b.y - a.y, d = Math.hypot(dx, dy), minD = a.radius + b.radius;
      if (d > 1e-6 && d < minD) {
        const p = (minD - d) * 0.5;
        a.x -= (dx / d) * p; a.y -= (dy / d) * p;
        b.x += (dx / d) * p; b.y += (dy / d) * p;
      }
    }

    // Bullets & hit detection
    const survivors = [];
    for (const b of this.bullets) {
      const prevX = b.x, prevY = b.y;
      b.age += dt;
      if (b.age >= b.maxLife) continue;
      stepBulletPhysics(b, dt, this.maze.walls, this.maze.wallThickness);
      let consumed = false;
      for (const tank of this.tanks) {
        if (!tank.alive) continue;
        const isSelf = b.owner === tank.id;
        if (isSelf && b.age < CONFIG_V2.selfSafeTime && b.bounces === 0) continue;
        const hitT = segmentCircleHit(prevX, prevY, b.x, b.y, tank.x, tank.y, tank.radius + b.radius);
        if (hitT !== null) {
          tank.alive = false;
          tank.deathInfo = { tick: this.tick, time: Number(this.time.toFixed(2)), killer: b.owner, isSelf, bounces: b.bounces };
          if (isSelf) this.stats[tank.id].selfKilled = true;
          else {
            this.stats[b.owner].kills += 1;
            if (b.bounces > 0) this.stats[b.owner].bounceKills += 1;
          }
          if (this.killGraceTimer === null) this.killGraceTimer = CONFIG_V2.postKillGrace;
          consumed = true;
          break;
        }
      }
      if (!consumed) survivors.push(b);
    }
    this.bullets = survivors;

    const alive = this.tanks.filter((t) => t.alive);
    if (alive.length === 0) {
      this.roundOver = true; this.winner = 'draw'; this.endReason = 'mutual';
    } else if (this.killGraceTimer !== null) {
      this.killGraceTimer -= dt;
      if (this.killGraceTimer <= 0) {
        this.roundOver = true; this.winner = alive[0].id; this.endReason = 'elimination';
      }
    } else if (this.time >= this.maxRoundTime) {
      this.roundOver = true; this.winner = 'draw'; this.endReason = 'timeout';
    }
  }
}
