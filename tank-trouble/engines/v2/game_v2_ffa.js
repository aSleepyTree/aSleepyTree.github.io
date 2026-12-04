// Tank Trouble V2 High-Tension Inertia 4-Tank Free-For-All (FFA) 60Hz Engine
// Same V2 physics (accel=450, brake=540, turnAccel=24, bulletSpeed=380, 8-mag, 4.2s)
// Backwards-compatible with 1v1 V2 bots via state.enemy (nearest alive) + full state.enemies.

import { SeededRNG } from '../v1/rng.js';
import { generateMaze, cellCenter } from '../v1/maze.js';
import {
  normalizeAngle, angleDiff, dist,
  resolveCircleWalls, stepBulletPhysics, segmentCircleHit,
  traceRay, findMazePath, hasLineOfSight,
} from '../v1/physics.js';
import { CONFIG_V2, BOT_HELPERS_V2 } from './game_v2.js';

export { CONFIG_V2, BOT_HELPERS_V2 };

export const V2_FFA_SLOTS = ['red', 'green', 'blue', 'purple'];

export class TankTroubleV2FFAGame {
  constructor(options = {}) {
    this.seed = options.seed ?? 1;
    this.maxRoundTime = options.maxRoundTime ?? 45;
    this.rng = new SeededRNG(this.seed);
    const cols = options.cols ?? this.rng.int(8, 11);
    const rows = options.rows ?? this.rng.int(6, 8);
    this.maze = generateMaze(this.rng, { cols, rows });
    this.tick = 0;
    this.time = 0;
    this.bullets = [];
    this.nextBulletId = 1;
    this.roundOver = false;
    this.winner = null;
    this.killGraceTimer = null;
    this.stats = {};
    for (const sid of V2_FFA_SLOTS) {
      this.stats[sid] = { shots: 0, kills: 0, selfKilled: false, bounceKills: 0, deathTick: null };
    }
    this.tanks = this._spawnTanks();
  }

  _spawnTanks() {
    const { cols, rows } = this.maze;
    const all = [];
    for (let r = 0; r < rows; r++) for (let c = 0; c < cols; c++) all.push({ c, r });
    this.rng.shuffle(all);
    const chosen = [];
    for (const cell of all) {
      if (chosen.every((k) => Math.abs(k.c - cell.c) + Math.abs(k.r - cell.r) >= 3)) {
        chosen.push(cell);
        if (chosen.length === 4) break;
      }
    }
    while (chosen.length < 4) chosen.push(all[chosen.length]);
    return V2_FFA_SLOTS.map((id, i) => {
      const p = cellCenter(this.maze, chosen[i].c, chosen[i].r);
      return {
        id, x: p.x, y: p.y, angle: this.rng.float(-Math.PI, Math.PI),
        speed: 0, omega: 0, vx: 0, vy: 0, radius: CONFIG_V2.tankRadius,
        alive: true, shootCooldown: 0, weapon: 'normal', weaponAmmo: 0, deathInfo: null,
      };
    });
  }

  getTank(id) { return this.tanks.find((t) => t.id === id); }
  countActiveBullets(ownerId) {
    let n = 0;
    for (let i = 0; i < this.bullets.length; i++) if (this.bullets[i].owner === ownerId) n++;
    return n;
  }

  getBotState(id) {
    const self = this.getTank(id);
    const enemies = this.tanks.filter((t) => t.id !== id).map((e) => ({
      id: e.id, x: e.x, y: e.y, angle: e.angle, speed: e.speed, omega: e.omega,
      vx: e.vx, vy: e.vy, radius: e.radius, alive: e.alive, weapon: 'normal',
    }));
    const aliveE = enemies.filter((e) => e.alive);
    let nearest = aliveE[0] || enemies[0];
    let bestD = Infinity;
    for (const e of aliveE) {
      const d = Math.hypot(e.x - self.x, e.y - self.y);
      if (d < bestD) { bestD = d; nearest = e; }
    }
    const activeBullets = this.countActiveBullets(id);
    return {
      tick: this.tick, time: this.time, dt: CONFIG_V2.dt, config: CONFIG_V2, maze: this.maze,
      self: {
        id: self.id, x: self.x, y: self.y, angle: self.angle,
        speed: self.speed, omega: self.omega, vx: self.vx, vy: self.vy,
        radius: self.radius, alive: self.alive,
        shootCooldown: self.shootCooldown, activeBullets,
        canShoot: self.alive && self.shootCooldown <= 0 && activeBullets < CONFIG_V2.maxActiveBullets,
        weapon: 'normal', weaponAmmo: 0,
      },
      enemy: nearest,
      enemies,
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
      const dOmega = turnRate * CONFIG_V2.turnSpeed - tank.omega;
      const maxDO = CONFIG_V2.turnAccel * dt;
      tank.omega += Math.max(-maxDO, Math.min(maxDO, dOmega));
      tank.angle = normalizeAngle(tank.angle + tank.omega * dt);

      const moveDir = (cmd.forward ? 1 : 0) - (cmd.backward ? 1 : 0);
      const targetSpd = moveDir > 0 ? CONFIG_V2.forwardSpeed : moveDir < 0 ? -CONFIG_V2.reverseSpeed : 0;
      const isBraking = (targetSpd === 0) || (tank.speed * targetSpd < 0);
      const maxDS = (isBraking ? CONFIG_V2.tankBrake : CONFIG_V2.tankAccel) * dt;
      const dS = targetSpd - tank.speed;
      tank.speed += Math.max(-maxDS, Math.min(maxDS, dS));

      tank.vx = Math.cos(tank.angle) * tank.speed;
      tank.vy = Math.sin(tank.angle) * tank.speed;
      const resolved = resolveCircleWalls(
        tank.x + tank.vx * dt, tank.y + tank.vy * dt,
        tank.radius, this.maze.walls, this.maze.wallThickness
      );
      if (resolved.collided) {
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

    for (let i = 0; i < 4; i++) {
      for (let j = i + 1; j < 4; j++) {
        const a = this.tanks[i], b = this.tanks[j];
        if (!a.alive || !b.alive) continue;
        const dx = b.x - a.x, dy = b.y - a.y, d = Math.hypot(dx, dy), minD = a.radius + b.radius;
        if (d > 1e-6 && d < minD) {
          const p = (minD - d) * 0.5;
          a.x -= (dx / d) * p; a.y -= (dy / d) * p;
          b.x += (dx / d) * p; b.y += (dy / d) * p;
        }
      }
    }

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
        if (segmentCircleHit(prevX, prevY, b.x, b.y, tank.x, tank.y, tank.radius + b.radius) !== null) {
          tank.alive = false;
          this.stats[tank.id].deathTick = this.tick;
          if (isSelf) this.stats[tank.id].selfKilled = true;
          else {
            this.stats[b.owner].kills += 1;
            if (b.bounces > 0) this.stats[b.owner].bounceKills += 1;
          }
          consumed = true;
          break;
        }
      }
      if (!consumed) survivors.push(b);
    }
    this.bullets = survivors;

    const alive = this.tanks.filter((t) => t.alive);
    if (alive.length === 0) {
      this.roundOver = true; this.winner = 'draw';
    } else if (alive.length === 1) {
      if (this.killGraceTimer === null) this.killGraceTimer = CONFIG_V2.postKillGrace;
      this.killGraceTimer -= dt;
      if (this.killGraceTimer <= 0) { this.roundOver = true; this.winner = alive[0].id; }
    } else if (this.time >= this.maxRoundTime) {
      this.roundOver = true; this.winner = 'draw';
    }
  }
}
