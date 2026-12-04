// Deterministic 60Hz Classic Tank Trouble game engine (browser + Node headless shared).

import { SeededRNG } from './rng.js';
import { generateMaze, cellCenter } from './maze.js';
import {
  normalizeAngle,
  angleDiff,
  dist,
  resolveCircleWalls,
  stepBulletPhysics,
  segmentCircleHit,
  traceRay,
  findMazePath,
  hasLineOfSight,
} from './physics.js';

export const CONFIG = {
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
  postKillGrace: 1.6,
  maxRoundTime: 45,
  powerupSpawnInterval: 7.5,
  maxPowerups: 2,
  powerupRadius: 11,
};

const POWERUP_TYPES = ['laser', 'gatling', 'frag'];

export const BOT_HELPERS = {
  normalizeAngle,
  angleDiff,
  dist,
  traceRay,
  findMazePath,
  hasLineOfSight,
};

export class TankTroubleGame {
  constructor(options = {}) {
    this.seed = options.seed ?? 1;
    this.enablePowerups = options.enablePowerups ?? true;
    this.maxRoundTime = options.maxRoundTime ?? CONFIG.maxRoundTime;
    this.recordEvents = options.recordEvents ?? true;
    this.rng = new SeededRNG(this.seed);
    this.maze = generateMaze(this.rng, options.mazeOptions || {});
    this.tick = 0;
    this.time = 0;
    this.bullets = [];
    this.powerups = [];
    this.particles = [];
    this.lasers = [];
    this.nextBulletId = 1;
    this.nextPowerupId = 1;
    this.powerupTimer = 4.0;
    this.roundOver = false;
    this.winner = null; // 'red' | 'green' | 'draw'
    this.endReason = null;
    this.killGraceTimer = null;
    this.events = [];
    this.debugDraw = { red: [], green: [] };
    this.stats = {
      red: { shots: 0, kills: 0, selfKilled: false, powerupsPicked: 0, killedByBounces: 0 },
      green: { shots: 0, kills: 0, selfKilled: false, powerupsPicked: 0, killedByBounces: 0 },
    };

    this.tanks = this._spawnTanks();
  }

  _spawnTanks() {
    const allCells = [];
    for (let r = 0; r < this.maze.rows; r++) {
      for (let c = 0; c < this.maze.cols; c++) allCells.push({ c, r });
    }
    const c1 = this.rng.choice(allCells);
    // Pick second spawn sufficiently far from first spawn
    const farCells = allCells.filter(
      (p) => Math.abs(p.c - c1.c) + Math.abs(p.r - c1.r) >= Math.max(3, Math.floor((this.maze.cols + this.maze.rows) / 3))
    );
    const c2 = this.rng.choice(farCells.length > 0 ? farCells : allCells.filter((p) => p.c !== c1.c || p.r !== c1.r));

    const p1 = cellCenter(this.maze, c1.c, c1.r);
    const p2 = cellCenter(this.maze, c2.c, c2.r);

    return [
      this._makeTank('red', '#d93829', '#a62216', p1.x, p1.y, this.rng.float(-Math.PI, Math.PI)),
      this._makeTank('green', '#2ca02c', '#1c731c', p2.x, p2.y, this.rng.float(-Math.PI, Math.PI)),
    ];
  }

  _makeTank(id, color, darkColor, x, y, angle) {
    return {
      id,
      color,
      darkColor,
      x,
      y,
      angle,
      vx: 0,
      vy: 0,
      radius: CONFIG.tankRadius,
      alive: true,
      shootCooldown: 0,
      weapon: 'normal',
      weaponAmmo: 0,
      gatlingBurst: 0,
      gatlingTimer: 0,
      deathInfo: null,
    };
  }

  getTank(id) {
    return this.tanks.find((t) => t.id === id);
  }

  // Returns clean read-only state snapshot for a given tank's bot.
  getBotState(tankId) {
    const self = this.getTank(tankId);
    const enemy = this.tanks.find((t) => t.id !== tankId);
    const ownBullets = this.bullets.filter((b) => b.owner === tankId).length;

    return {
      tick: this.tick,
      time: this.time,
      dt: CONFIG.dt,
      config: { ...CONFIG },
      maze: this.maze,
      self: {
        id: self.id,
        x: self.x,
        y: self.y,
        angle: self.angle,
        vx: self.vx,
        vy: self.vy,
        radius: self.radius,
        alive: self.alive,
        shootCooldown: self.shootCooldown,
        activeBullets: ownBullets,
        canShoot: self.alive && self.shootCooldown <= 0 && (self.weapon !== 'normal' || ownBullets < CONFIG.maxActiveBullets),
        weapon: self.weapon,
        weaponAmmo: self.weaponAmmo,
      },
      enemy: {
        id: enemy.id,
        x: enemy.x,
        y: enemy.y,
        angle: enemy.angle,
        vx: enemy.vx,
        vy: enemy.vy,
        radius: enemy.radius,
        alive: enemy.alive,
        weapon: enemy.weapon,
      },
      bullets: this.bullets.map((b) => ({
        id: b.id,
        owner: b.owner,
        x: b.x,
        y: b.y,
        vx: b.vx,
        vy: b.vy,
        radius: b.radius,
        age: b.age,
        remainingLife: Math.max(0, b.maxLife - b.age),
        bounces: b.bounces,
        kind: b.kind,
        canHitSelf: b.owner !== tankId || b.age >= CONFIG.selfSafeTime || b.bounces > 0,
      })),
      powerups: this.powerups.map((p) => ({ id: p.id, type: p.type, x: p.x, y: p.y, radius: p.radius })),
    };
  }

  // Advances simulation by 1 tick (1/60s) given controls { red: cmd, green: cmd }.
  step(controls = {}) {
    if (this.roundOver) return;
    const dt = CONFIG.dt;
    this.tick += 1;
    this.time = this.tick * dt;

    // 1. Update tanks
    for (const tank of this.tanks) {
      if (!tank.alive) continue;
      const cmd = controls[tank.id] || {};
      if (cmd.debugLines) this.debugDraw[tank.id] = cmd.debugLines;
      else this.debugDraw[tank.id] = [];

      const turn = (cmd.turnRight ? 1 : 0) - (cmd.turnLeft ? 1 : 0);
      const turnRate = typeof cmd.turn === 'number' ? Math.max(-1, Math.min(1, cmd.turn)) : turn;
      tank.angle = normalizeAngle(tank.angle + turnRate * CONFIG.turnSpeed * dt);

      const moveDir = (cmd.forward ? 1 : 0) - (cmd.backward ? 1 : 0);
      const speed = moveDir > 0 ? CONFIG.forwardSpeed : moveDir < 0 ? -CONFIG.reverseSpeed : 0;
      tank.vx = Math.cos(tank.angle) * speed;
      tank.vy = Math.sin(tank.angle) * speed;

      const resolved = resolveCircleWalls(
        tank.x + tank.vx * dt,
        tank.y + tank.vy * dt,
        tank.radius,
        this.maze.walls,
        this.maze.wallThickness
      );
      tank.x = resolved.x;
      tank.y = resolved.y;

      tank.shootCooldown = Math.max(0, tank.shootCooldown - dt);

      // Gatling burst continuation
      if (tank.gatlingBurst > 0) {
        tank.gatlingTimer -= dt;
        if (tank.gatlingTimer <= 0) {
          this._spawnBullet(tank, {
            speed: CONFIG.bulletSpeed * 1.15,
            radius: 2.6,
            maxLife: 3.5,
            spread: this.rng.float(-0.14, 0.14),
            kind: 'gatling',
          });
          tank.gatlingBurst -= 1;
          tank.gatlingTimer = 0.055;
        }
      }

      if (cmd.shoot && tank.shootCooldown <= 0) {
        this._handleShoot(tank);
      }
    }

    // Resolve tank-vs-tank overlap
    if (this.tanks[0].alive && this.tanks[1].alive) {
      const a = this.tanks[0];
      const b = this.tanks[1];
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const d = Math.hypot(dx, dy);
      const minD = a.radius + b.radius;
      if (d > 1e-6 && d < minD) {
        const push = (minD - d) * 0.5;
        a.x -= (dx / d) * push;
        a.y -= (dy / d) * push;
        b.x += (dx / d) * push;
        b.y += (dy / d) * push;
      }
    }

    // 2. Powerup spawning & pickup
    if (this.enablePowerups) {
      this._stepPowerups(dt);
    }

    // 3. Bullets movement, reflection, and hit checks
    this._stepBullets(dt);

    // 4. Visual effects decay (particles & laser beams)
    for (let i = this.particles.length - 1; i >= 0; i--) {
      const p = this.particles[i];
      p.x += p.vx * dt;
      p.y += p.vy * dt;
      p.vx *= 0.94;
      p.vy *= 0.94;
      p.life -= dt;
      if (p.life <= 0) this.particles.splice(i, 1);
    }
    for (let i = this.lasers.length - 1; i >= 0; i--) {
      this.lasers[i].life -= dt;
      if (this.lasers[i].life <= 0) this.lasers.splice(i, 1);
    }

    // 5. Round completion & classic grace window
    const aliveTanks = this.tanks.filter((t) => t.alive);
    if (aliveTanks.length < 2 && this.killGraceTimer === null) {
      this.killGraceTimer = CONFIG.postKillGrace;
    }
    if (this.killGraceTimer !== null) {
      this.killGraceTimer -= dt;
      if (this.killGraceTimer <= 0 || aliveTanks.length === 0) {
        this._finishRound();
      }
    } else if (this.time >= this.maxRoundTime) {
      this.roundOver = true;
      this.winner = 'draw';
      this.endReason = 'timeout';
    }
  }

  _muzzlePos(tank) {
    const mx = tank.x + Math.cos(tank.angle) * (CONFIG.turretLength + 2);
    const my = tank.y + Math.sin(tank.angle) * (CONFIG.turretLength + 2);
    // Prevent shooting through a wall when pressed directly against it
    if (!hasLineOfSight(this.maze, tank.x, tank.y, mx, my, 2.5)) {
      return { x: tank.x + Math.cos(tank.angle) * (tank.radius * 0.6), y: tank.y + Math.sin(tank.angle) * (tank.radius * 0.6) };
    }
    return { x: mx, y: my };
  }

  _handleShoot(tank) {
    if (tank.weapon === 'laser') {
      this._fireLaser(tank);
      tank.weapon = 'normal';
      tank.weaponAmmo = 0;
      tank.shootCooldown = 0.35;
      this.stats[tank.id].shots += 1;
      return;
    }
    if (tank.weapon === 'gatling') {
      tank.gatlingBurst = 10;
      tank.gatlingTimer = 0;
      tank.weapon = 'normal';
      tank.weaponAmmo = 0;
      tank.shootCooldown = 0.65;
      this.stats[tank.id].shots += 1;
      return;
    }
    if (tank.weapon === 'frag') {
      this._spawnBullet(tank, { speed: CONFIG.bulletSpeed * 0.95, radius: 4.5, maxLife: 2.2, kind: 'frag' });
      tank.weapon = 'normal';
      tank.weaponAmmo = 0;
      tank.shootCooldown = 0.3;
      this.stats[tank.id].shots += 1;
      return;
    }

    const activeCount = this.bullets.filter((b) => b.owner === tank.id && b.kind === 'normal').length;
    if (activeCount >= CONFIG.maxActiveBullets) return;
    this._spawnBullet(tank, { speed: CONFIG.bulletSpeed, radius: CONFIG.bulletRadius, maxLife: CONFIG.bulletLifetime, kind: 'normal' });
    tank.shootCooldown = CONFIG.shootCooldown;
    this.stats[tank.id].shots += 1;
  }

  _spawnBullet(tank, opts) {
    const muzzle = this._muzzlePos(tank);
    const ang = tank.angle + (opts.spread || 0);
    this.bullets.push({
      id: this.nextBulletId++,
      owner: tank.id,
      x: muzzle.x,
      y: muzzle.y,
      vx: Math.cos(ang) * opts.speed,
      vy: Math.sin(ang) * opts.speed,
      radius: opts.radius,
      age: 0,
      maxLife: opts.maxLife,
      bounces: 0,
      kind: opts.kind,
    });
  }

  _fireLaser(tank) {
    const muzzle = this._muzzlePos(tank);
    const targets = this.tanks
      .filter((t) => t.alive)
      .map((t) => ({
        id: t.id,
        x: t.x,
        y: t.y,
        radius: t.radius,
        ignoreFirstBounce: t.id === tank.id,
      }));
    const res = traceRay(this.maze, muzzle.x, muzzle.y, tank.angle, {
      maxDist: 1600,
      maxBounces: 5,
      bulletRadius: 2.5,
      targets,
    });
    this.lasers.push({ points: res.points, color: tank.color, life: 0.35, maxLife: 0.35 });
    if (res.hitTarget) {
      const victim = this.getTank(res.hitTarget.id);
      if (victim && victim.alive) {
        this._killTank(victim, tank.id, 'laser', res.hitTarget.bounces);
      }
    }
  }

  _stepPowerups(dt) {
    this.powerupTimer -= dt;
    if (this.powerupTimer <= 0 && this.powerups.length < CONFIG.maxPowerups) {
      const c = this.rng.int(0, this.maze.cols - 1);
      const r = this.rng.int(0, this.maze.rows - 1);
      const pos = cellCenter(this.maze, c, r);
      const occupied = this.powerups.some((p) => dist(p.x, p.y, pos.x, pos.y) < 25) ||
        this.tanks.some((t) => t.alive && dist(t.x, t.y, pos.x, pos.y) < 40);
      if (!occupied) {
        this.powerups.push({
          id: this.nextPowerupId++,
          type: this.rng.choice(POWERUP_TYPES),
          x: pos.x,
          y: pos.y,
          radius: CONFIG.powerupRadius,
        });
      }
      this.powerupTimer = CONFIG.powerupSpawnInterval;
    }

    for (let i = this.powerups.length - 1; i >= 0; i--) {
      const p = this.powerups[i];
      for (const tank of this.tanks) {
        if (!tank.alive || tank.weapon !== 'normal') continue;
        if (dist(tank.x, tank.y, p.x, p.y) <= tank.radius + p.radius) {
          tank.weapon = p.type;
          tank.weaponAmmo = 1;
          this.stats[tank.id].powerupsPicked += 1;
          this.powerups.splice(i, 1);
          break;
        }
      }
    }
  }

  _stepBullets(dt) {
    for (let i = this.bullets.length - 1; i >= 0; i--) {
      const b = this.bullets[i];
      const prevX = b.x;
      const prevY = b.y;
      b.age += dt;

      if (b.age >= b.maxLife) {
        if (b.kind === 'frag') this._explodeFrag(b);
        this.bullets.splice(i, 1);
        continue;
      }

      stepBulletPhysics(b, dt, this.maze.walls, this.maze.wallThickness);

      let hit = false;
      for (const tank of this.tanks) {
        if (!tank.alive) continue;
        const canHit = b.owner !== tank.id || b.age >= CONFIG.selfSafeTime || b.bounces > 0;
        if (!canHit) continue;
        const hitT = segmentCircleHit(prevX, prevY, b.x, b.y, tank.x, tank.y, tank.radius + b.radius);
        if (hitT !== null) {
          this._killTank(tank, b.owner, b.kind, b.bounces);
          hit = true;
          break;
        }
      }
      if (hit) this.bullets.splice(i, 1);
    }
  }

  _explodeFrag(b) {
    const count = 6;
    for (let k = 0; k < count; k++) {
      const ang = (Math.PI * 2 * k) / count + this.rng.float(-0.1, 0.1);
      this.bullets.push({
        id: this.nextBulletId++,
        owner: b.owner,
        x: b.x,
        y: b.y,
        vx: Math.cos(ang) * CONFIG.bulletSpeed * 1.05,
        vy: Math.sin(ang) * CONFIG.bulletSpeed * 1.05,
        radius: 2.5,
        age: CONFIG.selfSafeTime,
        maxLife: 2.2,
        bounces: 1,
        kind: 'shrapnel',
      });
    }
  }

  _killTank(victim, killerId, weaponKind, bounces) {
    victim.alive = false;
    const isSelf = victim.id === killerId;
    victim.deathInfo = {
      tick: this.tick,
      time: Number(this.time.toFixed(2)),
      killer: killerId,
      isSelf,
      weapon: weaponKind,
      bounces,
      x: Number(victim.x.toFixed(1)),
      y: Number(victim.y.toFixed(1)),
    };
    if (isSelf) {
      this.stats[victim.id].selfKilled = true;
    } else {
      this.stats[killerId].kills += 1;
      this.stats[killerId].killedByBounces = bounces;
    }
    if (this.recordEvents) {
      this.events.push({ type: 'kill', victim: victim.id, ...victim.deathInfo });
    }
    for (let i = 0; i < 18; i++) {
      const ang = this.rng.float(0, Math.PI * 2);
      const spd = this.rng.float(40, 170);
      this.particles.push({
        x: victim.x,
        y: victim.y,
        vx: Math.cos(ang) * spd,
        vy: Math.sin(ang) * spd,
        size: this.rng.float(2.5, 5.5),
        color: i % 3 === 0 ? '#222222' : victim.color,
        life: this.rng.float(0.35, 0.85),
        maxLife: 0.85,
      });
    }
  }

  _finishRound() {
    this.roundOver = true;
    const redAlive = this.getTank('red').alive;
    const greenAlive = this.getTank('green').alive;
    if (redAlive && !greenAlive) {
      this.winner = 'red';
      this.endReason = this.stats.green.selfKilled ? 'green_self_kill' : 'red_kill';
    } else if (greenAlive && !redAlive) {
      this.winner = 'green';
      this.endReason = this.stats.red.selfKilled ? 'red_self_kill' : 'green_kill';
    } else {
      this.winner = 'draw';
      this.endReason = 'mutual_destruction';
    }
  }

  getSummary() {
    return {
      seed: this.seed,
      winner: this.winner,
      endReason: this.endReason,
      ticks: this.tick,
      durationSec: Number(this.time.toFixed(2)),
      mazeSize: `${this.maze.cols}x${this.maze.rows}`,
      stats: this.stats,
      events: this.events,
    };
  }
}
