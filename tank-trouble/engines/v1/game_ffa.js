// Deterministic 60Hz 4-Tank Free-For-All (FFA) Tank Trouble engine (browser + Node headless shared).
// Zero changes to 1v1 engine/game.js; 100% backwards-compatible with 1v1 bots via state.enemy (nearest alive)
// while also exposing full multi-agent state.enemies for native FFA bots.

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
import { CONFIG, BOT_HELPERS } from './game.js';

export { CONFIG, BOT_HELPERS };

export const FFA_SLOTS = [
  { id: 'red',    color: '#d93829', darkColor: '#a62216' },
  { id: 'green',  color: '#2ca02c', darkColor: '#1c731c' },
  { id: 'blue',   color: '#2563eb', darkColor: '#1d4ed8' },
  { id: 'purple', color: '#9333ea', darkColor: '#6b21a8' },
];

export class TankTroubleFFAGame {
  constructor(options = {}) {
    this.seed = options.seed ?? 1;
    this.enablePowerups = options.enablePowerups ?? false;
    this.maxRoundTime = options.maxRoundTime ?? 45;
    this.recordEvents = options.recordEvents ?? false;
    this.rng = new SeededRNG(this.seed);
    // Slightly roomier maze for 4 tanks while keeping identical 72px cell geometry
    const cols = options.mazeOptions?.cols ?? this.rng.int(8, 11);
    const rows = options.mazeOptions?.rows ?? this.rng.int(6, 8);
    this.maze = generateMaze(this.rng, { cols, rows, ...(options.mazeOptions || {}) });
    this.tick = 0;
    this.time = 0;
    this.bullets = [];
    this.powerups = [];
    this.particles = [];
    this.lasers = [];
    this.nextBulletId = 1;
    this.roundOver = false;
    this.winner = null; // slot id or 'draw'
    this.endReason = null;
    this.killGraceTimer = null;
    this.events = [];
    this.slots = FFA_SLOTS.slice(0, options.slots === 3 ? 3 : 4);
    this.debugDraw = {};
    this.stats = {};
    for (const s of this.slots) {
      this.debugDraw[s.id] = [];
      this.stats[s.id] = { shots: 0, kills: 0, selfKilled: false, bounceKills: 0, deathTick: null };
    }
    this.tanks = this._spawnTanks();
  }

  _spawnTanks() {
    const allCells = [];
    for (let r = 0; r < this.maze.rows; r++) {
      for (let c = 0; c < this.maze.cols; c++) allCells.push({ c, r });
    }
    // Greedy farthest-point sampling so 4 spawns are well-separated across the maze
    const chosen = [this.rng.choice(allCells)];
    while (chosen.length < this.slots.length) {
      let bestDist = -1;
      let candidates = [];
      for (const cell of allCells) {
        let minD = Infinity;
        for (const p of chosen) {
          const d = Math.abs(cell.c - p.c) + Math.abs(cell.r - p.r);
          if (d < minD) minD = d;
        }
        if (minD > bestDist) {
          bestDist = minD;
          candidates = [cell];
        } else if (minD === bestDist) {
          candidates.push(cell);
        }
      }
      chosen.push(this.rng.choice(candidates));
    }
    // Shuffle chosen spawns across slots using RNG so slot 0 has no positional advantage
    this.rng.shuffle(chosen);
    return this.slots.map((slot, i) => {
      const pos = cellCenter(this.maze, chosen[i].c, chosen[i].r);
      return {
        id: slot.id,
        color: slot.color,
        darkColor: slot.darkColor,
        x: pos.x,
        y: pos.y,
        angle: this.rng.float(-Math.PI, Math.PI),
        vx: 0,
        vy: 0,
        radius: CONFIG.tankRadius,
        alive: true,
        shootCooldown: 0,
        weapon: 'normal',
        weaponAmmo: 0,
        deathInfo: null,
      };
    });
  }

  getTank(id) {
    return this.tanks.find((t) => t.id === id);
  }

  getBotState(tankId) {
    const self = this.getTank(tankId);
    const others = this.tanks.filter((t) => t.id !== tankId);
    const aliveOthers = others.filter((t) => t.alive);
    let nearest = aliveOthers[0] || others[0];
    let bestD = Infinity;
    for (const o of aliveOthers) {
      const d = dist(self.x, self.y, o.x, o.y);
      if (d < bestD) {
        bestD = d;
        nearest = o;
      }
    }
    const ownBullets = this.bullets.filter((b) => b.owner === tankId).length;
    const snap = (t) => ({
      id: t.id, x: t.x, y: t.y, angle: t.angle, vx: t.vx, vy: t.vy,
      radius: t.radius, alive: t.alive, weapon: t.weapon,
    });

    return {
      tick: this.tick,
      time: this.time,
      dt: CONFIG.dt,
      mode: 'ffa4',
      config: { ...CONFIG, maxRoundTime: this.maxRoundTime },
      maze: this.maze,
      self: {
        id: self.id, x: self.x, y: self.y, angle: self.angle, vx: self.vx, vy: self.vy,
        radius: self.radius, alive: self.alive, shootCooldown: self.shootCooldown,
        activeBullets: ownBullets,
        canShoot: self.alive && self.shootCooldown <= 0 && ownBullets < CONFIG.maxActiveBullets,
        weapon: self.weapon, weaponAmmo: self.weaponAmmo,
      },
      enemy: snap(nearest),
      enemies: others.map(snap),
      bullets: this.bullets.map((b) => ({
        id: b.id, owner: b.owner, x: b.x, y: b.y, vx: b.vx, vy: b.vy,
        radius: b.radius, age: b.age, remainingLife: Math.max(0, b.maxLife - b.age),
        bounces: b.bounces, kind: b.kind,
        canHitSelf: b.owner !== tankId || b.age >= CONFIG.selfSafeTime || b.bounces > 0,
      })),
      powerups: [],
    };
  }

  step(controls = {}) {
    if (this.roundOver) return;
    const dt = CONFIG.dt;
    this.tick += 1;
    this.time = this.tick * dt;

    // 1. Update alive tanks
    for (const tank of this.tanks) {
      if (!tank.alive) continue;
      const cmd = controls[tank.id] || {};
      this.debugDraw[tank.id] = cmd.debugLines || [];

      const turn = (cmd.turnRight ? 1 : 0) - (cmd.turnLeft ? 1 : 0);
      const turnRate = typeof cmd.turn === 'number' ? Math.max(-1, Math.min(1, cmd.turn)) : turn;
      tank.angle = normalizeAngle(tank.angle + turnRate * CONFIG.turnSpeed * dt);

      const moveDir = (cmd.forward ? 1 : 0) - (cmd.backward ? 1 : 0);
      const speed = moveDir > 0 ? CONFIG.forwardSpeed : moveDir < 0 ? -CONFIG.reverseSpeed : 0;
      tank.vx = Math.cos(tank.angle) * speed;
      tank.vy = Math.sin(tank.angle) * speed;

      const resolved = resolveCircleWalls(
        tank.x + tank.vx * dt, tank.y + tank.vy * dt,
        tank.radius, this.maze.walls, this.maze.wallThickness
      );
      tank.x = resolved.x;
      tank.y = resolved.y;

      tank.shootCooldown = Math.max(0, tank.shootCooldown - dt);
      if (cmd.shoot && tank.shootCooldown <= 0) {
        this._handleShoot(tank);
      }
    }

    // Pairwise tank-vs-tank overlap resolution across all 6 pairs
    for (let i = 0; i < this.tanks.length; i++) {
      const a = this.tanks[i];
      if (!a.alive) continue;
      for (let j = i + 1; j < this.tanks.length; j++) {
        const b = this.tanks[j];
        if (!b.alive) continue;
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
    }

    // 2. Step bullets & check hits
    for (let i = this.bullets.length - 1; i >= 0; i--) {
      const b = this.bullets[i];
      const prevX = b.x, prevY = b.y;
      b.age += dt;
      if (b.age >= b.maxLife) {
        this.bullets.splice(i, 1);
        continue;
      }
      stepBulletPhysics(b, dt, this.maze.walls, this.maze.wallThickness);
      let hit = false;
      for (const tank of this.tanks) {
        if (!tank.alive) continue;
        const canHit = b.owner !== tank.id || b.age >= CONFIG.selfSafeTime || b.bounces > 0;
        if (!canHit) continue;
        if (segmentCircleHit(prevX, prevY, b.x, b.y, tank.x, tank.y, tank.radius + b.radius) !== null) {
          this._killTank(tank, b.owner, b.kind, b.bounces);
          hit = true;
          break;
        }
      }
      if (hit) this.bullets.splice(i, 1);
    }

    // 3. Particle decay (browser visual)
    for (let i = this.particles.length - 1; i >= 0; i--) {
      const p = this.particles[i];
      p.x += p.vx * dt; p.y += p.vy * dt;
      p.vx *= 0.94; p.vy *= 0.94; p.life -= dt;
      if (p.life <= 0) this.particles.splice(i, 1);
    }

    // 4. Round end check (<= 1 alive triggers classic grace window)
    const aliveTanks = this.tanks.filter((t) => t.alive);
    if (aliveTanks.length <= 1 && this.killGraceTimer === null) {
      this.killGraceTimer = CONFIG.postKillGrace;
    }
    if (this.killGraceTimer !== null) {
      this.killGraceTimer -= dt;
      if (this.killGraceTimer <= 0 || aliveTanks.length === 0) {
        this._finishRound('elimination');
      }
    } else if (this.time >= this.maxRoundTime) {
      this._finishRound('timeout');
    }
  }

  _muzzlePos(tank) {
    const mx = tank.x + Math.cos(tank.angle) * (CONFIG.turretLength + 2);
    const my = tank.y + Math.sin(tank.angle) * (CONFIG.turretLength + 2);
    if (!hasLineOfSight(this.maze, tank.x, tank.y, mx, my, 2.5)) {
      return { x: tank.x + Math.cos(tank.angle) * (tank.radius * 0.6), y: tank.y + Math.sin(tank.angle) * (tank.radius * 0.6) };
    }
    return { x: mx, y: my };
  }

  _handleShoot(tank) {
    const activeCount = this.bullets.filter((b) => b.owner === tank.id).length;
    if (activeCount >= CONFIG.maxActiveBullets) return;
    const muzzle = this._muzzlePos(tank);
    this.bullets.push({
      id: this.nextBulletId++,
      owner: tank.id,
      x: muzzle.x, y: muzzle.y,
      vx: Math.cos(tank.angle) * CONFIG.bulletSpeed,
      vy: Math.sin(tank.angle) * CONFIG.bulletSpeed,
      radius: CONFIG.bulletRadius,
      age: 0, maxLife: CONFIG.bulletLifetime, bounces: 0, kind: 'normal',
    });
    tank.shootCooldown = CONFIG.shootCooldown;
    this.stats[tank.id].shots += 1;
  }

  _killTank(victim, killerId, weaponKind, bounces) {
    victim.alive = false;
    const isSelf = victim.id === killerId;
    this.stats[victim.id].deathTick = this.tick;
    victim.deathInfo = {
      tick: this.tick, time: Number(this.time.toFixed(2)),
      killer: killerId, isSelf, weapon: weaponKind, bounces,
    };
    if (isSelf) {
      this.stats[victim.id].selfKilled = true;
    } else {
      this.stats[killerId].kills += 1;
      if (bounces > 0) this.stats[killerId].bounceKills += 1;
    }
    if (this.recordEvents) {
      this.events.push({ type: 'kill', victim: victim.id, ...victim.deathInfo });
    }
    for (let i = 0; i < 14; i++) {
      const ang = this.rng.float(0, Math.PI * 2);
      const spd = this.rng.float(40, 170);
      this.particles.push({
        x: victim.x, y: victim.y, vx: Math.cos(ang) * spd, vy: Math.sin(ang) * spd,
        size: this.rng.float(2.5, 5.5), color: i % 3 === 0 ? '#222222' : victim.color,
        life: this.rng.float(0.35, 0.85), maxLife: 0.85,
      });
    }
  }

  _finishRound(reason) {
    this.roundOver = true;
    this.endReason = reason;
    const alive = this.tanks.filter((t) => t.alive);
    this.winner = alive.length === 1 ? alive[0].id : 'draw';
  }

  // Exact placement ranking: survivors rank above dead; dead ranked by later deathTick (ties broken by exact tie group).
  getPlacements() {
    const items = this.tanks.map((t) => {
      const st = this.stats[t.id];
      // Primary score: alive = Infinity, else deathTick; secondary tie-break NOT applied to survival rank so exact simultaneous deaths share rank
      const survKey = t.alive ? 1e9 : (st.deathTick ?? 0);
      return {
        slot: t.id,
        alive: t.alive,
        survKey,
        kills: st.kills,
        selfKilled: st.selfKilled,
        bounceKills: st.bounceKills,
        deathTick: st.deathTick,
      };
    });
    items.sort((a, b) => b.survKey - a.survKey || b.kills - a.kills);
    // Assign average ranks for exact ties on (survKey, kills)
    let i = 0;
    while (i < items.length) {
      let j = i;
      while (j + 1 < items.length && items[j + 1].survKey === items[i].survKey && items[j + 1].kills === items[i].kills) {
        j += 1;
      }
      const avgRank = (i + 1 + j + 1) / 2;
      for (let k = i; k <= j; k++) items[k].rank = avgRank;
      i = j + 1;
    }
    return items;
  }
}
