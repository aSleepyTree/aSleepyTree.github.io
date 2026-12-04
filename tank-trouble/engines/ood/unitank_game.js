// UniTank Unified 60Hz Deterministic Reference Engine (JS).
// Supports:
//  - Instant V1 OR inertia V2/Ice/Heavy kinematics + optional firing recoil
//  - Constant OR accelerating/decelerating OR bounce-speed-scaled bullets
//  - 2 / 3 / 4 tanks (1v1 & 4-FFA unified in one class)
//  - Classic V1 powerups (laser / gatling / frag) toggleable via spec.enablePowerups
//  - Strict Zero-Config Blind Mode (hideConfig: true) + legacy compat state mode
//  - 100% 1:1 numerical parity with frozen engine/game.js, game_v2.js, and game_v2_ffa.js

import { SeededRNG } from '../v1/rng.js';
import { generateMaze, cellCenter } from '../v1/maze.js';
import {
  normalizeAngle, angleDiff, dist,
  resolveCircleWalls, stepBulletPhysics, segmentCircleHit,
  traceRay, findMazePath, hasLineOfSight,
} from '../v1/physics.js';
import { TANK_SLOTS, CLASSIC_POWERUP_TYPES, EVENT_FLAGS, ZONE_EFFECT_MAP, UNITANK_LIMITS, makeSpec } from './spec.js';

export const UNITANK_HELPERS = {
  normalizeAngle,
  angleDiff,
  dist,
  traceRay,
  findMazePath,
  hasLineOfSight,
};

// Swept bullet physics extended with optional tangential bulletAccel, bounceSpeedMul,
// bulletCurve, bulletHoming, and bulletWallMode ('reflect' | 'absorb' | 'phase1').
function stepUniBulletPhysics(b, dt, walls, wallThickness, spec, tanks) {
  if (spec.bulletAccel === 0 && spec.bounceSpeedMul === 1.0 && spec.bulletCurve === 0 &&
      spec.bulletHoming === 0 && spec.bulletWallMode === 'reflect') {
    return stepBulletPhysics(b, dt, walls, wallThickness);
  }
  if (spec.bulletCurve !== 0 || spec.bulletHoming !== 0) {
    let dAng = spec.bulletCurve * dt;
    if (spec.bulletHoming !== 0 && tanks) {
      let bestD = Infinity, bestAng = null;
      for (let k = 0; k < tanks.length; k++) {
        const t = tanks[k];
        if (!t.alive || (t.id === b.owner && b.age < spec.selfSafeTime && b.bounces === 0)) continue;
        const d = Math.hypot(t.x - b.x, t.y - b.y);
        if (d < bestD && d > 1e-3) { bestD = d; bestAng = Math.atan2(t.y - b.y, t.x - b.x); }
      }
      if (bestAng !== null) {
        const curA = Math.atan2(b.vy, b.vx);
        const diff = angleDiff(curA, bestAng);
        const maxH = spec.bulletHoming * dt;
        dAng += Math.max(-maxH, Math.min(maxH, diff));
      }
    }
    if (dAng !== 0) {
      const c = Math.cos(dAng), sn = Math.sin(dAng);
      const nvx = b.vx * c - b.vy * sn, nvy = b.vx * sn + b.vy * c;
      b.vx = nvx; b.vy = nvy;
    }
  }
  if (spec.bulletAccel !== 0) {
    const spd = Math.hypot(b.vx, b.vy);
    if (spd > 1e-6) {
      const nextSpd = Math.max(spec.bulletMinSpeed, Math.min(spec.bulletMaxSpeed, spd + spec.bulletAccel * dt));
      const scale = nextSpd / spd;
      b.vx *= scale; b.vy *= scale;
    }
  }
  if (spec.bulletWallMode === 'phase1' && !b.phasedWall) {
    const prevX = b.x, prevY = b.y, prevVx = b.vx, prevVy = b.vy, prevB = b.bounces;
    const hit = stepBulletPhysics(b, dt, walls, wallThickness);
    if (hit > 0) {
      b.x = prevX + prevVx * dt; b.y = prevY + prevVy * dt;
      b.vx = prevVx; b.vy = prevVy; b.bounces = prevB; b.phasedWall = true;
      return 0;
    }
    return 0;
  }
  const prevBounces = b.bounces;
  const bounced = stepBulletPhysics(b, dt, walls, wallThickness);
  if (bounced > 0 && spec.bulletWallMode === 'absorb') {
    b.absorbed = true;
    return bounced;
  }
  if (bounced > 0 && spec.bounceSpeedMul !== 1.0) {
    const mul = Math.pow(spec.bounceSpeedMul, b.bounces - prevBounces);
    const spd = Math.hypot(b.vx, b.vy);
    if (spd > 1e-6) {
      const nextSpd = Math.max(spec.bulletMinSpeed, Math.min(spec.bulletMaxSpeed, spd * mul));
      const scale = nextSpd / spd;
      b.vx *= scale; b.vy *= scale;
    }
  }
  return bounced;
}

export class UniTankGame {
  constructor(options = {}) {
    this.spec = makeSpec(options.spec || {});
    this.seed = options.seed ?? 1;
    this.maxRoundTime = options.maxRoundTime ?? this.spec.maxRoundTime;
    this.enablePowerups = options.enablePowerups ?? this.spec.enablePowerups;
    this.hideConfig = options.hideConfig ?? this.spec.hideConfig;
    this.recordEvents = options.recordEvents ?? false;
    this.trialMeta = options.trialMeta ?? null; // { trialId, roundIndex, roundsPerTrial, prevRoundOutcomeBySlot }

    this.rng = new SeededRNG(this.seed);
    const s = this.spec;
    let mazeOpts;
    if (s.compatMode === 'v1') {
      mazeOpts = options.mazeOptions || {};
    } else {
      const cols = options.cols ?? this.rng.int(s.colsMin, s.colsMax);
      const rows = options.rows ?? this.rng.int(s.rowsMin, s.rowsMax);
      mazeOpts = {
        cols, rows,
        cellSize: s.cellSize,
        wallThickness: s.wallThickness,
        extraOpenRatio: s.extraOpenRatio,
      };
    }
    this.maze = generateMaze(this.rng, mazeOpts);

    this.tick = 0;
    this.time = 0;
    this.bullets = [];
    this.powerups = [];
    this.zones = [];
    this.particles = [];
    this.lasers = [];
    this.nextBulletId = 1;
    this.nextPowerupId = 1;
    this.powerupTimer = s.powerupInitialDelay;
    this.roundOver = false;
    this.winner = null;
    this.endReason = null;
    this.killGraceTimer = null;
    this.events = [];

    this.slots = TANK_SLOTS.slice(0, s.numTanks);
    this.stats = {};
    for (const sid of this.slots) {
      this.stats[sid] = {
        shots: 0, kills: 0, selfKilled: false, wallKilled: false,
        bounceKills: 0, powerupsPicked: 0, killedByBounces: 0, deathTick: null,
        deathCause: null,
      };
    }
    this.tanks = this._spawnTanks();
    if (s.zoneCount > 0 && s.zoneRulePack > 0) this._spawnZones();
  }

  _spawnZones() {
    const s = this.spec;
    const count = Math.min(UNITANK_LIMITS.MAX_ZONES, Math.max(0, Math.round(s.zoneCount)));
    // Deterministic per-Trial anonymous colorId permutation (same mapping across all rounds of a Trial!)
    const trialKey = (this.trialMeta?.trialId ?? 0) * 7919 + 13;
    const colorOrder = [0, 1, 2, 3];
    for (let i = 3; i > 0; i--) {
      const j = Math.abs((trialKey * (i + 3) + i * 31)) % (i + 1);
      const tmp = colorOrder[i]; colorOrder[i] = colorOrder[j]; colorOrder[j] = tmp;
    }
    const packEffects = s.zoneRulePack === 1
      ? [ZONE_EFFECT_MAP.mine, ZONE_EFFECT_MAP.speed, ZONE_EFFECT_MAP.mud]
      : s.zoneRulePack === 2
        ? [ZONE_EFFECT_MAP.mine, ZONE_EFFECT_MAP.portal, ZONE_EFFECT_MAP.portal]
        : [ZONE_EFFECT_MAP.mine, ZONE_EFFECT_MAP.gravity, ZONE_EFFECT_MAP.speed];
    const { cols, rows } = this.maze;
    for (let z = 0; z < count; z++) {
      for (let tries = 0; tries < 20; tries++) {
        const c = this.rng.int(0, cols - 1);
        const r = this.rng.int(0, rows - 1);
        const pos = cellCenter(this.maze, c, r);
        const nearTank = this.tanks.some((t) => dist(t.x, t.y, pos.x, pos.y) < 55);
        const nearZone = this.zones.some((zn) => dist(zn.x, zn.y, pos.x, pos.y) < 42);
        if (!nearTank && !nearZone) {
          const eff = packEffects[z % packEffects.length];
          const colorId = colorOrder[eff % 4];
          this.zones.push({
            id: z + 1, x: pos.x, y: pos.y, radius: 22.0,
            colorId, effect: eff, active: true,
          });
          break;
        }
      }
    }
  }

  _spawnTanks() {
    const s = this.spec;
    const { cols, rows } = this.maze;
    const cells = [];
    for (let r = 0; r < rows; r++) for (let c = 0; c < cols; c++) cells.push({ c, r });

    const makeTank = (id, p, angle, slotIdx) => ({
      id, x: p.x, y: p.y, angle,
      speed: 0, omega: 0, vx: 0, vy: 0,
      prevVx: 0, prevVy: 0, prevOmega: 0,
      prevCmd: { move: 0, turn: 0, shoot: false, forward: false, backward: false, turnLeft: false, turnRight: false },
      eventFlags: 0,
      radius: s.tankRadius,
      hp: Math.max(1, Math.round(s.tankMaxHp || 1)),
      maxHp: Math.max(1, Math.round(s.tankMaxHp || 1)),
      team: s.teamMode === 1 ? (slotIdx % 2) : slotIdx,
      portalCooldown: 0,
      alive: true, shootCooldown: 0,
      weapon: 'normal', weaponAmmo: 0,
      gatlingBurst: 0, gatlingTimer: 0,
      deathInfo: null,
    });

    if (s.compatMode === 'v1' && s.numTanks === 2) {
      const c1 = this.rng.choice(cells);
      const minD = Math.max(3, Math.floor((cols + rows) / 3));
      const far = cells.filter((p) => Math.abs(p.c - c1.c) + Math.abs(p.r - c1.r) >= minD);
      const c2 = this.rng.choice(far.length > 0 ? far : cells.filter((p) => p.c !== c1.c || p.r !== c1.r));
      return [
        makeTank('red', cellCenter(this.maze, c1.c, c1.r), this.rng.float(-Math.PI, Math.PI), 0),
        makeTank('green', cellCenter(this.maze, c2.c, c2.r), this.rng.float(-Math.PI, Math.PI), 1),
      ];
    }

    if (s.compatMode === 'v2' && s.numTanks === 2) {
      const pick = (arr) => arr[this.rng.int(0, arr.length - 1)];
      const c1 = pick(cells);
      const far = cells.filter((k) => Math.abs(k.c - c1.c) + Math.abs(k.r - c1.r) >= 4);
      const c2 = pick(far.length ? far : cells.filter((k) => k !== c1));
      return [
        makeTank('red', cellCenter(this.maze, c1.c, c1.r), this.rng.float(-Math.PI, Math.PI), 0),
        makeTank('green', cellCenter(this.maze, c2.c, c2.r), this.rng.float(-Math.PI, Math.PI), 1),
      ];
    }

    // Unified 2~4 tank spawn (exact parity with game_v2_ffa.js when numTanks === 4)
    this.rng.shuffle(cells);
    const chosen = [];
    const minDist = s.numTanks === 2 ? 4 : 3;
    for (const cell of cells) {
      if (chosen.every((k) => Math.abs(k.c - cell.c) + Math.abs(k.r - cell.r) >= minDist)) {
        chosen.push(cell);
        if (chosen.length === s.numTanks) break;
      }
    }
    while (chosen.length < s.numTanks) chosen.push(cells[chosen.length]);
    return this.slots.map((id, i) =>
      makeTank(id, cellCenter(this.maze, chosen[i].c, chosen[i].r), this.rng.float(-Math.PI, Math.PI), i)
    );
  }

  getTank(id) {
    for (let i = 0; i < this.tanks.length; i++) if (this.tanks[i].id === id) return this.tanks[i];
    return null;
  }

  countActiveBullets(ownerId, normalOnly = false) {
    let n = 0;
    for (let i = 0; i < this.bullets.length; i++) {
      const b = this.bullets[i];
      if (b.owner === ownerId && (!normalOnly || b.kind === 'normal')) n++;
    }
    return n;
  }

  // Returns read-only state snapshot.
  // When blind === true (default for UniTank-MetaRL), config & bullet remainingLife are withheld so
  // ZERO hidden engine constants leak; observable motion deltas (dvx, dvy, prevCmd) are provided.
  getBotState(id, opts = {}) {
    const blind = opts.blind ?? this.hideConfig;
    const s = this.spec;
    const self = this.getTank(id);
    const visR = s.visionRadius > 0 ? s.visionRadius : Infinity;
    const enemies = [];
    for (let i = 0; i < this.tanks.length; i++) {
      const e = this.tanks[i];
      if (e.id === id) continue;
      if (visR < Infinity && Math.hypot(e.x - self.x, e.y - self.y) > visR) continue;
      enemies.push({
        id: e.id, x: e.x, y: e.y, angle: e.angle,
        speed: e.speed, omega: e.omega, vx: e.vx, vy: e.vy,
        dvx: e.vx - e.prevVx, dvy: e.vy - e.prevVy,
        radius: e.radius, alive: e.alive, weapon: e.weapon,
        hp: e.hp, maxHp: e.maxHp, team: e.team, isAlly: s.teamMode === 1 && e.team === self.team,
      });
    }
    let nearest = enemies[0] || null;
    let bestD = Infinity;
    for (let i = 0; i < enemies.length; i++) {
      const e = enemies[i];
      if (!e.alive || e.isAlly) continue;
      const d = Math.hypot(e.x - self.x, e.y - self.y);
      if (d < bestD) { bestD = d; nearest = e; }
    }
    const ownNormal = this.countActiveBullets(id, this.enablePowerups);
    const ownTotal = this.countActiveBullets(id, false);
    const magCheck = s.compatMode === 'v1' ? ownTotal < s.maxActiveBullets : ownNormal < s.maxActiveBullets;
    const canShoot = self.alive && self.shootCooldown <= 0 &&
      (self.weapon !== 'normal' || magCheck);

    const bullets = [];
    for (let i = 0; i < this.bullets.length; i++) {
      const b = this.bullets[i];
      if (visR < Infinity && Math.hypot(b.x - self.x, b.y - self.y) > visR) continue;
      const item = {
        id: b.id, owner: b.owner,
        x: b.x, y: b.y, vx: b.vx, vy: b.vy,
        dvx: b.vx - b.prevVx, dvy: b.vy - b.prevVy,
        radius: b.radius, age: b.age, bounces: b.bounces, kind: b.kind,
        canHitSelf: b.owner !== id || b.age >= s.selfSafeTime || b.bounces > 0,
      };
      if (!blind) item.remainingLife = Math.max(0, b.maxLife - b.age);
      bullets.push(item);
    }

    const powerups = this.powerups
      .filter((p) => visR === Infinity || Math.hypot(p.x - self.x, p.y - self.y) <= visR)
      .map((p) => ({ id: p.id, type: p.type, x: p.x, y: p.y, radius: p.radius }));

    // Anonymous zones (STRICT blind mode NEVER exposes zone.effect!)
    const zones = this.zones
      .filter((z) => z.active && (visR === Infinity || Math.hypot(z.x - self.x, z.y - self.y) <= visR))
      .map((z) => ({ id: z.id, x: z.x, y: z.y, radius: z.radius, colorId: z.colorId, active: z.active }));

    return {
      tick: this.tick,
      time: this.time,
      dt: s.dt,
      blind,
      config: blind ? null : { ...s },
      maze: this.maze,
      self: {
        id: self.id, x: self.x, y: self.y, angle: self.angle,
        speed: self.speed, omega: self.omega, vx: self.vx, vy: self.vy,
        dvx: self.vx - self.prevVx, dvy: self.vy - self.prevVy, domega: self.omega - self.prevOmega,
        radius: self.radius, alive: self.alive,
        hp: self.hp, maxHp: self.maxHp, team: self.team,
        shootCooldown: self.shootCooldown, activeBullets: ownTotal, canShoot,
        weapon: self.weapon, weaponAmmo: self.weaponAmmo,
        prevCmd: { ...self.prevCmd },
        eventFlags: self.eventFlags,
      },
      enemy: nearest,
      enemies,
      bullets,
      powerups,
      zones,
      trialMeta: this.trialMeta ? {
        trialId: this.trialMeta.trialId,
        roundIndex: this.trialMeta.roundIndex,
        roundsPerTrial: this.trialMeta.roundsPerTrial,
        prevOutcome: this.trialMeta.prevOutcomeBySlot?.[id] ?? null,
      } : null,
    };
  }

  _muzzlePos(tank) {
    const s = this.spec;
    const len = s.turretLength + 2;
    const ux = Math.cos(tank.angle);
    const uy = Math.sin(tank.angle);
    const mx = tank.x + ux * len;
    const my = tank.y + uy * len;
    if (s.compatMode === 'v1') {
      if (!hasLineOfSight(this.maze, tank.x, tank.y, mx, my, 2.5)) {
        return { x: tank.x + ux * (tank.radius * 0.6), y: tank.y + uy * (tank.radius * 0.6) };
      }
      return { x: mx, y: my };
    }
    const rayCheck = traceRay(this.maze, tank.x, tank.y, tank.angle, { maxDist: len, maxBounces: 0, bulletRadius: 2.5 });
    const off = rayCheck.totalDist < len - 1 ? tank.radius * 0.6 : len;
    return { x: tank.x + ux * off, y: tank.y + uy * off };
  }

  _applyRecoil(tank, mult = 1.0) {
    const s = this.spec;
    if (s.recoilImpulse <= 0) return;
    if (s.tankAccel > 0) {
      tank.speed = Math.max(-s.reverseSpeed * 1.6, Math.min(s.forwardSpeed * 1.6, tank.speed - s.recoilImpulse * mult));
    } else {
      // For instant-kinematics engines with recoil, shift position slightly backwards cleanly
      const kickDist = s.recoilImpulse * mult * s.dt * 2.5;
      const res = resolveCircleWalls(
        tank.x - Math.cos(tank.angle) * kickDist,
        tank.y - Math.sin(tank.angle) * kickDist,
        tank.radius, this.maze.walls, this.maze.wallThickness
      );
      tank.x = res.x;
      tank.y = res.y;
    }
  }

  _spawnBullet(tank, opts) {
    const muzzle = this._muzzlePos(tank);
    const ang = tank.angle + (opts.spread || 0);
    const vx = Math.cos(ang) * opts.speed;
    const vy = Math.sin(ang) * opts.speed;
    this.bullets.push({
      id: this.nextBulletId++,
      owner: tank.id,
      x: muzzle.x, y: muzzle.y,
      vx, vy, prevVx: vx, prevVy: vy,
      radius: opts.radius,
      age: 0, maxLife: opts.maxLife, bounces: 0,
      kind: opts.kind,
    });
  }

  _fireLaser(tank) {
    const muzzle = this._muzzlePos(tank);
    const targets = this.tanks.filter((t) => t.alive).map((t) => ({
      id: t.id, x: t.x, y: t.y, radius: t.radius, ignoreFirstBounce: t.id === tank.id,
    }));
    const res = traceRay(this.maze, muzzle.x, muzzle.y, tank.angle, {
      maxDist: 1600, maxBounces: 5, bulletRadius: 2.5, targets,
    });
    this.lasers.push({ points: res.points, life: 0.35, maxLife: 0.35 });
    if (res.hitTarget) {
      const victim = this.getTank(res.hitTarget.id);
      if (victim && victim.alive) {
        this._killTank(victim, tank.id, 'laser', res.hitTarget.bounces);
      }
    }
  }

  _handleShoot(tank) {
    const s = this.spec;
    if (tank.weapon === 'laser') {
      this._fireLaser(tank);
      this._applyRecoil(tank, 1.2);
      tank.weapon = 'normal';
      tank.weaponAmmo = 0;
      tank.shootCooldown = 0.35;
      tank.eventFlags |= EVENT_FLAGS.FIRED;
      this.stats[tank.id].shots += 1;
      return;
    }
    if (tank.weapon === 'gatling') {
      tank.gatlingBurst = 10;
      tank.gatlingTimer = 0;
      tank.weapon = 'normal';
      tank.weaponAmmo = 0;
      tank.shootCooldown = 0.65;
      tank.eventFlags |= EVENT_FLAGS.FIRED;
      this.stats[tank.id].shots += 1;
      return;
    }
    if (tank.weapon === 'frag') {
      this._spawnBullet(tank, { speed: s.bulletSpeed * 0.95, radius: 4.5, maxLife: 2.2, kind: 'frag' });
      this._applyRecoil(tank, 1.1);
      tank.weapon = 'normal';
      tank.weaponAmmo = 0;
      tank.shootCooldown = 0.3;
      tank.eventFlags |= EVENT_FLAGS.FIRED;
      this.stats[tank.id].shots += 1;
      return;
    }
    const activeCount = this.countActiveBullets(tank.id, this.enablePowerups);
    if (activeCount >= s.maxActiveBullets) return;
    this._spawnBullet(tank, {
      speed: s.bulletSpeed, radius: s.bulletRadius, maxLife: s.bulletLifetime, kind: 'normal',
    });
    this._applyRecoil(tank, 1.0);
    tank.shootCooldown = s.shootCooldown;
    tank.eventFlags |= EVENT_FLAGS.FIRED;
    this.stats[tank.id].shots += 1;
  }

  _stepPowerups(dt) {
    const s = this.spec;
    this.powerupTimer -= dt;
    if (this.powerupTimer <= 0 && this.powerups.length < s.maxPowerups) {
      const c = this.rng.int(0, this.maze.cols - 1);
      const r = this.rng.int(0, this.maze.rows - 1);
      const pos = cellCenter(this.maze, c, r);
      const occupied = this.powerups.some((p) => dist(p.x, p.y, pos.x, pos.y) < 25) ||
        this.tanks.some((t) => t.alive && dist(t.x, t.y, pos.x, pos.y) < 40);
      if (!occupied) {
        this.powerups.push({
          id: this.nextPowerupId++,
          type: this.rng.choice(CLASSIC_POWERUP_TYPES),
          x: pos.x, y: pos.y, radius: s.powerupRadius,
        });
      }
      this.powerupTimer = s.powerupSpawnInterval;
    }
    for (let i = this.powerups.length - 1; i >= 0; i--) {
      const p = this.powerups[i];
      for (const tank of this.tanks) {
        if (!tank.alive || tank.weapon !== 'normal') continue;
        if (dist(tank.x, tank.y, p.x, p.y) <= tank.radius + p.radius) {
          tank.weapon = p.type;
          tank.weaponAmmo = 1;
          tank.eventFlags |= EVENT_FLAGS.POWERUP_PICKED;
          this.stats[tank.id].powerupsPicked += 1;
          this.powerups.splice(i, 1);
          break;
        }
      }
    }
  }

  _explodeFrag(b) {
    const s = this.spec;
    const count = 6;
    for (let k = 0; k < count; k++) {
      const ang = (Math.PI * 2 * k) / count + this.rng.float(-0.1, 0.1);
      const vx = Math.cos(ang) * s.bulletSpeed * 1.05;
      const vy = Math.sin(ang) * s.bulletSpeed * 1.05;
      this.bullets.push({
        id: this.nextBulletId++,
        owner: b.owner, x: b.x, y: b.y,
        vx, vy, prevVx: vx, prevVy: vy,
        radius: 2.5, age: s.selfSafeTime, maxLife: 2.2, bounces: 1, kind: 'shrapnel',
      });
    }
  }

  _killTank(victim, killerId, weaponKind, bounces) {
    const s = this.spec;
    const isWallOrZone = weaponKind === 'wall_lethal' || weaponKind === 'zone_mine';
    const isSelf = !isWallOrZone && victim.id === killerId;
    if (!isWallOrZone && s.teamMode === 1 && !s.friendlyFire && !isSelf) {
      const killer = this.getTank(killerId);
      if (killer && killer.team === victim.team) return;
    }
    if (!isWallOrZone && victim.hp > 1) {
      victim.hp -= 1;
      victim.eventFlags |= EVENT_FLAGS.DIED_BULLET;
      return;
    }
    victim.hp = 0;
    victim.alive = false;
    this.stats[victim.id].deathTick = this.tick;
    this.stats[victim.id].deathCause = isWallOrZone ? weaponKind : (isSelf ? 'self_kill' : weaponKind);
    victim.deathInfo = {
      tick: this.tick, time: Number(this.time.toFixed(2)),
      killer: killerId, isSelf, isWall: isWallOrZone, weapon: weaponKind, bounces,
    };
    if (isWallOrZone) {
      this.stats[victim.id].wallKilled = true;
      victim.eventFlags |= EVENT_FLAGS.DIED_WALL_OR_ZONE;
    } else if (isSelf) {
      this.stats[victim.id].selfKilled = true;
      victim.eventFlags |= EVENT_FLAGS.DIED_SELF;
    } else {
      victim.eventFlags |= EVENT_FLAGS.DIED_BULLET;
      const killer = this.getTank(killerId);
      if (killer) killer.eventFlags |= EVENT_FLAGS.GOT_KILL_OR_ZONE_FX;
      this.stats[killerId].kills += 1;
      if (bounces > 0) this.stats[killerId].bounceKills += 1;
      this.stats[killerId].killedByBounces = bounces;
    }
    if (this.recordEvents) {
      this.events.push({ type: 'kill', victim: victim.id, ...victim.deathInfo });
    }
    if (s.compatMode === 'v1') {
      // Preserve exact V1 RNG sequence parity (18 particles x 4 rng.float calls)
      for (let i = 0; i < 18; i++) {
        this.rng.float(0, Math.PI * 2);
        this.rng.float(40, 170);
        this.rng.float(2.5, 5.5);
        this.rng.float(0.35, 0.85);
      }
    }
  }

  step(controls = {}) {
    if (this.roundOver) return;
    const s = this.spec;
    const dt = s.dt;
    this.tick += 1;
    this.time = this.tick * dt;

    // 1. Update tanks
    for (const tank of this.tanks) {
      tank.eventFlags = 0;
      if (!tank.alive) continue;
      const cmd = controls[tank.id] || {};
      const turnRaw = (cmd.turnRight ? 1 : 0) - (cmd.turnLeft ? 1 : 0);
      const turnRate = typeof cmd.turn === 'number' ? Math.max(-1, Math.min(1, cmd.turn)) : turnRaw;
      const moveDir = (cmd.forward ? 1 : 0) - (cmd.backward ? 1 : 0);
      tank.prevVx = tank.vx;
      tank.prevVy = tank.vy;
      tank.prevOmega = tank.omega;
      tank.prevCmd = {
        move: moveDir,
        turn: turnRate,
        shoot: !!cmd.shoot,
        forward: !!cmd.forward, backward: !!cmd.backward,
        turnLeft: !!cmd.turnLeft, turnRight: !!cmd.turnRight,
      };

      if (s.turnAccel > 0) {
        const dOmega = turnRate * s.turnSpeed - tank.omega;
        const maxDO = s.turnAccel * dt;
        tank.omega += Math.max(-maxDO, Math.min(maxDO, dOmega));
        tank.angle = normalizeAngle(tank.angle + tank.omega * dt);
      } else {
        tank.omega = turnRate * s.turnSpeed;
        tank.angle = normalizeAngle(tank.angle + tank.omega * dt);
      }

      const targetSpd = moveDir > 0 ? s.forwardSpeed : moveDir < 0 ? -s.reverseSpeed : 0;
      if (s.tankAccel > 0) {
        const isBraking = (targetSpd === 0) || (tank.speed * targetSpd < 0);
        const maxDS = (isBraking ? s.tankBrake : s.tankAccel) * dt;
        const dS = targetSpd - tank.speed;
        tank.speed += Math.max(-maxDS, Math.min(maxDS, dS));
      } else {
        tank.speed = targetSpd;
      }

      let speedMult = 1.0;
      if (tank.portalCooldown > 0) tank.portalCooldown = Math.max(0, tank.portalCooldown - dt);
      if (this.zones.length > 0) {
        for (let zi = 0; zi < this.zones.length; zi++) {
          const z = this.zones[zi];
          if (!z.active) continue;
          const zd = Math.hypot(tank.x - z.x, tank.y - z.y);
          if (zd <= z.radius + tank.radius * 0.5) {
            if (z.effect === ZONE_EFFECT_MAP.mine) {
              this._killTank(tank, tank.id, 'zone_mine', 0);
              break;
            } else if (z.effect === ZONE_EFFECT_MAP.speed) {
              speedMult = 1.55;
              tank.eventFlags |= EVENT_FLAGS.GOT_KILL_OR_ZONE_FX;
            } else if (z.effect === ZONE_EFFECT_MAP.mud) {
              speedMult = 0.45;
              tank.eventFlags |= EVENT_FLAGS.GOT_KILL_OR_ZONE_FX;
            } else if (z.effect === ZONE_EFFECT_MAP.portal && tank.portalCooldown <= 0) {
              const other = this.zones.find((o) => o !== z && o.active && o.effect === ZONE_EFFECT_MAP.portal);
              if (other) {
                tank.x = other.x; tank.y = other.y; tank.portalCooldown = 1.2;
                tank.eventFlags |= EVENT_FLAGS.GOT_KILL_OR_ZONE_FX;
              }
            }
          }
          if (z.effect === ZONE_EFFECT_MAP.gravity && zd > 12 && zd < z.radius * 4.5) {
            const pull = 120.0 * dt / Math.max(24, zd);
            tank.x += ((z.x - tank.x) / zd) * pull * 18;
            tank.y += ((z.y - tank.y) / zd) * pull * 18;
          }
        }
        if (!tank.alive) continue;
      }

      tank.vx = Math.cos(tank.angle) * tank.speed * speedMult + s.windX * dt * 10;
      tank.vy = Math.sin(tank.angle) * tank.speed * speedMult + s.windY * dt * 10;
      const candX = tank.x + tank.vx * dt;
      const candY = tank.y + tank.vy * dt;
      const resolved = resolveCircleWalls(
        candX, candY,
        tank.radius, this.maze.walls, this.maze.wallThickness
      );
      if (resolved.collided) {
        tank.eventFlags |= EVENT_FLAGS.WALL_HIT;
        if (s.wallMode === 'lethal' && this.tick > 1) {
          tank.x = resolved.x;
          tank.y = resolved.y;
          this._killTank(tank, tank.id, 'wall_lethal', 0);
          continue;
        } else if (s.wallMode === 'bounce') {
          tank.eventFlags |= EVENT_FLAGS.WALL_BOUNCE;
          const pnx = resolved.x - candX;
          const pny = resolved.y - candY;
          const pnLen = Math.hypot(pnx, pny);
          const bouncePush = 3.0 * s.wallBounceRestitution;
          let bx = resolved.x, by = resolved.y;
          if (pnLen > 1e-6) {
            const bRes = resolveCircleWalls(
              resolved.x + (pnx / pnLen) * bouncePush,
              resolved.y + (pny / pnLen) * bouncePush,
              tank.radius, this.maze.walls, this.maze.wallThickness
            );
            bx = bRes.x; by = bRes.y;
          }
          tank.x = bx;
          tank.y = by;
          const rest = s.wallBounceRestitution;
          tank.speed = Math.max(-s.reverseSpeed * 1.4, Math.min(s.forwardSpeed * 1.4, -tank.speed * rest));
          tank.vx = Math.cos(tank.angle) * tank.speed;
          tank.vy = Math.sin(tank.angle) * tank.speed;
        } else {
          if (s.tankAccel > 0) {
            const moved = (Math.hypot(resolved.x - tank.x, resolved.y - tank.y) / dt) * s.wallDamping;
            if (Math.abs(tank.speed) > moved + 1) tank.speed = Math.sign(tank.speed) * moved;
          }
          tank.x = resolved.x;
          tank.y = resolved.y;
        }
      } else {
        tank.x = resolved.x;
        tank.y = resolved.y;
      }

      tank.shootCooldown = Math.max(0, tank.shootCooldown - dt);

      if (tank.gatlingBurst > 0) {
        tank.gatlingTimer -= dt;
        if (tank.gatlingTimer <= 0) {
          this._spawnBullet(tank, {
            speed: s.bulletSpeed * 1.15, radius: 2.6, maxLife: 3.5,
            spread: this.rng.float(-0.14, 0.14), kind: 'gatling',
          });
          this._applyRecoil(tank, 0.25);
          tank.gatlingBurst -= 1;
          tank.gatlingTimer = 0.055;
        }
      }

      if (cmd.shoot && tank.shootCooldown <= 0) {
        this._handleShoot(tank);
      }
    }

    // 2. Tank-tank separation
    for (let i = 0; i < this.tanks.length; i++) {
      for (let j = i + 1; j < this.tanks.length; j++) {
        const a = this.tanks[i], b = this.tanks[j];
        if (!a.alive || !b.alive) continue;
        const dx = b.x - a.x, dy = b.y - a.y, d = Math.hypot(dx, dy), minD = a.radius + b.radius;
        if (d > 1e-6 && d < minD) {
          const push = (minD - d) * 0.5;
          a.x -= (dx / d) * push; a.y -= (dy / d) * push;
          b.x += (dx / d) * push; b.y += (dy / d) * push;
        }
      }
    }

    // 3. Powerups
    if (this.enablePowerups) {
      this._stepPowerups(dt);
    }

    // 4. Bullets
    if (s.compatMode === 'v1') {
      for (let i = this.bullets.length - 1; i >= 0; i--) {
        const b = this.bullets[i];
        const prevX = b.x, prevY = b.y;
        b.prevVx = b.vx; b.prevVy = b.vy;
        b.age += dt;
        if (b.age >= b.maxLife) {
          if (b.kind === 'frag') this._explodeFrag(b);
          this.bullets.splice(i, 1);
          continue;
        }
        stepUniBulletPhysics(b, dt, this.maze.walls, this.maze.wallThickness, s, this.tanks);
        if (b.absorbed) { this.bullets.splice(i, 1); continue; }
        let hit = false;
        for (const tank of this.tanks) {
          if (!tank.alive) continue;
          const canHit = b.owner !== tank.id || b.age >= s.selfSafeTime || b.bounces > 0;
          if (!canHit) continue;
          if (segmentCircleHit(prevX, prevY, b.x, b.y, tank.x, tank.y, tank.radius + b.radius) !== null) {
            this._killTank(tank, b.owner, b.kind, b.bounces);
            hit = true;
            break;
          }
        }
        if (hit) this.bullets.splice(i, 1);
      }
    } else {
      const survivors = [];
      const fragExplosions = [];
      for (let i = 0; i < this.bullets.length; i++) {
        const b = this.bullets[i];
        const prevX = b.x, prevY = b.y;
        b.prevVx = b.vx; b.prevVy = b.vy;
        b.age += dt;
        if (b.age >= b.maxLife) {
          if (b.kind === 'frag') fragExplosions.push(b);
          continue;
        }
        stepUniBulletPhysics(b, dt, this.maze.walls, this.maze.wallThickness, s, this.tanks);
        if (b.absorbed) continue;
        let consumed = false;
        for (const tank of this.tanks) {
          if (!tank.alive) continue;
          const isSelf = b.owner === tank.id;
          if (isSelf && b.age < s.selfSafeTime && b.bounces === 0) continue;
          if (segmentCircleHit(prevX, prevY, b.x, b.y, tank.x, tank.y, tank.radius + b.radius) !== null) {
            this._killTank(tank, b.owner, b.kind, b.bounces);
            if (s.compatMode === 'v2' && this.killGraceTimer === null) {
              this.killGraceTimer = s.postKillGrace;
            }
            consumed = true;
            break;
          }
        }
        if (!consumed) survivors.push(b);
      }
      this.bullets = survivors;
      for (const fb of fragExplosions) this._explodeFrag(fb);
    }

    for (let i = this.lasers.length - 1; i >= 0; i--) {
      this.lasers[i].life -= dt;
      if (this.lasers[i].life <= 0) this.lasers.splice(i, 1);
    }

    // 5. Round completion & grace window
    const alive = this.tanks.filter((t) => t.alive);
    if (s.compatMode === 'v1') {
      if (alive.length < 2 && this.killGraceTimer === null) {
        this.killGraceTimer = s.postKillGrace;
      }
      if (this.killGraceTimer !== null) {
        this.killGraceTimer -= dt;
        if (this.killGraceTimer <= 0 || alive.length === 0) {
          this.roundOver = true;
          this.winner = alive.length === 1 ? alive[0].id : 'draw';
          this.endReason = alive.length === 1 ? `${alive[0].id}_win` : 'mutual';
        }
      } else if (this.time >= this.maxRoundTime) {
        this.roundOver = true; this.winner = 'draw'; this.endReason = 'timeout';
      }
    } else if (s.compatMode === 'v2') {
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
    } else {
      // Unified 2~4 tank FFA / 1v1 completion (exact parity with game_v2_ffa.js)
      if (alive.length === 0) {
        this.roundOver = true; this.winner = 'draw'; this.endReason = 'mutual';
      } else if (alive.length === 1) {
        if (this.killGraceTimer === null) this.killGraceTimer = s.postKillGrace;
        this.killGraceTimer -= dt;
        if (this.killGraceTimer <= 0) {
          this.roundOver = true; this.winner = alive[0].id; this.endReason = 'elimination';
        }
      } else if (this.time >= this.maxRoundTime) {
        this.roundOver = true; this.winner = 'draw'; this.endReason = 'timeout';
      }
    }
  }
}
