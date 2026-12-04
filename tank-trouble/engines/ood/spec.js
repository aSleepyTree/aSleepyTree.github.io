// UniTank Frozen v1.0 Unified Engine Specification (XLand-Grade Wide Contract + 3-Stage Curriculum).
// Single source of truth shared 1:1 across JS reference engine, CUDA vectorized engine, and 512-vCPU eval.
//
// Engineering Principle:
//   - Freeze ALL 5 atomic entity interfaces NOW (Walls, Tanks[hp/team], Bullets, Powerups, Anonymous Zones)
//   - Stage-1 keeps zones=0, hp=1, slide-walls, full-vision => ZERO overhead (0.000 ms for unused tokens)
//   - Stage-2 / Stage-3 warm-start Stage-1 weights seamlessly without changing a single tensor shape!

export const TANK_SLOTS = ['red', 'green', 'blue', 'purple'];
export const CLASSIC_POWERUP_TYPES = ['laser', 'gatling', 'frag'];
export const WEAPON_ID_MAP = { normal: 0, laser: 1, gatling: 2, frag: 3 };
export const BULLET_KIND_MAP = { normal: 0, gatling: 1, frag: 2, shrapnel: 3 };
export const WALL_MODE_MAP = { slide: 0, bounce: 1, lethal: 2 };
export const BULLET_WALL_MODE_MAP = { reflect: 0, absorb: 1, phase1: 2 };
export const ZONE_EFFECT_MAP = { none: 0, mine: 1, speed: 2, mud: 3, portal: 4, gravity: 5 };

// Event bitmask for Fast-Slow Event-Triggered Memory (z_rule updates ONLY on non-zero events or roundEnd)
export const EVENT_FLAGS = {
  WALL_HIT: 1 << 0,
  WALL_BOUNCE: 1 << 1,
  FIRED: 1 << 2,
  POWERUP_PICKED: 1 << 3,
  DIED_BULLET: 1 << 4,
  DIED_SELF: 1 << 5,
  DIED_WALL_OR_ZONE: 1 << 6,
  GOT_KILL_OR_ZONE_FX: 1 << 7,
};

// Frozen Full-Stack JS <-> CUDA Structural Limits (v1.0-Frozen)
export const UNITANK_LIMITS = {
  MAX_COLS: 12,
  MAX_ROWS: 9,
  MAX_CELLS: 108,
  MAX_WALLS: 160,
  MAX_TANKS: 4,
  MAX_BULLETS: 32,
  MAX_POWERUPS: 4,
  MAX_ZONES: 8,
  MAX_ENEMY_TOKENS: 3,
  MAX_BULLET_TOKENS: 24,
  SELF_FEAT_DIM: 30,
  RAY_FEAT_DIM: 16,
  AIM_FEAT_DIM: 92,
  ENEMY_FEAT_DIM: 17,
  BULLET_FEAT_DIM: 16,
  POWERUP_FEAT_DIM: 6,
  ZONE_FEAT_DIM: 8,
  SPEC_FLOAT_COUNT: 42,
};

export const SPEC_FLOAT_COUNT = UNITANK_LIMITS.SPEC_FLOAT_COUNT;

export const DEFAULT_UNITANK_SPEC = {
  name: 'unitank_default',
  compatMode: 'unitank', // 'v1' | 'v2' | 'ffa' | 'unitank'
  dt: 1 / 60,

  // 1. Tank Kinematics & Dynamics (tankAccel <= 0 => instant V1 start/stop; turnAccel <= 0 => instant turn)
  tankRadius: 13,
  turretLength: 18,
  forwardSpeed: 145,
  reverseSpeed: 100,
  tankAccel: 450,
  tankBrake: 540,
  turnSpeed: 3.4,
  turnAccel: 24.0,
  recoilImpulse: 0.0,
  wallDamping: 1.0,
  wallMode: 'slide',        // 'slide' | 'bounce' | 'lethal'
  wallBounceRestitution: 0.75,

  // 2. Ballistics & Ricochet Dynamics
  bulletSpeed: 380,
  bulletAccel: 0.0,         // px/s^2 tangential acceleration
  bounceSpeedMul: 1.0,      // speed multiplier per wall bounce
  bulletMinSpeed: 80,
  bulletMaxSpeed: 850,
  bulletRadius: 3.5,
  bulletLifetime: 4.2,
  maxActiveBullets: 8,
  shootCooldown: 0.12,
  selfSafeTime: 0.12,

  // 3. Maze Topology
  colsMin: 7,
  colsMax: 10,
  rowsMin: 5,
  rowsMax: 7,
  cellSize: 72,
  wallThickness: 5,
  extraOpenRatio: 0.18,

  // 4. Match & Entity Rules
  numTanks: 2,
  postKillGrace: 1.4,
  maxRoundTime: 40,

  // 5. Classic V1 Powerups (laser / gatling / frag)
  enablePowerups: false,
  powerupInitialDelay: 4.0,
  powerupSpawnInterval: 7.5,
  maxPowerups: 2,
  powerupRadius: 11,

  // 6. XLand Stage-2/3 Reserved Extensions (ALL 0 / OFF in Stage-1 => 0ms overhead!)
  bulletWallMode: 'reflect', // 'reflect' | 'absorb' (sponge) | 'phase1' (ghost through 1 wall)
  bulletCurve: 0.0,          // rad/s banana-curve turn rate
  bulletHoming: 0.0,         // rad/s mild homing turn rate
  windX: 0.0,                // px/s^2 global wind drift X
  windY: 0.0,                // px/s^2 global wind drift Y
  tankMaxHp: 1,              // 1 = classic one-shot; 2~3 = multi-HP / shield
  teamMode: 0,               // 0 = FFA / 1v1, 1 = 2v2 (slots 0&2 vs 1&3)
  friendlyFire: 0,           // 0 = off, 1 = on
  visionRadius: 0.0,         // 0 = full map visible; >0 = Fog-of-War radius in px
  zoneCount: 0,              // 0..8 anonymous map zones
  zoneRulePack: 0,           // 0=none, 1=mines+speed+mud, 2=mines+portals, 3=mines+gravity+speed
  curriculumStage: 1,

  // 7. Trial / In-Context RL Protocol
  roundsPerTrial: 5,
  hideConfig: true,          // Strict zero-config blind mode
};

export function makeSpec(overrides = {}) {
  return { ...DEFAULT_UNITANK_SPEC, ...overrides };
}

export const PRESETS = {
  // === EXACT 1:1 LEGACY PARITY PRESETS ===
  V1_CLASSIC: makeSpec({
    name: 'V1_CLASSIC', compatMode: 'v1',
    forwardSpeed: 135, reverseSpeed: 95, tankAccel: 0, tankBrake: 0, turnSpeed: 3.3, turnAccel: 0,
    bulletSpeed: 245, bulletLifetime: 8.5, maxActiveBullets: 5, shootCooldown: 0.16, selfSafeTime: 0.14,
    postKillGrace: 1.6, maxRoundTime: 45, enablePowerups: true,
  }),
  V1_NOPOWERUP: makeSpec({
    name: 'V1_NOPOWERUP', compatMode: 'v1',
    forwardSpeed: 135, reverseSpeed: 95, tankAccel: 0, tankBrake: 0, turnSpeed: 3.3, turnAccel: 0,
    bulletSpeed: 245, bulletLifetime: 8.5, maxActiveBullets: 5, shootCooldown: 0.16, selfSafeTime: 0.14,
    postKillGrace: 1.6, maxRoundTime: 45, enablePowerups: false,
  }),
  V2_INERTIA: makeSpec({ name: 'V2_INERTIA', compatMode: 'v2' }),
  V2_4FFA: makeSpec({
    name: 'V2_4FFA', compatMode: 'ffa',
    colsMin: 8, colsMax: 11, rowsMin: 6, rowsMax: 8, numTanks: 4, maxRoundTime: 45,
  }),
  V2_4FFA_POWERUPS: makeSpec({
    name: 'V2_4FFA_POWERUPS', compatMode: 'unitank',
    colsMin: 8, colsMax: 11, rowsMin: 6, rowsMax: 8, numTanks: 4, maxRoundTime: 45,
    enablePowerups: true, powerupSpawnInterval: 6.0, maxPowerups: 3,
  }),

  // === HELD-OUT UNSEEN OOD ENGINES (FROZEN FOR BLIND 5-ROUND ADAPTATION EVAL) ===
  OOD_ICE_FAST: makeSpec({
    name: 'OOD_ICE_FAST', forwardSpeed: 175, reverseSpeed: 120,
    tankAccel: 220, tankBrake: 190, turnSpeed: 3.8, turnAccel: 13.0,
    bulletSpeed: 490, bulletLifetime: 3.0, maxActiveBullets: 10, shootCooldown: 0.09,
  }),
  OOD_HEAVY_BOUNCE: makeSpec({
    name: 'OOD_HEAVY_BOUNCE', forwardSpeed: 110, reverseSpeed: 80,
    tankAccel: 700, tankBrake: 800, turnSpeed: 2.6, turnAccel: 18.0,
    bulletSpeed: 210, bulletLifetime: 7.5, maxActiveBullets: 6, shootCooldown: 0.18, extraOpenRatio: 0.12,
  }),
  OOD_RICOCHET_TURBO: makeSpec({
    name: 'OOD_RICOCHET_TURBO', forwardSpeed: 140, reverseSpeed: 95,
    tankAccel: 380, tankBrake: 420, turnSpeed: 3.3, turnAccel: 20.0,
    bulletSpeed: 260, bulletAccel: 35.0, bounceSpeedMul: 1.22,
    bulletLifetime: 5.5, maxActiveBullets: 6, shootCooldown: 0.15,
  }),
  OOD_RECOIL_POWERUPS: makeSpec({
    name: 'OOD_RECOIL_POWERUPS', forwardSpeed: 155, reverseSpeed: 105,
    tankAccel: 360, tankBrake: 340, turnSpeed: 3.5, turnAccel: 22.0, recoilImpulse: 95.0,
    bulletSpeed: 330, bulletAccel: -18.0, bounceSpeedMul: 0.92,
    bulletLifetime: 5.2, maxActiveBullets: 7, shootCooldown: 0.14, extraOpenRatio: 0.34,
    enablePowerups: true, powerupInitialDelay: 2.5, powerupSpawnInterval: 5.5, maxPowerups: 3,
  }),
  OOD_LETHAL_WALL: makeSpec({
    name: 'OOD_LETHAL_WALL', forwardSpeed: 140, reverseSpeed: 95,
    tankAccel: 420, tankBrake: 480, turnSpeed: 3.4, turnAccel: 22.0,
    wallMode: 'lethal', bulletSpeed: 340, bulletLifetime: 4.8, maxActiveBullets: 7,
    shootCooldown: 0.13, extraOpenRatio: 0.24, curriculumStage: 2,
  }),
  OOD_BOUNCE_WALL: makeSpec({
    name: 'OOD_BOUNCE_WALL', forwardSpeed: 160, reverseSpeed: 110,
    tankAccel: 320, tankBrake: 300, turnSpeed: 3.5, turnAccel: 20.0,
    wallMode: 'bounce', wallBounceRestitution: 0.85, bulletSpeed: 360, bulletLifetime: 4.5,
    maxActiveBullets: 8, shootCooldown: 0.12, extraOpenRatio: 0.22, curriculumStage: 2,
  }),
  OOD_XLAND_ZONES: makeSpec({
    name: 'OOD_XLAND_ZONES', forwardSpeed: 150, reverseSpeed: 100,
    tankAccel: 380, tankBrake: 420, turnSpeed: 3.4, turnAccel: 22.0,
    bulletSpeed: 340, bulletCurve: 0.45, bulletLifetime: 4.8, maxActiveBullets: 7,
    shootCooldown: 0.14, extraOpenRatio: 0.28, tankMaxHp: 2,
    zoneCount: 5, zoneRulePack: 1, curriculumStage: 2,
  }),
};

// 3-Stage Curriculum Sampler (Stage-1 clean foundation -> Stage-2 walls/zones/curve/hp -> Stage-3 full XLand!)
export function sampleRandomSpec(rng, opts = {}) {
  const stage = opts.stage ?? 1;
  const mode = opts.mode ?? 'anchor_mix';
  const u = rng.next();
  if (mode === 'anchor_mix' && u < 0.22) return makeSpec(PRESETS.V1_CLASSIC);
  if (mode === 'anchor_mix' && u < 0.44) return makeSpec(PRESETS.V2_INERTIA);
  if (mode === 'anchor_mix' && u < 0.56) return makeSpec(PRESETS.V2_4FFA);

  const instMv = rng.next() < 0.28;
  const instTr = instMv ? (rng.next() < 0.75) : (rng.next() < 0.15);
  const fSpd = rng.float(105, 180);
  const rSpd = fSpd * rng.float(0.62, 0.78);
  const hasVarB = rng.next() < 0.35;
  const numTanks = rng.next() < (opts.ffaProb ?? 0.20) ? (rng.next() < 0.75 ? 4 : 3) : 2;
  const enablePw = rng.next() < (opts.powerupProb ?? 0.32);

  let wallMode = 'slide', wallBounceRestitution = 0.75;
  let bulletWallMode = 'reflect', bulletCurve = 0.0, bulletHoming = 0.0;
  let windX = 0.0, windY = 0.0, tankMaxHp = 1, teamMode = 0, friendlyFire = 0;
  let visionRadius = 0.0, zoneCount = 0, zoneRulePack = 0;

  if (stage >= 2) {
    const wu = rng.next();
    if (wu < 0.14) { wallMode = 'bounce'; wallBounceRestitution = Number(rng.float(0.55, 1.05).toFixed(2)); }
    else if (wu < 0.24) { wallMode = 'lethal'; }
    const bwu = rng.next();
    if (bwu < 0.12) bulletWallMode = 'absorb';
    else if (bwu < 0.20) bulletWallMode = 'phase1';
    if (rng.next() < 0.22) bulletCurve = Number(rng.float(-0.75, 0.75).toFixed(2));
    if (rng.next() < 0.20) tankMaxHp = rng.int(2, 3);
    if (rng.next() < 0.35) { zoneCount = rng.int(3, 6); zoneRulePack = 1; }
  }
  if (stage >= 3) {
    if (rng.next() < 0.18) bulletHoming = Number(rng.float(0.35, 1.10).toFixed(2));
    if (rng.next() < 0.18) { windX = Number(rng.float(-55, 55).toFixed(1)); windY = Number(rng.float(-55, 55).toFixed(1)); }
    if (rng.next() < 0.18) visionRadius = Number(rng.float(190, 320).toFixed(0));
    if (numTanks === 4 && rng.next() < 0.35) { teamMode = 1; friendlyFire = rng.next() < 0.4 ? 1 : 0; }
    if (zoneCount > 0 && rng.next() < 0.5) zoneRulePack = rng.int(2, 3);
  }

  return makeSpec({
    name: `DR_S${stage}`,
    compatMode: 'unitank',
    forwardSpeed: Number(fSpd.toFixed(1)),
    reverseSpeed: Number(rSpd.toFixed(1)),
    tankAccel: instMv ? 0 : Number(rng.float(200, 750).toFixed(1)),
    tankBrake: instMv ? 0 : Number(rng.float(180, 850).toFixed(1)),
    turnSpeed: Number(rng.float(2.5, 4.0).toFixed(2)),
    turnAccel: instTr ? 0 : Number(rng.float(12.0, 38.0).toFixed(1)),
    recoilImpulse: rng.next() < 0.25 ? Number(rng.float(25, 105).toFixed(1)) : 0.0,
    wallMode, wallBounceRestitution,
    bulletSpeed: Number(rng.float(200, 480).toFixed(1)),
    bulletAccel: hasVarB ? Number(rng.float(-35, 50).toFixed(1)) : 0.0,
    bounceSpeedMul: hasVarB ? Number(rng.float(0.85, 1.24).toFixed(2)) : 1.0,
    bulletLifetime: Number(rng.float(3.0, 8.8).toFixed(2)),
    maxActiveBullets: rng.int(4, 10),
    shootCooldown: Number(rng.float(0.09, 0.22).toFixed(3)),
    selfSafeTime: Number(rng.float(0.10, 0.16).toFixed(3)),
    colsMin: numTanks > 2 ? 8 : 6, colsMax: numTanks > 2 ? 11 : 10,
    rowsMin: numTanks > 2 ? 6 : 5, rowsMax: numTanks > 2 ? 8 : 7,
    extraOpenRatio: Number(rng.float(0.10, 0.36).toFixed(2)),
    numTanks, maxRoundTime: numTanks > 2 ? 45 : 40,
    enablePowerups: enablePw,
    powerupInitialDelay: Number(rng.float(2.5, 5.0).toFixed(1)),
    powerupSpawnInterval: Number(rng.float(5.0, 8.5).toFixed(1)),
    maxPowerups: numTanks > 2 ? 3 : 2,
    bulletWallMode, bulletCurve, bulletHoming, windX, windY,
    tankMaxHp, teamMode, friendlyFire, visionRadius, zoneCount, zoneRulePack,
    curriculumStage: stage,
    roundsPerTrial: opts.roundsPerTrial ?? 5,
    hideConfig: true,
  });
}

// Pack EngineSpec into flat float32 array (42 floats) for exact 1:1 JS <-> CUDA transfer
export function packSpecFloat32(spec) {
  const s = makeSpec(spec);
  return new Float32Array([
    s.dt, s.tankRadius, s.turretLength,
    s.forwardSpeed, s.reverseSpeed, s.tankAccel, s.tankBrake,
    s.turnSpeed, s.turnAccel, s.recoilImpulse, s.wallDamping,
    WALL_MODE_MAP[s.wallMode] ?? 0, s.wallBounceRestitution,
    s.bulletSpeed, s.bulletAccel, s.bounceSpeedMul, s.bulletMinSpeed, s.bulletMaxSpeed,
    s.bulletRadius, s.bulletLifetime, s.maxActiveBullets, s.shootCooldown, s.selfSafeTime,
    s.cellSize, s.wallThickness, s.extraOpenRatio,
    s.numTanks, s.postKillGrace, s.maxRoundTime,
    s.enablePowerups ? 1.0 : 0.0,
    BULLET_WALL_MODE_MAP[s.bulletWallMode] ?? 0,
    s.bulletCurve, s.bulletHoming, s.windX, s.windY,
    s.tankMaxHp, s.teamMode, s.friendlyFire, s.visionRadius,
    s.zoneCount, s.zoneRulePack, s.curriculumStage,
  ]);
}
