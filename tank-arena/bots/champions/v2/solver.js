// V2 GT-V3 Exact 60Hz Inertial Physics, Branch-and-Bound Minimax & Checkmate Solver.
// Bit-exact 60Hz V2 inertial rollout matching coop_apex/v2_arena/game_v2.js (< 1e-12 pos err):

import {
  segmentD2, buildExactWorld, bulletRisk60, RISK_V2, bulletPenaltyAfterHorizon,
  liveBulletTicks60, otherKillerAfterSelfHit, projectedKiller, tankWaypointClear,
  PI, HALF_PI, clamp, norm, angleDiff, segCircleHitExact, continuousMazePathDist,
} from '../shared/exact_world.js?v=2';
import {
  TACTICS_V2, findCoverTargetShared, findSafeBankPocketsShared,
  findMirrorBankThreatsShared, evalMirrorBankDangerShared, hasFastMirrorBankShared,
} from '../shared/tactics.js';

export const V2_CFG = {
  dt: 1 / 60,
  tankRadius: 13,
  turretLength: 18,
  forwardSpeed: 145,
  reverseSpeed: 100,
  tankAccel: 450,
  tankBrake: 540,
  turnSpeed: 3.4,
  turnAccel: 24.0,
  bulletSpeed: 380,
  bulletRadius: 3.5,
  bulletLifetime: 4.2,
  maxActiveBullets: 8,
  shootCooldown: 0.12,
  selfSafeTime: 0.12,
  postKillGrace: 1.4,
  maxRoundTime: 40,
};

export const H60 = 54;             // 0.90s exact 60Hz swept-segment horizon (~342px V2 bullet travel)
export const ESC_H60 = 54;         // 0.90s exact 60Hz inertial escape horizon
export const ESC_STRIDE = ESC_H60 + 1;
export const NUM_ESC = 17;         // 17 realistic 60Hz V2 inertial enemy escape trajectories
export const PINCER_DELAY60 = 8;   // Exact game_v2.js shootCooldown = 0.12s -> 8 ticks!

const DT = V2_CFG.dt;
const MAX_DO = V2_CFG.turnAccel * DT;        // 0.40 rad/s per tick
const MAX_DS_ACC = V2_CFG.tankAccel * DT;    // 7.50 px/s per tick
const MAX_DS_BRK = V2_CFG.tankBrake * DT;    // 9.00 px/s per tick
const BUL_SPD60 = V2_CFG.bulletSpeed * DT;   // 6.3333 px/tick

export { segmentD2 };

export function buildExactWorldV2(maze) {
  return buildExactWorld(maze, DT, V2_CFG.turretLength, V2_CFG.tankRadius);
}

let _lastAngV2 = NaN, _lastCosV2 = 1, _lastSinV2 = 0;

export function stepV2Tank60(world, st, moveDir, turnRate) {
  const targetOmega = clamp(turnRate, -1, 1) * V2_CFG.turnSpeed;
  st.omega += clamp(targetOmega - st.omega, -MAX_DO, MAX_DO);
  st.ang = norm(st.ang + st.omega * DT);

  const targetSpd = moveDir > 0 ? V2_CFG.forwardSpeed : moveDir < 0 ? -V2_CFG.reverseSpeed : 0;
  const isBraking = (targetSpd === 0) || (st.spd * targetSpd < 0);
  const maxDS = isBraking ? MAX_DS_BRK : MAX_DS_ACC;
  st.spd += clamp(targetSpd - st.spd, -maxDS, maxDS);

  const ox = st.x, oy = st.y;
  let vx = 0, vy = 0;
  if (st.spd !== 0) {
    if (st.ang !== _lastAngV2) { _lastAngV2 = st.ang; _lastCosV2 = Math.cos(st.ang); _lastSinV2 = Math.sin(st.ang); }
    vx = _lastCosV2 * st.spd;
    vy = _lastSinV2 * st.spd;
  }
  world.resolve(ox + vx * DT, oy + vy * DT, V2_CFG.tankRadius);
  if (world.collided) {
    const moved = Math.hypot(world.x - ox, world.y - oy) / DT;
    if (Math.abs(st.spd) > moved + 1) st.spd = Math.sign(st.spd) * moved;
  }
  st.x = world.x;
  st.y = world.y;
}

export function stepV2Pair60(world, stS, sMove, sTurn, stE, eMove, eTurn, enemyAlive = true) {
  stepV2Tank60(world, stS, sMove, sTurn);
  if (!enemyAlive) return false;
  stepV2Tank60(world, stE, eMove, eTurn);
  return separateV2Tanks(stS, stE);
}

function separateV2Tanks(stS, stE) {
  const dx = stE.x - stS.x, dy = stE.y - stS.y;
  const d2 = dx * dx + dy * dy;
  if (d2 < 676 && d2 > 1e-12) {
    const d = Math.sqrt(d2);
    const p = (26 - d) * 0.5;
    const ux = dx / d, uy = dy / d;
    stS.x -= ux * p; stS.y -= uy * p;
    stE.x += ux * p; stE.y += uy * p;
    return true;
  }
  return false;
}

export function routeAllowsDirectHitV2(world, path, ticks, readyTick) {
  const step = V2_CFG.bulletSpeed * DT;
  const hitRadiusSq = (V2_CFG.tankRadius + V2_CFG.bulletRadius) ** 2;
  const invStepSq = 1 / (step * step);
  for (let launch = Math.max(1, readyTick); launch <= ticks; launch++) {
    const from = path[launch];
    if (!Number.isFinite(from.ea)) continue;
    const muzzle = world.muzzleExact(from.ex, from.ey, from.ea);
    const dx = Math.cos(from.ea) * step, dy = Math.sin(from.ea) * step;
    const steps = ticks - launch + 1;
    world.castExact(muzzle.x, muzzle.y, dx * steps, dy * steps, V2_CFG.bulletRadius + world.half);
    const directSteps = world.hitAxis ? Math.ceil(world.hitT * steps) - 1 : steps;
    let x = muzzle.x, y = muzzle.y;
    for (let i = 0; i < directSteps; i++) {
      const target = path[launch + i];
      if (segmentD2(target.sx, target.sy, x, y, dx, dy, invStepSq) <= hitRadiusSq) return true;
      x += dx; y += dy;
    }
  }
  return false;
}

export function v2HeadingTurnCmd(ang, omega, targetAng) {
  const diff = angleDiff(ang, targetAng);
  const stopDist = (omega * Math.abs(omega)) / (2 * V2_CFG.turnAccel);
  const err = diff - stopDist;
  if (Math.abs(diff) < 0.012 && Math.abs(omega) < 0.35) return 0;
  return clamp(err / 0.085, -1, 1);
}

export function v2TurnTime(ang, omega, targetAng) {
  const diff = angleDiff(ang, targetAng);
  const ad = Math.abs(diff);
  if (ad < 0.03) return 0;
  const sgn = diff >= 0 ? 1 : -1;
  const wAligned = omega * sgn;
  const brakeT = wAligned < 0 ? (-wAligned / V2_CFG.turnAccel) : 0;
  const brakeOver = wAligned < 0 ? (wAligned * wAligned) / (2 * V2_CFG.turnAccel) : 0;
  const w0 = Math.max(0, wAligned);
  const effDist = ad + brakeOver;
  const tRamp = (V2_CFG.turnSpeed - w0) / V2_CFG.turnAccel;
  const dRamp = w0 * tRamp + 0.5 * V2_CFG.turnAccel * tRamp * tRamp;
  if (effDist <= dRamp) {
    return brakeT + (Math.sqrt(w0 * w0 + 2 * V2_CFG.turnAccel * effDist) - w0) / V2_CFG.turnAccel;
  }
  return brakeT + tRamp + (effDist - dRamp) / V2_CFG.turnSpeed;
}

export const liveBulletTicksV2 = liveBulletTicks60;

export function roundCanReachTankV2(bx, by, ux, uy, remainingDistance, x, y, tankSeparation = 0) {
  const rx = x - bx, ry = y - by;
  const along = rx * ux + ry * uy, across = rx * uy - ry * ux;
  const v = V2_CFG.bulletSpeed, u = V2_CFG.forwardSpeed;
  const radius = V2_CFG.tankRadius + V2_CFG.bulletRadius + u * DT;
  const end = remainingDistance / v;
  const contact = Math.max(0,tankSeparation - 2*V2_CFG.tankRadius) / (2*u) - DT;
  function overlaps(start, stop, radiusAtZero, speed) {
    const t = clamp((v*along + speed*radiusAtZero) / (v*v - speed*speed), start, stop);
    return (along-v*t)**2 + across**2 <= (radiusAtZero + speed*t)**2 + 1e-8;
  }
  if (contact > 0 && overlaps(0, Math.min(contact,end), radius, u)) return true;
  return contact <= end && overlaps(Math.max(0,contact), end, radius-u*contact, 2*u);
}

export function forecastBulletExactV2(world, x, y, vx, vy, r, age, remLife, ownerId, selfId, maxTicks, delayTicks = 0, initBounces = 0) {
  const delay = Math.min(delayTicks, maxTicks);
  const n = world.legacyBulletExpiry
    ? Math.min(maxTicks, delay + Math.floor(Math.max(0, remLife - 1e-9) / DT) + 1)
    : delay + liveBulletTicksV2(age, remLife, maxTicks - delay);
  const x1 = new Float64Array(n), y1 = new Float64Array(n);
  const x2 = new Float64Array(n), y2 = new Float64Array(n);
  const active = new Uint8Array(n);
  const bounces = new Uint8Array(n);
  const sim = { x, y, vx, vy, r, age, rem: remLife, bounces: initBounces };
  const isOwn = ownerId === selfId;
  let len = 0;
  for (let t = 0; t < n; t++) {
    if (t < delayTicks) { len = t + 1; continue; }
    if (world.legacyBulletExpiry && sim.rem <= DT + 1e-9) break;
    const ox = sim.x, oy = sim.y;
    world.stepBulletExact(sim, DT);
    x1[t] = ox; y1[t] = oy; x2[t] = sim.x; y2[t] = sim.y;
    bounces[t] = sim.bounces;
    active[t] = (!isOwn || sim.bounces > 0 || sim.age >= V2_CFG.selfSafeTime - 1e-9) ? 1 : 0;
    len = t + 1;
  }
  return { n: len, x1, y1, x2, y2, active, bounces, r, isOwn };
}

function observedFlights(world, rounds, selfId, ticks) {
  return rounds.map(b => forecastBulletExactV2(world, b.x, b.y, b.vx, b.vy,
    b.radius, b.age, b.remainingLife, b.owner, selfId, ticks, 0, b.bounces));
}

function residualHit(flights, x, y, tick, radius, consumed) {
  const j = tick - 1;
  for (let i = 0; i < flights.length; i++) {
    const f = flights[i];
    if (i + 2 === consumed || !f.active[j]) continue;
    if (segCircleHitExact(f.x1[j], f.y1[j], f.x2[j], f.y2[j], x, y, radius + f.r) !== null) return true;
  }
  return false;
}

function residualEscape(world, pose, flights, first, last, radius, consumed, accept) {
  let best = null;
  const drive = pose.spd < 0 ? -1 : 1;
  for (const turn of [0, -1, 1]) {
    for (const move of [drive, -drive, 0]) {
      if (accept && !accept.tryControl()) return best || { safe: false };
      const st = { ...pose };
      let t = first;
      for (; t <= last; t++) {
        stepV2Tank60(world, st, move, turn);
        if (residualHit(flights, st.x, st.y, t, radius, consumed)) break;
        if (accept) { accept.path[2*t] = st.x; accept.path[2*t+1] = st.y; }
      }
      if (t > last && (!accept || accept.verify())) return { move, turn, safe: true };
      if (!best || t > best.hit) best = { move, turn, hit: t, safe: false };
    }
  }
  return best;
}

export function observedGraceEscapeV2(world, s, rounds, ticks) {
  const speed = s.speed ?? (Math.cos(s.angle) * (s.vx || 0) + Math.sin(s.angle) * (s.vy || 0));
  const pose = { x: s.x, y: s.y, ang: s.angle, spd: speed, omega: s.omega ?? 0 };
  return residualEscape(world, pose, observedFlights(world, rounds, s.id, ticks),
    1, ticks, s.radius, 0, null);
}

export function bulletRisk60V2(frame, x, y, isGhost, consumedToken = 0) { return bulletRisk60(frame, x, y, isGhost, consumedToken, RISK_V2); }

export function muzzleDirectHitDistV2(world, ax, ay, aAng, bx, by, targetR = V2_CFG.tankRadius + V2_CFG.bulletRadius - 0.5, maxD = 285) {
  const ux = Math.cos(aAng), uy = Math.sin(aAng);
  const dx = bx - ax, dy = by - ay;
  const proj = dx * ux + dy * uy;
  const rPad = targetR + 1e-4;
  if (proj < -rPad || proj > maxD + 24 + rPad) return -1;
  const perp = dx * uy - dy * ux;
  if (perp * perp > rPad * rPad) return -1;
  const muz = world.muzzleExact(ax, ay, aAng);
  const pad = V2_CFG.bulletRadius + world.half;
  const wDist = world.ray(muz.x, muz.y, ux, uy, maxD, pad);
  const ht = segCircleHitExact(muz.x, muz.y, muz.x + ux * wDist, muz.y + uy * wDist, bx, by, targetR);
  return ht === null ? -1 : Math.max(1e-3, wDist * ht);
}

export function evalUndodgeableShotV2(world, ax, ay, aAng, aBul, aCdSteps, bx, by, bAng, bSpd = 0, exactBarrel = false) {
  if (aBul >= V2_CFG.maxActiveBullets || aCdSteps > 0) return 0;
  const dx = bx - ax, dy = by - ay, d2 = dx * dx + dy * dy;
  if (d2 > 280 * 280) return 0;
  const d = Math.sqrt(d2);
  if (d < 1e-3) return 1.0;

  let hitDist = muzzleDirectHitDistV2(world, ax, ay, aAng, bx, by);
  let aimErr = 0, shotA = aAng;
  if (hitDist < 0) {
    if (exactBarrel) return 0;
    shotA = Math.atan2(dy, dx);
    aimErr = Math.abs(angleDiff(aAng, shotA));
    if (aimErr > 0.17) return 0;
    hitDist = muzzleDirectHitDistV2(world, ax, ay, shotA, bx, by);
    if (hitDist < 0) return 0;
  }

  const bVx = Math.cos(bAng) * bSpd, bVy = Math.sin(bAng) * bSpd;
  const vClosing = clamp(-(bVx * dx + bVy * dy) / d, -100, 145);
  const vRel = Math.max(240, V2_CFG.bulletSpeed + vClosing * 0.85);
  const tFly = Math.max(0.01, hitDist / vRel);

  const perpV0 = Math.abs(-Math.sin(shotA) * bVx + Math.cos(shotA) * bVy);
  const offPerp = Math.min(Math.abs(angleDiff(bAng, shotA + HALF_PI)), Math.abs(angleDiff(bAng, shotA - HALF_PI)));
  const sinMid = Math.sin(Math.min(HALF_PI, Math.max(0, HALF_PI - offPerp) + 1.35 * tFly));
  const acceleratedTravel = perpV0 * tFly + 0.45 * V2_CFG.tankAccel * tFly * tFly * sinMid;
  const maxPerpTravel = world.legacyEscapeEstimate ? acceleratedTravel
    : Math.min(acceleratedTravel, V2_CFG.forwardSpeed * tFly);
  const effTravel = maxPerpTravel + (aimErr > 0.05 ? (aimErr - 0.05) * 48 : 0);

  if (effTravel <= 15.8) return 1.0;
  if (effTravel >= 27.5) return 0.0;
  return (27.5 - effTravel) / 11.7;
}

export function findCoverTargetV2(world, sx, sy, ex, ey) {
  return findCoverTargetShared(world, sx, sy, ex, ey, TACTICS_V2, undefined, world.tankNavClearance != null);
}

export function findSafeBankPocketsV2(world, s, e) {
  return findSafeBankPocketsShared(world, s, e, TACTICS_V2, muzzleDirectHitDistV2);
}

export function findMirrorBankThreatsV2(world, e, s, nearFX = null, nearFY = null) {
  return findMirrorBankThreatsShared(world, e, s, TACTICS_V2, nearFX, nearFY);
}

const evalMirrorBankDanger = evalMirrorBankDangerShared;

export function hasFastMirrorBankV2(world, ex, ey, sx, sy, nearFX, nearFY, maxLen = 365) {
  return hasFastMirrorBankShared(world, ex, ey, sx, sy, nearFX, nearFY, maxLen, 2, 3);
}

export function resolvePolicyAngleV2(pol, sx, sy, ox, oy, world, stage2 = false) {
  const kind = stage2 && pol.kind2 ? pol.kind2 : pol.kind;
  const off = stage2 && pol.off2 !== undefined ? pol.off2 : (pol.off || 0);
  if (kind === 'fixed') return stage2 && pol.ang2 !== undefined ? pol.ang2 : pol.ang;
  if (kind === 'point') {
    const tx = stage2 && pol.tx2 !== undefined ? pol.tx2 : pol.tx;
    const ty = stage2 && pol.ty2 !== undefined ? pol.ty2 : pol.ty;
    return norm(Math.atan2(ty - sy, tx - sx) + off);
  }
  if (kind === 'track') return norm(Math.atan2(oy - sy, ox - sx) + off);
  const c1 = world.cellIdx(sx, sy), c2 = world.cellIdx(ox, oy);
  if (c1 === c2) return norm(Math.atan2(oy - sy, ox - sx) + off);
  const h1 = world.nextHop[c1 * world.nCells + c2];
  if (h1 >= 0) {
    const h2 = world.nextHop[h1 * world.nCells + c2];
    const pN = V2_CFG.tankRadius - 0.15;
    if (h2 >= 0 && h2 !== h1
      && world.los(world.cxArr[h2], world.cyArr[h2], sx, sy, pN)
      && world.los(sx, sy, world.cxArr[h2], world.cyArr[h2], pN)) {
      return norm(Math.atan2(world.cyArr[h2] - sy, world.cxArr[h2] - sx) + off);
    }
    if (world.los(world.cxArr[h1], world.cyArr[h1], sx, sy, pN)
      && world.los(sx, sy, world.cxArr[h1], world.cyArr[h1], pN)) {
      return norm(Math.atan2(world.cyArr[h1] - sy, world.cxArr[h1] - sx) + off);
    }
    return norm(Math.atan2(world.cyArr[c1] - sy, world.cxArr[c1] - sx) + off);
  }
  return norm(Math.atan2(oy - sy, ox - sx) + off);
}

export const mazePathDist = continuousMazePathDist;

export function solveCoupledMinimaxV3({
  projectedTicks, hasRealTail = false, observedRounds,
  world, s, sSpd, sOmg, e, eSpd, eOmg, real60, opp60, hasReal60, hasOpp60, aimAng, safeRoots, bankInfo,
  enemyBankLanes = null, coverInfo = null, hasGuaranteedKill = false,
  sCdSteps, eCdSteps, myActiveBullets, enemyActiveBullets,
  minMyBulRem = 99, eReloadRem = 0, sSlotReady60, eSlotReady60, eSecondSlotReady60 = Infinity, eShotReady60 = Math.max(1, eCdSteps * 2 + 1), time, staleTicks = 0, stuckTicks = 0, tryReverseNav = false, tier, evalFullBullet60, v4 = null,
}) {
  
  const sBullets = myActiveBullets;
  const eBullets = enemyActiveBullets;
  const trackImpacts = true;
  const enemyFirst = e.id === 'red';
  const h60 = tier.h60 || H60;
  const safeThrough = projectedTicks ?? h60;
  const rootH = Math.min(Math.floor(h60 / 2), tier.mmH || 18);
  const H = rootH;
  const toEnemy0 = Math.atan2(e.y - s.y, e.x - s.x);
  const dist0 = Math.hypot(e.x - s.x, e.y - s.y);
  const enAimErr0 = Math.abs(angleDiff(e.angle, norm(toEnemy0 + PI)));
  const tMyAim0 = v2TurnTime(s.angle, sOmg, toEnemy0) + sCdSteps / 30;
  const tEnAim0 = v2TurnTime(e.angle, eOmg, norm(toEnemy0 + PI)) + eCdSteps / 30;
  const hasLos0 = dist0 < 285 && world.los(e.x, e.y, s.x, s.y, V2_CFG.bulletRadius);
  const eAimedAtS0 = hasLos0 && enAimErr0 < 0.34;
  const losingDraw0 = dist0 < 205 && (tEnAim0 + 0.02 < tMyAim0 || eAimedAtS0);

  const unarmedCoverW = tier.unarmedCoverW ?? 1.15;
  const enAimPenW = tier.enAimPenW ?? 1.10;
  const enBankPenW = tier.enBankPenW ?? 1.15;
  const cqbRaceW = tier.cqbRaceW ?? 1.15;
  const cqbStrafeW = tier.cqbStrafeW ?? 1.10;
  const cqbPressW = tier.cqbPressW ?? 1.05;
  const endgameRampT = tier.endgameRampT ?? 11;
  const bankBonusW = tier.bankBonus ?? 0.90;
  const chaseWBase = tier.chaseW ?? 1.85;
  const idealD0Base = tier.idealD0 ?? 118;

  const sCell = world.cellIdx(s.x, s.y);
  let retreatAng = norm(toEnemy0 + PI), bestRetSc = -1e9;
  const r0 = (sCell / world.cols) | 0, c0 = sCell - r0 * world.cols;
  const nb = [[0, -1], [1, 0], [0, 1], [-1, 0]];
  for (let d = 0; d < 4; d++) {
    const nc = c0 + nb[d][0], nr = r0 + nb[d][1];
    if (nc < 0 || nc >= world.cols || nr < 0 || nr >= world.rows) continue;
    const nk = nr * world.cols + nc;
    if (world.distMatrix[sCell * world.nCells + nk] !== 1) continue;
    const cx = world.cxArr[nk], cy = world.cyArr[nk];
    const hasL = world.los(cx, cy, e.x, e.y, V2_CFG.bulletRadius);
    const sc = Math.hypot(cx - e.x, cy - e.y) + (hasL ? 0 : 155) + world.exits[nk] * 25;
    if (sc > bestRetSc) { bestRetSc = sc; retreatAng = Math.atan2(cy - s.y, cx - s.x); }
  }

  const sUnarmed = sBullets >= V2_CFG.maxActiveBullets;
  const eUnarmed = eBullets >= V2_CFG.maxActiveBullets;
  const selfSlotReleaseTick = sSlotReady60 ?? (minMyBulRem > 0 ? Math.ceil(minMyBulRem * 60 - 1e-9) + 1 : Infinity);
  const firstSlotReleaseTick = eSlotReady60 ?? (eReloadRem > 0 ? Math.ceil(eReloadRem * 60 - 1e-9) + 1 : Infinity);
  const enemyReadyTick = Math.max(eShotReady60, eUnarmed ? firstSlotReleaseTick : 1);
  const sReloadLose = sUnarmed && (!eUnarmed || minMyBulRem > eReloadRem - 0.25);
  const eReloadLose = eUnarmed && (!sUnarmed || eReloadRem > minMyBulRem + 0.25);
  const lowAmmoRetreat = !sUnarmed && !eUnarmed && sBullets >= 7 && eBullets <= 4 && dist0 < 235 && !hasGuaranteedKill;
  const ammoAdv = eBullets - sBullets;

  const cov = coverInfo || ((sReloadLose || lowAmmoRetreat || losingDraw0) ? findCoverTargetV2(world, s.x, s.y, e.x, e.y) : null);
  const coverAng = cov ? cov.ang : retreatAng;
  const staleP = (!sUnarmed && sBullets <= 4 && staleTicks > 330)
    ? clamp((staleTicks - 330) / 390, 0, 1)
    : 0;
  const bankDecayBase = time < endgameRampT ? 1.0 : Math.max(0.0, (endgameRampT + 6 - time) / 6.0);
  const bankDecay = staleP > 0 ? bankDecayBase * Math.max(0.0, 1 - staleP * 1.35) : bankDecayBase;
  const bp = (!sUnarmed && bankDecay > 0.01 && bankInfo) ? bankInfo.bestPocket : null;
  const pockets = (!sUnarmed && bankDecay > 0.01 && bankInfo) ? bankInfo.pockets : null;

  const lateT = (time > endgameRampT && sBullets <= 5 && !sUnarmed)
    ? clamp((time - endgameRampT) / 11, 0, 1)
    : 0;
  const effProgress = staleP > lateT ? staleP : lateT;
  const wbDist = staleP > 0 ? (135 - 68 * effProgress) : (135 - 52 * lateT);
  const idealD0Eff = staleP > 0 ? (idealD0Base - 40 * effProgress) : (idealD0Base - 30 * lateT);

  const rawU = [];
  if ((sReloadLose || lowAmmoRetreat) && !eUnarmed) {
    rawU.push(
      { kind: 'fixed', ang: coverAng, move: 1 },
      { kind: 'fixed', ang: norm(coverAng + PI), move: -1 },
      { kind: 'fixed', ang: retreatAng, move: 1 },
      { kind: 'fixed', ang: norm(retreatAng + PI), move: -1 },
      { kind: 'fixed', ang: coverAng, move: 1, sw: 6, kind2: 'fixed', ang2: retreatAng, move2: 1 },
      { kind: 'fixed', ang: norm(coverAng + PI), move: -1, sw: 6, kind2: 'fixed', ang2: coverAng, move2: 1 },
      { kind: 'track', off: HALF_PI, move: 1 },
      { kind: 'track', off: -HALF_PI, move: 1 },
      { kind: 'track', off: HALF_PI, move: -1 },
      { kind: 'track', off: -HALF_PI, move: -1 },
    );
  }
  const zenoBreak = !hasLos0 && !sReloadLose && (stuckTicks >= 35 || tryReverseNav);
  rawU.push(
    { kind: 'track', off: 0, move: -1 },
    { kind: 'track', off: 0, move: 1 },
    { kind: 'track', off: 0, move: 0 },
    { kind: 'nav', off: 0, move: 1 },
    ...(!zenoBreak ? [
      { kind: 'track', off: 0, move: 0, sw: 5, kind2: 'track', off2: 0, move2: 1 },
      { kind: 'track', off: 0, move: 0, sw: 5, kind2: 'track', off2: 0, move2: -1 },
    ] : [
      { kind: 'nav', off: PI, move: -1 },
      { kind: 'nav', off: 0, move: 0, sw: 5, kind2: 'nav', off2: 0, move2: 1 },
    ]),
    { kind: 'track', off: 0, move: -1, sw: 6, kind2: 'track', off2: 0, move2: 1 },
    { kind: 'track', off: 0, move: 1, sw: 8, kind2: 'track', off2: 0, move2: -1 },
    { kind: 'nav', off: 0, move: 1, sw: 8, kind2: 'track', off2: 0, move2: -1 },
    { kind: 'nav', off: 0, move: 1, sw: 8, kind2: 'track', off2: 0, move2: 0 },
    { kind: 'track', off: 0, move: -1, sw: 8, kind2: 'track', off2: 0, move2: 0 },
    { kind: 'track', off: 0.45, move: 1, sw: 8, kind2: 'track', off2: 0, move2: -1 },
    { kind: 'track', off: -0.45, move: 1, sw: 8, kind2: 'track', off2: 0, move2: -1 },
    { kind: 'track', off: 0.38, move: 1 }, { kind: 'track', off: -0.38, move: 1 },
    { kind: 'track', off: 0.42, move: -1 }, { kind: 'track', off: -0.42, move: -1 },
    { kind: 'track', off: 0.90, move: 1 }, { kind: 'track', off: -0.90, move: 1 },
    { kind: 'track', off: HALF_PI, move: 1 }, { kind: 'track', off: -HALF_PI, move: 1 },
    { kind: 'fixed', ang: aimAng, move: 0 }, { kind: 'fixed', ang: aimAng, move: 1 }, { kind: 'fixed', ang: aimAng, move: -1 },
    { kind: 'fixed', ang: coverAng, move: 1 }, { kind: 'fixed', ang: norm(coverAng + PI), move: -1 },
    { kind: 'fixed', ang: retreatAng, move: 1 }, { kind: 'fixed', ang: norm(retreatAng + PI), move: -1 },
  );
  if (dist0 < 205 && !eUnarmed) {
    rawU.push(
      { kind: 'track', off: HALF_PI, move: 1, sw: 6, kind2: 'track', off2: 0, move2: -1 },
      { kind: 'track', off: -HALF_PI, move: 1, sw: 6, kind2: 'track', off2: 0, move2: -1 },
      { kind: 'fixed', ang: norm(coverAng + PI), move: -1, sw: 7, kind2: 'track', off2: 0, move2: 0 },
      { kind: 'fixed', ang: coverAng, move: 1, sw: 7, kind2: 'track', off2: 0, move2: 0 },
    );
  }
  
  if (bp) {
    const dp = Math.hypot(bp.x - s.x, bp.y - s.y);
    rawU.push({ kind: 'fixed', ang: bp.ang, move: 0 });
    if (dp > 10) {
      const swP = clamp(Math.round(dp / 4.8), 3, 12);
      rawU.push({ kind: 'point', tx: bp.x, ty: bp.y, move: 1, sw: swP, kind2: 'fixed', ang2: bp.ang, move2: 0 });
      rawU.push({ kind: 'point', tx: bp.x, ty: bp.y, off: PI, move: -1, sw: swP, kind2: 'fixed', ang2: bp.ang, move2: 0 });
    }
  }
  if (safeRoots && safeRoots.length) {
    for (let i = 0; i < safeRoots.length; i++) {
      const sr = safeRoots[i];
      rawU.push({
        kind: 'fixed', ang: sr.a, move: sr.m,
        preCost: sr.c, preHitT: sr.firstHitT, preMaxRisk: sr.maxRisk,
        isMultiStage: !!sr.isMultiStage,
        ...(sr.sw ? { sw: sr.sw, kind2: 'fixed', ang2: sr.a2, move2: sr.m2 } : {}),
      });
    }
  }

  const U = [];
  for (let i = 0; i < rawU.length; i++) {
    const p = rawU[i];
    const a0 = resolvePolicyAngleV2(p, s.x, s.y, e.x, e.y, world, false);
    let dup = false;
    for (let k = 0; k < U.length; k++) {
      if ((hasReal60 || hasRealTail) && (U[k].kind !== p.kind || U[k].tx !== p.tx || U[k].ty !== p.ty
        || U[k].tx2 !== p.tx2 || U[k].ty2 !== p.ty2)) continue;
      const sameStage1 = U[k].move === p.move && (U[k].sw || 0) === (p.sw || 0) && Math.abs(angleDiff(U[k].a0, a0)) < 0.08;
      const sameStage2 = (
        !!U[k].isMultiStage === !!p.isMultiStage
        && ((p.sw || 0) === 0 || (
          (U[k].move2 ?? null) === (p.move2 ?? null)
          && (U[k].kind2 || '') === (p.kind2 || '')
          && Math.abs(angleDiff(U[k].ang2 ?? U[k].off2 ?? 0, p.ang2 ?? p.off2 ?? 0)) < 0.12
        ))
      );
      const keepReverseNav = tryReverseNav && p.kind === 'nav' && p.move === -1 && !p.sw && U[k].kind !== 'nav';
      if (sameStage1 && sameStage2 && !keepReverseNav) {
        if (p.preCost !== undefined) {
          if (U[k].kind !== p.kind || U[k].ang !== p.ang || U[k].ang2 !== p.ang2) continue;
          if (U[k].preCost === undefined || p.preCost < U[k].preCost) {
            U[k] = { ...p, a0, fullBulCost: p.preCost, fullHitT: p.preHitT ?? 999,
              fullMaxRisk: p.preMaxRisk ?? 0 };
          }
          dup = true; break;
        }
        if (p.preCost !== undefined && p.preCost < U[k].fullBulCost) {
          U[k].fullBulCost = p.preCost;
          U[k].fullHitT = Math.max(U[k].fullHitT, p.preHitT ?? 999);
          U[k].fullMaxRisk = Math.min(U[k].fullMaxRisk, p.preMaxRisk ?? 0);
        }
        dup = true; break;
      }
    }
    if (dup) continue;
    const fc = p.preCost !== undefined
      ? { cost: p.preCost, firstHitT: p.preHitT ?? 999, maxRisk: p.preMaxRisk ?? 0 }
      : evalFullBullet60(a0, p.move, p);
    U.push({ ...p, a0, fullBulCost: fc.cost, fullHitT: fc.firstHitT, fullMaxRisk: fc.maxRisk });
  }

  U.sort((p, q) => {
    const ps = p.fullHitT > safeThrough ? 0 : 1, qs = q.fullHitT > safeThrough ? 0 : 1;
    if (ps !== qs) return ps - qs;
    if (ps === 1 && p.fullHitT !== q.fullHitT) return q.fullHitT - p.fullHitT;
    return p.fullBulCost - q.fullBulCost;
  });
  const safeU = U.filter((u) => u.fullHitT > safeThrough && u.fullMaxRisk < 48);
  const effMaxU = 44;
  const activeU = safeU.length > 0 ? safeU.slice(0, effMaxU) : U.slice(0, Math.min(24, U.length));

  const V = [
    { kind: 'track', off: 0, move: 1 },
    { kind: 'nav', off: 0, move: 1 },
    { kind: 'track', off: 0, move: 0 },
    { kind: 'track', off: 0, move: -1 },
    { kind: 'track', off: 0.45, move: 1 },
    { kind: 'track', off: -0.45, move: 1 },
    { kind: 'track', off: HALF_PI, move: 1 },
    { kind: 'track', off: -HALF_PI, move: 1 },
  ];
  {
    V.push({ kind: 'nav', off: 0, move: 1, sw: 8, kind2: 'track', off2: 0, move2: 0 });
  }

  const nearFX = bankInfo ? bankInfo.nearFX : [];
  const nearFY = bankInfo ? bankInfo.nearFY : [];
  const deepFX = nearFX;
  const deepFY = nearFY;
  const hasMirrorLanes = !eUnarmed && enBankPenW > 0 && enemyBankLanes && enemyBankLanes.length > 0;
  const canCheckTermBank = !eUnarmed && enBankPenW > 0 && (nearFX.length > 0 || nearFY.length > 0);
  const canCheckDeepBank = false;
  const nV = V.length;
  const nU = activeU.length;
  const v4Ws = null;
  let deepGateVal = 0;
  if (v4Ws) {
    v4Ws.stats.ply1Nodes = 0; v4Ws.stats.ply2Nodes = 0; v4Ws.stats.ply3Nodes = 0;
    v4Ws.stats.ply2Pruned = 0; v4Ws.stats.ply3Pruned = 0;
    v4Ws.stats.depthReached = 1; v4Ws.stats.treeMs = 0; v4Ws.stats.ply2FireBonusHits = 0;
  }

  function evalLeaf(curS, curE, uMoveEnd, threatAcc, isDeep) {
    const dEnd = Math.hypot(curE.x - curS.x, curE.y - curS.y);
    const aSE = Math.atan2(curE.y - curS.y, curE.x - curS.x);
    const aES = norm(aSE + PI);
    const myAimErr = Math.abs(angleDiff(curS.ang, aSE));
    const enAimErr = Math.abs(angleDiff(curE.ang, aES));
    const tMyAim = v2TurnTime(curS.ang, curS.omega, aSE);
    const tEnAim = v2TurnTime(curE.ang, curE.omega, aES);
    const myCanHit = dEnd < 285 && muzzleDirectHitDistV2(world, curS.x, curS.y, aSE, curE.x, curE.y) > 0;
    const enCanHit = dEnd < 285 && muzzleDirectHitDistV2(world, curE.x, curE.y, aES, curS.x, curS.y) > 0;
    const hasLine = myCanHit || enCanHit;
    const hasLos300 = dEnd < 300 && (hasLine || world.los(curS.x, curS.y, curE.x, curE.y, V2_CFG.bulletRadius));
    const pathD = mazePathDist(world, curS.x, curS.y, curE.x, curE.y, hasLine);

    let enBankDanger = (hasMirrorLanes && !enCanHit) ? evalMirrorBankDanger(curS.x, curS.y, enemyBankLanes) : 0;
    if (enBankDanger < 0.35 && !hasLos300 && dEnd < 305 && (isDeep ? canCheckDeepBank : canCheckTermBank)) {
      if (hasFastMirrorBankV2(world, curE.x, curE.y, curS.x, curS.y, isDeep ? deepFX : nearFX, isDeep ? deepFY : nearFY, 365)) {
        enBankDanger = Math.max(enBankDanger, 0.85);
      }
    }

    let bankTerm = 0;
    if (pockets && pockets.length > 0 && !enCanHit && !myCanHit && bankBonusW > 0) {
      for (let pi = 0; pi < pockets.length; pi++) {
        const pk = pockets[pi];
        const dPk = Math.hypot(curS.x - pk.x, curS.y - pk.y);
        if (dPk < 145) {
          const v = ((145 - dPk) * 0.48 - Math.abs(angleDiff(curS.ang, pk.ang)) * 30 + (pk.score - 60) * 0.28) * (bankBonusW / 0.85) * bankDecay;
          if (v > bankTerm) bankTerm = v;
        }
      }
    }

    let pay;
    if (sReloadLose) {
      const urg = minMyBulRem > 0.35 ? 1.0 : 0.72;
      const distToCov = cov ? Math.hypot(curS.x - cov.x, curS.y - cov.y) : 0;
      const losTerm = hasLos300
        ? (-220 * unarmedCoverW * urg - (300 - dEnd) * 1.15 - (dEnd < 185 ? (185 - dEnd) * 3.1 : 0))
        : (155 * unarmedCoverW * urg + (dEnd > 180 ? 48 * unarmedCoverW : 0));
      const distSafe = Math.min(dEnd, 280) * 0.82;
      const covPull = cov ? (hasLos300 ? -distToCov * 0.65 : -distToCov * 0.15) : 0;
      const conePen = (hasLos300 && enAimErr < 0.35 && dEnd < 280)
        ? -(0.37 - enAimErr) * (288 - dEnd) * 1.95 * enAimPenW : 0;
      const perpDodge = (hasLos300 && uMoveEnd !== 0 && enAimErr < 0.44)
        ? Math.abs(Math.sin(curS.ang - aES)) * 40 * enAimPenW : 0;
      pay = losTerm + distSafe + covPull + conePen + perpDodge - enBankDanger * 82 * enBankPenW + threatAcc;
    } else if (eReloadLose) {
      pay = -pathD * 1.62 + (myCanHit ? 124 : 0) - myAimErr * 90 + threatAcc;
    } else if (lowAmmoRetreat) {
      const distToCov = cov ? Math.hypot(curS.x - cov.x, curS.y - cov.y) : 0;
      const losTerm = hasLos300
        ? (-125 * unarmedCoverW - (260 - Math.min(dEnd, 260)) * 1.05)
        : (92 * unarmedCoverW + (dEnd > 175 ? 32 * unarmedCoverW : 0));
      const aimKeep = (enAimErr - myAimErr) * 86;
      const backPen = (hasLine && dEnd < 175 && myAimErr > 0.72) ? -(myAimErr - 0.72) * (175 - dEnd) * 2.4 : 0;
      const conePen = (hasLos300 && enAimErr < 0.34 && dEnd < 270)
        ? -(0.36 - enAimErr) * (275 - dEnd) * 1.85 * enAimPenW : 0;
      const perpDodge = (hasLos300 && uMoveEnd !== 0 && enAimErr < 0.40)
        ? Math.abs(Math.sin(curS.ang - aES)) * 38 * cqbStrafeW : 0;
      pay = losTerm + Math.min(dEnd, 260) * 0.50 - (hasLos300 ? distToCov * 0.35 : 0)
        + aimKeep + backPen + conePen + perpDodge + bankTerm * 0.65 - enBankDanger * 72 * enBankPenW + threatAcc;
    } else {
      const lastBulDeficit = (sBullets >= 7 && eBullets <= 4);
      let coneTerm = 0, perpTerm = 0, cqbRaceTerm = 0, coverDuckTerm = 0;
      if (!eUnarmed) {
        const weBeatDraw = (tMyAim + 0.05 < tEnAim && !sUnarmed && !lastBulDeficit && myCanHit);
        const enemyBeatsDraw = (tEnAim + 0.02 < tMyAim);
        if (hasLos300 && dEnd < 275) {
          if (enAimErr < 0.32 && !weBeatDraw && enAimPenW > 0) {
            coneTerm = -(0.34 - enAimErr) * (280 - dEnd) * 1.72 * enAimPenW;
          }
          if (dEnd < 210) {
            if (enemyBeatsDraw) {
              cqbRaceTerm = -Math.min(0.65, tMyAim - tEnAim) * (220 - dEnd) * 2.10 * cqbRaceW;
              if (uMoveEnd !== 0) perpTerm = Math.abs(Math.sin(curS.ang - aES)) * 42 * cqbStrafeW;
            } else if (weBeatDraw) {
              cqbRaceTerm = (210 - dEnd) * 0.85 * cqbPressW;
            } else if (uMoveEnd !== 0 && enAimErr < 0.38) {
              perpTerm = Math.abs(Math.sin(curS.ang - aES)) * 34 * cqbStrafeW;
            }
          } else if (uMoveEnd !== 0 && enAimErr < 0.36 && !weBeatDraw) {
            perpTerm = Math.abs(Math.sin(curS.ang - aES)) * 32 * enAimPenW;
          }
        } else if (!hasLine && (losingDraw0 || (eAimedAtS0 && (myAimErr > enAimErr || ammoAdv < 0)))) {
          coverDuckTerm = (losingDraw0 ? 54 : 28) * cqbRaceW + Math.max(0, 0.9 - myAimErr) * 24;
          if (staleP > 0 && !losingDraw0) coverDuckTerm *= (1 - staleP);
        }
      }
      const enBankTerm = (staleP > 0.25 && !hasLine)
        ? -enBankDanger * 68 * enBankPenW * (1 - 0.55 * staleP)
        : -enBankDanger * 68 * enBankPenW;

      if (!hasLine && (pathD >= wbDist || time > 10 || staleP > 0.15)) {
        const baseChase = lastBulDeficit ? 0.18 : (time > 13 ? chaseWBase * 1.18 : (time > 8 ? chaseWBase : 1.15));
        const chaseW = lastBulDeficit ? 0.18 : Math.max(baseChase, chaseWBase * (1 + (staleP > 0 ? 1.15 : 1.05) * effProgress));
        const aimGentle = (enAimErr - myAimErr) * 26;
        pay = -pathD * chaseW + aimGentle + bankTerm + enBankTerm + coverDuckTerm + threatAcc;
      } else {
        const aimAdv = (enAimErr - myAimErr) * 126;
        const backPen = (hasLine && dEnd < 175 && myAimErr > 0.72) ? -(myAimErr - 0.72) * (175 - dEnd) * 2.65 : 0;
        const cornerAimPen = (!hasLine && pathD < 145 && myAimErr > 0.55) ? -(myAimErr - 0.55) * (145 - pathD) * 1.35 : 0;
        let zoneTerm = 0;
        if (hasLine && dEnd < 175) {
          if (lastBulDeficit) zoneTerm = -(175 - dEnd) * 2.9;
          else if (myAimErr + 0.08 < enAimErr && ammoAdv >= 0) zoneTerm = (175 - dEnd) * 1.18;
          else if (enAimErr + 0.06 < myAimErr || ammoAdv < 0) zoneTerm = -(175 - dEnd) * 2.65;
        }
        const idealD = lastBulDeficit ? 180 : ((ammoAdv >= 1 || time > 6) ? Math.max(68, idealD0Eff - 24) : (ammoAdv === 0 ? idealD0Eff : 165));
        let distTerm = -Math.abs(dEnd - idealD) * 0.45;
        if (!hasLine && !lastBulDeficit) {
          if (effProgress > 0) {
            distTerm = -pathD * (0.70 + 1.35 * effProgress) + distTerm * 0.2;
          } else if (ammoAdv >= 0 && time > 11) {
            const lateW = Math.min(1.20, 0.35 + (time - 11) * 0.065);
            distTerm = -pathD * lateW + distTerm * 0.25;
          }
        }
        pay = aimAdv + backPen + cornerAimPen + zoneTerm + distTerm
          + bankTerm + enBankTerm + coneTerm + perpTerm + cqbRaceTerm + coverDuckTerm + threatAcc;
      }
    }

    
    
    
    
    return pay;
  }

  let bestIdx1 = 0, bestU = activeU[0], bestVal = -1e12, bestMin = -1e12;
  let bestSBulMax = 0, bestWorstHitT = 999;

  const stS = { x: 0, y: 0, ang: 0, spd: 0, omega: 0 };
  const stE = { x: 0, y: 0, ang: 0, spd: 0, omega: 0 };
  const checkEndgame = trackImpacts && hasOpp60 && observedRounds?.length;
  const grace = Math.ceil(V2_CFG.postKillGrace / DT);
  const proofHorizon = 2 * H + grace;
  const closingPerTick = (V2_CFG.bulletSpeed - V2_CFG.forwardSpeed) * DT;
  const maxShotFlight = Math.ceil((280 + V2_CFG.turretLength + 2) / closingPerTick);
  const observedHorizon = proofHorizon + maxShotFlight;
  let remainingEscapeControls = 2 * H;
  const selfPath = checkEndgame ? new Float64Array(2 * proofHorizon) : null;
  const enemyPath = checkEndgame && enemyReadyTick <= 2 * H ? new Float64Array(5 * (2 * H + 1)) : null;
  const launchFlights = enemyPath ? new Map() : null;
  let enemyPathTicks = 0;
  let endgameFlights;
  function remainingRoundHits(x, y, t, skipToken) {
    endgameFlights ??= observedFlights(world, observedRounds, s.id, observedHorizon);
    return residualHit(endgameFlights, x, y, t, s.radius, skipToken);
  }

  function supportsProjectedFinish(tick, root) {
    if (!(hasReal60 || hasRealTail)) return true;
    const tailOnly = hasRealTail && !hasReal60;
    const limitFlight = root.fullMaxRisk > 0 && (!eBullets || tick === 2 * H);
    if (!tailOnly && !limitFlight) return true;
    const muzzle = world.muzzleExact(stS.x, stS.y, stS.ang);
    const nearestHull = Math.hypot(muzzle.x - stE.x, muzzle.y - stE.y) - e.radius - V2_CFG.bulletRadius;
    if (limitFlight && nearestHull > (2 * H - tick + 1) * BUL_SPD60) return false;
    if (!tailOnly || nearestHull <= 0) return true;
    const clear = world.ray(muzzle.x, muzzle.y, Math.cos(stS.ang), Math.sin(stS.ang),
      nearestHull, V2_CFG.bulletRadius + world.half);
    return clear + 1e-6 >= nearestHull;
  }

  function residualThreatAfterShot(tick, separation) {
    
    if (!observedRounds?.length) return !!(hasReal60 || hasRealTail);
    endgameFlights ??= observedFlights(world, observedRounds, s.id, observedHorizon);
    const flight = Math.ceil((separation + V2_CFG.turretLength + 2) / closingPerTick);
    const brake = { ...stS };
    const step = V2_CFG.forwardSpeed * DT;
    let pushReach = 0;
    let stopped = false;
    for (let dt = 1; dt <= flight + grace - 1; dt++) {
      if (!pushReach) {
        if (!stopped) {
          const x = brake.x, y = brake.y;
          stepV2Tank60(world, brake, 0, 0);
          stopped = !brake.spd && !brake.omega && brake.x === x && brake.y === y;
        }
        if (dt <= flight) {
          const gapX = brake.x - stE.x, gapY = brake.y - stE.y;
          const reach = s.radius + e.radius + dt * step;
          if (gapX * gapX + gapY * gapY <= reach * reach) pushReach = 2 * step;
        }
      } else {
        pushReach += 2 * step;
      }
      if (residualHit(endgameFlights, brake.x, brake.y, tick + dt, s.radius + pushReach, 0)) return true;
    }
    return false;
  }

  const sampleTicks = 4;
  const shotReach = V2_CFG.turretLength + 2 + sampleTicks * BUL_SPD60 + e.radius + V2_CFG.bulletRadius;
  function previousDirectImpact(tick, shooter, target, enemyAim, vp) {
    const launch = tick - 1, last = launch + sampleTicks - 1 + grace - 1;
    const separation = Math.hypot(shooter.x-target.x, shooter.y-target.y);
    const hitRadius = e.radius + V2_CFG.bulletRadius;
    if (separation <= s.radius + e.radius + 2 * sampleTicks * V2_CFG.forwardSpeed * DT || separation > shotReach) return 0;
    const direct = (from, to) => muzzleDirectHitDistV2(world, from.x, from.y, from.ang, to.x, to.y,
      hitRadius, sampleTicks * BUL_SPD60);
    if (direct(stS, stE) > 0 || direct(shooter, target) < 0) return 0;

    function round(from, owner, trigger) {
      const muzzle = world.muzzleExact(from.x, from.y, from.ang);
      return forecastBulletExactV2(world, muzzle.x, muzzle.y, Math.cos(from.ang)*V2_CFG.bulletSpeed,
        Math.sin(from.ang)*V2_CFG.bulletSpeed, V2_CFG.bulletRadius, 0, V2_CFG.bulletLifetime,
        owner, s.id, last, trigger-1);
    }
    const shot = round(shooter, s.id, launch);
    let impact = 0;
    for (let t=launch; t<launch+sampleTicks; t++) {
      const j=t-1;
      if (shot.bounces[j]) break;
      if (segCircleHitExact(shot.x1[j],shot.y1[j],shot.x2[j],shot.y2[j],target.x,target.y,hitRadius) !== null) {
        impact=t; break;
      }
    }
    if (!impact) return 0;
    endgameFlights ??= observedFlights(world, observedRounds, s.id, observedHorizon);
    const flights = [...endgameFlights,shot];
    const mine = {...shooter}, enemy = {...target};
    for (let t=launch; t<=impact; t++) {
      if (t>launch) {
        if (t%2) enemyAim=resolvePolicyAngleV2(vp,enemy.x,enemy.y,mine.x,mine.y,world,false);
        stepV2Tank60(world,mine,0,0);
        stepV2Tank60(world,enemy,0,v2HeadingTurnCmd(enemy.ang,enemy.omega,enemyAim));
        if (enemy.x!==target.x || enemy.y!==target.y) return 0;
      }
      if (t>=enemyReadyTick) flights.push(round(enemy,e.id,t));
      if (residualHit(flights,mine.x,mine.y,t,s.radius,0)) return 0;
    }
    return residualEscape(world,mine,flights,impact+1,impact+grace-1,s.radius,0,null).safe ? impact : 0;
  }
  const previousSelf = {}, previousEnemy = {};
  function safeUnfiredRounds(deathTick, left, right, top, bottom) {
    if (enemyReadyTick > deathTick) return true;
    if (!enemyPath || enemyPathTicks < deathTick || !Number.isInteger(enemyReadyTick) || enemyReadyTick < 1) return false;
    const hitR = s.radius + V2_CFG.bulletRadius, ownerR = e.radius + V2_CFG.bulletRadius;
    for (let launch = enemyReadyTick; launch <= deathTick; launch++) {
      const at = 5 * launch;
      const x = enemyPath[at], y = enemyPath[at+1], ang = enemyPath[at+2];
      if (!Number.isFinite(ang) || !Number.isFinite(x) || !Number.isFinite(y)) return false;
      const key = x + ',' + y + ',' + ang;
      let f = launchFlights.get(key);
      if (!f) {
        if (launchFlights.size >= 2 * H) return false;
        const muzzle = world.muzzleExact(x, y, ang);
        f = forecastBulletExactV2(world, muzzle.x, muzzle.y, Math.cos(ang) * V2_CFG.bulletSpeed,
          Math.sin(ang) * V2_CFG.bulletSpeed, V2_CFG.bulletRadius, 0, V2_CFG.bulletLifetime, e.id, s.id, proofHorizon);
        f.bounds = [];
        launchFlights.set(key, f);
      }
      const ticks = deathTick + grace - launch;
      if (f.n < ticks) return false;
      let box = f.bounds[ticks];
      if (!box) {
        box = {left:f.x1[0], right:f.x1[0], top:f.y1[0], bottom:f.y1[0]};
        for (let j = 0; j < ticks; j++) {
          box.left = Math.min(box.left,f.x2[j]); box.right = Math.max(box.right,f.x2[j]);
          box.top = Math.min(box.top,f.y2[j]); box.bottom = Math.max(box.bottom,f.y2[j]);
        }
        f.bounds[ticks] = box;
      }
      const nearSelf = box.right + hitR >= left && box.left - hitR <= right &&
        box.bottom + hitR >= top && box.top - hitR <= bottom;
      const ownerTicks = deathTick - launch;
      const ownerArmed = ownerTicks > 0 &&
        (f.bounces[ownerTicks-1] > 0 || ownerTicks * DT >= V2_CFG.selfSafeTime - 1e-9);
      if (!nearSelf && !ownerArmed) continue;
      let age = 0;
      const last = nearSelf ? deathTick + grace - 1 : deathTick - 1;
      for (let t = launch; t <= last; t++) {
        const j = t - launch;
        age += DT;
        if (nearSelf && segCircleHitExact(f.x1[j],f.y1[j],f.x2[j],f.y2[j],selfPath[2*t],selfPath[2*t+1],hitR) !== null) return false;
        if (t < deathTick && (f.bounces[j] || age >= V2_CFG.selfSafeTime) &&
            segCircleHitExact(f.x1[j],f.y1[j],f.x2[j],f.y2[j],enemyPath[5*t+3],enemyPath[5*t+4],ownerR) !== null) return false;
      }
    }
    return true;
  }
  function survivesGrace(deathTick, token) {
    if (!selfPath || !deathTick || token < 2 || token - 2 >= observedRounds.length) return false;
    const brake = { ...stS };
    let stopped = false;
    let left = brake.x, right = brake.x, top = brake.y, bottom = brake.y;
    for (let t = 1; t < deathTick + grace; t++) {
      const tail = t > 2 * H;
      if (tail && !stopped) {
        const ox = brake.x, oy = brake.y;
        stepV2Tank60(world, brake, 0, 0);
        stopped = brake.spd === 0 && brake.omega === 0 && brake.x === ox && brake.y === oy;
      }
      const x = tail ? brake.x : selfPath[2*t], y = tail ? brake.y : selfPath[2*t + 1];
      if (tail) { selfPath[2*t] = x; selfPath[2*t+1] = y; }
      left = Math.min(left,x); right = Math.max(right,x); top = Math.min(top,y); bottom = Math.max(bottom,y);
      const consumed = t > deathTick || (t === deathTick && enemyFirst) ? token : 0;
      if ((!consumed || observedRounds.length > 1) && remainingRoundHits(x, y, t, consumed)) return false;
    }
    return safeUnfiredRounds(deathTick,left,right,top,bottom);
  }

  function canEvadeAfterKill(tick, token) {
    if (!remainingEscapeControls || !selfPath || token < 2 || token - 2 >= observedRounds.length) return false;
    endgameFlights ??= observedFlights(world, observedRounds, s.id, observedHorizon);
    const last = tick + grace - 1;
    return residualEscape(world, stS, endgameFlights, tick + 1, last, s.radius, token, {
      path: selfPath,
      tryControl() {
        if (!remainingEscapeControls) return false;
        remainingEscapeControls--;
        return true;
      },
      verify() {
        if (enemyReadyTick > tick) return true;
        let left = Infinity, right = -Infinity, top = Infinity, bottom = -Infinity;
        for (let t = 1; t <= last; t++) {
          const x = selfPath[2*t], y = selfPath[2*t+1];
          left = Math.min(left,x); right = Math.max(right,x);
          top = Math.min(top,y); bottom = Math.max(bottom,y);
        }
        return safeUnfiredRounds(tick,left,right,top,bottom);
      },
    }).safe;
  }
  const routePath = tryReverseNav
    ? Array.from({length: 2 * H + 1}, () => ({sx:0, sy:0, ex:0, ey:0, ea:0})) : null;

  const uCacheLen = 2 * H + 2;
  const uCx = new Float64Array(uCacheLen), uCy = new Float64Array(uCacheLen), uCa = new Float64Array(uCacheLen);
  const uCs = new Float64Array(uCacheLen), uCo = new Float64Array(uCacheLen);

  for (let i = 0; i < nU; i++) {
    const u = activeU[i];
    const fullBulPen = (u.fullHitT <= h60
      ? 1250 + (h60 + 1 - u.fullHitT) * 16
      : bulletPenaltyAfterHorizon(u, h60, 1))
      + (zenoBreak && u.move === 0 && !(u.sw && u.sw < H && u.move2)
        ? 55 * clamp((stuckTicks - 30) / 40, 0.5, 2.5) : 0);
    const netUb = 1600 - fullBulPen;

    const uIndep = (u.kind === 'fixed' || u.kind === 'point') && (!u.sw || u.kind2 === 'fixed' || u.kind2 === 'point');
    if (uIndep) {
      stS.x = s.x; stS.y = s.y; stS.ang = s.angle; stS.spd = sSpd; stS.omega = sOmg;
      for (let t = 0; t < H; t++) {
        const uS2 = !!(u.sw && t >= u.sw);
        const uMv = uS2 ? u.move2 : u.move;
        const uTgt = u.kind === 'fixed' && !uS2 ? u.a0 : resolvePolicyAngleV2(u, stS.x, stS.y, e.x, e.y, world, uS2);
        const t60a = t * 2 + 1;
        for (let sub = 0; sub < 2; sub++) {
          stepV2Tank60(world, stS, uMv, v2HeadingTurnCmd(stS.ang, stS.omega, uTgt));
          const k = t60a + sub;
          uCx[k] = stS.x; uCy[k] = stS.y; uCa[k] = stS.ang; uCs[k] = stS.spd; uCo[k] = stS.omega;
        }
      }
    }

    let minPayoff = Infinity, sumPayoff = 0, usedV = 0;
    let worstSBulMax = 0, worstHitT = 999;
    let anyFatal = 0, anyMidFatal = 0;
    let survivingReplies = 0;
    let pruned = false;
    let safeReverseNav = tryReverseNav && u.kind === 'nav' && u.move === -1
      && !u.sw && u.fullHitT > safeThrough && u.fullMaxRisk < 48;
    const routeDx = safeReverseNav ? -Math.cos(u.a0) : 0;
    const routeDy = safeReverseNav ? -Math.sin(u.a0) : 0;

    for (let j = 0; j < nV; j++) {
      const vp = V[j];
      enemyPathTicks = 0;
      
      stS.x = s.x; stS.y = s.y; stS.ang = s.angle; stS.spd = sSpd; stS.omega = sOmg;
      stE.x = e.x; stE.y = e.y; stE.ang = e.angle; stE.spd = eSpd; stE.omega = eOmg;
      let payoff = 0, settled = false, threatAcc = 0;
      let sBulMax = 0, sHitT = 999, eBulDead = false, deathTick = 0;
      let escapeWin = false;
      let uMoveEnd = u.move;
      let midCaptured = false;
      let hadContact = false;

      for (let t = 0; t < H; t++) {
        const uS2 = !!(u.sw && t >= u.sw);
        const vS2 = !!(vp.sw && t >= vp.sw);
        const uMv = uS2 ? u.move2 : u.move;
        const vMv = vS2 ? vp.move2 : vp.move;
        uMoveEnd = uMv;

        const osX = stS.x, osY = stS.y, oeX = stE.x, oeY = stE.y;
        let uTgt = (uIndep && !hadContact) ? NaN : (u.kind === 'fixed' && !uS2 ? u.a0 : resolvePolicyAngleV2(u, osX, osY, oeX, oeY, world, uS2));
        const vTgt = resolvePolicyAngleV2(vp, oeX, oeY, osX, osY, world, vS2);
        const checkWindow = observedRounds?.length && vp.move === 0 && !vp.sw &&
          stE.spd === 0 && (t & 1) === 1 && Math.abs(stS.x-stE.x) <= shotReach + V2_CFG.forwardSpeed * DT &&
          Math.abs(stS.y-stE.y) <= shotReach + V2_CFG.forwardSpeed * DT;

        const t60a = t * 2 + 1;
        for (let sub = 0; sub < 2; sub++) {
          const t60 = t60a + sub;
          const eTr = v2HeadingTurnCmd(stE.ang, stE.omega, vTgt);
          if (uIndep && !hadContact) {
            stS.x = uCx[t60]; stS.y = uCy[t60]; stS.ang = uCa[t60]; stS.spd = uCs[t60]; stS.omega = uCo[t60];
            if (!eBulDead) {
              stepV2Tank60(world, stE, vMv, eTr);
              if (enemyPath) { enemyPath[5*t60] = stE.x; enemyPath[5*t60+1] = stE.y; enemyPath[5*t60+2] = stE.ang; }
              if (safeReverseNav) { const pose = routePath[t60]; pose.ex = stE.x; pose.ey = stE.y; }
              if (separateV2Tanks(stS, stE)) hadContact = true;
              if (enemyPath) { enemyPath[5*t60+3] = stE.x; enemyPath[5*t60+4] = stE.y; enemyPathTicks = t60; }
            }
            if (safeReverseNav) { const pose = routePath[t60]; pose.sx = stS.x; pose.sy = stS.y; pose.ea = eBulDead ? NaN : stE.ang; }
          } else if (safeReverseNav || enemyPath) {
            if (Number.isNaN(uTgt)) uTgt = u.kind === 'fixed' && !uS2 ? u.a0 : resolvePolicyAngleV2(u, osX, osY, oeX, oeY, world, uS2);
            stepV2Tank60(world, stS, uMv, v2HeadingTurnCmd(stS.ang, stS.omega, uTgt));
            if (!eBulDead) {
              stepV2Tank60(world, stE, vMv, eTr);
              if (enemyPath) {
                enemyPath[5*t60] = stE.x; enemyPath[5*t60+1] = stE.y; enemyPath[5*t60+2] = stE.ang;
              }
              if (safeReverseNav) {
                const pose = routePath[t60];
                pose.ex = stE.x; pose.ey = stE.y;
              }
              if (separateV2Tanks(stS, stE)) hadContact = true;
              if (enemyPath) {
                enemyPath[5*t60+3] = stE.x; enemyPath[5*t60+4] = stE.y;
                enemyPathTicks = t60;
              }
            }
            if (safeReverseNav) {
              const pose = routePath[t60];
              pose.sx = stS.x; pose.sy = stS.y; pose.ea = eBulDead ? NaN : stE.ang;
            }
          } else {
            if (Number.isNaN(uTgt)) uTgt = u.kind === 'fixed' && !uS2 ? u.a0 : resolvePolicyAngleV2(u, osX, osY, oeX, oeY, world, uS2);
            if (stepV2Pair60(world, stS, uMv, v2HeadingTurnCmd(stS.ang, stS.omega, uTgt), stE, vMv, eTr, !eBulDead)) hadContact = true;
          }

          if (checkWindow && sub === 0) {
            Object.assign(previousSelf,stS);
            Object.assign(previousEnemy,stE);
          }
          const oFrame = hasOpp60 ? opp60[t60] : null;
          if (selfPath) { selfPath[2*t60] = stS.x; selfPath[2*t60+1] = stS.y; }
          if (!eBulDead && enemyFirst && oFrame?.length) eBulDead = projectedKiller(oFrame, stE.x, stE.y, false, bulletRisk60V2);
          if (hasReal60 && real60[t60].length > 0) {
            const risk = bulletRisk60V2(real60[t60], stS.x, stS.y, false, eBulDead);
            const terminalGraze = risk < 0 && checkEndgame && eBulDead >= 2 &&
              eBulDead - 2 < observedRounds.length &&
              !remainingRoundHits(stS.x, stS.y, t60, eBulDead);
            if (risk < 0 && !terminalGraze) {
              if (trackImpacts && !eBulDead) {
                eBulDead = otherKillerAfterSelfHit(real60[t60], stS.x, stS.y, oFrame, stE.x, stE.y, false, bulletRisk60V2);
              }
              sHitT = t60;
              if (eBulDead && !deathTick) deathTick = t60;
              payoff = trackImpacts && eBulDead ? -360 : -1260 + t60 * 8;
              settled = true;
              break;
            }
            const kd = risk / (1 + t60 * 0.032);
            if (kd > sBulMax) sBulMax = kd;
          }
          if (!eBulDead && !enemyFirst && oFrame?.length) eBulDead = projectedKiller(oFrame, stE.x, stE.y, false, bulletRisk60V2);
          if (eBulDead && !deathTick) deathTick = t60;
          if (deathTick === t60 && canEvadeAfterKill(t60, eBulDead)) {
            escapeWin = true;
            settled = true;
            break;
          }
        }
        if (settled) break;

        if ((t & 1) === 1 && !eBulDead) {
          const d2 = (stE.x - stS.x) * (stE.x - stS.x) + (stE.y - stS.y) * (stE.y - stS.y);
          if (d2 < 280 * 280) {
            const tick60 = t60a + 1;
            const selfRounds = sBullets - Number(sUnarmed && tick60 >= selfSlotReleaseTick);
            const pS = evalUndodgeableShotV2(world, stS.x, stS.y, stS.ang, selfRounds, Math.max(0, sCdSteps - t), stE.x, stE.y, stE.ang, stE.spd, false);
            const disc = 1 / (1 + t * 0.08);
            const stepW = 1.0;
            const freedSlots = Math.min(eBullets, Number(tick60 >= firstSlotReleaseTick) + Number(tick60 >= eSecondSlotReady60));
            const pE = evalUndodgeableShotV2(world, stE.x, stE.y, stE.ang, eBullets - freedSlots, Math.max(0, eCdSteps - t), stS.x, stS.y, stS.ang, stS.spd, false);
            if (pS >= 0.70 && pE < 0.25) {
              if (supportsProjectedFinish(tick60, u) && !residualThreatAfterShot(tick60, Math.sqrt(d2))) {
                payoff = 920 - t * 11; settled = true; break;
              }
              if (checkWindow && s.shootCooldown <= (tick60-1)*DT &&
                  (!sUnarmed || tick60-1 >= selfSlotReleaseTick)) {
                const hit = previousDirectImpact(tick60, previousSelf, previousEnemy, vTgt, vp);
                if (hit) { payoff = 920 - hit * 5.5; settled = true; break; }
              }
            }
            if (pE >= 0.70 && pS < 0.25) { payoff = -990 + t * 11; settled = true; break; }
            if (pE >= 0.70 && pS >= 0.70) { payoff = -360; settled = true; break; }
            threatAcc += (pS * 175 - pE * 280) * disc * stepW;
          }
        }
        

        
      }

      

      if (safeReverseNav) {
        const progress = (stS.x - s.x) * routeDx + (stS.y - s.y) * routeDy;
        if (settled || progress <= 1e-6 ||
            routeAllowsDirectHitV2(world, routePath, 2 * H, enemyReadyTick)) safeReverseNav = false;
      }
      if (eBulDead && usedV > 0) {

      }

      const survivor = escapeWin || (!settled && eBulDead && survivesGrace(deathTick, eBulDead));
      const mutual = checkEndgame && settled && payoff === -360 && sHitT !== 999 && eBulDead > 1 &&
        eBulDead - 2 < observedRounds.length && remainingRoundHits(stS.x, stS.y, sHitT, eBulDead);
      if (survivor) {
        survivingReplies++;
        payoff = 920 - deathTick * 5.5;
        settled = true;
      } else if (!settled) {
        payoff = trackImpacts && eBulDead ? 0 : evalLeaf(stS, stE, uMoveEnd, threatAcc, false);
      }

      const net = survivor || mutual ? payoff : payoff - fullBulPen - (sBulMax > 30 ? sBulMax * 2.2 : sBulMax * 0.65);

      

      if (sBulMax > worstSBulMax) worstSBulMax = sBulMax;
      if (sHitT < worstHitT) worstHitT = sHitT;
      if (net < minPayoff) minPayoff = net;
      sumPayoff += net;
      usedV++;

      {
        const remV = nV - 1 - j;
        if (!safeReverseNav && survivingReplies !== usedV && remV > 0 && bestVal > -1e11) {
          const avgUb = (sumPayoff + remV * (checkEndgame ? Math.max(920,netUb) : netUb)) / (usedV + remV);
          if (0.84 * minPayoff + 0.16 * avgUb < bestVal - 0.5) {
            pruned = true;
            break;
          }
        }
      }
    }

    if (pruned || usedV === 0) {
      
      continue;
    }
    const val = 0.84 * minPayoff + 0.16 * (sumPayoff / usedV);
    if (survivingReplies === nV) {
      return { ang: u.a0, move: u.move, val, minVal: minPayoff,
        firstHitT: 999, fullMaxRisk: worstSBulMax, survivalWin: true,
        isMultiStage: !!(u.isMultiStage || u.sw), stats: v4Ws?.stats };
    }
    if (safeReverseNav && usedV === nV) {
      return {
        ang: u.a0, move: u.move, val, minVal: minPayoff,
        firstHitT: Math.min(u.fullHitT, worstHitT), fullMaxRisk: Math.max(u.fullMaxRisk, worstSBulMax),
        isMultiStage: false, safeReverseNav: true,
      };
    }
    
    if (val > bestVal) {
      bestVal = val;
      bestMin = minPayoff;
      bestIdx1 = i;
      bestU = u;
      bestSBulMax = worstSBulMax;
      bestWorstHitT = worstHitT;
    }
  }

  

  return {
    ang: bestU.a0,
    move: bestU.move,
    val: bestVal,
    minVal: bestMin,
    firstHitT: Math.min(bestU.fullHitT, bestWorstHitT),
    fullMaxRisk: Math.max(bestU.fullMaxRisk, bestSBulMax),
    isMultiStage: !!(bestU.isMultiStage || bestU.sw),
  };
}
