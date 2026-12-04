// V1 Ply-1 + Closed-Loop Ply-2/3 Adversarial Tree Search with B&B Cutoffs & Horizon Gate.
// Single-responsibility module extracted with 100% bit-identity from GT-V23.1.

import { otherKillerAfterSelfHit, projectedKiller } from '../shared/exact_world.js';
import {
  PI, HALF_PI, V1_CFG, TURN60, FWD60, REV60, INV_TURN_SPD,
  H60, TREE_H60, PLY1_MID_TICK, PLY1_END_TICK, PLY2_START_TICK, PLY2_END_TICK,
  PLY3_START_TICK, PLY3_END_TICK,
  clamp, norm, angleDiff, segmentD2, bulletRisk60, bulletPenaltyAfterHorizon, step60PairExact,
  muzzleDirectHitDist, resolvePolicyAngle,
} from './phys60.js';
import {
  ensureGeoTopo, evalStrategicLeaf, findCoverTarget,
  evalMirrorBankDanger, hasFastMirrorBank, mazePathDist, fastLocalCoverAngle,
} from './geom_bfs.js';
import { evalUndodgeableShot, PINCER_DELAY60 } from './weapons.js';

const MAX_U = 48;
const MAX_E1 = 10;
const MAX_K1 = 14;

export function createV23TreeWorkspace() {
  const nP1 = MAX_U * MAX_E1;
  const nP2 = MAX_K1 * MAX_E1;
  return {
    p1Sx: new Float64Array(nP1), p1Sy: new Float64Array(nP1), p1Sa: new Float64Array(nP1),
    p1Ex: new Float64Array(nP1), p1Ey: new Float64Array(nP1), p1Ea: new Float64Array(nP1),
    p1Threat: new Float64Array(nP1), p1BulMax: new Float64Array(nP1),
    p1HitT: new Int16Array(nP1), p1EBulDead: new Uint32Array(nP1), p1EnemyReady60: new Float64Array(nP1),
    p1MidSettled: new Uint8Array(nP1), p1MidFatal: new Uint8Array(nP1),
    p1UMove: new Int8Array(nP1), p1Pushed: new Uint8Array(nP1),

    p1Net: new Float64Array(nP1), p1Pay: new Float64Array(nP1),
    p1FullFatal: new Uint8Array(nP1), p1Used: new Uint8Array(nP1),
    p1ThreatScore: new Float64Array(nP1),

    uVal1: new Float64Array(MAX_U), uMin1: new Float64Array(MAX_U),
    uWorstHit1: new Int16Array(MAX_U), uWorstBul1: new Float64Array(MAX_U),
    uAnyFatal1: new Uint8Array(MAX_U), uAnyMidFatal1: new Uint8Array(MAX_U),
    uFullPen: new Float64Array(MAX_U),

    p2E1Idx: new Int8Array(nP2),
    p2Sx: new Float64Array(nP2), p2Sy: new Float64Array(nP2), p2Sa: new Float64Array(nP2),
    p2Ex: new Float64Array(nP2), p2Ey: new Float64Array(nP2), p2Ea: new Float64Array(nP2),
    p2Threat: new Float64Array(nP2), p2BulMax: new Float64Array(nP2),
    p2HitT: new Int16Array(nP2), p2Settled: new Uint8Array(nP2),
    p2EBulDead: new Uint32Array(nP2), p2UMove: new Int8Array(nP2),
    p2Pushed: new Uint8Array(nP2),
    p2V2Eff: new Float64Array(nP2), p2BlendVal: new Float64Array(nP2),
    p2A2Kind: new Int8Array(nP2), p2A2Ang: new Float64Array(nP2),
    p2A2Off: new Float64Array(nP2), p2A2Move: new Int8Array(nP2),
    p2KeptRoot: new Uint8Array(nP2),
    p2HasS2: new Uint8Array(nP2),

    kRootIdx: new Int16Array(MAX_K1),
    kE1Count: new Int8Array(MAX_K1),
    kTotalUsed: new Int8Array(MAX_K1),
    kTailMin: new Float64Array(MAX_K1),
    kTailSum: new Float64Array(MAX_K1),
    kTailHit: new Int16Array(MAX_K1),
    kTailBul: new Float64Array(MAX_K1),
    kVal2: new Float64Array(MAX_K1), kMin2: new Float64Array(MAX_K1),
    kWorstHit2: new Int16Array(MAX_K1), kWorstBul2: new Float64Array(MAX_K1),
    kDone2: new Uint8Array(MAX_K1),

    p3Val: new Float64Array(nP2),
    p3Done: new Uint8Array(nP2),
    p3HitT: new Int16Array(nP2),
    p3BulMax: new Float64Array(nP2),

    st: {
      sx: 0, sy: 0, sa: 0, ex: 0, ey: 0, ea: 0,
      payoff: 0, settled: false, fatal: false, threatAcc: 0,
      sBulMax: 0, sHitT: 999, eBulDead: false, uMoveEnd: 0, pushed: false,
    },
    tailStates: Array.from({ length: 8 * MAX_E1 }, () => ({})),
    outS2: {
      sx: 0, sy: 0, sa: 0, ex: 0, ey: 0, ea: 0,
      threat: 0, bulMax: 0, hitT: 999, settled: 0, eBulDead: 0, uMove: 0, pushed: 0, bestAi: 0,
    },

    enShot: {
      active: false, n: 0, hitR2: 0,
      x1: new Float64Array(26), y1: new Float64Array(26),
      dx: new Float64Array(26), dy: new Float64Array(26),
      inv: new Float64Array(26),
    },

    a2Pols: Array.from({ length: 8 }, () => ({ kind: 0, ang: 0, off: 0, move: 0 })),
    e2Pols: Array.from({ length: 7 }, () => ({ kind: 0, ang: 0, off: 0, move: 0 })),
    a3Pols: Array.from({ length: 6 }, () => ({ kind: 0, ang: 0, off: 0, move: 0 })),
    e3Pols: Array.from({ length: 6 }, () => ({ kind: 0, ang: 0, off: 0, move: 0 })),

    eRankIdx: new Int8Array(MAX_E1),
    eRankKey: new Float64Array(MAX_E1),
    kOrder: new Int16Array(MAX_K1),

    stats: {
      ply1Nodes: 0, ply2Nodes: 0, ply3Nodes: 0,
      ply2Pruned: 0, ply3Pruned: 0,
      depthReached: 1, treeMs: 0, ply2FireBonusHits: 0,
    },
  };
}

function kindToCode(kind) {
  if (kind === 'fixed') return 0;
  if (kind === 'track') return 1;
  if (kind === 'nav') return 2;
  return 0;
}

function resolveFastAngle(kindCode, ang, off, sx, sy, ox, oy, world) {
  if (kindCode === 0) return ang;
  if (kindCode === 1) return norm(Math.atan2(oy - sy, ox - sx) + off);
  const c1 = world.cellIdx(sx, sy), c2 = world.cellIdx(ox, oy);
  if (c1 === c2) return norm(Math.atan2(oy - sy, ox - sx) + off);
  const h1 = world.nextHop[c1 * world.nCells + c2];
  if (h1 >= 0) {
    const h2 = world.nextHop[h1 * world.nCells + c2];
    const pN = V1_CFG.tankRadius - 0.5;
    if (h2 >= 0 && h2 !== h1 && world.los(world.cxArr[h2], world.cyArr[h2], sx, sy, pN) && world.los(sx, sy, world.cxArr[h2], world.cyArr[h2], pN)) {
      return norm(Math.atan2(world.cyArr[h2] - sy, world.cxArr[h2] - sx) + off);
    }
    if (world.los(world.cxArr[h1], world.cyArr[h1], sx, sy, pN) && world.los(sx, sy, world.cxArr[h1], world.cyArr[h1], pN)) {
      return norm(Math.atan2(world.cyArr[h1] - sy, world.cxArr[h1] - sx) + off);
    }
    return norm(Math.atan2(world.cyArr[c1] - sy, world.cxArr[c1] - sx) + off);
  }
  return norm(Math.atan2(oy - sy, ox - sx) + off);
}

export function evalLeafV23(ctx, sx, sy, sa, ex, ey, ea, uMoveEnd, threatAcc, isDeep) {
  const {
    world, e, enemyBankLanes, nearFX, nearFY, hasMirrorLanes, canCheckTermBank,
    deepFX, deepFY, canCheckDeepBank, pockets, bankBonusW, bankDecay, cov,
    stratField, sBullets, eBullets, sUnarmed, eUnarmed, sReloadLose, eReloadLose,
    lowAmmoRetreat, ammoAdv, minMyBulRem, unarmedCoverW, enAimPenW, enBankPenW,
    cqbRaceW, cqbStrafeW, cqbPressW, losingDraw0, eAimedAtS0, wbDist, idealD0Eff,
    chaseWBase, staleP, effProgress, dist0, time, endgameRampT, tier,
  } = ctx;

  const dEnd = Math.hypot(ex - sx, ey - sy);
  const aSE = Math.atan2(ey - sy, ex - sx);
  const aES = norm(aSE + PI);
  const myAimErr = Math.abs(angleDiff(sa, aSE));
  const enAimErr = Math.abs(angleDiff(ea, aES));
  const tMyAim = myAimErr * INV_TURN_SPD;
  const tEnAim = enAimErr * INV_TURN_SPD;
  let myCanHit, enCanHit, hasLine, hasLos250;
  if (!isDeep) {
    myCanHit = dEnd < 245 && muzzleDirectHitDist(world, sx, sy, aSE, ex, ey) > 0;
    enCanHit = dEnd < 245 && muzzleDirectHitDist(world, ex, ey, aES, sx, sy) > 0;
    hasLine = myCanHit || enCanHit;
    hasLos250 = dEnd < 250 && (hasLine || world.los(sx, sy, ex, ey, V1_CFG.bulletRadius));
  } else {
    const directLos = dEnd < 250 && world.los(sx, sy, ex, ey, V1_CFG.bulletRadius);
    myCanHit = directLos ? (dEnd < 245) : (dEnd < 220 && muzzleDirectHitDist(world, sx, sy, aSE, ex, ey) > 0);
    enCanHit = directLos ? (dEnd < 245) : (dEnd < 220 && muzzleDirectHitDist(world, ex, ey, aES, sx, sy) > 0);
    hasLine = myCanHit || enCanHit;
    hasLos250 = directLos || hasLine;
  }
  const pathD = mazePathDist(world, sx, sy, ex, ey, hasLine);

  let enBankDanger = (hasMirrorLanes && !enCanHit) ? evalMirrorBankDanger(sx, sy, enemyBankLanes) : 0;
  if (enBankDanger < 0.35 && !hasLos250 && dEnd < 245) {
    if (!isDeep) {
      if (canCheckTermBank && hasFastMirrorBank(world, ex, ey, sx, sy, nearFX, nearFY, 300, 2, 3)) {
        enBankDanger = Math.max(enBankDanger, 0.85);
      }
    } else if (canCheckDeepBank) {
      if (hasFastMirrorBank(world, ex, ey, sx, sy, deepFX, deepFY, 300, 4, 7)) {
        enBankDanger = Math.max(enBankDanger, 0.85);
      }
    }
  }

  let bankTerm = 0;
  if (pockets && pockets.length > 0 && !enCanHit && !myCanHit && bankBonusW > 0) {
    for (let pi = 0; pi < pockets.length; pi++) {
      const pk = pockets[pi];
      const dPk = Math.hypot(sx - pk.x, sy - pk.y);
      if (dPk < 140) {
        const v = ((140 - dPk) * 0.50 - Math.abs(angleDiff(sa, pk.ang)) * 30 + (pk.score - 60) * 0.28) * (bankBonusW / 0.85) * bankDecay;
        if (v > bankTerm) bankTerm = v;
      }
    }
  }

  const scEnd = world.cellIdx(sx, sy);
  const ecEnd = world.cellIdx(ex, ey);
  const strat = stratField ? evalStrategicLeaf({
    world, stratField, sc: scEnd, ec: ecEnd, dEnd, pathD, hasLos250, myCanHit,
    myAimErr, enAimErr, tMyAim, tEnAim, enBankDanger,
    sBullets, eBullets, sUnarmed, eUnarmed, sReloadLose, eReloadLose,
    staleP, dist0, time, endgameRampT, tier,
  }) : null;

  if (sReloadLose) {
    const urg = minMyBulRem > 0.35 ? 1.0 : 0.72;
    const distToCov = cov ? Math.hypot(sx - cov.x, sy - cov.y) : 0;
    const losTerm = hasLos250
      ? (-220 * unarmedCoverW * urg - (250 - dEnd) * 1.30 - (dEnd < 160 ? (160 - dEnd) * 3.5 : 0))
      : (155 * unarmedCoverW * urg + (dEnd > 160 ? 48 * unarmedCoverW : 0));
    const distSafe = Math.min(dEnd, 240) * 0.88;
    const covPull = cov ? (hasLos250 ? -distToCov * 0.65 : -distToCov * 0.15) : 0;
    const conePen = (hasLos250 && enAimErr < 0.35 && dEnd < 230)
      ? -(0.37 - enAimErr) * (238 - dEnd) * 2.2 * enAimPenW : 0;
    const perpDodge = (hasLos250 && uMoveEnd !== 0 && enAimErr < 0.44)
      ? Math.abs(Math.sin(sa - aES)) * 40 * enAimPenW : 0;
    const sGeo = strat ? (strat.geoTrapTerm + strat.voronoiTerm + strat.powerupTerm) : 0;
    return losTerm + distSafe + covPull + conePen + perpDodge - enBankDanger * 82 * enBankPenW + sGeo + threatAcc;
  }
  if (eReloadLose) {
    const sGeo = strat ? (strat.geoTrapTerm + strat.voronoiTerm) : 0;
    return -pathD * 1.62 + (myCanHit ? 118 : 0) - myAimErr * 90 + sGeo + threatAcc;
  }
  if (lowAmmoRetreat) {
    const distToCov = cov ? Math.hypot(sx - cov.x, sy - cov.y) : 0;
    const losTerm = hasLos250
      ? (-125 * unarmedCoverW - (215 - Math.min(dEnd, 215)) * 1.20)
      : (92 * unarmedCoverW + (dEnd > 155 ? 32 * unarmedCoverW : 0));
    const aimKeep = (enAimErr - myAimErr) * 86;
    const backPen = (hasLine && dEnd < 145 && myAimErr > 0.72) ? -(myAimErr - 0.72) * (145 - dEnd) * 2.6 : 0;
    const conePen = (hasLos250 && enAimErr < 0.34 && dEnd < 220)
      ? -(0.36 - enAimErr) * (225 - dEnd) * 2.1 * enAimPenW : 0;
    const perpDodge = (hasLos250 && uMoveEnd !== 0 && enAimErr < 0.40)
      ? Math.abs(Math.sin(sa - aES)) * 38 * cqbStrafeW : 0;
    const sGeo = strat
      ? (strat.geoTrapTerm + strat.voronoiTerm + strat.powerupTerm
        + strat.antiCqbTerm * 0.75 + strat.cornerDomTerm * 0.75 + strat.ammoTempoTerm * 0.45)
      : 0;
    return losTerm + Math.min(dEnd, 220) * 0.55 - (hasLos250 ? distToCov * 0.35 : 0)
      + aimKeep + backPen + conePen + perpDodge + bankTerm * 0.65 - enBankDanger * 72 * enBankPenW + sGeo + threatAcc;
  }

  const lastBulDeficit = (sBullets >= 4 && eBullets <= 2);
  const enemyLaserPen = (e.weapon === 'laser' && enCanHit) ? -280 : 0;
  const guardActive = !!(strat && strat.cqbGuardScale > 0.25 && !strat.decisiveAdv);

  let coneTerm = 0, perpTerm = 0, cqbRaceTerm = 0, coverDuckTerm = 0;
  if (!eUnarmed) {
    const weBeatDraw = (tMyAim + 0.05 < tEnAim && !sUnarmed && !lastBulDeficit && myCanHit);
    const enemyBeatsDraw = (tEnAim + 0.02 < tMyAim);
    if (hasLos250 && dEnd < 225) {
      if (enAimErr < 0.32 && !weBeatDraw && enAimPenW > 0) {
        coneTerm = -(0.34 - enAimErr) * (230 - dEnd) * 1.95 * enAimPenW;
      }
      if (dEnd < 175) {
        if (enemyBeatsDraw) {
          cqbRaceTerm = -Math.min(1.15, tMyAim - tEnAim) * (185 - dEnd) * 2.35 * cqbRaceW;
          if (hasLine && dEnd < 88 && enAimErr < 0.28 && myAimErr > 0.30) {
            cqbRaceTerm -= ((88 - dEnd) / 40) * clamp((myAimErr - 0.25) / 0.90, 0.35, 1.35) * 145 * cqbRaceW;
          }
          if (uMoveEnd !== 0) {
            const distGate = dEnd >= 88 ? 1.0 : clamp((dEnd - 48) / 40, 0, 1);
            const angGate = myAimErr <= 1.20 ? 1.0 : clamp((2.05 - myAimErr) / 0.85, 0, 1);
            perpTerm = Math.abs(Math.sin(sa - aES)) * 42 * cqbStrafeW * distGate * angGate;
          }
        } else if (weBeatDraw) {
          const effPressD = guardActive ? Math.max(dEnd, strat.cqbSafeDist) : dEnd;
          cqbRaceTerm = (175 - effPressD) * 0.92 * cqbPressW;
        } else if (uMoveEnd !== 0 && enAimErr < 0.38) {
          perpTerm = Math.abs(Math.sin(sa - aES)) * 34 * cqbStrafeW;
        }
      } else if (uMoveEnd !== 0 && enAimErr < 0.36 && !weBeatDraw) {
        perpTerm = Math.abs(Math.sin(sa - aES)) * 32 * enAimPenW;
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
    const baseChase = lastBulDeficit ? 0.18 : (time > 14 ? chaseWBase * 1.18 : (time > 8 ? chaseWBase : 1.15));
    const chaseW = lastBulDeficit ? 0.18 : Math.max(baseChase, chaseWBase * (1 + (staleP > 0 ? 1.15 : 1.05) * effProgress));
    const aimGentle = (enAimErr - myAimErr) * 26;
    const sGeo = strat
      ? (strat.geoTrapTerm + strat.voronoiTerm + strat.powerupTerm + strat.cornerDomTerm + strat.ammoTempoTerm)
      : 0;
    const rawOff = -pathD * chaseW + aimGentle + enemyLaserPen + bankTerm + enBankTerm + coverDuckTerm + sGeo + threatAcc;
    
    return rawOff;
  }

  const aimAdv = (enAimErr - myAimErr) * 126;
  const backPen = (hasLine && dEnd < 145 && myAimErr > 0.72)
    ? -(myAimErr - 0.72) * (145 - dEnd) * 2.95
      - (dEnd < 110 && myAimErr > HALF_PI && uMoveEnd === -1 ? (110 - dEnd) * 1.45 : 0)
    : 0;
  const cornerAimPen = (!hasLine && pathD < 128 && myAimErr > 0.55) ? -(myAimErr - 0.55) * (128 - pathD) * 1.40 : 0;
  let zoneTerm = 0;
  if (hasLine && dEnd < 145) {
    if (lastBulDeficit) {
      zoneTerm = -(145 - dEnd) * 3.2;
    } else if (myAimErr + 0.08 < enAimErr && ammoAdv >= 0) {
      const effZoneD = guardActive ? Math.max(dEnd, strat.cqbSafeDist) : dEnd;
      zoneTerm = (145 - effZoneD) * 1.30;
    } else if (enAimErr + 0.06 < myAimErr || ammoAdv < 0) {
      zoneTerm = -(145 - dEnd) * 2.95;
    }
  }
  let idealD = lastBulDeficit ? 152 : ((ammoAdv >= 1 || time > 6) ? Math.max(56, idealD0Eff - 22) : (ammoAdv === 0 ? idealD0Eff : 148));
  if (guardActive && !strat.highMagPress) {
    const targetSafeD = (tier.cqbSafeDist ?? 96) + 8;
    idealD = idealD + (Math.max(idealD, targetSafeD) - idealD) * strat.cqbGuardScale;
  }
  let distTerm = -Math.abs(dEnd - idealD) * 0.48;
  if (!hasLine && !lastBulDeficit) {
    if (effProgress > 0) {
      distTerm = -pathD * (0.70 + 1.35 * effProgress) + distTerm * 0.2;
    } else if (ammoAdv >= 0 && time > 12) {
      const lateW = Math.min(1.20, 0.35 + (time - 12) * 0.065);
      distTerm = -pathD * lateW + distTerm * 0.25;
    }
  }
  const sGeo = strat
    ? (strat.geoTrapTerm + strat.voronoiTerm + strat.powerupTerm
      + strat.antiCqbTerm + strat.cornerDomTerm + strat.ammoTempoTerm)
    : 0;
  const rawLeaf = aimAdv + backPen + cornerAimPen + enemyLaserPen + zoneTerm + distTerm
    + bankTerm + enBankTerm + coneTerm + perpTerm + cqbRaceTerm + coverDuckTerm + sGeo + threatAcc;
  
  return rawLeaf;
}

function runSegment60V23(ctx, st, uPol, vPol, tStart, tEnd, enShot, projectionsOnly = false) {
  const {
    world, real60, real60Ext, opp60, opp60Ext, hasReal60, hasOpp60, h60,
    sBullets, eBullets, sCdSteps, eCdSteps,
  } = ctx;
  const hasEnShot = !!(enShot && enShot.active);

  let uTgt = 0, vTgt = 0;
  let uMv = uPol.move;
  const vMv = vPol.move;
  const rootPolicy = uPol.rootPolicy;
  const uIsNav = uPol.kind === 2;
  const vIsNav = vPol.kind === 2;
  st.uMoveEnd = uMv;

  let prevSx = st.sx, prevSy = st.sy, prevEx = st.ex, prevEy = st.ey;

  for (let t = tStart; t <= tEnd; t++) {
    const dtStep = t - tStart;
    if ((dtStep & 1) === 0) {
      if (rootPolicy) {
        const switched = !!rootPolicy.sw && t > 2 * rootPolicy.sw;
        uTgt = resolvePolicyAngle(rootPolicy, st.sx, st.sy, st.ex, st.ey, world, switched);
        uMv = switched ? rootPolicy.move2 : rootPolicy.move;
        st.uMoveEnd = uMv;
      } else if (!uIsNav || (dtStep & 7) === 0) {
        uTgt = resolveFastAngle(uPol.kind, uPol.ang, uPol.off, st.sx, st.sy, st.ex, st.ey, world);
      }
      if (!vIsNav || (dtStep & 7) === 0) {
        vTgt = resolveFastAngle(vPol.kind, vPol.ang, vPol.off, st.ex, st.ey, st.sx, st.sy, world);
      }
    }

    prevSx = st.sx; prevSy = st.sy;
    prevEx = st.ex; prevEy = st.ey;
    step60PairExact(world, st, uTgt, uMv, vTgt, vMv, !st.eBulDead);

    const sx = st.sx, sy = st.sy, ex = st.ex, ey = st.ey;

    const oFrame = t <= h60 ? (hasOpp60 ? opp60[t] : null) : (opp60Ext && t <= TREE_H60 ? opp60Ext[t - h60] : null);
    if (!st.eBulDead && ctx.enemyFirst && oFrame?.length) st.eBulDead = projectedKiller(oFrame, ex, ey, true, bulletRisk60);
    const rFrame = t <= h60 ? (hasReal60 ? real60[t] : null) :
      (ctx.realTail60?.[t] ?? real60Ext?.[t - h60]);
    if (rFrame && rFrame.length > 0) {
      const risk = bulletRisk60(rFrame, sx, sy, false, st.eBulDead);
      if (risk < 0) {
        st.sHitT = t;
        if (!st.eBulDead) {
          st.eBulDead = otherKillerAfterSelfHit(rFrame, sx, sy, oFrame, ex, ey, true, bulletRisk60);
        }
        st.payoff = st.eBulDead ? -360 : -1260 + t * 8;
        st.settled = true;
        st.fatal = true;
        return;
      }
      const kd = risk / (1 + t * 0.032);
      if (kd > st.sBulMax) st.sBulMax = kd;
    }

    if (hasEnShot) {
      const bt = dtStep + 1;
      if (bt <= enShot.n) {
        const ax = enShot.x1[bt], ay = enShot.y1[bt];
        if (Math.abs(sx - ax) <= 32 && Math.abs(sy - ay) <= 32) {
          const d2 = segmentD2(sx, sy, ax, ay, enShot.dx[bt], enShot.dy[bt], enShot.inv[bt]);
          if (d2 <= enShot.hitR2 + 0.35) {
            st.sHitT = t;
            st.payoff = st.eBulDead ? -360 : -1220 + t * 8;
            st.settled = true;
            st.fatal = true;
            return;
          }
          if (d2 < 676) {
            const r = (d2 < enShot.hitR2 + 80 ? 68 + (enShot.hitR2 + 80 - d2) * 1.05 : (676 - d2) * 0.045) / (1 + t * 0.032);
            if (r > st.sBulMax) st.sBulMax = r;
          }
        }
      }
    }

    if (!st.eBulDead && !ctx.enemyFirst && oFrame?.length) st.eBulDead = projectedKiller(oFrame, ex, ey, true, bulletRisk60);
    if (!projectionsOnly && !st.eBulDead && ((dtStep & 3) === 3 || t === tEnd)) {
      const d2 = (ex - sx) * (ex - sx) + (ey - sy) * (ey - sy);
      if (d2 < 215 * 215) {
        const t30 = (t - 1) >> 1;
        const sCdRem = Math.max(0, sCdSteps - t30);
        const eCdRem = Math.max(0, eCdSteps - t30);
        const aSE = Math.atan2(ey - sy, ex - sx);
        const closeD = d2 < 48 * 48;
        const own = sBullets - Number(sBullets > 0 && t >= ctx.sSlotReady60);
        const enemy = eBullets - Number(eBullets > 0 && t >= (ctx.eDeepReady60 ?? ctx.eSlotReady60));
        const canCheckS = own < V1_CFG.maxActiveBullets && sCdRem === 0 && (closeD || Math.abs(angleDiff(st.sa, aSE)) <= 0.36);
        const canCheckE = enemy < V1_CFG.maxActiveBullets && t >= (ctx.eDeepReady60 ?? 1) && eCdRem === 0 &&
          (closeD || Math.abs(angleDiff(st.ea, norm(aSE + PI))) <= 0.36);
        if (canCheckS || canCheckE) {
          const svx = (sx - prevSx) * 60, svy = (sy - prevSy) * 60;
          const evx = (ex - prevEx) * 60, evy = (ey - prevEy) * 60;
          const pS = canCheckS ? evalUndodgeableShot(world, sx, sy, st.sa, own, 0, ex, ey, st.ea, evx, evy) : 0;
          const pE = canCheckE ? evalUndodgeableShot(world, ex, ey, st.ea, enemy, 0, sx, sy, st.sa, svx, svy) : 0;
          if (pS >= 0.70 && pE < 0.25) { st.payoff = 920 - t * 5.5; st.settled = true; return; }
          if (pE >= 0.70 && pS < 0.25) { st.payoff = -990 + t * 5.5; st.settled = true; st.fatal = true; return; }
          if (pE >= 0.70 && pS >= 0.70) { st.payoff = -360; st.settled = true; st.fatal = true; return; }
          const disc = 1 / (1 + t30 * 0.08);
          st.threatAcc += (pS * 175 - pE * 280) * disc;
        }
      }
    }
  }
}

function fillRecourseA(pols, maxA, world, topo, sx, sy, ex, ey, keepKind, keepAng, keepOff, keepMove, rootPolicy) {
  const covAng = fastLocalCoverAngle(world, topo, sx, sy, ex, ey);
  const revMv = keepMove === 1 ? -1 : (keepMove === -1 ? 1 : -1);
  pols[0].kind = keepKind; pols[0].ang = keepAng; pols[0].off = keepOff; pols[0].move = keepMove;
  pols[0].rootPolicy = rootPolicy;
  pols[1].kind = 1; pols[1].ang = 0; pols[1].off = 0; pols[1].move = revMv;
  pols[2].kind = 1; pols[2].ang = 0; pols[2].off = 0; pols[2].move = 0;
  pols[3].kind = 1; pols[3].ang = 0; pols[3].off = HALF_PI; pols[3].move = 1;
  pols[4].kind = 1; pols[4].ang = 0; pols[4].off = -HALF_PI; pols[4].move = 1;
  pols[5].kind = 0; pols[5].ang = covAng; pols[5].off = 0; pols[5].move = 1;
  let cnt = Math.min(6, maxA);
  if (maxA >= 7) {
    pols[6].kind = 2; pols[6].ang = 0; pols[6].off = 0; pols[6].move = 1;
    cnt = 7;
  }
  if (maxA >= 8) {
    pols[7].kind = 0; pols[7].ang = norm(covAng + PI); pols[7].off = 0; pols[7].move = -1;
    cnt = 8;
  }
  return cnt;
}

function fillRecourseE(pols, maxE, world, topo, sx, sy, ex, ey) {
  const eCovAng = fastLocalCoverAngle(world, topo, ex, ey, sx, sy);
  pols[0].kind = 1; pols[0].ang = 0; pols[0].off = 0; pols[0].move = 1;
  pols[1].kind = 2; pols[1].ang = 0; pols[1].off = 0; pols[1].move = 1;
  pols[2].kind = 1; pols[2].ang = 0; pols[2].off = 0; pols[2].move = 0;
  pols[3].kind = 1; pols[3].ang = 0; pols[3].off = 0; pols[3].move = -1;
  pols[4].kind = 0; pols[4].ang = eCovAng; pols[4].off = 0; pols[4].move = 1;
  if (maxE >= 6) {
    const aES = Math.atan2(sy - ey, sx - ex);
    const aL = norm(aES + HALF_PI), aR = norm(aES - HALF_PI);
    const dL = world.ray(ex, ey, Math.cos(aL), Math.sin(aL), 48, V1_CFG.tankRadius);
    const dR = world.ray(ex, ey, Math.cos(aR), Math.sin(aR), 48, V1_CFG.tankRadius);
    pols[5].kind = 1; pols[5].ang = 0; pols[5].off = dL >= dR ? HALF_PI : -HALF_PI; pols[5].move = 1;
    return 6;
  }
  return Math.min(5, maxE);
}

function solveClosedLoopSubgameV23(
  ctx, ws, aPols, nA, ePols, nE,
  sx0, sy0, sa0, ex0, ey0, ea0, threat0, bulMax0, hitT0, eBulDead0, pushed0,
  tStart, tEnd, isPly3, switchPen, outBestS2, enShot, hardDeadline, useNodeBudget = false, tailEnd = 0,
) {
  const st = ws.st;
  const stats = ws.stats;
  const netUb = 1750;
  const splitBudget = ctx.tier.detPly2Nodes > 0;
  const counter = isPly3 ? 'ply3Nodes' : 'ply2Nodes';
  const nodeLimit = splitBudget
    ? (isPly3 ? (ctx.tier.detPly3Nodes ?? 350) : ctx.tier.detPly2Nodes)
    : hardDeadline - (isPly3 ? stats.ply2Nodes : stats.ply3Nodes);
  let bestVal = -1e12;
  let bestWorstHitT = 999;
  let bestWorstBul = 0;
  let bestAi = 0;

  let winS2Sx = sx0, winS2Sy = sy0, winS2Sa = sa0;
  let winS2Ex = ex0, winS2Ey = ey0, winS2Ea = ea0;
  let winS2Threat = threat0, winS2Bul = bulMax0, winS2Hit = hitT0;
  let winS2Settled = 0, winS2EBulDead = eBulDead0, winS2UMove = 0, winS2Pushed = pushed0 ? 1 : 0;

  for (let ai = 0; ai < nA; ai++) {
    if (!useNodeBudget && ai >= 1 && performance.now() >= hardDeadline) return null;
    const aPol = aPols[ai];
    const swCost = ai === 0 ? 0 : switchPen;
    let minPay = Infinity, sumPay = 0, usedE = 0;
    let worstHit = 999, worstBul = 0;
    let pruned = false;

    let curWorstNet = Infinity;
    let wSx = sx0, wSy = sy0, wSa = sa0, wEx = ex0, wEy = ey0, wEa = ea0;
    let wThreat = threat0, wBul = bulMax0, wHit = hitT0;
    let wSettled = 0, wEDead = eBulDead0, wUMv = aPol.move, wPush = pushed0 ? 1 : 0;

    for (let ei = 0; ei < nE; ei++) {
      if (useNodeBudget && stats[counter] >= nodeLimit) return null;
      st.sx = sx0; st.sy = sy0; st.sa = sa0;
      st.ex = ex0; st.ey = ey0; st.ea = ea0;
      st.payoff = 0; st.settled = false; st.fatal = false;
      st.threatAcc = threat0; st.sBulMax = bulMax0; st.sHitT = hitT0;
      st.eBulDead = eBulDead0; st.uMoveEnd = aPol.move; st.pushed = pushed0;

      runSegment60V23(ctx, st, aPol, ePols[ei], tStart, tEnd, enShot);
      if (tailEnd && ai > 0) Object.assign(ws.tailStates[ai * MAX_E1 + ei], st);
      if (isPly3) stats.ply3Nodes++;
      else stats.ply2Nodes++;

      if (st.eBulDead && usedE > 0 && !(st.settled && st.fatal)) continue;

      const pay = st.settled
        ? st.payoff
        : evalLeafV23(ctx, st.sx, st.sy, st.sa, st.ex, st.ey, st.ea, st.uMoveEnd, st.threatAcc, true);
      const net = pay - (st.sBulMax > 30 ? st.sBulMax * 2.2 : st.sBulMax * 0.65) - swCost;

      if (st.sBulMax > worstBul) worstBul = st.sBulMax;
      if (st.sHitT < worstHit) worstHit = st.sHitT;
      if (net < minPay) {
        minPay = net;
        if (outBestS2 && net < curWorstNet) {
          curWorstNet = net;
          wSx = st.sx; wSy = st.sy; wSa = st.sa;
          wEx = st.ex; wEy = st.ey; wEa = st.ea;
          wThreat = st.threatAcc; wBul = st.sBulMax; wHit = st.sHitT;
          wSettled = st.settled ? 1 : 0; wEDead = st.eBulDead;
          wUMv = st.uMoveEnd; wPush = st.pushed ? 1 : 0;
        }
      }
      sumPay += net;
      usedE++;

      const remE = nE - 1 - ei;
      if (remE > 0 && bestVal > -1e11) {
        const avgUb = (sumPay + remE * (netUb - swCost)) / (usedE + remE);
        if (0.84 * minPay + 0.16 * avgUb < bestVal - 0.5) {
          pruned = true;
          if (isPly3) stats.ply3Pruned += remE;
          else stats.ply2Pruned += remE;
          break;
        }
      }
    }

    if (pruned || usedE === 0) continue;
    const val = 0.84 * minPay + 0.16 * (sumPay / usedE);
    if (val > bestVal) {
      bestVal = val;
      bestWorstHitT = worstHit;
      bestWorstBul = worstBul;
      bestAi = ai;
      if (outBestS2) {
        winS2Sx = wSx; winS2Sy = wSy; winS2Sa = wSa;
        winS2Ex = wEx; winS2Ey = wEy; winS2Ea = wEa;
        winS2Threat = wThreat; winS2Bul = wBul; winS2Hit = wHit;
        winS2Settled = wSettled; winS2EBulDead = wEDead;
        winS2UMove = wUMv; winS2Pushed = wPush;
      }
    }
  }

  if (outBestS2) {
    outBestS2.sx = winS2Sx; outBestS2.sy = winS2Sy; outBestS2.sa = winS2Sa;
    outBestS2.ex = winS2Ex; outBestS2.ey = winS2Ey; outBestS2.ea = winS2Ea;
    outBestS2.threat = winS2Threat; outBestS2.bulMax = winS2Bul; outBestS2.hitT = winS2Hit;
    outBestS2.settled = winS2Settled; outBestS2.eBulDead = winS2EBulDead;
    outBestS2.uMove = winS2UMove; outBestS2.pushed = winS2Pushed; outBestS2.bestAi = bestAi;
  }
  let tailSafe = true;
  if (tailEnd && bestAi > 0 && bestWorstHitT > tEnd) {
    for (let ei = 0; ei < nE; ei++) {
      const tail = ws.tailStates[bestAi * MAX_E1 + ei];
      if (!tail.settled) {
        runSegment60V23(ctx, tail, aPols[bestAi], ePols[ei], tEnd + 1, tailEnd, null, true);
      }
      if (tail.settled) { tailSafe = false; break; }
    }
  }
  return { val: bestVal, worstHitT: bestWorstHitT, worstBul: bestWorstBul, bestAi, tailSafe };
}

function runPly1V23({
  ws, world, s, e, real60, real60Ext, realTail60, opp60, opp60Ext,
  openingRound, projectedTicks,
  hasReal60, hasRealTail, hasOpp60, navAng, aimAng, safeRoots, bankInfo,
  enemyBankLanes, coverInfo, stratField, hasGuaranteedKill,
  sCdSteps, eCdSteps, myActiveBullets, enemyActiveBullets,
  minMyBulRem, eReloadRem, sSlotReady60, eSlotReady60, eShotReady60, eFollowSlot60, time, staleTicks, tier, evalFullBullet60,
  isDeepMode, pendingPincer = null,
}) {
  const sBullets = myActiveBullets;
  const eBullets = enemyActiveBullets;
  const h60 = tier.h60 || H60;
  const safeThrough = projectedTicks ?? h60;
  const H = Math.min(Math.floor(h60 / 2), tier.mmH || 18);
  const toEnemy0 = Math.atan2(e.y - s.y, e.x - s.x);
  const dist0 = Math.hypot(e.x - s.x, e.y - s.y);
  const myAimErr0 = Math.abs(angleDiff(s.angle, toEnemy0));
  const enAimErr0 = Math.abs(angleDiff(e.angle, norm(toEnemy0 + PI)));
  const tMyAim0 = myAimErr0 * INV_TURN_SPD + sCdSteps / 30;
  const tEnAim0 = enAimErr0 * INV_TURN_SPD + eCdSteps / 30;
  const hasLos0 = dist0 < 235 && world.los(e.x, e.y, s.x, s.y, V1_CFG.bulletRadius);
  const eAimedAtS0 = hasLos0 && enAimErr0 < 0.34;
  const losingDraw0 = dist0 < 165 && (tEnAim0 + 0.02 < tMyAim0 || eAimedAtS0);

  const unarmedCoverW = tier.unarmedCoverW ?? 1.15;
  const enAimPenW = tier.enAimPenW ?? 1.10;
  const enBankPenW = tier.enBankPenW ?? 1.15;
  const cqbRaceW = tier.cqbRaceW ?? 1.15;
  const cqbStrafeW = tier.cqbStrafeW ?? 1.10;
  const cqbPressW = tier.cqbPressW ?? 1.05;
  const endgameRampT = tier.endgameRampT ?? 12;
  const bankBonusW = tier.bankBonus ?? 0.90;
  const chaseWBase = tier.chaseW ?? 1.85;
  const idealD0Base = tier.idealD0 ?? 96;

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
    const hasL = world.los(cx, cy, e.x, e.y, V1_CFG.bulletRadius);
    const sc = Math.hypot(cx - e.x, cy - e.y) + (hasL ? 0 : 145) + world.exits[nk] * 25;
    if (sc > bestRetSc) { bestRetSc = sc; retreatAng = Math.atan2(cy - s.y, cx - s.x); }
  }

  const sUnarmed = sBullets >= V1_CFG.maxActiveBullets;
  const eUnarmed = eBullets >= V1_CFG.maxActiveBullets;
  const slotReadyTick = eUnarmed ? (eSlotReady60 ?? (eReloadRem > 0 ? Math.ceil(eReloadRem * 60 - 1e-9) + 1 : Infinity)) : 1;
  const enemyReadyTick = Math.max(eShotReady60, slotReadyTick);
  const myAmmo0 = Math.max(0, V1_CFG.maxActiveBullets - sBullets);
  const enAmmo0 = Math.max(0, V1_CFG.maxActiveBullets - eBullets);
  const sReloadLose = (sUnarmed && (!eUnarmed || minMyBulRem > eReloadRem - 0.25));
  const eReloadLose = eUnarmed && (!sUnarmed || eReloadRem > minMyBulRem + 0.25);
  const lowMag0 = myAmmo0 <= 1 && enAmmo0 >= 2 && !eUnarmed;
  const lowAmmoRetreat = !sUnarmed && !eUnarmed && sBullets === 4 && eBullets <= 2 && dist0 < 205 && !hasGuaranteedKill;
  const ammoAdv = eBullets - sBullets;

  const cov = coverInfo || ((sReloadLose || lowAmmoRetreat || lowMag0 || losingDraw0) ? findCoverTarget(world, s.x, s.y, e.x, e.y, true) : null);
  const coverAng = cov ? cov.ang : retreatAng;
  const staleP = (!sUnarmed && sBullets <= 2 && staleTicks > 360)
    ? clamp((staleTicks - 360) / 420, 0, 1)
    : 0;
  const bankDecayBase = time < endgameRampT ? 1.0 : Math.max(0.0, (endgameRampT + 6 - time) / 6.0);
  const bankDecay = staleP > 0 ? bankDecayBase * Math.max(0.0, 1 - staleP * 1.35) : bankDecayBase;
  const bp = (!sUnarmed && bankDecay > 0.01 && bankInfo) ? bankInfo.bestPocket : null;
  const pockets = (!sUnarmed && bankDecay > 0.01 && bankInfo) ? bankInfo.pockets : null;

  const lateT = (time > endgameRampT && sBullets <= 3 && !sUnarmed)
    ? clamp((time - endgameRampT) / 12, 0, 1)
    : 0;
  const effProgress = staleP > lateT ? staleP : lateT;
  const wbDist = staleP > 0 ? (115 - 60 * effProgress) : (115 - 47 * lateT);
  const idealD0Eff = staleP > 0 ? (idealD0Base - 36 * effProgress) : (idealD0Base - 28 * lateT);

  const rawU = [];
  if ((sReloadLose || lowAmmoRetreat || lowMag0) && !eUnarmed) {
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
  rawU.push(
    { kind: 'track', off: 0, move: -1 },
    { kind: 'track', off: 0, move: 1 },
    { kind: 'track', off: 0, move: 0 },
    { kind: 'nav', off: 0, move: 1 },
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
  if (dist0 < 165 && !eUnarmed) {
    const skipCqbFlank = dist0 < 95 && Math.abs(angleDiff(s.angle, toEnemy0)) > 0.85;
    if (!skipCqbFlank) {
      rawU.push(
        { kind: 'track', off: HALF_PI, move: 1, sw: 6, kind2: 'track', off2: 0, move2: -1 },
        { kind: 'track', off: -HALF_PI, move: 1, sw: 6, kind2: 'track', off2: 0, move2: -1 },
      );
    }
    rawU.push(
      { kind: 'fixed', ang: norm(coverAng + PI), move: -1, sw: 7, kind2: 'track', off2: 0, move2: 0 },
      { kind: 'fixed', ang: coverAng, move: 1, sw: 7, kind2: 'track', off2: 0, move2: 0 },
    );
    {
      rawU.push(
        { kind: 'track', off: 0.72, move: -1 },
        { kind: 'track', off: -0.72, move: -1 },
        { kind: 'track', off: 0.60, move: -1, sw: 5, kind2: 'track', off2: 0, move2: -1 },
        { kind: 'track', off: -0.60, move: -1, sw: 5, kind2: 'track', off2: 0, move2: -1 },
      );
    }
  }
  if (stratField) {
    const cp = stratField.bestCornerPt;
    if (cp && !sUnarmed && effProgress < 0.55) {
      const dcp = Math.hypot(cp.x - s.x, cp.y - s.y);
      if (dcp > 14) {
        const swC = clamp(Math.round(dcp / 4.5), 4, 12);
        rawU.push(
          { kind: 'point', tx: cp.x, ty: cp.y, move: 1, sw: swC, kind2: 'track', off2: 0, move2: 0 },
          { kind: 'point', tx: cp.x, ty: cp.y, off: PI, move: -1, sw: swC, kind2: 'track', off2: 0, move2: 0 },
        );
      }
    }
    const ep = stratField.bestEscapePt;
    if (ep && (sReloadLose || lowMag0 || stratField.topo.isDeadBranch[sCell] || stratField.topo.adjLen[sCell] === 1)) {
      rawU.push(
        { kind: 'point', tx: ep.x, ty: ep.y, move: 1 },
        { kind: 'point', tx: ep.x, ty: ep.y, off: PI, move: -1 },
      );
    }
  }
  if (bp) {
    const dp = Math.hypot(bp.x - s.x, bp.y - s.y);
    rawU.push({ kind: 'fixed', ang: bp.ang, move: 0 });
    if (dp > 10) {
      const swP = clamp(Math.round(dp / 4.5), 3, 12);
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
    const a0 = resolvePolicyAngle(p, s.x, s.y, e.x, e.y, world, false);
    let dup = false;
    for (let k = 0; k < U.length; k++) {
      if ((hasReal60 || hasRealTail) && (U[k].kind !== p.kind
        || U[k].tx !== p.tx || U[k].ty !== p.ty || U[k].tx2 !== p.tx2 || U[k].ty2 !== p.ty2)) continue;
      const sameStage1 = U[k].move === p.move && (U[k].sw || 0) === (p.sw || 0) && Math.abs(angleDiff(U[k].a0, a0)) < 0.08;
      const sameStage2 = (
        !!U[k].isMultiStage === !!p.isMultiStage
        && ((p.sw || 0) === 0 || (
          (U[k].move2 ?? null) === (p.move2 ?? null)
          && (U[k].kind2 || '') === (p.kind2 || '')
          && Math.abs(angleDiff(U[k].ang2 ?? U[k].off2 ?? 0, p.ang2 ?? p.off2 ?? 0)) < 0.12
        ))
      );
      if (sameStage1 && sameStage2) {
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
  const effMaxU = Math.min(MAX_U, tier.mmMaxU || 26);
  const maxU = Math.min(MAX_U, effMaxU);
  const useSafe = safeU.length > 0;
  let activeU;
  activeU = useSafe ? safeU.slice(0, maxU) : U.slice(0, Math.min(24, U.length));
  const nU = activeU.length;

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
  const contactFlight = 2 * V1_CFG.bulletSpeed * V1_CFG.dt;
  const contactRange = V1_CFG.turretLength + 2 + contactFlight + V1_CFG.tankRadius + V1_CFG.bulletRadius;
  if (enemyReadyTick <= Math.min(22, 2 * H)
      && dist0 <= contactRange + 2 * H * (2 * FWD60)) {
    V.push({ kind: 'track', off: 0, move: 1, holdForContact: true });
  }
  const nV = Math.min(MAX_E1, V.length);

  const sMaxV60 = (m) => (m === 1 ? FWD60 : m === -1 ? REV60 : 0);
  const hitR2Base = (V1_CFG.tankRadius + V1_CFG.bulletRadius) ** 2;
  const bulStep60 = V1_CFG.bulletSpeed / 60;
  const bulMaxRay = V1_CFG.bulletSpeed * V1_CFG.bulletLifetime;
  const bulWallPad = V1_CFG.bulletRadius + world.half;
  const nearFX = bankInfo ? bankInfo.nearFX : [];
  const nearFY = bankInfo ? bankInfo.nearFY : [];
  const deepFX = nearFX.length > 0 ? nearFX : world.facesX;
  const deepFY = nearFY.length > 0 ? nearFY : world.facesY;
  const hasMirrorLanes = !eUnarmed && enBankPenW > 0 && enemyBankLanes && enemyBankLanes.length > 0;
  const canCheckTermBank = !eUnarmed && enBankPenW > 0 && (nearFX.length > 0 || nearFY.length > 0);
  const canCheckDeepBank = !eUnarmed && enBankPenW > 0 && (deepFX.length > 0 || deepFY.length > 0);

  const enemyFirst = e.id === 'red';
  const ctx = {
    enemyFirst,
    sSlotReady60, eSlotReady60,
    ws, world, s, e, real60, real60Ext, realTail60, opp60, opp60Ext, hasReal60, hasOpp60, h60,
    sBullets, eBullets, sCdSteps, eCdSteps, sUnarmed, eUnarmed, sReloadLose, eReloadLose,
    lowAmmoRetreat, ammoAdv, minMyBulRem, enemyBankLanes, nearFX, nearFY, hasMirrorLanes,
    canCheckTermBank, deepFX, deepFY, canCheckDeepBank, pockets, bankBonusW, bankDecay,
    cov, stratField, unarmedCoverW, enAimPenW, enBankPenW, cqbRaceW, cqbStrafeW, cqbPressW,
    losingDraw0, eAimedAtS0, wbDist, idealD0Eff, chaseWBase, staleP, effProgress,
    dist0, time, endgameRampT, tier, pendingPincer, deepGate: 0,
  };

  let bestIdx1 = 0, bestU = activeU[0], bestVal = -1e12, bestMin = -1e12;
  let bestSBulMax = 0, bestWorstHitT = 999;
  const uCacheLen = 2 * (H + 6) + 2;
  const uCx = new Float64Array(uCacheLen);
  const uCy = new Float64Array(uCacheLen);
  const uCa = new Float64Array(uCacheLen);

  for (let i = 0; i < nU; i++) {
    const u = activeU[i];
    const ownRound = openingRound ? openingRound(u.a0, u.move) : null;
    const fullBulPen = u.fullHitT <= h60
      ? 1250 + (h60 + 1 - u.fullHitT) * 16
      : bulletPenaltyAfterHorizon(u, h60, 1);
    if (isDeepMode) ws.uFullPen[i] = fullBulPen;
    const netUb = 1750 - fullBulPen;

    const uIndep = (u.kind === 'fixed' || u.kind === 'point') && (!u.sw || u.kind2 === 'fixed' || u.kind2 === 'point');
    if (uIndep) {
      let psx = s.x, psy = s.y, psa = s.angle;
      let plA = NaN, pCos = 0, pSin = 0;
      const maxSteps = ownRound ? H + 6 : H;
      for (let t = 0; t < maxSteps; t++) {
        const uS2 = !!(u.sw && t >= u.sw);
        const uMv = uS2 ? u.move2 : u.move;
        const uTgt = u.kind === 'fixed' && !uS2 ? u.a0 : resolvePolicyAngle(u, psx, psy, e.x, e.y, world, uS2);
        const uSp60 = sMaxV60(uMv);
        const t60a = t * 2 + 1;
        for (let sub = 0; sub < 2; sub++) {
          psa = norm(psa + clamp(angleDiff(psa, uTgt), -TURN60, TURN60));
          if (uSp60 !== 0) {
            if (psa !== plA) { plA = psa; pCos = Math.cos(psa); pSin = Math.sin(psa); }
            world.resolve(psx + pCos * uSp60, psy + pSin * uSp60, V1_CFG.tankRadius);
            psx = world.x; psy = world.y;
          }
          const k60 = t60a + sub;
          uCx[k60] = psx; uCy[k60] = psy; uCa[k60] = psa;
        }
      }
    }

    let minPayoff = Infinity, sumPayoff = 0, usedV = 0;
    let worstSBulMax = 0, worstHitT = 999;
    let anyFatal = 0, anyMidFatal = 0;
    let pruned = false;

    for (let j = 0; j < nV; j++) {
      const vp = V[j];
      const slot = i * MAX_E1 + j;
      let sx = s.x, sy = s.y, sa = s.angle;
      let ex = e.x, ey = e.y, ea = e.angle;
      let payoff = 0, settled = false, threatAcc = 0;
      let sBulMax = 0, sHitT = 999, eBulDead = false;
      let uMoveEnd = u.move;
      let midCaptured = false, midPushed = 0;
      let hadContact = false;
      let eShotAct = false, eShotFired = false, eBx = 0, eBy = 0, earliestRefire = Infinity;
      let declinedOpening = false;
      let ownHitTick = 0, selfDeathTick = 0, endTick = 2 * H;
      let shotUx = 0, shotUy = 0, remainingDistance = 0;
      let lastSa = NaN, cosSa = 0, sinSa = 0;
      let lastEa = NaN, cosEa = 0, sinEa = 0;

      for (let t = 0; 2 * t < endTick; t++) {
        const uS2 = !!(u.sw && t >= u.sw);
        const vS2 = !!(vp.sw && t >= vp.sw);
        const uMv = uS2 ? u.move2 : u.move;
        const vMv = vS2 ? vp.move2 : vp.move;
        uMoveEnd = uMv;

        let uTgt = (uIndep && !hadContact) ? NaN : (u.kind === 'fixed' && !uS2 ? u.a0 : resolvePolicyAngle(u, sx, sy, ex, ey, world, uS2));
        const vTgt = resolvePolicyAngle(vp, ex, ey, sx, sy, world, vS2);

        const t60a = t * 2 + 1;
        const t60b = t60a + 1;

        let svx = 0, svy = 0, evx = 0, evy = 0;
        let lastPush = 0;
        {
          const uSp60 = sMaxV60(uMv), vSp60 = sMaxV60(vMv);
          const osX = sx, osY = sy, oeX = ex, oeY = ey;
          for (let sub = 0; sub < 2; sub++) {
            const t60 = t60a + sub;
            if (!selfDeathTick) {
              if (uIndep && !hadContact) {
                sx = uCx[t60]; sy = uCy[t60]; sa = uCa[t60];
              } else {
                if (Number.isNaN(uTgt)) uTgt = u.kind === 'fixed' && !uS2 ? u.a0 : resolvePolicyAngle(u, osX, osY, oeX, oeY, world, uS2);
                const daS = clamp(angleDiff(sa, uTgt), -TURN60, TURN60);
                sa = norm(sa + daS);
                if (uSp60 !== 0) {
                  if (sa !== lastSa) { lastSa = sa; cosSa = Math.cos(sa); sinSa = Math.sin(sa); }
                  world.resolve(sx + cosSa * uSp60, sy + sinSa * uSp60, V1_CFG.tankRadius);
                  sx = world.x; sy = world.y;
                }
              }
            }
            const enemyMoves = !eBulDead;
            if (enemyMoves) {
              const daE = clamp(angleDiff(ea, vTgt), -TURN60, TURN60);
              ea = norm(ea + daE);
              if (vSp60 !== 0) {
                if (ea !== lastEa) { lastEa = ea; cosEa = Math.cos(ea); sinEa = Math.sin(ea); }
                world.resolve(ex + cosEa * vSp60, ey + sinEa * vSp60, V1_CFG.tankRadius);
                ex = world.x; ey = world.y;
              }
              if (!selfDeathTick && !eShotFired && t60 >= enemyReadyTick
                  && (vp.holdForContact ? t < H : t <= 10)) {
                const ldx = sx - ex, ldy = sy - ey;
                if (ldx * ldx + ldy * ldy < 235 * 235 && Math.abs(angleDiff(ea, Math.atan2(ldy, ldx))) < 0.24
                  && world.los(ex, ey, sx, sy, V1_CFG.bulletRadius)) {
                  const muzzle = world.muzzle(ex, ey, ea);
                  eBx = muzzle.x; eBy = muzzle.y;
                  shotUx = Math.cos(ea); shotUy = Math.sin(ea);
                  remainingDistance = world.ray(eBx, eBy, shotUx, shotUy, bulMaxRay, bulWallPad);
                  let fireNow = true;
                  if (vp.holdForContact) {
                    const dist = Math.min(remainingDistance, contactFlight);
                    if (segmentD2(sx, sy, eBx, eBy, shotUx * dist, shotUy * dist, dist ? 1 / (dist * dist) : 0) > hitR2Base) {
                      if (t60 <= 22) declinedOpening = true;
                      fireNow = false;
                    }
                  }
                  if (fireNow) {
                    eShotFired = true; eShotAct = true;
                    earliestRefire = Math.max(t60 + PINCER_DELAY60, eFollowSlot60);
                  }
                }
              }
            }
            const cdx = ex - sx, cdy = ey - sy, cd2 = cdx * cdx + cdy * cdy;
            if (enemyMoves && !selfDeathTick && cd2 < 676 && cd2 > 1e-12) {
              const cd = Math.sqrt(cd2), push = (26 - cd) * 0.5;
              const ux = cdx / cd, uy = cdy / cd;
              sx -= ux * push; sy -= uy * push;
              ex += ux * push; ey += uy * push;
              lastPush = 1;
              hadContact = true;
            } else {
              lastPush = 0;
            }
            if (ownRound && !eBulDead && t60 <= ownRound.ticks) {
              const bx = ownRound.x + (t60 - 1) * ownRound.dx, by = ownRound.y + (t60 - 1) * ownRound.dy;
              if (segmentD2(ex, ey, bx, by, ownRound.dx, ownRound.dy, ownRound.inv) <= ownRound.hitR2) {
                ownHitTick = t60;
                eBulDead = 1;
                endTick = t60 + ownRound.incoming.grace - 1;
              }
            }
            const oFrame = hasOpp60 ? opp60[t60] : null;
            if (!eBulDead && enemyFirst && oFrame?.length) eBulDead = projectedKiller(oFrame, ex, ey, true, bulletRisk60);
            const rFrame = t60 <= h60 ? (hasReal60 ? real60[t60] : null) : ownRound?.incoming.tail?.[t60];
            if (!selfDeathTick && rFrame?.length) {
              const risk = bulletRisk60(rFrame, sx, sy, false, eBulDead);
              if (risk < 0) {
                if (!eBulDead) {
                  eBulDead = otherKillerAfterSelfHit(rFrame, sx, sy, oFrame, ex, ey, true, bulletRisk60);
                }
                sHitT = t60;
                payoff = eBulDead ? -360 : -1260 + t60 * 8;
                if (ownRound && !eBulDead && t60 < ownRound.ticks) {
                  selfDeathTick = t60;
                  endTick = Math.min(ownRound.ticks, t60 + ownRound.incoming.grace - 1);
                } else {
                  settled = true;
                  break;
                }
              }
              const kd = risk / (1 + t60 * 0.032);
              if (kd > sBulMax) sBulMax = kd;
            }
            if (!eBulDead && !enemyFirst && oFrame?.length) eBulDead = projectedKiller(oFrame, ex, ey, true, bulletRisk60);
            if (eShotAct && !selfDeathTick) {
              const adist = Math.min(bulStep60, remainingDistance);
              const adx = shotUx * adist, ady = shotUy * adist;
              const ad2 = segmentD2(sx, sy, eBx, eBy, adx, ady, adist > 0 ? 1 / (adist * adist) : 0);
              eBx += adx; eBy += ady; remainingDistance -= adist;
              eShotAct = remainingDistance > 1e-7;
              if (ad2 <= hitR2Base) {
                payoff = eBulDead ? -360 : -1120 + t60 * 8;
                if (ownRound && !eBulDead && t60 < ownRound.ticks) {
                  selfDeathTick = t60;
                  eShotAct = false;
                  endTick = Math.min(ownRound.ticks, t60 + ownRound.incoming.grace - 1);
                } else {
                  settled = true;
                  break;
                }
              } else if (ad2 < 625) {
                const ar = (25 - Math.sqrt(ad2)) * 2.2;
                if (ar > sBulMax) sBulMax = ar;
              }
            }
            if (selfDeathTick && eBulDead) { payoff = -360; settled = true; break; }
            if (ownHitTick && ((!eShotAct && t60 >= ownRound.incoming.lastFrame) || t60 >= endTick)) {
              const unseen = ownRound.incoming.projectedThrough < Math.min(endTick, ownRound.incoming.latestLiveTick);
              payoff = (unseen || (eShotFired && !eShotAct)) ? 0 : 920 - ownHitTick * 5.5;
              settled = true;
              break;
            }
            if (selfDeathTick && t60 >= endTick) { settled = true; break; }
          }
          if (settled) break;
          svx = (sx - osX) * 30; svy = (sy - osY) * 30;
          evx = (ex - oeX) * 30; evy = (ey - oeY) * 30;
        }

        if ((t & 1) === 1 && !eBulDead && !selfDeathTick) {
          const d2 = (ex - sx) * (ex - sx) + (ey - sy) * (ey - sy);
          if (d2 < 215 * 215) {
            const ownAmmo = sBullets - Number(sBullets > 0 && t60b >= sSlotReady60);
            const enemyAmmo = eBullets - Number(eBullets > 0 && t60b >= eSlotReady60);
            const pS = ownRound ? 0 : evalUndodgeableShot(world, sx, sy, sa, ownAmmo, Math.max(0, sCdSteps - t), ex, ey, ea, evx, evy);
            const disc = 1 / (1 + t * 0.08);
            const rxB = sx - eBx, ryB = sy - eBy;
            const trackingRound = eShotAct && rxB * shotUx + ryB * shotUy > -18
              && Math.abs(rxB * shotUy - ryB * shotUx) < 34;
            if (trackingRound) {
              const followThreat = tier.l2ReadyRefire && t60b >= earliestRefire
                ? evalUndodgeableShot(world, ex, ey, ea, 0, 0, sx, sy, sa, svx, svy, true) : 0;
              threatAcc += (pS * 175 - followThreat * 280) * disc;
            } else {
              const pE = vp.holdForContact && !eShotFired ? 0 : eShotFired
                ? (t60b >= earliestRefire ? evalUndodgeableShot(world, ex, ey, ea, 0, 0, sx, sy, sa, svx, svy) : 0)
                : evalUndodgeableShot(world, ex, ey, ea, enemyAmmo, Math.max(0, eCdSteps - t), sx, sy, sa, svx, svy);
              if (pS >= 0.70 && pE < 0.25) { payoff = 920 - t * 11; settled = true; break; }
              if (!ownRound && pE >= 0.70 && pS < 0.25) { payoff = -990 + t * 11; settled = true; break; }
              if (pE >= 0.70 && pS >= 0.70) { payoff = -360; settled = true; break; }
              threatAcc += (pS * 175 - pE * 280) * disc;
            }
          }
        }

        if (isDeepMode && t === 8) {
          midCaptured = true;
          midPushed = lastPush;
          ws.p1Sx[slot] = sx; ws.p1Sy[slot] = sy; ws.p1Sa[slot] = sa;
          ws.p1Ex[slot] = ex; ws.p1Ey[slot] = ey; ws.p1Ea[slot] = ea;
          ws.p1Threat[slot] = threatAcc; ws.p1BulMax[slot] = sBulMax;
          ws.p1HitT[slot] = sHitT; ws.p1EBulDead[slot] = eBulDead;
          ws.p1EnemyReady60[slot] = eShotFired ? earliestRefire : enemyReadyTick;
          ws.p1MidSettled[slot] = ownRound ? 1 : 0; ws.p1MidFatal[slot] = 0;
          ws.p1UMove[slot] = uMoveEnd; ws.p1Pushed[slot] = midPushed;
        }
        if (ownRound && t + 1 === H && !selfDeathTick && !ownHitTick && (eShotAct || 2 * H < ownRound.ticks)) {
          endTick = 2 * (H + 6);
        }
      }

      if (!ownRound && eShotAct && !settled) {
        let sxEx = sx, syEx = sy, saEx = sa;
        for (let tEx = H; tEx < H + 6 && eShotAct && !settled; tEx++) {
          const switched = !!(u.sw && tEx >= u.sw);
          const angle = resolvePolicyAngle(u, sxEx, syEx, ex, ey, world, switched);
          const move = switched ? u.move2 : u.move;
          for (let sub = 1; sub <= 2 && eShotAct && !settled; sub++) {
            saEx = norm(saEx + clamp(angleDiff(saEx, angle), -TURN60, TURN60));
            const sp = sMaxV60(move);
            if (sp !== 0) {
              world.resolve(sxEx + Math.cos(saEx) * sp, syEx + Math.sin(saEx) * sp, V1_CFG.tankRadius);
              sxEx = world.x; syEx = world.y;
            }
            const tEx60 = tEx * 2 + sub;
            const adist = Math.min(bulStep60, remainingDistance);
            const adx = shotUx * adist, ady = shotUy * adist;
            const ad2 = segmentD2(sxEx, syEx, eBx, eBy, adx, ady, adist > 0 ? 1 / (adist * adist) : 0);
            eBx += adx; eBy += ady; remainingDistance -= adist;
            eShotAct = remainingDistance > 1e-7;
            if (ad2 <= hitR2Base) {
              payoff = eBulDead ? -360 : -1120 + tEx60 * 8;
              settled = true;
            } else if (ad2 < 625) {
              const ar = (25 - Math.sqrt(ad2)) * 2.2;
              if (ar > sBulMax) sBulMax = ar;
            }
          }
        }
      }

      if (ws) ws.stats.ply1Nodes++;

      if (vp.holdForContact && !(declinedOpening && eShotFired)) {
        if (isDeepMode) ws.p1Used[slot] = 0;
        continue;
      }
      if (eBulDead && usedV > 0) {
        if (!ownHitTick && !(settled && payoff < 0)) {
          if (isDeepMode) ws.p1Used[slot] = 0;
          continue;
        }
      }

      if (!settled) {
        payoff = evalLeafV23(ctx, sx, sy, sa, ex, ey, ea, uMoveEnd, threatAcc, false);
      }

      const net = payoff - fullBulPen - (sBulMax > 30 ? sBulMax * 2.2 : sBulMax * 0.65);

      if (isDeepMode) {
        if (!midCaptured) {
          ws.p1Sx[slot] = sx; ws.p1Sy[slot] = sy; ws.p1Sa[slot] = sa;
          ws.p1Ex[slot] = ex; ws.p1Ey[slot] = ey; ws.p1Ea[slot] = ea;
          ws.p1Threat[slot] = threatAcc; ws.p1BulMax[slot] = sBulMax;
          ws.p1HitT[slot] = sHitT; ws.p1EBulDead[slot] = eBulDead;
          ws.p1EnemyReady60[slot] = eShotFired ? earliestRefire : enemyReadyTick;
          ws.p1MidSettled[slot] = settled ? 1 : 0;
          ws.p1MidFatal[slot] = (sHitT <= PLY1_MID_TICK || (settled && payoff < -300)) ? 1 : 0;
          ws.p1UMove[slot] = uMoveEnd; ws.p1Pushed[slot] = 0;
        }
        const fullFatal = (sHitT <= PLY1_END_TICK || (settled && payoff < -300)) ? 1 : 0;
        ws.p1Pay[slot] = payoff;
        ws.p1Net[slot] = net;
        ws.p1FullFatal[slot] = fullFatal;
        ws.p1Used[slot] = 1;
        const d1 = Math.hypot(ws.p1Ex[slot] - ws.p1Sx[slot], ws.p1Ey[slot] - ws.p1Sy[slot]);
        const eErr1 = Math.abs(angleDiff(ws.p1Ea[slot], Math.atan2(ws.p1Sy[slot] - ws.p1Ey[slot], ws.p1Sx[slot] - ws.p1Ex[slot])));
        ws.p1ThreatScore[slot] = net + d1 * 0.45 + eErr1 * 55;
        if (fullFatal) anyFatal = 1;
        if (ws.p1MidFatal[slot]) anyMidFatal = 1;
      }

      if (sBulMax > worstSBulMax) worstSBulMax = sBulMax;
      if (sHitT < worstHitT) worstHitT = sHitT;
      if (net < minPayoff) minPayoff = net;
      sumPayoff += net;
      usedV++;

      if (!isDeepMode) {
        const remV = nV - 1 - j;
        if (remV > 0 && bestVal > -1e11) {
          const avgUb = (sumPayoff + remV * netUb) / (usedV + remV);
          if (0.84 * minPayoff + 0.16 * avgUb < bestVal - 0.5) {
            pruned = true;
            break;
          }
        }
      }
    }

    if (pruned || usedV === 0) {
      if (isDeepMode) {
        ws.uVal1[i] = -1e11; ws.uMin1[i] = -1e11;
        ws.uWorstHit1[i] = 0; ws.uWorstBul1[i] = 999;
        ws.uAnyFatal1[i] = 1; ws.uAnyMidFatal1[i] = 1;
      }
      continue;
    }

    const val = 0.84 * minPayoff + 0.16 * (sumPayoff / usedV);
    if (isDeepMode) {
      ws.uVal1[i] = val; ws.uMin1[i] = minPayoff;
      ws.uWorstHit1[i] = worstHitT; ws.uWorstBul1[i] = worstSBulMax;
      ws.uAnyFatal1[i] = anyFatal; ws.uAnyMidFatal1[i] = anyMidFatal;
    }
    if (val > bestVal) {
      bestVal = val; bestMin = minPayoff; bestIdx1 = i; bestU = u;
      bestSBulMax = worstSBulMax; bestWorstHitT = worstHitT;
    }
  }

  return {
    activeU, nU, nV, ctx, h60, dist0, hasLos0, eUnarmed,
    bestIdx1, bestU, bestVal, bestMin, bestSBulMax, bestWorstHitT,
  };
}

export function solveCoupledMinimaxV23({
  ws = null, world, s, e, real60, real60Ext = null, realTail60 = null, opp60, opp60Ext = null,
  openingRound = null, projectedTicks,
  hasReal60, hasRealTail = false, hasOpp60, navAng, aimAng, safeRoots, bankInfo,
  enemyBankLanes = null, coverInfo = null, stratField = null, hasGuaranteedKill = false,
  sCdSteps, eCdSteps, myActiveBullets, enemyActiveBullets,
  minMyBulRem = 99, eReloadRem = 0, sSlotReady60, eSlotReady60, eShotReady60 = Math.max(1, eCdSteps * 2 + 1),
  eFollowSlot60 = enemyActiveBullets + 1 < V1_CFG.maxActiveBullets ? 1 : Infinity, time, staleTicks = 0, tier, evalFullBullet60,
  tickStartMs = 0, pendingPincer = null,
}) {
  const maxPly = tier.maxPly ?? 1;
  const isDeepMode = maxPly >= 2 && !!ws;
  const tTree0 = isDeepMode ? performance.now() : 0;

  if (ws) {
    ws.stats.ply1Nodes = 0; ws.stats.ply2Nodes = 0; ws.stats.ply3Nodes = 0;
    ws.stats.ply2Pruned = 0; ws.stats.ply3Pruned = 0;
    ws.stats.depthReached = 1; ws.stats.treeMs = 0; ws.stats.ply2FireBonusHits = 0;
  }

  const p1 = runPly1V23({
    ws, world, s, e, real60, real60Ext, realTail60, opp60, opp60Ext,
    openingRound, projectedTicks,
    hasReal60, hasRealTail, hasOpp60, navAng, aimAng, safeRoots, bankInfo,
    enemyBankLanes, coverInfo, stratField, hasGuaranteedKill,
    sCdSteps, eCdSteps, myActiveBullets, enemyActiveBullets,
    minMyBulRem, eReloadRem, sSlotReady60, eSlotReady60, eShotReady60, eFollowSlot60, time, staleTicks, tier, evalFullBullet60,
    isDeepMode, pendingPincer,
  });
  const {
    activeU, nU, nV, ctx, h60, dist0, hasLos0, eUnarmed,
    bestIdx1, bestU, bestVal, bestMin, bestSBulMax, bestWorstHitT,
  } = p1;

  if (!isDeepMode) {
    return {
      ang: bestU.a0, move: bestU.move, val: bestVal, minVal: bestMin,
      firstHitT: Math.min(bestU.fullHitT, bestWorstHitT),
      fullMaxRisk: Math.max(bestU.fullMaxRisk, bestSBulMax),
      isMultiStage: !!bestU.isMultiStage,
    };
  }

  const deepGate = (hasLos0 && dist0 < 155)
    ? clamp((dist0 - 85) / 70, 0, 1)
    : 1.0;
  ctx.deepGate = deepGate;
  if (deepGate <= 0.02) {
    ws.stats.treeMs = performance.now() - tTree0;
    return {
      ang: bestU.a0, move: bestU.move, val: bestVal, minVal: bestMin,
      firstHitT: Math.min(bestU.fullHitT, bestWorstHitT),
      fullMaxRisk: Math.max(bestU.fullMaxRisk, bestSBulMax),
      isMultiStage: !!bestU.isMultiStage,
      stats: ws.stats,
    };
  }

  let detP2 = tier.detPly2Nodes || 0;
  let detP3 = tier.detPly3Nodes ?? 350;
  if (tier.quietGate && !hasReal60 && !hasOpp60 && !hasLos0 && dist0 >= (tier.quietDist || 190)
      && !eUnarmed && !ctx.sUnarmed && !(ctx.pockets && ctx.pockets.length)) {
    detP2 = Math.min(detP2, tier.quietP2 ?? 120);
    detP3 = 0;
  } else if (tier.nonCqbScale && tier.nonCqbScale < 1 && !hasReal60 && !hasLos0 && dist0 >= 155) {
    detP2 = Math.max(80, Math.round(detP2 * tier.nonCqbScale));
    detP3 = Math.round(detP3 * tier.nonCqbScale);
  }
  const detBudget = detP2 > 0 ? (detP2 + detP3) : (tier.detNodeBudget || 0);
  const useNodeBudget = detBudget > 0;
  const isOver = (lim) => useNodeBudget ? (ws.stats.ply2Nodes + ws.stats.ply3Nodes) >= lim : performance.now() >= lim;
  const isOverP2 = (lim) => detP2 > 0 ? ws.stats.ply2Nodes >= detP2 : isOver(lim);
  const isOverP3 = (lim) => detP2 > 0 ? ws.stats.ply3Nodes >= detP3 : isOver(lim);
  const budgetMs = tier.budgetMs ?? 5.5;
  const minTreeMs = budgetMs >= 11.5 ? 7.8 : (budgetMs >= 8.0 ? 4.8 : 2.8);
  const hardDeadline = useNodeBudget ? detBudget : Math.min(tickStartMs + 13.0, Math.max(tTree0 + minTreeMs, tickStartMs + budgetMs * 0.90));
  const absMaxDeadline = useNodeBudget ? (detP2 > 0 ? detP2 : Math.floor(detBudget * 1.15)) : (tickStartMs + 13.4);
  const ply2SoftDeadline = maxPly >= 3
    ? (useNodeBudget ? (detP2 > 0 ? detP2 : Math.floor(detBudget * 0.65)) : Math.min(hardDeadline - 2.2, Math.max(tTree0 + (budgetMs >= 11.5 ? 4.8 : 2.6), tickStartMs + budgetMs * 0.58)))
    : hardDeadline;
  const ply3SoftDeadline = useNodeBudget ? (detP2 > 0 ? detP3 : Math.floor(detBudget * 0.90)) : Math.min(tickStartMs + 12.2, Math.max(tTree0 + minTreeMs * 0.90, tickStartMs + budgetMs * 0.85));

  let finalIdx = bestIdx1;
  let finalVal = bestVal;
  let finalMin = bestMin;
  let finalHit = Math.min(bestU.fullHitT, bestWorstHitT);
  let finalBul = Math.max(bestU.fullMaxRisk, bestSBulMax);

  const wantK1 = Math.min(MAX_K1, tier.K1 || 6);
  const wantE1 = Math.min(nV, tier.E1 || 5);
  const nA2Max = tier.A2 || (wantK1 >= 11 ? 7 : 6);
  const nE2Max = tier.E2 || (wantK1 >= 8 ? 6 : 5);
  const topo = ensureGeoTopo(world);
  const vetoEnPad = tier.vetoEnPad ?? 0.20;
  const p1StickBonus = 8.0;

  if (nU >= 2 && !isOver(hardDeadline)) {
    const strictPool = [];
    const midSurvPool = [];
    for (let i = 0; i < nU; i++) {
      const midAlive = ws.uWorstHit1[i] > PLY1_MID_TICK && !ws.uAnyMidFatal1[i];
      if (midAlive) {
        midSurvPool.push(i);
        if (ws.uWorstHit1[i] > PLY1_END_TICK && !ws.uAnyFatal1[i] && activeU[i].fullHitT > h60) {
          strictPool.push(i);
        }
      }
    }
    const basePool = strictPool.length >= 2 ? strictPool : (midSurvPool.length >= 2 ? midSurvPool : null);

    if (basePool && basePool.length >= 2) {
      basePool.sort((a, b) => ws.uVal1[b] - ws.uVal1[a]);
      const bestSurvVal1 = ws.uVal1[basePool[0]];
      const marginCut = bestSurvVal1 - 140;
      const pool = [];
      for (let pi = 0; pi < basePool.length; pi++) {
        const idx = basePool[pi];
        if (pool.length < 2 || ws.uVal1[idx] >= marginCut) pool.push(idx);
      }

      const kList = [pool[0]];
      const isSim = (ia, ib) => activeU[ia].move === activeU[ib].move
        && Math.abs(angleDiff(activeU[ia].a0, activeU[ib].a0)) < 0.22;
      for (let pi = 1; pi < pool.length && kList.length < wantK1 - 2; pi++) {
        const idx = pool[pi];
        if (!kList.some((x) => isSim(x, idx))) kList.push(idx);
      }
      if (!kList.some((x) => activeU[x].move === 1)) {
        const fi = pool.find((x) => activeU[x].move === 1);
        if (fi !== undefined && kList.length < wantK1) kList.push(fi);
      }
      if (!kList.some((x) => activeU[x].move === -1)) {
        const ri = pool.find((x) => activeU[x].move === -1);
        if (ri !== undefined && kList.length < wantK1) kList.push(ri);
      }
      for (let pi = 1; pi < pool.length && kList.length < wantK1; pi++) {
        const idx = pool[pi];
        if (!kList.includes(idx)) kList.push(idx);
      }

      const nK1 = kList.length;
      const outS2 = ws.outS2;
      let lastTailFrame = 0;
      const proofThrough = projectedTicks ?? Math.max(h60, (realTail60?.length ?? 1) - 1,
        h60 + (real60Ext?.length ?? 1) - 1);
      let completeProjection = true;
      const projectedFrame = t => t <= h60 ? real60?.[t] : (realTail60?.[t] ?? real60Ext?.[t-h60]);
      {
        for (let t = PLY2_END_TICK + 1; t <= proofThrough; t++) {
          const frame = projectedFrame(t);
          if (frame == null) { completeProjection = false; break; }
          if (frame.length) lastTailFrame = t;
        }
      }
      const canVerifyTail = u => completeProjection &&
        (u.fullHitT <= h60 || u.fullHitT === 999 || (u.fullHitT <= proofThrough && projectedFrame(u.fullHitT)?.length > 0));
      const switchPen2 = 8.0;

      let bestK2 = -1, bestVal2 = -1e12, bestMin2 = -1e12;
      let bestHit2 = 999, bestBul2 = 0;
      let completedK = 0;

      for (let ki = 0; ki < nK1; ki++) ws.kDone2[ki] = 0;
      const minK2BeforeP3 = maxPly >= 3 ? Math.min(nK1, budgetMs >= 11.5 ? 5 : 4) : nK1;

      for (let ki = 0; ki < nK1; ki++) {
        const curDead = (maxPly >= 3 && ki >= minK2BeforeP3) ? ply2SoftDeadline : hardDeadline;
        if ((detP2 > 0 || ki >= 3) && isOverP2(curDead)) break;

        const uIdx = kList[ki];
        const u = activeU[uIdx];
        ws.kRootIdx[ki] = uIdx;

        let rCnt = 0;
        let fastestJ = -1, fastestKey = Infinity;
        for (let j = 0; j < nV; j++) {
          const slot = uIdx * MAX_E1 + j;
          if (!ws.p1Used[slot]) continue;
          ws.eRankIdx[rCnt] = j;
          ws.eRankKey[rCnt] = ws.p1Net[slot];
          rCnt++;
          if (ws.p1ThreatScore[slot] < fastestKey) {
            fastestKey = ws.p1ThreatScore[slot];
            fastestJ = j;
          }
        }
        for (let a = 1; a < rCnt; a++) {
          const ki0 = ws.eRankIdx[a], kv0 = ws.eRankKey[a];
          let b = a - 1;
          while (b >= 0 && ws.eRankKey[b] > kv0) {
            ws.eRankIdx[b + 1] = ws.eRankIdx[b];
            ws.eRankKey[b + 1] = ws.eRankKey[b];
            b--;
          }
          ws.eRankIdx[b + 1] = ki0;
          ws.eRankKey[b + 1] = kv0;
        }
        const eCount = Math.min(wantE1, rCnt);
        if (fastestJ >= 0 && eCount >= 2) {
          let foundIdx = -1;
          for (let ei = 0; ei < rCnt; ei++) if (ws.eRankIdx[ei] === fastestJ) { foundIdx = ei; break; }
          if (foundIdx >= eCount) {
            const tmpIdx = ws.eRankIdx[eCount - 1], tmpKey = ws.eRankKey[eCount - 1];
            ws.eRankIdx[eCount - 1] = ws.eRankIdx[foundIdx];
            ws.eRankKey[eCount - 1] = ws.eRankKey[foundIdx];
            ws.eRankIdx[foundIdx] = tmpIdx;
            ws.eRankKey[foundIdx] = tmpKey;
          }
        }

        let tailMin = Infinity, tailSum = 0, tailHit = 999, tailBul = 0;
        for (let ei = eCount; ei < rCnt; ei++) {
          const p1Slot = uIdx * MAX_E1 + ws.eRankIdx[ei];
          const vTail = ws.p1Net[p1Slot];
          if (vTail < tailMin) tailMin = vTail;
          tailSum += vTail;
          if (ws.p1HitT[p1Slot] < tailHit) tailHit = ws.p1HitT[p1Slot];
          if (ws.p1BulMax[p1Slot] > tailBul) tailBul = ws.p1BulMax[p1Slot];
        }
        ws.kE1Count[ki] = eCount;
        ws.kTotalUsed[ki] = rCnt;
        ws.kTailMin[ki] = tailMin;
        ws.kTailSum[ki] = tailSum;
        ws.kTailHit[ki] = tailHit;
        ws.kTailBul[ki] = tailBul;

        const inStage2 = !!(u.sw && 9 >= u.sw);
        const keepKind = kindToCode(inStage2 && u.kind2 ? u.kind2 : u.kind);
        const keepAng = (inStage2 && u.ang2 !== undefined) ? u.ang2 : u.a0;
        const keepOff = (inStage2 && u.off2 !== undefined) ? u.off2 : (u.off || 0);
        const keepMove = inStage2 ? u.move2 : u.move;
        const keepRoot = (u.kind === 'point' || u.kind2 === 'point' ||
          (u.sw && 2 * u.sw >= PLY2_START_TICK)) ? u : null;
        const postP2BulPen = (u.fullHitT > PLY2_END_TICK && u.fullHitT <= h60)
          ? (520 + (h60 + 1 - u.fullHitT) * 12)
          : (u.fullHitT > h60 ? bulletPenaltyAfterHorizon(u, h60, 2) : 0);
        const outerUb = 1750;
        const stickB = ki === 0 ? p1StickBonus : 0;

        let minE1 = tailMin, sumE1 = tailSum;
        let worstHitE1 = tailHit, worstBulE1 = tailBul;
        let pruned1 = false, timedOut = false;
        const allowOuterPrune = !(maxPly >= 3 && ki < minK2BeforeP3);

        for (let ei = 0; ei < eCount; ei++) {
          if ((detP2 > 0 || ki >= 3) && isOverP2(curDead)) { timedOut = true; break; }
          const eIdx = ws.eRankIdx[ei];
          const p1Slot = uIdx * MAX_E1 + eIdx;
          const p2Slot = ki * MAX_E1 + ei;
          ws.p2E1Idx[p2Slot] = eIdx;
          ws.p2HasS2[p2Slot] = 0;
          ws.p3Done[p2Slot] = 0;

          const p1Net = ws.p1Net[p1Slot];
          let v2Eff = p1Net;
          let valE1 = p1Net;
          let hitE1 = ws.p1HitT[p1Slot];
          let bulE1 = ws.p1BulMax[p1Slot];

          if (ws.p1MidSettled[p1Slot]) {
            ws.p2V2Eff[p2Slot] = p1Net;
            ws.p2BlendVal[p2Slot] = p1Net;
            ws.p2HitT[p2Slot] = hitE1;
            ws.p2BulMax[p2Slot] = bulE1;
            ws.p2Settled[p2Slot] = 1;
          } else {
            const sx1 = ws.p1Sx[p1Slot], sy1 = ws.p1Sy[p1Slot], sa1 = ws.p1Sa[p1Slot];
            const ex1 = ws.p1Ex[p1Slot], ey1 = ws.p1Ey[p1Slot], ea1 = ws.p1Ea[p1Slot];

            ws.enShot.active = false;
            ctx.eDeepReady60 = eSlotReady60 == null ? undefined : ws.p1EnemyReady60[p1Slot];
            

            const nA2 = fillRecourseA(ws.a2Pols, nA2Max, world, topo, sx1, sy1, ex1, ey1, keepKind, keepAng, keepOff, keepMove, keepRoot);
            const nE2 = fillRecourseE(ws.e2Pols, nE2Max, world, topo, sx1, sy1, ex1, ey1);
            const sub = solveClosedLoopSubgameV23(
              ctx, ws, ws.a2Pols, nA2, ws.e2Pols, nE2,
              sx1, sy1, sa1, ex1, ey1, ea1,
              ws.p1Threat[p1Slot], bulE1, hitE1, ws.p1EBulDead[p1Slot], ws.p1Pushed[p1Slot] === 1,
              PLY2_START_TICK, PLY2_END_TICK,
              false, switchPen2, outS2, ws.enShot,
              ki >= 3 ? curDead : absMaxDeadline, useNodeBudget,
              postP2BulPen > 0 && canVerifyTail(u) ? lastTailFrame : 0,
            );
            ws.enShot.active = false;
            if (!sub) { timedOut = true; break; }

            const p2PostSafe = canVerifyTail(u) && sub.bestAi > 0 && sub.worstHitT > PLY2_END_TICK && sub.tailSafe;
            const effPostP2Pen = p2PostSafe ? 0 : postP2BulPen;
            v2Eff = sub.val - effPostP2Pen;
            const w2 = 0.40 * deepGate;
            valE1 = (1 - w2) * p1Net + w2 * v2Eff;
            if (sub.worstHitT <= PLY2_END_TICK || v2Eff < -700) {
              const w2Dom = 0.70 * deepGate;
              const p2Dom = (1 - w2Dom) * p1Net + w2Dom * v2Eff;
              if (p2Dom < valE1) valE1 = p2Dom;
            }
            if (ws.p1FullFatal[p1Slot] && valE1 > p1Net) valE1 = p1Net;

            hitE1 = Math.min(hitE1, sub.worstHitT);
            bulE1 = Math.max(bulE1, sub.worstBul);

            ws.p2V2Eff[p2Slot] = v2Eff;
            ws.p2BlendVal[p2Slot] = valE1;
            ws.p2HitT[p2Slot] = hitE1;
            ws.p2BulMax[p2Slot] = bulE1;
            ws.p2Settled[p2Slot] = outS2.settled;
            if (!outS2.settled) {
              ws.p2Sx[p2Slot] = outS2.sx; ws.p2Sy[p2Slot] = outS2.sy; ws.p2Sa[p2Slot] = outS2.sa;
              ws.p2Ex[p2Slot] = outS2.ex; ws.p2Ey[p2Slot] = outS2.ey; ws.p2Ea[p2Slot] = outS2.ea;
              ws.p2Threat[p2Slot] = outS2.threat; ws.p2EBulDead[p2Slot] = outS2.eBulDead;
              ws.p2UMove[p2Slot] = outS2.uMove; ws.p2Pushed[p2Slot] = outS2.pushed;
              const winA2 = ws.a2Pols[outS2.bestAi];
              ws.p2KeptRoot[p2Slot] = winA2.rootPolicy ? 1 : 0;
              ws.p2A2Kind[p2Slot] = winA2.kind; ws.p2A2Ang[p2Slot] = winA2.ang;
              ws.p2A2Off[p2Slot] = winA2.off; ws.p2A2Move[p2Slot] = winA2.move;
              ws.p2HasS2[p2Slot] = 1;
            }
          }

          if (hitE1 < worstHitE1) worstHitE1 = hitE1;
          if (bulE1 > worstBulE1) worstBulE1 = bulE1;
          if (valE1 < minE1) minE1 = valE1;
          sumE1 += valE1;

          const remE1 = eCount - 1 - ei;
          if (allowOuterPrune && remE1 > 0 && bestVal2 > -1e11) {
            const avgUb1 = (sumE1 + remE1 * outerUb) / rCnt;
            if (0.84 * minE1 + 0.16 * avgUb1 + stickB < bestVal2 - 0.5) {
              pruned1 = true;
              break;
            }
          }
        }

        if (timedOut) break;
        if (pruned1 || rCnt === 0) continue;

        const val2 = 0.84 * minE1 + 0.16 * (sumE1 / rCnt) + stickB;
        ws.kVal2[ki] = val2; ws.kMin2[ki] = minE1;
        ws.kWorstHit2[ki] = worstHitE1; ws.kWorstBul2[ki] = worstBulE1;
        ws.kDone2[ki] = 1;
        completedK++;

        if (val2 > bestVal2) {
          bestVal2 = val2; bestMin2 = minE1; bestK2 = ki;
          bestHit2 = worstHitE1; bestBul2 = worstBulE1;
        }
      }

      const minCommitK = Math.min(nK1, 3);
      if (completedK >= minCommitK && bestK2 >= 0) {
        ws.stats.depthReached = 2;
        finalIdx = ws.kRootIdx[bestK2];
        finalVal = bestVal2;
        finalMin = bestMin2;
        finalHit = Math.min(activeU[finalIdx].fullHitT, bestHit2);
        finalBul = Math.max(activeU[finalIdx].fullMaxRisk, bestBul2);

        if (maxPly >= 3 && !isOverP3(ply3SoftDeadline)) {
          let dCnt = 0;
          for (let ki = 0; ki < nK1; ki++) {
            if (ws.kDone2[ki]) ws.kOrder[dCnt++] = ki;
          }
          for (let a = 1; a < dCnt; a++) {
            const ka = ws.kOrder[a], va = ws.kVal2[ka];
            let b = a - 1;
            while (b >= 0 && ws.kVal2[ws.kOrder[b]] < va) {
              ws.kOrder[b + 1] = ws.kOrder[b];
              b--;
            }
            ws.kOrder[b + 1] = ka;
          }

          const nA3Max = tier.A3 || (budgetMs >= 11.5 ? 6 : 5);
          const nE3Max = tier.E3 || (budgetMs >= 11.5 ? 6 : 5);
          const switchPen3 = 6.0;
          const passes = budgetMs >= 11.5
            ? [[3, 2], [5, 3], [8, 4], [10, 6]]
            : [[3, 2], [5, 3], [7, 4]];

          for (let pi = 0; pi < passes.length; pi++) {
            if (isOverP3(ply3SoftDeadline)) break;
            const passK2 = Math.min(dCnt, passes[pi][0]);
            const passE1 = passes[pi][1];
            if (passK2 < 2) break;

            let passBestKi = -1, passBestVal = -1e12, passBestMin = -1e12;
            let passBestHit = 999, passBestBul = 0;
            let passAborted = false;

            for (let oi = 0; oi < passK2; oi++) {
              const ki = ws.kOrder[oi];
              const uIdx = ws.kRootIdx[ki];
              const u = activeU[uIdx];
              const eCount = ws.kE1Count[ki];
              const rCnt = ws.kTotalUsed[ki];
              const p3E = Math.min(eCount, passE1);
              const postP3BulPen = u.fullHitT > h60
                ? bulletPenaltyAfterHorizon(u, h60, 3)
                : 0;
              const stickB3 = ki === 0 ? p1StickBonus : 0;

              let min3 = ws.kTailMin[ki], sum3 = ws.kTailSum[ki];
              let wHit3 = ws.kTailHit[ki], wBul3 = ws.kTailBul[ki];

              for (let ei = 0; ei < eCount; ei++) {
                const p2Slot = ki * MAX_E1 + ei;
                let vCell = ws.p2BlendVal[p2Slot];
                let hCell = ws.p2HitT[p2Slot];
                let bCell = ws.p2BulMax[p2Slot];

                if (ei < p3E && ws.p2HasS2[p2Slot]) {
                  if (!ws.p3Done[p2Slot]) {
                    if (isOverP3(hardDeadline)) { passAborted = true; break; }
                    const sx2 = ws.p2Sx[p2Slot], sy2 = ws.p2Sy[p2Slot], sa2 = ws.p2Sa[p2Slot];
                    const ex2 = ws.p2Ex[p2Slot], ey2 = ws.p2Ey[p2Slot], ea2 = ws.p2Ea[p2Slot];

                    ws.enShot.active = false;
                    ctx.eDeepReady60 = eSlotReady60 == null ? undefined : ws.p1EnemyReady60[uIdx * MAX_E1 + ws.p2E1Idx[p2Slot]];
                    

                    const keptRoot = ws.p2KeptRoot[p2Slot] ? u : null;
                    const keptMove = keptRoot?.sw && PLY3_START_TICK > 2 * keptRoot.sw ? keptRoot.move2 : ws.p2A2Move[p2Slot];
                    const nA3 = fillRecourseA(
                      ws.a3Pols, nA3Max, world, topo, sx2, sy2, ex2, ey2,
                      ws.p2A2Kind[p2Slot], ws.p2A2Ang[p2Slot], ws.p2A2Off[p2Slot], keptMove, keptRoot,
                    );
                    const nE3 = fillRecourseE(ws.e3Pols, nE3Max, world, topo, sx2, sy2, ex2, ey2);
                    const sub3 = solveClosedLoopSubgameV23(
                      ctx, ws, ws.a3Pols, nA3, ws.e3Pols, nE3,
                      sx2, sy2, sa2, ex2, ey2, ea2,
                      ws.p2Threat[p2Slot], bCell, hCell, ws.p2EBulDead[p2Slot], ws.p2Pushed[p2Slot] === 1,
                      PLY3_START_TICK, PLY3_END_TICK,
                      true, switchPen3, null, ws.enShot, detP2 > 0 ? detP3 : hardDeadline, useNodeBudget,
                      postP3BulPen > 0 && canVerifyTail(u) ? lastTailFrame : 0,
                    );
                    ws.enShot.active = false;
                    if (!sub3) { passAborted = true; break; }

                    const p1Slot = uIdx * MAX_E1 + ws.p2E1Idx[p2Slot];
                    const p1Net = ws.p1Net[p1Slot];
                    const v2Eff = ws.p2V2Eff[p2Slot];
                    const effPostP3Pen = (canVerifyTail(u) && sub3.bestAi > 0 && sub3.worstHitT > PLY3_END_TICK && sub3.tailSafe) ? 0 : postP3BulPen;
                    const v3Eff = sub3.val - effPostP3Pen;

                    const w2_3 = 0.30 * deepGate, w3_3 = 0.22 * deepGate;
                    let blend3 = (1 - w2_3 - w3_3) * p1Net + w2_3 * v2Eff + w3_3 * v3Eff;
                    if (sub3.worstHitT <= PLY3_END_TICK || v3Eff < -700) {
                      const w2d = 0.20 * deepGate, w3d = 0.55 * deepGate;
                      const p3Dom = (1 - w2d - w3d) * p1Net + w2d * v2Eff + w3d * v3Eff;
                      if (p3Dom < blend3) blend3 = p3Dom;
                    }
                    if (ws.p1FullFatal[p1Slot] && blend3 > p1Net) blend3 = p1Net;

                    ws.p3Val[p2Slot] = blend3;
                    ws.p3HitT[p2Slot] = Math.min(hCell, sub3.worstHitT);
                    ws.p3BulMax[p2Slot] = Math.max(bCell, sub3.worstBul);
                    ws.p3Done[p2Slot] = 1;
                  }
                  vCell = ws.p3Val[p2Slot];
                  hCell = ws.p3HitT[p2Slot];
                  bCell = ws.p3BulMax[p2Slot];
                }

                if (hCell < wHit3) wHit3 = hCell;
                if (bCell > wBul3) wBul3 = bCell;
                if (vCell < min3) min3 = vCell;
                sum3 += vCell;
              }

              if (passAborted) break;
              if (rCnt === 0) continue;
              const v3Root = 0.84 * min3 + 0.16 * (sum3 / rCnt) + stickB3;
              if (v3Root > passBestVal) {
                passBestVal = v3Root; passBestMin = min3; passBestKi = ki;
                passBestHit = wHit3; passBestBul = wBul3;
              }
            }

            if (!passAborted && passBestKi >= 0) {
              ws.stats.depthReached = 3;
              finalIdx = ws.kRootIdx[passBestKi];
              finalVal = passBestVal; finalMin = passBestMin;
              finalHit = Math.min(activeU[finalIdx].fullHitT, passBestHit);
              finalBul = Math.max(activeU[finalIdx].fullMaxRisk, passBestBul);
            }
          }
        }
      }
    }
  }

  ws.stats.treeMs = performance.now() - tTree0;
  const winU = activeU[finalIdx];
  return {
    ang: winU.a0, move: winU.move, val: finalVal, minVal: finalMin,
    firstHitT: finalHit, fullMaxRisk: finalBul, isMultiStage: !!winU.isMultiStage, stats: ws.stats,
  };
}
