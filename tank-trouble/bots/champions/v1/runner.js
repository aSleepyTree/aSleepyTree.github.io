// V1 Modular Bot Runner wiring phys60, geom_bfs, weapons, and tree_search.
// Clean, maintainable orchestration with 100% bit-identity to GT-V23.1.

import {
  PI, TWO_PI, V1_CFG, DT, TURN60, FWD60, REV60, H60,
  clamp, norm, angleDiff, segmentD2, buildExactWorld, muzzleDirectHitDist,
  createBulletFrameBuilder, evalHeading60Hz, evalTail30, scoreSurvState,
} from './phys60.js?v=2';
import { runFinalSafetyVetoShared } from '../shared/tactics.js';
import {
  ensureGeoTopo, computeSafeEscapeDegree, buildStrategicField,
  findCoverTarget, findSafeBankPockets, findMirrorBankThreats,
} from './geom_bfs.js';
import {
  ESC_STRIDE, PINCER_DELAY60,
  createOffenseWorkspace, buildEnemyEscapes60Hz, evalShotCheckmate, evalPincer,
  evalUndodgeableShot, evalFireNormalAmmoLock,
} from './weapons.js';
import {
  createV23TreeWorkspace, solveCoupledMinimaxV23,
} from './tree_search.js';

export const V1_GT31C_CFG = {
  id: 'v1_clean',
  name: 'V1-Clean (Lossless 0-Diff GT-V31C)',
  N30: 49, stage1HalfK: 6, beamSplits60: [12, 30], beamWidths: [7, 5],
  mmH: 18, mmMaxU: 26, mmDist: 265,
  ghostSuppressDist: 155, unarmedCoverW: 1.15, enAimPenW: 1.10, enBankPenW: 1.15,
  cqbRaceW: 1.15, cqbStrafeW: 1.10, cqbPressW: 1.05, cqbReserveDist: 150,
  endgameRampT: 12, bankBonus: 0.90, pincerBonus: 1.0, keepAimBonus: 6.0,
  chaseW: 1.85, idealD0: 96, vetoOwnPad: 0.90, vetoEnPad: 0.20,
  pReq4: 0.995, dReq4: 22, pReq3: 0.84, b4PKill: 0.82, b4FastHit: 12,
  h60: 51, selfSafeTicks: 145, rayCount: 144,
  shotEvalTop: 10, pincerTop: 3, pincerA2Max: 5, fineSteps: 4, scanPeriod: 1, farScanPeriod: 3,
  geoW: 1.15, voronoiW: 1.05, antiCqbW: 1.10, cornerDomW: 1.15, ammoTempoW: 1.10,
  cqbSafeDist: 96, cqbDangerDist: 78,
  maxPly: 3, budgetMs: 9.5, K1: 9, E1: 6, detPly2Nodes: 550, detPly3Nodes: 140,
};

function computeNavGoal(world, s, e, live, selfCell, enemyCell, powerups, sWep, distE, hasDirectLosNow) {
  let navTargetX = live ? e.x : s.x, navTargetY = live ? e.y : s.y, navTargetCell = enemyCell;
  let chasingPowerup = false;
  
  let goalX = navTargetX, goalY = navTargetY;
  if (live && navTargetCell !== selfCell) {
    const hop1 = world.nextHop[selfCell * world.nCells + navTargetCell];
    if (hop1 >= 0) {
      const hop2 = world.nextHop[hop1 * world.nCells + navTargetCell];
      const pad = s.radius - 0.5;
      const navOk = (gx, gy) => world.los(gx, gy, s.x, s.y, pad) && world.los(s.x, s.y, gx, gy, pad);
      if (hop2 >= 0 && hop2 !== hop1 && navOk(world.cxArr[hop2], world.cyArr[hop2])) {
        goalX = world.cxArr[hop2]; goalY = world.cyArr[hop2];
      } else if (navOk(world.cxArr[hop1], world.cyArr[hop1])) {
        goalX = world.cxArr[hop1]; goalY = world.cyArr[hop1];
      } else { goalX = world.cxArr[selfCell]; goalY = world.cyArr[selfCell]; }
    }
  }
  return { navAng: Math.atan2(goalY - s.y, goalX - s.x), chasingPowerup };
}

function scanNormalShotCandidates({
  world, s, e, sWep, directAng, navAng, bankInfo, offWs, ei, C,
  lockedAim, hasLocked, hasPendingPincer, pendingPincerAim, scanPhase,
  keepW, pincerBonusW, evalShotDetailed, evalPincerFollowUp,
}) {
  const tL = ei.tLead60;
  const leadX = offWs.escX[tL], leadY = offWs.escY[tL];
  const halfT = Math.max(1, tL >> 1);
  const halfX = offWs.escX[halfT], halfY = offWs.escY[halfT];

  const cands = [lockedAim, s.angle, directAng];
  cands.push(Math.atan2(leadY - s.y, leadX - s.x));
  cands.push(Math.atan2(halfY - s.y, halfX - s.x));

  if (hasPendingPincer) {
    cands.push(
      pendingPincerAim,
      norm(pendingPincerAim + 0.045),
      norm(pendingPincerAim - 0.045),
      norm(pendingPincerAim + 0.09),
      norm(pendingPincerAim - 0.09),
    );
  }
  for (let i = 0; i < ei.lastLosAngles.length; i++) cands.push(ei.lastLosAngles[i]);
  if (ei.covBreaks) {
    const tCov = clamp(tL, 6, 32);
    cands.push(Math.atan2(offWs.escY[4 * ESC_STRIDE + tCov] - s.y, offWs.escX[4 * ESC_STRIDE + tCov] - s.x));
    cands.push(Math.atan2(offWs.escY[5 * ESC_STRIDE + tCov] - s.y, offWs.escX[5 * ESC_STRIDE + tCov] - s.x));
  }
  if (bankInfo && bankInfo.bestPocket && Math.hypot(bankInfo.bestPocket.x - s.x, bankInfo.bestPocket.y - s.y) < 32) {
    cands.push(bankInfo.bestPocket.ang);
  }

  const nFX = [], nFY = [];
  {
    for (let i = 0; i < world.facesX.length; i++) {
      const f = world.facesX[i];
      if ((s.x - f) * (e.x - f) > 0 && Math.abs(s.x - f) + Math.abs(e.x - f) <= 460) {
        cands.push(Math.atan2(e.y - s.y, 2 * f - e.x - s.x));
        if (tL >= 4 && (s.x - f) * (leadX - f) > 0) {
          cands.push(Math.atan2(leadY - s.y, 2 * f - leadX - s.x));
        }
        if (Math.abs(s.x - f) + Math.abs(e.x - f) <= 300) nFX.push(f);
      }
      for (let pi = 0; pi < ei.coverPocketPts.length; pi++) {
        const cp = ei.coverPocketPts[pi];
        if ((s.x - f) * (cp.x - f) > 0 && Math.abs(s.x - f) + Math.abs(cp.x - f) <= 400) {
          cands.push(Math.atan2(cp.y - s.y, 2 * f - cp.x - s.x));
        }
      }
    }
    for (let i = 0; i < world.facesY.length; i++) {
      const f = world.facesY[i];
      if ((s.y - f) * (e.y - f) > 0 && Math.abs(s.y - f) + Math.abs(e.y - f) <= 460) {
        cands.push(Math.atan2(2 * f - e.y - s.y, e.x - s.x));
        if (tL >= 4 && (s.y - f) * (leadY - f) > 0) {
          cands.push(Math.atan2(2 * f - leadY - s.y, leadX - s.x));
        }
        if (Math.abs(s.y - f) + Math.abs(e.y - f) <= 300) nFY.push(f);
      }
      for (let pi = 0; pi < ei.coverPocketPts.length; pi++) {
        const cp = ei.coverPocketPts[pi];
        if ((s.y - f) * (cp.y - f) > 0 && Math.abs(s.y - f) + Math.abs(cp.y - f) <= 400) {
          cands.push(Math.atan2(2 * f - cp.y - s.y, cp.x - s.x));
        }
      }
    }
    {
      for (let ix = 0; ix < nFX.length && ix < 3; ix++) {
        const mx = 2 * nFX[ix] - e.x;
        for (let iy = 0; iy < nFY.length && iy < 3; iy++) cands.push(Math.atan2(2 * nFY[iy] - e.y - s.y, mx - s.x));
      }
    }
  }

  const nextPhase = (scanPhase + 1) % 3;
  const pOff = (nextPhase * TWO_PI) / (C.rayCount * 3);
  for (let i = 0; i < C.rayCount; i++) cands.push(norm(-PI + pOff + (i * TWO_PI) / C.rayCount));

  const rTargets = [
    { id: 'el', x: leadX, y: leadY, radius: e.radius * 0.98 },
    { id: 'ec', x: e.x, y: e.y, radius: e.radius * 0.92 },
    { id: 'self', x: s.x, y: s.y, radius: s.radius + 3, ignoreFirstBounce: true },
  ];
  if (ei.coverPocketPts.length > 0) {
    rTargets.push({ id: 'cp', x: ei.coverPocketPts[0].x, y: ei.coverPocketPts[0].y, radius: e.radius * 0.95 });
  }

  const hitList = [];
  for (let i = 0; i < cands.length; i++) {
    const a = cands[i], muz = world.muzzle(s.x, s.y, a);
    const r = world.traceTargets(muz.x, muz.y, a, 860, 4, 3.5, rTargets);
    if (r && r.hitTarget.id !== 'self') {
      const cpPen = r.hitTarget.id === 'cp' ? 8 : 0;
      hitList.push({ a, q: 300 - r.dist * 0.24 - r.bounces * 22 - cpPen - Math.abs(angleDiff(s.angle, a)) * 30 });
    }
  }
  if (hasPendingPincer) hitList.push({ a: pendingPincerAim, q: 295 });
  for (let i = 0; i < ei.lastLosAngles.length; i++) hitList.push({ a: ei.lastLosAngles[i], q: 292 });
  hitList.sort((a, b) => b.q - a.q);

  let bestA = navAng, bestS = -1, bestPinc = null;
  const seenA = [];
  const evalTop = [];
  for (let i = 0; i < hitList.length && seenA.length < C.shotEvalTop; i++) {
    const a = norm(hitList[i].a);
    if (seenA.some((x) => Math.abs(angleDiff(x, a)) < 0.007)) continue;
    seenA.push(a);
    const d = evalShotDetailed(s.x, s.y, a);
    const keepB = (keepW > 0 && hasLocked && Math.abs(angleDiff(a, lockedAim)) < 0.14) ? keepW : 0;
    const pincFollowB = (hasPendingPincer && Math.abs(angleDiff(a, pendingPincerAim)) < 0.12 && d.fracKilled >= 0.35) ? 24 : 0;
    const sc = d.sc + keepB + pincFollowB - Math.abs(angleDiff(s.angle, a)) * 12;
    evalTop.push({ a, d, sc });
    if (sc > bestS) { bestS = sc; bestA = a; }
  }
  if (sWep === 'normal' && s.activeBullets <= 2 && evalTop.length > 0 && pincerBonusW > 0) {
    evalTop.sort((p, q) => q.sc - p.sc);
    const nPinc = Math.min(C.pincerTop || 3, evalTop.length);
    for (let pi = 0; pi < nPinc; pi++) {
      const cand = evalTop[pi];
      if (cand.d.sc <= 0) continue;
      const pinc = evalPincerFollowUp(s.x, s.y, cand.a, cand.d);
      let pincBonus = 0;
      if (pinc.combFrac >= 0.90 && pinc.gainFrac >= 0.18) {
        pincBonus = (pinc.gainFrac * 58 + 34 + (pinc.combFrac >= 0.99 ? 22 : 0)) * pincerBonusW;
      } else if (pinc.pincerGain >= 0.20) {
        pincBonus = (pinc.pincerGain * 48 + (pinc.pincerProb >= 0.80 ? 18 : 0)) * pincerBonusW;
      }
      const totSc = cand.sc + pincBonus;
      if (totSc > bestS) {
        bestS = totSc; bestA = cand.a; bestPinc = pinc;
      } else if (Math.abs(angleDiff(cand.a, bestA)) < 0.008) {
        bestPinc = pinc;
      }
    }
  }
  if (bestS > 0) {
    const center = bestA;
    for (let k = -C.fineSteps; k <= C.fineSteps; k++) {
      if (k === 0) continue;
      const a = norm(center + k * 0.0055);
      const d = evalShotDetailed(s.x, s.y, a);
      const keepB = (keepW > 0 && hasLocked && Math.abs(angleDiff(a, lockedAim)) < 0.14) ? keepW : 0;
      const pincFollowB = (hasPendingPincer && Math.abs(angleDiff(a, pendingPincerAim)) < 0.12 && d.fracKilled >= 0.35) ? 24 : 0;
      const sc = d.sc + keepB + pincFollowB - Math.abs(angleDiff(s.angle, a)) * 12;
      if (sc > bestS) { bestS = sc; bestA = a; bestPinc = null; }
    }
  }
  return { bestA, bestS, bestPinc, nextPhase };
}

function runSurvivalSearch60({
  world, s, h60, C, tick, aimAng, navAng, baseMove, heldAng, heldMove, heldTick,
  hasReal60, hasRealTail, useGhostSurv, survExposed, sUnarmed, contact,
  real60, ghost60, ep60x, ep60y, evalSurvRollout60, scoreSurvivalTail60,
}) {
  let chosenAng = aimAng, chosenMove = baseMove;
  let bestBeamHitT = 999, bestBeamMaxRisk = 0;
  let newHeldAng = heldAng, newHeldMove = heldMove, newHeldTick = heldTick;
  const safeRoots = [];

  const recordSafeRoot = (a, m, st, isMultiStage = false, sw = 0, a2 = 0, m2 = 0) => {
    let c = st.firstHitT <= h60 ? (2600 - 34 * st.firstHitT) : (st.maxRisk + st.sumRisk * 0.024);
    if (st.firstHitT > h60 && st.firstHitT < 999) c = st.cost;
    for (let k = 0; k < safeRoots.length; k++) {
      if (safeRoots[k].m === m && Math.abs(angleDiff(safeRoots[k].a, a)) < 0.14) {
        if (st.firstHitT > safeRoots[k].firstHitT || (st.firstHitT === safeRoots[k].firstHitT && c < safeRoots[k].c)) {
          safeRoots[k].a = a;
          safeRoots[k].c = c;
          safeRoots[k].firstHitT = st.firstHitT;
          safeRoots[k].maxRisk = st.maxRisk;
          safeRoots[k].isMultiStage = isMultiStage;
          if (isMultiStage && sw > 0) { safeRoots[k].sw = sw; safeRoots[k].a2 = a2; safeRoots[k].m2 = m2; }
          else { delete safeRoots[k].sw; delete safeRoots[k].a2; delete safeRoots[k].m2; }
        }
        return;
      }
    }
    safeRoots.push(isMultiStage && sw > 0
      ? { a, m, c, firstHitT: st.firstHitT, maxRisk: st.maxRisk, isMultiStage, sw, a2, m2 }
      : { a, m, c, firstHitT: st.firstHitT, maxRisk: st.maxRisk, isMultiStage });
  };

  if (hasReal60 || hasRealTail || useGhostSurv) {
    const baseRes = evalSurvRollout60(aimAng, baseMove, 999, 0, 0);
    bestBeamHitT = baseRes.firstHitT;
    bestBeamMaxRisk = baseRes.maxRisk;
    recordSafeRoot(aimAng, baseMove, baseRes, false);
    if (baseRes.firstHitT <= h60 || baseRes.cost > 3.0) {
      let bestCost = baseRes.cost;
      const stickBonus = (tick - heldTick < 5);
      function scorePlan60(a, mm, sw60, m2, off2) {
        const r = evalSurvRollout60(a, mm, sw60, m2, off2);
        const isMs = sw60 <= h60;
        recordSafeRoot(a, mm, r, isMs, isMs ? Math.max(1, Math.round(sw60 / 2)) : 0, isMs ? norm(a + off2) : 0, isMs ? m2 : 0);
        let v = r.cost + 1.4 + 0.55 * Math.abs(angleDiff(a, aimAng)) + (mm === baseMove ? 0 : 0.85);
        if (stickBonus) v += (mm !== heldMove ? 1.8 : 0) + 0.45 * Math.abs(angleDiff(a, heldAng));
        return { v, r };
      }
      const s1Seeds = [];
      const tryS1 = (a, mm) => {
        const res = scorePlan60(a, mm, 999, 0, 0);
        if (res.v < bestCost) {
          bestCost = res.v; chosenAng = a; chosenMove = mm;
          bestBeamHitT = res.r.firstHitT; bestBeamMaxRisk = res.r.maxRisk;
        }
        s1Seeds.push({ a, mm });
      };
      const halfK = C.stage1HalfK, dStep = PI / (halfK + 0.5);
      tryS1(aimAng, 0);
      tryS1(s.angle, 0);
      for (const mm of [-1, 1]) {
        tryS1(aimAng, mm); tryS1(navAng, mm); tryS1(s.angle, mm); tryS1(heldAng, mm);
        for (let k = 1; k <= halfK; k++) {
          tryS1(norm(s.angle + k * dStep), mm);
          tryS1(norm(s.angle - k * dStep), mm);
        }
      }
      if ((bestBeamHitT <= h60 || bestCost > 20) && hasReal60) {
        const ba = chosenAng;
        for (const sw60 of [10, 22, 36]) {
          for (const mm of [-1, 1]) {
            for (const a of [s.angle, ba, norm(s.angle - 1.25), norm(s.angle + 1.25)]) {
              for (const [m2, off2] of [[0, 0], [-mm, 0], [mm, 1.57], [mm, -1.57]]) {
                const res = scorePlan60(a, mm, sw60, m2, off2);
                if (res.v < bestCost) {
                  bestCost = res.v; chosenAng = a; chosenMove = mm;
                  bestBeamHitT = res.r.firstHitT; bestBeamMaxRisk = res.r.maxRisk;
                }
              }
            }
          }
        }
        for (const a of [norm(s.angle + 1.57), norm(s.angle - 1.57), norm(s.angle + 1.02), norm(s.angle - 1.02)]) {
          for (const m2 of [1, -1]) {
            const res = scorePlan60(a, 0, 10, m2, 0);
            if (res.v < bestCost) {
              bestCost = res.v; chosenAng = a; chosenMove = 0;
              bestBeamHitT = res.r.firstHitT; bestBeamMaxRisk = res.r.maxRisk;
            }
          }
        }
      }
      const splits = C.beamSplits60, widths = C.beamWidths;
      if (splits && splits.length > 0 && (bestBeamHitT <= h60 || bestCost > 16.0) && hasReal60) {
        const stageBounds = [0, ...splits, h60], nStages = stageBounds.length - 1;
        let curBeam = [];
        {
          const all0 = [];
          for (let i = 0; i < s1Seeds.length; i++) {
            const sd = s1Seeds[i];
            const seg = evalHeading60Hz(world, real60, ghost60, ep60x, ep60y, useGhostSurv, s.x, s.y, s.angle, sd.a, sd.mm, 1, stageBounds[1], 999, 0, 0, 0, survExposed, sUnarmed, contact);
            all0.push({ ...seg, a0: sd.a, m0: sd.mm, aCur: sd.a, sc: scoreSurvState(seg, h60) });
          }
          all0.sort((p, q) => p.sc - q.sc);
          const w0 = widths[0], seen = new Set();
          for (let i = 0; i < all0.length && curBeam.length < w0; i++) {
            const nd = all0[i], bk = `${(nd.x / 16) | 0}_${(nd.y / 16) | 0}_${nd.m0}`;
            if (seen.has(bk) && curBeam.length >= 4) continue;
            seen.add(bk); curBeam.push(nd);
          }
        }
        const acts = [[0, 0], [1, 0], [-1, 0], [1, 1.55], [1, -1.55], [-1, 1.55], [-1, -1.55]];
        for (let st = 1; st < nStages; st++) {
          const tStart = stageBounds[st] + 1, tEnd = stageBounds[st + 1], isLast = st === nStages - 1;
          const nextAll = [];
          for (let bi = 0; bi < curBeam.length; bi++) {
            const nd = curBeam[bi];
            if (nd.firstHitT <= h60) continue;
            if (isLast && st > 1) {
              const exported = evalSurvRollout60(nd.a0, nd.m0, 2 * nd.sw, nd.m2, angleDiff(nd.a0, nd.a2));
              recordSafeRoot(nd.a0, nd.m0, exported, true, nd.sw, nd.a2, nd.m2);
            }
            for (let ai = 0; ai < acts.length; ai++) {
              const [mv, off] = acts[ai], aNext = norm(nd.aCur + off);
              const seg = evalHeading60Hz(world, real60, ghost60, ep60x, ep60y, useGhostSurv, nd.x, nd.y, nd.ang, aNext, mv, tStart, tEnd, nd.firstHitT, nd.maxRisk, nd.sumRisk, nd.nearMax, survExposed, sUnarmed, contact);
              const safeC = isLast && hasRealTail
                ? scoreSurvivalTail60(seg, aNext, mv) : scoreSurvState(seg, h60);
              const bSw = st === 1 ? Math.max(1, Math.round(stageBounds[1] / 2)) : nd.sw;
              const bA2 = st === 1 ? aNext : nd.a2;
              const bM2 = st === 1 ? mv : nd.m2;
              if (isLast) {
                if (st === 1) {
                  const exported = evalSurvRollout60(nd.a0, nd.m0, 2 * bSw, bM2, angleDiff(nd.a0, bA2));
                  recordSafeRoot(nd.a0, nd.m0, exported, true, bSw, bA2, bM2);
                }
                let v = safeC + 1.6 + 0.55 * Math.abs(angleDiff(nd.a0, aimAng)) + (nd.m0 === baseMove ? 0 : 0.85);
                if (stickBonus) v += (nd.m0 !== heldMove ? 1.8 : 0) + 0.45 * Math.abs(angleDiff(nd.a0, heldAng));
                if (v < bestCost) {
                  bestCost = v; chosenAng = nd.a0; chosenMove = nd.m0;
                  bestBeamHitT = seg.firstHitT; bestBeamMaxRisk = seg.maxRisk;
                }
              } else {
                nextAll.push({ ...seg, a0: nd.a0, m0: nd.m0, aCur: aNext, sw: bSw, a2: bA2, m2: bM2, sc: safeC });
              }
            }
          }
          if (!isLast) {
            nextAll.sort((p, q) => p.sc - q.sc);
            const wKeep = widths[st], pruned = [], seen = new Set();
            for (let i = 0; i < nextAll.length && pruned.length < wKeep; i++) {
              const nd = nextAll[i], bk = `${(nd.x / 18) | 0}_${(nd.y / 18) | 0}`;
              if (seen.has(bk) && pruned.length >= 4) continue;
              seen.add(bk); pruned.push(nd);
            }
            curBeam = pruned;
          }
        }
      }
      if (bestCost < baseRes.cost) { newHeldAng = chosenAng; newHeldMove = chosenMove; newHeldTick = tick; }
    }
  }

  return { chosenAng, chosenMove, bestBeamHitT, bestBeamMaxRisk, safeRoots, heldAng: newHeldAng, heldMove: newHeldMove, heldTick: newHeldTick };
}

function runFinalSafetyVeto60({
  world, s, e, live, h60, chosenAng, chosenMove, multiStageRescue,
  hasRealTail, real60, ghost60, realTail30, tailStart30, N30, ep60x, ep60y,
  contact, enemyEmpty, sUnarmed, enemyBankLanes, coverInfo,
}) {
  const cur60 = evalHeading60Hz(world, real60, ghost60, ep60x, ep60y, false, s.x, s.y, s.angle, chosenAng, chosenMove, 1, h60, 999, 0, 0, 0, false, false, contact);
  const needVeto = multiStageRescue ? (cur60.firstHitT <= 4) : (cur60.firstHitT <= h60);
  if (!needVeto) return { vetoTriggered: false, multiStageRescue, chosenAng, chosenMove, bestHitT: cur60.firstHitT };

  const scoreSafeTie = (r60, ra, rm) => {
    let sc = -r60.maxRisk * 1.4 - Math.abs(angleDiff(ra, chosenAng)) * 4.0;
    if (hasRealTail) {
      const tl = evalTail30(world, realTail30, tailStart30, N30, r60.x, r60.y, r60.ang, ra, rm, r60.maxRisk, r60.sumRisk);
      sc -= Math.max(0, tl.maxRisk - r60.maxRisk) * 1.8;
    }
    if (live && !enemyEmpty) {
      const dx = r60.x - e.x, dy = r60.y - e.y;
      const d = Math.hypot(dx, dy);
      if (d < 235) {
        const hasL = world.los(e.x, e.y, r60.x, r60.y, V1_CFG.bulletRadius);
        if (hasL) {
          const eErr = Math.abs(angleDiff(e.angle, Math.atan2(dy, dx)));
          if (eErr < 0.34 && d < 215) sc -= (sUnarmed ? 72 : 36);
          else if (sUnarmed) sc -= 30;
        } else {
          if (sUnarmed) sc += 48;
          if (enemyBankLanes && enemyBankLanes.length > 0) {
            for (let li = 0; li < enemyBankLanes.length; li++) {
              const L = enemyBankLanes[li];
              if (segmentD2(r60.x, r60.y, L.bx, L.by, L.dx, L.dy, L.invLen2) < 900) sc -= 26 * L.weight;
            }
          }
        }
      }
      const topo = ensureGeoTopo(world);
      const rc = world.cellIdx(r60.x, r60.y);
      const ecNow = world.cellIdx(e.x, e.y);
      const rEsc = computeSafeEscapeDegree(world, topo, rc, ecNow);
      if (topo.adjLen[rc] === 1 || topo.isDeadBranch[rc]) sc -= 14;
      sc += Math.min(rEsc.safeEsc, 3) * 5;
    }
    return sc;
  };

  const res = runFinalSafetyVetoShared({
    cur60, s, h60, chosenAng, chosenMove, coverInfo,
    emPlans: [[1, 8, -1], [-1, 8, 1], [1, 8, 0], [-1, 8, 0], [1, 5, -1], [-1, 5, 1]],
    evalSingle: (ra, rm) => evalHeading60Hz(world, real60, ghost60, ep60x, ep60y, false, s.x, s.y, s.angle, ra, rm, 1, h60, 999, 0, 0, 0, false, false, contact),
    evalSeg2: (ea1, m1, sw, m2) => {
      const p1 = evalHeading60Hz(world, real60, ghost60, ep60x, ep60y, false, s.x, s.y, s.angle, ea1, m1, 1, sw, 999, 0, 0, 0, false, false, contact);
      return p1.firstHitT <= h60 ? p1 : evalHeading60Hz(world, real60, ghost60, ep60x, ep60y, false, p1.x, p1.y, p1.ang, ea1, m2, sw + 1, h60, p1.firstHitT, p1.maxRisk, p1.sumRisk, p1.nearMax, false, false, contact);
    },
    scoreSafeTie,
  });
  return { vetoTriggered: true, multiStageRescue: false, chosenAng: res.chosenAng, chosenMove: res.chosenMove, bestHitT: res.best60.firstHitT };
}

export function createV1ModularBot(tierCfg = {}) {
  const C = { ...V1_GT31C_CFG, ...tierCfg };
  return {
    id: C.id,
    name: C.name,
    create() {
      let world = null, mazeRef = null;
      let ex0 = null, ey0 = null, evx = 0, evy = 0;
      let previousEnemyAngle = 0, previousEnemyTick = -2;
      
      let previousGear = 0, previousTurn = 0, gearSamples = 0, turnSamples = 0;
      let lockedAim = 0, lockedScore = -1, hasLocked = false, lastScanTick = -100;
      let lockedPincer = null;
      let pendingPincerTick = -100, pendingPincerAim = 0, pendingPincerMove = 0;
      let heldAng = 0, heldMove = 0, heldTick = -100;
      let gatlingUntilTick = -100, gatlingSafeAng = 0;
      let scanPhase = 0;
      let noCloseTicks = 0, noShotTicks = 0;

      const h60 = C.h60 || H60;
      const firstReplyEnd = 2 * Math.min(C.mmH || 18, Math.floor(h60 / 2));
      const tailStart30 = (h60 >> 1) + (h60 & 1);
      const selfSafeTicks = C.selfSafeTicks || 145;
      const N30 = Math.max(49, C.N30 || 49);
      const N60_TOTAL = Math.max(h60, N30 * 2);
      const frames = createBulletFrameBuilder({
        h60, tailStart30, N30, N60_TOTAL,
        vetoOwnPad: C.vetoOwnPad ?? 0.90,
        vetoEnPad: C.vetoEnPad ?? 0.20,
        maxPly: C.maxPly ?? 1,
      });
      const { real60, ghost60, opp60, real60Ext, opp60Ext, realTail30, realTail60 } = frames;
      const fullReal60 = realTail60 ? real60.concat(realTail60.slice(h60 + 1)) : real60;
      const ep60x = new Float64Array(N60_TOTAL + 2);
      const ep60y = new Float64Array(ep60x.length);
      
      const offWs = createOffenseWorkspace();
      const treeWs = createV23TreeWorkspace();

      const diag = {
        ticks: 0, treeTicks: 0,
        ply1Nodes: 0, ply2Nodes: 0, ply3Nodes: 0,
        ply2Pruned: 0, ply3Pruned: 0,
        depth2Ticks: 0, depth3Ticks: 0,
        totalMs: 0, maxTickMs: 0,
        jointPincerTriggers: 0, jointSnapTriggers: 0, jointFollowTicks: 0, ply2FireBonusHits: 0,
      };

      return {
        getDiagStats() { return { ...diag }; },
        decide(state) {
          const tickStartMs = performance.now();
          const s = state.self, e = state.enemy, tick = state.tick;
          if (!s || !s.alive) return { forward: false, backward: false, turnLeft: false, turnRight: false, turn: 0, shoot: false };
          if (!world || mazeRef !== state.maze || tick === 0) {
            world = buildExactWorld(state.maze); mazeRef = state.maze;
            world.tankNavClearance = V1_CFG.tankRadius - 0.5;
            world._cleanGeom = true;
            world._cleanPathDist = true;
            frames.reset();
            previousEnemyTick = -2;
            ex0 = null; ey0 = null; evx = 0; evy = 0;
            lockedAim = s.angle; lockedScore = -1; hasLocked = false; lastScanTick = -100;
            lockedPincer = null; pendingPincerTick = -100; pendingPincerAim = s.angle; pendingPincerMove = 0;
            heldAng = s.angle; heldMove = 0; heldTick = -100;
            gatlingUntilTick = -100; gatlingSafeAng = s.angle;
            noCloseTicks = 0; noShotTicks = 0;
          }

          const live = !!(e && e.alive);
          
          previousEnemyTick = live ? tick : -2;
          previousEnemyAngle = live ? e.angle : 0;
          const selfCell = world.cellIdx(s.x, s.y);
          const enemyCell = live ? world.cellIdx(e.x, e.y) : selfCell;
          const mazeDist = live ? world.distMatrix[selfCell * world.nCells + enemyCell] : 99;

          if (live) {
            if (ex0 !== null) {
              evx = 0.68 * evx + 0.32 * clamp((e.x - ex0) * 60, -140, 140);
              evy = 0.68 * evy + 0.32 * clamp((e.y - ey0) * 60, -140, 140);
            }
            ex0 = e.x; ey0 = e.y;
            let ox = e.x, oy = e.y;
            ep60x[0] = ox; ep60y[0] = oy;
            const predictionEnd = state.bullets.length ? N60_TOTAL : h60;
            for (let t = 1; t <= predictionEnd + 1; t++) {
              world.resolve(ox + evx * DT, oy + evy * DT, e.radius);
              ox = world.x; oy = world.y;
              ep60x[t] = ox; ep60y[t] = oy;
            }
          }

          const proj = frames.projectBullets60(world, state, s, e, live);
          const { hasReal60, hasRealTail, hasOpp60, enemyBulCnt, minEnemyBulRem, minSelfBulRem, enemyLastShotTick } = proj;

          const dxE = live ? e.x - s.x : 0, dyE = live ? e.y - s.y : 0;
          const distE = live ? Math.hypot(dxE, dyE) : 9999;
          const contact = live && distE < 52;
          const directAng = live ? Math.atan2(dyE, dxE) : s.angle;
          const sWep = s.weapon || 'normal';
          const hasSpecWep = sWep === 'laser' || sWep === 'gatling' || sWep === 'frag';
          const enemyEmpty = enemyBulCnt >= V1_CFG.maxActiveBullets && minEnemyBulRem >= 1.1 && (!e || (e.weapon || 'normal') === 'normal');
          const sUnarmed = !hasSpecWep && s.activeBullets >= V1_CFG.maxActiveBullets;
          const canFireThisTick = !!(live && (s.canShoot || (
            (s.shootCooldown || 0) <= DT && (hasSpecWep || s.activeBullets < V1_CFG.maxActiveBullets)
          )));
          const eCd60 = Math.max(1, enemyLastShotTick + PINCER_DELAY60 - tick);
          const eCdSteps = Math.max(0, Math.ceil(eCd60 / 2));
          const sCdSteps = Math.max(0, Math.ceil((s.shootCooldown || 0) * 30));
          const hasDirectLosNow = live && world.los(s.x, s.y, e.x, e.y, V1_CFG.bulletRadius);
          if (live) {
            if (hasDirectLosNow && distE < 150) noCloseTicks = 0;
            else noCloseTicks++;
            noShotTicks++;
          }
          const staleTicks = Math.max(noCloseTicks, noShotTicks);
          const staleP = (live && !sUnarmed && s.activeBullets <= 2 && staleTicks > 360)
            ? clamp((staleTicks - 360) / 420, 0, 1)
            : 0;
          const eMuzPeek = live && !enemyEmpty && distE < 225 && muzzleDirectHitDist(world, e.x, e.y, e.angle, s.x, s.y, s.radius + 6.5, 225) > 0;
          const exposed = live && !enemyEmpty && ((distE < 340 && hasDirectLosNow) || eMuzPeek);

          let hasGhost60 = false;
          if (exposed) {
            const facing = norm(e.angle - directAng - PI);
            const gBoost = sUnarmed ? 1.65 : (distE < 130 || eMuzPeek ? 1.55 : 1.0);
            if (Math.abs(facing) < 0.44 || eMuzPeek) {
              const ex0G = ep60x[Math.min(h60, eCd60)], ey0G = ep60y[Math.min(h60, eCd60)];
              if (frames.bakeGhost60(world, ex0G, ey0G, e.angle, eCd60, Math.min(1.0, 0.56 * gBoost), 36)) hasGhost60 = true;
            }
            const turn60 = Math.max(eCd60, Math.round(Math.abs(facing) / TURN60));
            if (turn60 < 34) {
              const exG = ep60x[Math.min(h60, turn60)], eyG = ep60y[Math.min(h60, turn60)];
              const aAim = Math.atan2(s.y - eyG, s.x - exG);
              if (frames.bakeGhost60(world, exG, eyG, aAim, turn60 + 1, Math.min(0.88, 0.38 * gBoost), 32)) hasGhost60 = true;
            }
          }

          let escInfo = null;
          const ensureEscapes = () => {
            if (!escInfo && live) {
              escInfo = buildEnemyEscapes60Hz(offWs, world, s, e, evx, evy, ep60x, ep60y, opp60, hasOpp60, h60);
            }
            return escInfo;
          };

          const coverInfo = (live && !enemyEmpty && (sUnarmed || (!hasSpecWep && s.activeBullets >= 4 && enemyBulCnt <= 2) || (distE < 165 && exposed)))
            ? findCoverTarget(world, s.x, s.y, e.x, e.y, true)
            : null;
          const powerups = state.powerups || [];
          const { navAng, chasingPowerup } = computeNavGoal(world, s, e, live, selfCell, enemyCell, powerups, sWep, distE, hasDirectLosNow);

          const inMinimaxZone = live && (distE < C.mmDist || mazeDist <= 2 || (sUnarmed && !enemyEmpty && (distE < 340 || exposed)));
          const bankInfo = (inMinimaxZone && !sUnarmed && sWep === 'normal')
            ? findSafeBankPockets(world, s, e)
            : null;
          const enemyBankLanes = (inMinimaxZone && !enemyEmpty && (C.enBankPenW ?? 1.15) > 0)
            ? findMirrorBankThreats(world, e, s, bankInfo ? bankInfo.nearFX : null, bankInfo ? bankInfo.nearFY : null)
            : null;
          const stratField = inMinimaxZone
            ? buildStrategicField(
              world, s, e, powerups,
              bankInfo ? bankInfo.nearFX : null, bankInfo ? bankInfo.nearFY : null,
              hasSpecWep ? 0 : s.activeBullets, enemyBulCnt, staleP,
            )
            : null;

          const evalShotDetailed = (px, py, ang) => evalShotCheckmate(offWs, world, s, e, ensureEscapes(), px, py, ang, ep60x, ep60y);
          const evalPincerFollowUp = (px, py, a1, d1) => {
            if (!live || sWep !== 'normal') {
              return { combFrac: d1.fracKilled, gainFrac: 0, pincerProb: d1.pKill, pincerGain: 0, combMinimaxClear: d1.minimaxClear, followAim: a1 };
            }
            return evalPincer(offWs, world, s, e, ensureEscapes(), bankInfo, px, py, a1, d1, C.pincerA2Max || 5);
          };

          let aimAng = navAng, baseMove = 0;
          const keepW = C.keepAimBonus ?? 6.0;
          const pincerBonusW = C.pincerBonus ?? 1.0;
          const endgameRampT = C.endgameRampT ?? 12;
          const hasPendingPincer = !!(live && sWep === 'normal'
            && tick - pendingPincerTick >= 1
            && tick - pendingPincerTick <= PINCER_DELAY60 + 3
            && s.activeBullets >= 1 && s.activeBullets <= 3);

          if (live && !sUnarmed) {
            const effScanPeriod = (distE < 185 || hasDirectLosNow || hasPendingPincer || !hasLocked)
              ? (C.scanPeriod || 1)
              : (C.farScanPeriod || C.scanPeriod || 2);
            if (tick - lastScanTick >= effScanPeriod || (!hasLocked && tick - lastScanTick >= 2) || hasPendingPincer) {
              lastScanTick = tick;
              const sr = scanNormalShotCandidates({
                world, s, e, sWep, directAng, navAng, bankInfo, offWs, ei: ensureEscapes(), C,
                lockedAim, hasLocked, hasPendingPincer, pendingPincerAim, scanPhase,
                keepW, pincerBonusW, evalShotDetailed, evalPincerFollowUp,
              });
              scanPhase = sr.nextPhase;
              lockedAim = sr.bestA; lockedScore = sr.bestS; hasLocked = sr.bestS > 44; lockedPincer = sr.bestPinc;
            }
            const forceAntiDrawNav = staleP > 0.15 && !hasDirectLosNow;
            const canStandSnipe = (!forceAntiDrawNav && state.time < endgameRampT + 3 && lockedScore > 125) || hasDirectLosNow;
            if (!chasingPowerup && hasLocked && (lockedScore > 118 || distE < 155 || hasPendingPincer || (state.time > 10 && s.activeBullets <= 1 && lockedScore > 75))) {
              if ((!hasDirectLosNow && state.time > endgameRampT + 3 && lockedScore < 140)
                || (forceAntiDrawNav && !(lockedScore > 145 && Math.abs(angleDiff(lockedAim, navAng)) < 0.75))) {
                aimAng = navAng;
                baseMove = Math.abs(angleDiff(navAng, s.angle)) < 1.18 ? 1 : 0;
              } else {
                aimAng = lockedAim;
                baseMove = (Math.abs(angleDiff(aimAng, navAng)) < 0.85 && distE > 105) || !canStandSnipe ? 1 : 0;
              }
            } else {
              aimAng = navAng;
              baseMove = Math.abs(angleDiff(navAng, s.angle)) < 1.18 ? 1 : 0;
            }
          } else if (live && sUnarmed) {
            const cAng = coverInfo ? coverInfo.ang : norm(directAng + PI);
            const diffC = Math.abs(angleDiff(s.angle, cAng));
            if (diffC > 2.05) { aimAng = norm(cAng + PI); baseMove = -1; }
            else { aimAng = cAng; baseMove = 1; }
          }

          const suppressGhost = inMinimaxZone && distE < (C.ghostSuppressDist || 155) && !sUnarmed;
          const useGhostSurv = hasGhost60 && !suppressGhost;
          const survExposed = suppressGhost ? false : exposed;
          const evalFullBullet60 = (a, m, policy) => {
            if (!hasReal60 && !hasRealTail) return { cost: 0, firstHitT: 999, maxRisk: 0 };
            const end = hasRealTail ? N60_TOTAL : h60;
            const st = evalHeading60Hz(world, fullReal60, ghost60, ep60x, ep60y, false, s.x, s.y, s.angle, a, m, 1, end, 999, 0, 0, 0, false, false, contact, policy);
            if (st.firstHitT <= h60) return { cost: 2600 - 34 * st.firstHitT + st.maxRisk * 0.3, firstHitT: st.firstHitT, maxRisk: st.maxRisk };
            if (st.firstHitT <= end) return { cost: Math.max(220, 2600 - 24 * st.firstHitT) + st.maxRisk * 0.3, firstHitT: st.firstHitT, maxRisk: st.maxRisk };
            return { cost: st.maxRisk + st.sumRisk * 0.024, firstHitT: 999, maxRisk: st.maxRisk };
          };

          const evalSurvRollout60 = (a1, m1, sw60, m2, off2) => {
            let st;
            if (sw60 > h60) {
              st = evalHeading60Hz(world, real60, ghost60, ep60x, ep60y, useGhostSurv, s.x, s.y, s.angle, a1, m1, 1, h60, 999, 0, 0, 0, survExposed, sUnarmed, contact);
            } else {
              const p1 = evalHeading60Hz(world, real60, ghost60, ep60x, ep60y, useGhostSurv, s.x, s.y, s.angle, a1, m1, 1, sw60, 999, 0, 0, 0, survExposed, sUnarmed, contact);
              if (p1.firstHitT <= h60) st = p1;
              else st = evalHeading60Hz(world, real60, ghost60, ep60x, ep60y, useGhostSurv, p1.x, p1.y, p1.ang, norm(a1 + off2), m2, sw60 + 1, h60, p1.firstHitT, p1.maxRisk, p1.sumRisk, p1.nearMax, survExposed, sUnarmed, contact);
            }
            const aTail = sw60 > h60 ? a1 : norm(a1 + off2);
            const mTail = sw60 > h60 ? m1 : m2;
            const cost = scoreSurvivalTail60(st, aTail, mTail);
            return { cost, ...st };
          };

          function scoreSurvivalTail60(st, aTail, mTail) {
            if (st.firstHitT > h60 && hasRealTail) {
              const tail = evalHeading60Hz(world, realTail60, ghost60, ep60x, ep60y, false, st.x, st.y, st.ang, aTail, mTail, h60 + 1, N60_TOTAL, 999, st.maxRisk, st.sumRisk, st.nearMax, false, false, false);
              st.maxRisk = tail.maxRisk; st.sumRisk = tail.sumRisk;
              if (tail.firstHitT <= N60_TOTAL) {
                st.firstHitT = tail.firstHitT;
                return Math.max(220, 2600 - 24 * tail.firstHitT) + st.maxRisk * 0.3 + st.nearMax;
              }
            }
            return scoreSurvState(st, h60);
          }

          const survRes = runSurvivalSearch60({
            world, s, h60, C, tick, aimAng, navAng, baseMove, heldAng, heldMove, heldTick,
            hasReal60, hasRealTail, useGhostSurv, survExposed, sUnarmed, contact,
            real60, ghost60, ep60x, ep60y, evalSurvRollout60, scoreSurvivalTail60,
          });
          let chosenAng = survRes.chosenAng, chosenMove = survRes.chosenMove;
          const bestBeamHitT = survRes.bestBeamHitT;
          const safeRoots = survRes.safeRoots;
          heldAng = survRes.heldAng; heldMove = survRes.heldMove; heldTick = survRes.heldTick;

          let multiStageRescue = false;
          const pReq4 = C.pReq4 ?? 0.995;
          const dReq4 = C.dReq4 ?? 22;

          const poseAfterMove = (ang, move) => {
            const speed = move === 1 ? FWD60 : move === -1 ? REV60 : 0;
            if (!speed) return { x: s.x, y: s.y };
            world.resolve(s.x + Math.cos(ang) * speed, s.y + Math.sin(ang) * speed, V1_CFG.tankRadius);
            return { x: world.x, y: world.y };
          };
          const normalFireAt = (ang, x, y, chosenMove, chosenAng, checkChosenFollow, pincerOut, doomedTicks) =>
            evalFireNormalAmmoLock({
              world, s, e, x, y, ang, evx, evy, distE, enemyBulCnt, enemyEmpty, minEnemyBulRem,
              hasDirectLosNow, staleP, time: state.time, endgameRampT, hasPendingPincer, pendingPincerAim,
              lockedPincer, lockedAim, chosenMove, chosenAng, contact, checkChosenFollow,
              C, selfSafeTicks, ep60x, ep60y,
              ensureEscapes, evalShotDetailed, evalPincerFollowUp, pincerOut, doomedTicks, existingRounds: state.bullets,
            });
          const modelOpeningShot = canFireThisTick && hasDirectLosNow && distE < 155 && !(s.shootCooldown > DT);
          const openingCache = modelOpeningShot ? [new Map(), new Map(), new Map()] : null;
          let incoming = null;
          const openingRound = (aim, move) => {
            if (hasReal60 && evalFullBullet60(aim,move).firstHitT <= h60) return null;
            const ang = norm(s.angle + TURN60 * clamp(angleDiff(s.angle, aim) / TURN60, -1, 1));
            const cache = openingCache[move + 1];
            if (cache.has(ang)) return cache.get(ang);
            const {x,y} = poseAfterMove(ang,move);
            const rad = e.radius + V1_CFG.bulletRadius;
            let round = null;
            if (muzzleDirectHitDist(world,x,y,ang,e.x,e.y,rad,165) > 0 &&
                normalFireAt(ang,x,y,move,aim,false,{followAim:null},999)) {
              const muzzle = world.muzzle(x,y,ang);
              const ux = Math.cos(ang), uy = Math.sin(ang), speed = V1_CFG.bulletSpeed * DT;
              const clear = world.ray(muzzle.x,muzzle.y,ux,uy,V1_CFG.bulletLifetime * V1_CFG.bulletSpeed,
                V1_CFG.bulletRadius + world.half);
              if (!incoming) {
                let grace = 0;
                for (let rem = state.config?.postKillGrace ?? 1.6; rem > 0; rem -= DT) grace++;
                const projectedThrough = realTail60 ? N60_TOTAL : h60;
                let lastFrame = 0, latestLiveTick = 0;
                for (const b of state.bullets) {
                  const life = b.remainingLife;
                  const reach = s.radius + b.radius + (Math.hypot(b.vx,b.vy) + 2 * V1_CFG.forwardSpeed) * life;
                  if (Math.hypot(s.x-b.x,s.y-b.y) <= reach) {
                    latestLiveTick = Math.max(latestLiveTick,Math.ceil(life / DT) + 1);
                  }
                }
                for (let t = Math.min(latestLiveTick,projectedThrough); t > 0; t--) {
                  if ((t <= h60 ? real60[t] : realTail60[t])?.length) { lastFrame = t; break; }
                }
                incoming = {grace,projectedThrough,lastFrame,latestLiveTick,tail:realTail60};
              }
              round = { x:muzzle.x, y:muzzle.y, dx:ux*speed, dy:uy*speed, inv:1/(speed*speed),
                ticks:Math.floor(clear/speed), hitR2:rad*rad, incoming };
            }
            cache.set(ang,round);
            return round;
          };

          if (inMinimaxZone && !(sWep === 'laser' && hasLocked) && !(chasingPowerup && distE > 155)) {
            const curSingle = hasReal60 || hasRealTail ? evalFullBullet60(chosenAng, chosenMove) : { firstHitT: 999, maxRisk: 0 };
            multiStageRescue = (hasReal60 && bestBeamHitT > h60 && curSingle.firstHitT <= h60);
            {
              safeRoots.sort((p, q) => {
                const through = N60_TOTAL;
                const ps = p.firstHitT > through ? 0 : 1, qs = q.firstHitT > through ? 0 : 1;
                if (ps !== qs) return ps - qs;
                return p.c - q.c;
              });
              const curMuzD = muzzleDirectHitDist(world, s.x, s.y, s.angle, e.x, e.y, e.radius + V1_CFG.bulletRadius - 0.5, 46);
              const curPChk = evalUndodgeableShot(world, s.x, s.y, s.angle, hasSpecWep ? 0 : s.activeBullets, sCdSteps, e.x, e.y, e.angle, evx, evy, true);
              const hasGuaranteedKill = canFireThisTick && curMuzD > 0
                && (curMuzD <= dReq4 || (curPChk >= pReq4 && curMuzD <= 46));
              const mmRoots = safeRoots.slice(0, 14);
              const pendingPincer = null;
              const mm = solveCoupledMinimaxV23({
                projectedTicks: N60_TOTAL,
                ws: treeWs, world, s, e, real60, real60Ext, realTail60, opp60, opp60Ext, hasReal60, hasRealTail, hasOpp60,
                openingRound: modelOpeningShot ? openingRound : null,
                navAng, aimAng,
                safeRoots: mmRoots, bankInfo, enemyBankLanes, coverInfo, stratField, hasGuaranteedKill,
                sCdSteps, eCdSteps,
                myActiveBullets: hasSpecWep ? 0 : s.activeBullets,
                enemyActiveBullets: enemyBulCnt,
                minMyBulRem: minSelfBulRem,
                sSlotReady60: proj.sSlotReady60,
                eSlotReady60: proj.eSlotReady60,
                eShotReady60: Math.max(1, enemyLastShotTick + 1 + PINCER_DELAY60 - tick),
                eReloadRem: enemyBulCnt >= V1_CFG.maxActiveBullets ? minEnemyBulRem : 0,
                eFollowSlot60: enemyBulCnt + 1 < V1_CFG.maxActiveBullets ? 1 : (enemyBulCnt >= V1_CFG.maxActiveBullets ? proj.eSecondSlotReady60 : proj.eSlotReady60),
                time: state.time, staleTicks, tier: C, evalFullBullet60, tickStartMs, pendingPincer,
              });
              diag.treeTicks++;
              diag.ply1Nodes += treeWs.stats.ply1Nodes;
              diag.ply2Nodes += treeWs.stats.ply2Nodes;
              diag.ply3Nodes += treeWs.stats.ply3Nodes;
              diag.ply2Pruned += treeWs.stats.ply2Pruned;
              diag.ply3Pruned += treeWs.stats.ply3Pruned;
              if (treeWs.stats.ply2FireBonusHits) diag.ply2FireBonusHits += treeWs.stats.ply2FireBonusHits;
              if (treeWs.stats.depthReached >= 2) diag.depth2Ticks++;
              if (treeWs.stats.depthReached >= 3) diag.depth3Ticks++;
              if (mm.firstHitT > N60_TOTAL || mm.firstHitT >= Math.max(curSingle.firstHitT, bestBeamHitT)) {
                chosenAng = mm.ang;
                chosenMove = mm.move;
                multiStageRescue = !!mm.isMultiStage;
              }
            }
          }

          let jointPincerRes = null;
          

          let vetoTriggered = false, doomedTicks = 999;
          if (hasReal60) {
            const vr = runFinalSafetyVeto60({
              world, s, e, live, h60, chosenAng, chosenMove, multiStageRescue,
              hasRealTail, real60, ghost60, realTail30, tailStart30, N30, ep60x, ep60y,
              contact, enemyEmpty, sUnarmed, enemyBankLanes, coverInfo,
            });
            vetoTriggered = vr.vetoTriggered;
            multiStageRescue = vr.multiStageRescue;
            chosenAng = vr.chosenAng;
            chosenMove = vr.chosenMove;
            
          }

          

          let turnCmd = clamp(angleDiff(s.angle, chosenAng) / TURN60, -1, 1);
          const nextAng = norm(s.angle + turnCmd * TURN60);
          const stepPose = (ang) => poseAfterMove(ang,chosenMove);
          const pose = stepPose(nextAng);
          const pincerOut = { followAim: null };

          const evalFireAt = (ang, x, y, checkChosenFollow = false) => normalFireAt(ang, x, y, chosenMove, chosenAng, checkChosenFollow, pincerOut, doomedTicks);

          let shoot = false;
          if (live && canFireThisTick) {
            if (jointPincerRes && jointPincerRes.fire && !vetoTriggered && Math.abs(angleDiff(nextAng, jointPincerRes.ang1)) < 0.015) {
              shoot = true; pincerOut.followAim = jointPincerRes.followAim; pendingPincerMove = jointPincerRes.followMove; diag.jointPincerTriggers++;
            } else {
              shoot = evalFireAt(nextAng, pose.x, pose.y, false);
            }
            const allowSnap = !multiStageRescue && !vetoTriggered;
            if (!shoot && allowSnap && tick > gatlingUntilTick && (sWep === 'laser' || s.activeBullets < V1_CFG.maxActiveBullets)) {
              const baseBul = hasReal60 || hasRealTail ? evalFullBullet60(chosenAng, chosenMove) : { firstHitT: 999, maxRisk: 0 };
              const ei = ensureEscapes();
              const tL = ei.tLead60;
              const leadA = Math.atan2(offWs.escY[tL] - s.y, offWs.escX[tL] - s.x);
              const snapTargets = [];
              if (hasPendingPincer) snapTargets.push(pendingPincerAim);
              if (hasLocked) snapTargets.push(lockedAim);
              if (ei.lastLosAngles.length > 0) snapTargets.push(ei.lastLosAngles[0]);
              snapTargets.push(directAng, leadA);
              for (let si = 0; si < snapTargets.length; si++) {
                const ta = snapTargets[si];
                if (!Number.isFinite(ta)) continue;
                const df = angleDiff(s.angle, ta);
                if (Math.abs(df) > TURN60 + 1e-4) continue;
                if (Math.abs(angleDiff(ta, nextAng)) < 0.004) continue;
                if (hasReal60 || hasRealTail) {
                  const s60 = evalFullBullet60(ta, chosenMove);
                  if (doomedTicks <= 18) {
                    if (s60.firstHitT < doomedTicks) continue;
                  } else if (s60.firstHitT <= h60 || s60.maxRisk > Math.max(14, baseBul.maxRisk + 4)) continue;
                }
                const sp2 = stepPose(ta);
                if (evalFireAt(ta, sp2.x, sp2.y, true)) {
                  turnCmd = clamp(df / TURN60, -1, 1);
                  shoot = true;
                  break;
                }
              }
              
            }
            if (shoot && pincerOut.followAim !== null) {
              pendingPincerTick = tick;
              pendingPincerAim = pincerOut.followAim;
              if (!(jointPincerRes && jointPincerRes.fire && !vetoTriggered)) pendingPincerMove = chosenMove;
            }
          }
          if (shoot) noShotTicks = 0;

          const tickMs = performance.now() - tickStartMs;
          diag.ticks++;
          diag.totalMs += tickMs;
          if (tickMs > diag.maxTickMs) diag.maxTickMs = tickMs;

          return {
            forward: chosenMove === 1,
            backward: chosenMove === -1,
            turnLeft: turnCmd < -1e-4,
            turnRight: turnCmd > 1e-4,
            turn: turnCmd,
            shoot,
          };
        },
      };
    },
  };
}
export { createV1ModularBot as createV1GameTheoryBotV23 };
