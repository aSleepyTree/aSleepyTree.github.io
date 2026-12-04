// V2 GT-V3 Unified Exact-Inertia 60Hz Scale Runner for Tank Trouble V2.
// Combines:

import {
  PI, TWO_PI, clamp, norm, angleDiff, segmentD2, pushSeg60,
  guaranteedFirstTickImpact, unavoidableDirectImpact,
} from '../shared/exact_world.js?v=2';
import { runFinalSafetyVetoShared } from '../shared/tactics.js';
import {
  V2_CFG, H60, PINCER_DELAY60,
  buildExactWorldV2, stepV2Tank60, v2HeadingTurnCmd,
  forecastBulletExactV2, liveBulletTicksV2, bulletRisk60V2, observedGraceEscapeV2,
  muzzleDirectHitDistV2, evalUndodgeableShotV2,
  findCoverTargetV2, findSafeBankPocketsV2, findMirrorBankThreatsV2, mazePathDist,
  resolvePolicyAngleV2, solveCoupledMinimaxV3,
} from './solver.js?v=2';

const DT = V2_CFG.dt;
const MAX_DO = V2_CFG.turnAccel * DT; // 0.40 rad/s per tick
const RING = 128;
const RING_MASK = RING - 1;

export const V2_GT58_CFG = {
  id: 'v2_clean',
  name: 'V2-GT-V5.8A Clean (0-diff)',
  N30: 45, h60: H60, stage1HalfK: 6, useSwitch2: true,
  beamSplits60: [12, 30], beamWidths: [7, 5],
  mmH: 18, mmMaxU: 18, mmDist: 310,
  ghostSuppressDist: 185, antiCamp: true, reserveAmmo: true,
  unarmedCoverW: 1.15, enAimPenW: 1.10, enBankPenW: 1.15,
  cqbRaceW: 1.15, cqbStrafeW: 1.10, cqbPressW: 1.05, cqbReserveDist: 185,
  endgameRampT: 11, bankBonus: 0.90, keepAimBonus: 6.0,
  chaseW: 1.85, idealD0: 118, vetoOwnPad: 0.95, vetoEnPad: 0.25,
  pReq7: 0.985, dReq7: 34, pReq6: 0.82, b7PKill: 0.78, b7FastHit: 12,
  selfSafeTicks: 135, rayCount: 128, mirror1: true, mirror2: true,
  shotEvalTop: 8, fineSteps: 4, scanPeriod: 1, farScanPeriod: 3,
};

export function createV2GameTheoryBotV3(tierCfg = {}) {
  const C = { ...V2_GT58_CFG, ...tierCfg };
  return {
    id: C.id,
    name: C.name,
    create() {
      let world = null, mazeRef = null;
      let enemyLastShotTick = -100, lastEnemyBulId = 0;
      let lockedAim = 0, lockedScore = -1, hasLocked = false, lastScanTick = -100;
      let heldAng = 0, heldMove = 0, heldTick = -100;
      let scanPhase = 0;
      let noCloseTicks = 0, noShotTicks = 0, stuckTicks = 0;
      let stationaryVetoTicks = 0;
      let stalledBankAim = null;
      let vetoSelfX = 0, vetoSelfY = 0, vetoEnemyX = 0, vetoEnemyY = 0;
      let reverseWaypoint = -1;
      let boundaryWaypoint = -1, advancedOutside = false, reversedInside = false, finishWaypoint = false;
      let prevX = 0, prevY = 0;

      const h60 = C.h60 || H60;
      const tailStart30 = (h60 >> 1) + (h60 & 1);
      const selfSafeTicks = C.selfSafeTicks || 135;
      const N30 = Math.max(45, C.N30 || 45);
      const N60_TOTAL = Math.max(h60, N30 * 2);
      const vetoOwnPad = C.vetoOwnPad ?? 0.95;
      const vetoEnPad = C.vetoEnPad ?? 0.25;
      const bulletCache = new Map();
      let eliminationTick;
      const real60 = Array.from({ length: h60 + 1 }, () => []);
      const ghost60 = Array.from({ length: h60 + 1 }, () => []);
      const opp60 = Array.from({ length: h60 + 1 }, () => []);
      const realTail30 = Array.from({ length: N30 }, () => []);
      const realTail60 = Array.from({ length: N60_TOTAL + 1 }, () => []);
      const fullReal60 = real60.concat(realTail60.slice(h60 + 1));
      const ep60x = new Float64Array(N60_TOTAL + 2);
      const ep60y = new Float64Array(ep60x.length);

      function projectBullets60(state, s, e, live) {
        const now = state.tick;
        const trackImpacts = true;
        opp60.enemyFirst = live && e.id === 'red';
        for (let t = 1; t <= h60; t++) {
          real60[t].length = 0;
          ghost60[t].length = 0;
          opp60[t].length = 0;
        }
        for (let i = tailStart30 - 1; i < N30; i++) realTail30[i].length = 0;
        if (realTail60) {
          for (let t = h60 + 1; t <= N60_TOTAL; t++) realTail60[t].length = 0;
        }

        let hasReal60 = false, hasRealTail = false, hasOpp60 = false, imminentKill = false;
        let enemyBulCnt = 0, minEnemyBulRem = 99, minSelfBulRem = 99;
        let sSlotReady60 = Infinity, eSlotReady60 = Infinity, eSecondSlotReady60 = Infinity;
        const sim = { x: 0, y: 0, vx: 0, vy: 0, r: 3.5, age: 0, rem: 0, bounces: 0 };

        for (let bi = 0; bi < state.bullets.length; bi++) {
          const b = state.bullets[bi];
          const isOwn = b.owner === s.id;
          const isEnemyOwn = live && b.owner === e.id;
          const nTicks = world.legacyBulletExpiry
            ? Math.min(N60_TOTAL, Math.floor((b.remainingLife - 1e-9) / DT))
            : liveBulletTicksV2(b.age, b.remainingLife, N60_TOTAL);
          if (isOwn) {
            if (b.remainingLife < minSelfBulRem) minSelfBulRem = b.remainingLife;
            sSlotReady60 = Math.min(sSlotReady60, nTicks + 2);
          }
          if (isEnemyOwn) {
            enemyBulCnt++;
            const release = nTicks + 2;
            if (release < eSlotReady60) {
              eSecondSlotReady60 = eSlotReady60;
              eSlotReady60 = release;
            } else if (release < eSecondSlotReady60) {
              eSecondSlotReady60 = release;
            }
            if (b.remainingLife < minEnemyBulRem) minEnemyBulRem = b.remainingLife;
            if (b.id > lastEnemyBulId) { lastEnemyBulId = b.id; enemyLastShotTick = now - Math.round(b.age * 60); }
          }

          const dSelf = Math.hypot(b.x - s.x, b.y - s.y);
          const dOpp = live ? Math.hypot(b.x - e.x, b.y - e.y) : 9999;
          if (dSelf > 840 && dOpp > 700) continue;

          if (nTicks <= 0) continue;

          let tr = bulletCache.get(b.id);
          if (!tr) {
            tr = { p: new Float64Array(RING * 6), end: -1, seen: now };
            bulletCache.set(b.id, tr);
          }
          const p = tr.p;
          const curSlot = (now & RING_MASK) * 6;
          const curBounces = b.bounces || 0;
          if (
            tr.seen < now - 1 || tr.end < now
            || Math.abs(p[curSlot] - b.x) + Math.abs(p[curSlot + 1] - b.y) > 1e-6
            || p[curSlot + 2] !== b.vx || p[curSlot + 3] !== b.vy || p[curSlot + 4] !== curBounces
          ) {
            p[curSlot] = b.x; p[curSlot + 1] = b.y;
            p[curSlot + 2] = b.vx; p[curSlot + 3] = b.vy;
            p[curSlot + 4] = curBounces; p[curSlot + 5] = b.remainingLife;
            tr.end = now;
          }
          tr.seen = now;

          const targetEnd = now + nTicks;
          for (let tk = tr.end + 1; tk <= targetEnd; tk++) {
            const prevIdx = ((tk - 1) & RING_MASK) * 6;
            const nextIdx = (tk & RING_MASK) * 6;
            sim.x = p[prevIdx]; sim.y = p[prevIdx + 1];
            sim.vx = p[prevIdx + 2]; sim.vy = p[prevIdx + 3];
            sim.bounces = p[prevIdx + 4]; sim.rem = p[prevIdx + 5];
            sim.r = b.radius; sim.age = b.age + (tk - 1 - now) * DT;
            world.stepBulletExact(sim, DT);
            p[nextIdx] = sim.x; p[nextIdx + 1] = sim.y;
            p[nextIdx + 2] = sim.vx; p[nextIdx + 3] = sim.vy;
            p[nextIdx + 4] = sim.bounces; p[nextIdx + 5] = sim.rem;
          }
          if (targetEnd > tr.end) tr.end = targetEnd;

          const selfHitR = V2_CFG.tankRadius + b.radius + (isOwn ? vetoOwnPad : vetoEnPad);
          const selfHitR2 = selfHitR * selfHitR;
          const oppHitR2 = (V2_CFG.tankRadius + b.radius) * (V2_CFG.tankRadius + b.radius);
          const token = trackImpacts ? bi + 2 : 0;
          const nextSlot = ((now + 1) & RING_MASK) * 6;
          const consumedOnFirst = trackImpacts && live && guaranteedFirstTickImpact(
            world, state, s, e, b, p[nextSlot], p[nextSlot + 1], p[nextSlot + 4], V2_CFG);
          const n60 = consumedOnFirst ? 1 : Math.min(h60, nTicks);
          for (let t = 1; t <= n60; t++) {
            const j = ((now + t - 1) & RING_MASK) * 6;
            const l = ((now + t) & RING_MASK) * 6;
            const x1 = p[j], y1 = p[j + 1], x2 = p[l], y2 = p[l + 1];
            const bnc = p[l + 4];
            const ageT = b.age + t * DT;
            const reach = 42 + 2.55 * t;
            const reach2 = reach * reach;

            if (!isOwn || bnc > 0 || ageT >= V2_CFG.selfSafeTime - 1e-9) {
              const dx = x1 - s.x, dy = y1 - s.y;
              if (dx * dx + dy * dy <= reach2) {
                pushSeg60(real60[t], x1, y1, x2, y2, selfHitR2, token);
                hasReal60 = true;
              }
            }
            if (live && (!isEnemyOwn || bnc > 0 || ageT >= V2_CFG.selfSafeTime - 1e-9)) {
              const dx = x1 - e.x, dy = y1 - e.y;
              if (dx * dx + dy * dy <= reach2) {
                pushSeg60(opp60[t], x1, y1, x2, y2, oppHitR2, token);
                hasOpp60 = true;
              }
            }
          }

          if (consumedOnFirst) { imminentKill = true; continue; }
          if (realTail60 && nTicks > h60) {
            const nTailEnd = Math.min(N60_TOTAL, nTicks);
            for (let t = h60 + 1; t <= nTailEnd; t++) {
              const j = ((now + t - 1) & RING_MASK) * 6;
              const l = ((now + t) & RING_MASK) * 6;
              const x1 = p[j], y1 = p[j + 1], x2 = p[l], y2 = p[l + 1];
              const bnc = p[l + 4];
              const ageT = b.age + t * DT;
              if (!isOwn || bnc > 0 || ageT >= V2_CFG.selfSafeTime - 1e-9) {
                const reach = 48 + t * 2.6;
                const dx = x1 - s.x, dy = y1 - s.y;
                if (dx * dx + dy * dy <= reach * reach) {
                  pushSeg60(realTail60[t], x1, y1, x2, y2, selfHitR2);
                  hasRealTail = true;
                }
              }
            }
          }

          for (let i = tailStart30; i < N30; i++) {
            const t = i * 2 + 1;
            if (t > nTicks) break;
            const l = ((now + t) & RING_MASK) * 6;
            const x2 = p[l], y2 = p[l + 1], bnc = p[l + 4];
            if (!isOwn || bnc > 0 || b.age + t * DT >= V2_CFG.selfSafeTime - 1e-9) {
              const reach = 48 + (i + 1) * 5.2;
              const dx = x2 - s.x, dy = y2 - s.y;
              if (dx * dx + dy * dy <= reach * reach) {
                realTail30[i].push(x2, y2, isOwn ? 1.25 : 1.0);
                hasRealTail = true;
              }
            }
          }
        }

        for (const [id, tr] of bulletCache) {
          if (tr.seen < now - 2) bulletCache.delete(id);
        }
        return { hasReal60, hasRealTail, hasOpp60, imminentKill, enemyBulCnt, minEnemyBulRem, minSelfBulRem, sSlotReady60, eSlotReady60, eSecondSlotReady60 };
      }

      function bakeGhost60(x0, y0, ang, delay60, weight, maxLen60) {
        const muz = world.muzzleExact(x0, y0, ang);
        const sim = {
          x: muz.x, y: muz.y,
          vx: Math.cos(ang) * V2_CFG.bulletSpeed, vy: Math.sin(ang) * V2_CFG.bulletSpeed,
          r: V2_CFG.bulletRadius, age: 0, rem: 1.15, bounces: 0,
        };
        let added = false;
        const endT = Math.min(h60, delay60 + maxLen60);
        for (let t = Math.max(1, delay60); t <= endT; t++) {
          const ox = sim.x, oy = sim.y;
          world.stepBulletExact(sim, DT);
          const dx = ox - x0, dy = oy - y0;
          if (dx * dx + dy * dy <= 480 * 480) {
            pushSeg60(ghost60[t], ox, oy, sim.x, sim.y, weight);
            added = true;
          }
          if (sim.bounces > 0 && maxLen60 <= 28) break;
        }
        return added;
      }

      function evalHeading60HzV2(useGhost, x, y, ang, spd, omega, targetAng, move, tStart, tEnd, firstHitT, maxRisk, sumRisk, nearMax, exposed, sUnarmed, contact, realFrames = real60, policy = null) {
        const st = { x, y, ang, spd, omega };
        const nearR = sUnarmed ? 175 : 112;
        const nearW = sUnarmed ? 1.25 : 0.44;
        for (let t = tStart; t <= tEnd; t++) {
          if (policy && (t & 1)) {
            const switched = !!policy.sw && t > 2 * policy.sw;
            targetAng = resolvePolicyAngleV2(policy, st.x, st.y, ep60x[t - 1], ep60y[t - 1], world, switched);
            move = switched ? policy.move2 : policy.move;
          }
          const tr = v2HeadingTurnCmd(st.ang, st.omega, targetAng);
          stepV2Tank60(world, st, move, tr);
          if (contact && t <= 22) {
            const cdx = st.x - ep60x[t], cdy = st.y - ep60y[t];
            const cd2 = cdx * cdx + cdy * cdy;
            if (cd2 < 676 && cd2 > 1e-12) {
              const f = 13 / Math.sqrt(cd2) - 0.5;
              st.x += cdx * f; st.y += cdy * f;
            }
          }
          if (exposed && t <= 38) {
            const d = Math.hypot(st.x - ep60x[t], st.y - ep60y[t]);
            if (d < nearR) {
              const np = ((nearR - d) * nearW) / (1 + t * 0.024);
              if (np > nearMax) nearMax = np;
            }
          }
          if (realFrames[t].length > 0) {
            const risk = bulletRisk60V2(realFrames[t], st.x, st.y, false);
            if (risk < 0) {
              if (t < firstHitT) firstHitT = t;
              return { x: st.x, y: st.y, ang: st.ang, spd: st.spd, omega: st.omega, firstHitT, maxRisk, sumRisk, nearMax };
            }
            const dr = risk / (1 + t * 0.026);
            if (dr > maxRisk) maxRisk = dr;
            sumRisk += dr;
          }
          if (useGhost && ghost60[t].length > 0) {
            const gr = bulletRisk60V2(ghost60[t], st.x, st.y, true) * Math.max(0.22, 1.08 - 0.022 * t);
            if (gr > maxRisk) maxRisk = gr;
            sumRisk += gr * 0.65;
          }
        }
        return { x: st.x, y: st.y, ang: st.ang, spd: st.spd, omega: st.omega, firstHitT, maxRisk, sumRisk, nearMax };
      }

      function evalTail30V2(x, y, ang, spd, omega, targetAng, move, maxRisk, sumRisk) {
        const st = { x, y, ang, spd, omega };
        for (let i = tailStart30; i < N30; i++) {
          let tr = v2HeadingTurnCmd(st.ang, st.omega, targetAng);
          stepV2Tank60(world, st, move, tr);
          tr = v2HeadingTurnCmd(st.ang, st.omega, targetAng);
          stepV2Tank60(world, st, move, tr);
          const f = realTail30[i];
          if (!f.length) continue;
          for (let j = 0; j < f.length; j += 3) {
            const dx = st.x - f[j], dy = st.y - f[j + 1], d2 = dx * dx + dy * dy;
            if (d2 > 1156) continue;
            const d = Math.sqrt(d2);
            const raw = d < 19.8 ? 195 + (19.8 - d) * 5.2 : d < 25.5 ? (25.5 - d) * 10.5 : (34.0 - d) * 0.4;
            const k = (raw / (1 + i * 0.075)) * f[j + 2];
            if (k > maxRisk) maxRisk = k;
            sumRisk += k;
          }
        }
        return { maxRisk, sumRisk };
      }

      function scoreSurvState(st) {
        if (st.firstHitT <= h60) return 2600 - 34 * st.firstHitT + st.maxRisk * 0.3 + st.nearMax;
        return st.maxRisk + st.sumRisk * 0.024 + st.nearMax;
      }

      function verifyShotSelfSafe60V2(stShot, followMove, followAng, contact, maxTicks = selfSafeTicks, enemyOpt = null, existingRounds = []) {
        const muz = world.muzzleExact(stShot.x, stShot.y, stShot.ang);
        const ux = Math.cos(stShot.ang), uy = Math.sin(stShot.ang);
        const bf = forecastBulletExactV2(
          world, muz.x, muz.y,
          ux * V2_CFG.bulletSpeed, uy * V2_CFG.bulletSpeed,
          V2_CFG.bulletRadius, 0, maxTicks * DT + 0.05, 'self', 'self', maxTicks, 0, 0,
        );
        if (bf.n > 1 && (bf.bounces[0] > 0 || bf.bounces[1] > 0)) return false;

        const simMove = { x: stShot.x, y: stShot.y, ang: stShot.ang, spd: stShot.spd, omega: stShot.omega };
        const simBrake = { x: stShot.x, y: stShot.y, ang: stShot.ang, spd: stShot.spd, omega: stShot.omega };
        const hitR = V2_CFG.tankRadius + V2_CFG.bulletRadius + 0.70;
        const enemyHit = enemyOpt
          ? unavoidableDirectImpact(world, stShot.x, stShot.y, enemyOpt, bf, V2_CFG, existingRounds, true) : Infinity;
        let minClearMove = Infinity, minClearBrake = Infinity;

        for (let t = 0; t < bf.n; t++) {
          if (t > 0 && t < 48) {
            const tr = v2HeadingTurnCmd(simMove.ang, simMove.omega, followAng);
            stepV2Tank60(world, simMove, followMove, tr);
            if (Math.abs(simBrake.spd) > 1e-4 || Math.abs(simBrake.omega) > 1e-4) {
              stepV2Tank60(world, simBrake, 0, 0);
            }
            if (contact && t <= 20) {
              const cdx = simMove.x - ep60x[t], cdy = simMove.y - ep60y[t], cd2 = cdx * cdx + cdy * cdy;
              if (cd2 < 676 && cd2 > 1e-12) {
                const f = 13 / Math.sqrt(cd2) - 0.5;
                simMove.x += cdx * f; simMove.y += cdy * f;
              }
            }
          } else if (t >= 48) {
            if (Math.abs(simMove.spd) > 1e-4 || Math.abs(simMove.omega) > 1e-4) {
              stepV2Tank60(world, simMove, 0, 0);
            }
          }
          const dxB = bf.x2[t] - bf.x1[t], dyB = bf.y2[t] - bf.y1[t];
          const len2 = dxB * dxB + dyB * dyB;
          const inv = len2 > 1e-10 ? 1 / len2 : 0;
          if (t === enemyHit) break;
          if (!bf.active[t]) continue;
          const dMove = Math.sqrt(segmentD2(simMove.x, simMove.y, bf.x1[t], bf.y1[t], dxB, dyB, inv)) - hitR;
          if (dMove < minClearMove) minClearMove = dMove;
          const dBrake = Math.sqrt(segmentD2(simBrake.x, simBrake.y, bf.x1[t], bf.y1[t], dxB, dyB, inv)) - hitR;
          if (dBrake < minClearBrake) minClearBrake = dBrake;
          if (minClearMove < 6.4 || minClearBrake < 2.2) return false;
        }
        return minClearMove >= 7.5 && !(minClearBrake < 3.6 && minClearMove < 13.5);
      }

      function evalShotApex60(s, e, px, py, ang) {
        const muz = world.muzzleExact(px, py, ang);
        const bf = forecastBulletExactV2(
          world, muz.x, muz.y,
          Math.cos(ang) * V2_CFG.bulletSpeed, Math.sin(ang) * V2_CFG.bulletSpeed,
          V2_CFG.bulletRadius, 0, 0.96, s.id, s.id, h60, 0, 0,
        );
        const selfR = s.radius + V2_CFG.bulletRadius + 4.9;
        const selfR2 = selfR * selfR;
        const hitR = e.radius + V2_CFG.bulletRadius - 0.6;
        const hitR2 = hitR * hitR;
        let selfUnsafe = 9999, hitLeadT = -1, hitHalfT = -1, hitCurT = -1, fastHit = 999, hitB = 5;

        for (let t = 0; t < bf.n; t++) {
          const ax = bf.x1[t], ay = bf.y1[t];
          const dx = bf.x2[t] - ax, dy = bf.y2[t] - ay;
          const len2 = dx * dx + dy * dy;
          const inv = len2 > 1e-10 ? 1 / len2 : 0;
          if (selfUnsafe === 9999 && bf.active[t] && Math.abs(px - ax) <= 32 && Math.abs(py - ay) <= 32) {
            if (segmentD2(px, py, ax, ay, dx, dy, inv) <= selfR2) selfUnsafe = t + 1;
          }
          const t1 = t + 1;
          if (hitLeadT < 0 && Math.abs(ep60x[t1] - ax) <= 30 && Math.abs(ep60y[t1] - ay) <= 30) {
            if (segmentD2(ep60x[t1], ep60y[t1], ax, ay, dx, dy, inv) <= hitR2) {
              hitLeadT = t1;
              if (t1 < fastHit) { fastHit = t1; hitB = bf.bounces[t]; }
            }
          }
          const th = t1 >> 1;
          if (hitHalfT < 0 && Math.abs(ep60x[th] - ax) <= 30 && Math.abs(ep60y[th] - ay) <= 30) {
            if (segmentD2(ep60x[th], ep60y[th], ax, ay, dx, dy, inv) <= hitR2) {
              hitHalfT = t1;
              if (t1 < fastHit) { fastHit = t1; hitB = bf.bounces[t]; }
            }
          }
          if (hitCurT < 0 && Math.abs(e.x - ax) <= 30 && Math.abs(e.y - ay) <= 30) {
            if (segmentD2(e.x, e.y, ax, ay, dx, dy, inv) <= hitR2) {
              hitCurT = t1;
              if (t1 < fastHit) { fastHit = t1; hitB = bf.bounces[t]; }
            }
          }
        }
        if (fastHit === 999 || (selfUnsafe < fastHit && selfUnsafe < 40)) {
          return { sc: -1, pKill: 0, fracKilled: 0, minimaxClear: 40, survLeft: 17, fastHit: 999, hitB: 5 };
        }
        let sc = 128 - fastHit * 1.85 - hitB * 6.5;
        let hits = 0;
        if (hitLeadT > 0) { sc += 26; hits++; }
        if (hitHalfT > 0) { sc += 12; hits++; }
        if (hitCurT > 0) { sc += 8; hits++; }
        if (selfUnsafe < 32) sc -= 80;
        else if (selfUnsafe < 50) sc -= 18;
        const pEst = clamp(0.18 + hits * 0.24 - fastHit * 0.008 - hitB * 0.08, 0.08, 0.95);
        return { sc, pKill: pEst, fracKilled: pEst, minimaxClear: fastHit <= 12 ? 6 : 16, survLeft: 4, fastHit, hitB };
      }

      return {
        decide(state) {
          const s = state.self, e = state.enemy, tick = state.tick;
          if (!s || !s.alive) return { forward: false, backward: false, turnLeft: false, turnRight: false, turn: 0, shoot: false };
          if (!world || mazeRef !== state.maze || tick === 0) {
            world = buildExactWorldV2(state.maze);
            world.legacyBulletExpiry = false;
            world.legacyEscapeEstimate = false;
            world.tankNavClearance = V2_CFG.tankRadius - 0.15;
            mazeRef = state.maze;
            bulletCache.clear();
            eliminationTick = undefined;
            enemyLastShotTick = -100; lastEnemyBulId = 0;
            lockedAim = s.angle; lockedScore = -1; hasLocked = false; lastScanTick = -100;
            heldAng = s.angle; heldMove = 0; heldTick = -100;
            noCloseTicks = 0; noShotTicks = 0; stuckTicks = 0;
            stationaryVetoTicks = 0;
            stalledBankAim = null;
            reverseWaypoint = -1;
            boundaryWaypoint = -1;
            advancedOutside = reversedInside = finishWaypoint = false;
            prevX = s.x; prevY = s.y;
          }

          const live = !!(e && e.alive);
          if (e && !live) {
            eliminationTick ??= tick;
            const remaining = Math.max(1, Math.ceil(V2_CFG.postKillGrace / DT) - 1 - (tick - eliminationTick));
            const escape = state.bullets.length ? observedGraceEscapeV2(world, s, state.bullets, remaining)
              : { move: 0, turn: 0 };
            return { forward: escape.move === 1, backward: escape.move === -1,
              turnLeft: escape.turn < 0, turnRight: escape.turn > 0, turn: escape.turn, shoot: false };
          }
          const sSpd = s.speed ?? (Math.cos(s.angle) * (s.vx || 0) + Math.sin(s.angle) * (s.vy || 0));
          const sOmg = s.omega ?? 0;
          const eSpd = live ? (e.speed ?? (Math.cos(e.angle) * (e.vx || 0) + Math.sin(e.angle) * (e.vy || 0))) : 0;
          const eOmg = live ? (e.omega ?? 0) : 0;
          const selfCell = world.cellIdx(s.x, s.y);
          const enemyCell = live ? world.cellIdx(e.x, e.y) : selfCell;
          const mazeDist = live ? world.distMatrix[selfCell * world.nCells + enemyCell] : 99;

          const proj = projectBullets60(state, s, e, live);
          const { hasReal60, hasRealTail, hasOpp60, enemyBulCnt, minEnemyBulRem, minSelfBulRem } = proj;
          if (live) {
            const eSt = { x: e.x, y: e.y, ang: e.angle, spd: eSpd, omega: eOmg };
            const eMoveGuess = eSpd > 15 ? 1 : eSpd < -15 ? -1 : 0;
            ep60x[0] = e.x; ep60y[0] = e.y;
            const end = hasRealTail ? N60_TOTAL + 1 : h60 + 1;
            for (let t = 1; t <= end; t++) {
              const tCmd = t <= 12 ? clamp(eSt.omega / V2_CFG.turnSpeed, -1, 1) : 0;
              stepV2Tank60(world, eSt, eMoveGuess, tCmd);
              ep60x[t] = eSt.x; ep60y[t] = eSt.y;
            }
          }

          const dxE = live ? e.x - s.x : 0, dyE = live ? e.y - s.y : 0;
          const distE = live ? Math.hypot(dxE, dyE) : 9999;
          const contact = live && distE < 54;
          const directAng = live ? Math.atan2(dyE, dxE) : s.angle;
          const enemyEmpty = enemyBulCnt >= V2_CFG.maxActiveBullets && minEnemyBulRem >= 0.85;
          const sUnarmed = s.activeBullets >= V2_CFG.maxActiveBullets;
          const canFireThisTick = !!(live && (s.canShoot || (
            (s.shootCooldown || 0) <= DT && s.activeBullets < V2_CFG.maxActiveBullets
          )));
          const eCd60 = Math.max(1, enemyLastShotTick + PINCER_DELAY60 - tick);
          const eCdSteps = Math.max(0, Math.ceil(eCd60 / 2));
          const sCdSteps = Math.max(0, Math.ceil((s.shootCooldown || 0) * 30));
          const hasDirectLosNow = live && world.los(s.x, s.y, e.x, e.y, V2_CFG.bulletRadius);
          if (live) {
            if (hasDirectLosNow && distE < 185) noCloseTicks = 0;
            else noCloseTicks++;
            noShotTicks++;
            if (!hasDirectLosNow && Math.hypot(s.x - prevX, s.y - prevY) < 0.65) stuckTicks++;
            else stuckTicks = 0;
            prevX = s.x; prevY = s.y;
          }
          const staleTicks = Math.max(noCloseTicks, noShotTicks);
          const staleP = (live && !sUnarmed && s.activeBullets <= 4 && staleTicks > 330)
            ? clamp((staleTicks - 330) / 390, 0, 1)
            : 0;
          const eMuzPeek = live && !enemyEmpty && distE < 285 && muzzleDirectHitDistV2(world, e.x, e.y, e.angle, s.x, s.y, s.radius + 6.5, 285) > 0;
          const exposed = live && !enemyEmpty && ((distE < 410 && hasDirectLosNow) || eMuzPeek);

          let hasGhost60 = false;
          if (exposed) {
            const facing = norm(e.angle - directAng - PI);
            const gBoost = sUnarmed ? 1.65 : (distE < 160 || eMuzPeek ? 1.55 : 1.0);
            if (Math.abs(facing) < 0.45 || eMuzPeek) {
              const ex0G = ep60x[Math.min(h60, eCd60)], ey0G = ep60y[Math.min(h60, eCd60)];
              if (bakeGhost60(ex0G, ey0G, e.angle, eCd60, Math.min(1.0, 0.56 * gBoost), 32)) hasGhost60 = true;
            }
            const turn60 = Math.max(eCd60, Math.round(Math.abs(facing) / (V2_CFG.turnSpeed * DT)) + 3);
            if (turn60 < 34) {
              const exG = ep60x[Math.min(h60, turn60)], eyG = ep60y[Math.min(h60, turn60)];
              const aAim = Math.atan2(s.y - eyG, s.x - exG);
              if (bakeGhost60(exG, eyG, aAim, turn60 + 1, Math.min(0.88, 0.38 * gBoost), 28)) hasGhost60 = true;
            }
          }

          const coverInfo = (live && !enemyEmpty && (sUnarmed || (s.activeBullets >= 7 && enemyBulCnt <= 4) || (distE < 205 && exposed)))
            ? findCoverTargetV2(world, s.x, s.y, e.x, e.y)
            : null;
          let goalX = live ? e.x : s.x, goalY = live ? e.y : s.y;
          if (live && enemyCell !== selfCell) {
            const hop1 = world.nextHop[selfCell * world.nCells + enemyCell];
            if (hop1 >= 0) {
              const hop2 = world.nextHop[hop1 * world.nCells + enemyCell];
              const navOk = (gx, gy) => world.los(gx, gy, s.x, s.y, s.radius - 0.15)
                && world.los(s.x, s.y, gx, gy, s.radius - 0.15);
              if (hop2 >= 0 && hop2 !== hop1 && navOk(world.cxArr[hop2], world.cyArr[hop2])) {
                goalX = world.cxArr[hop2]; goalY = world.cyArr[hop2];
              } else if (navOk(world.cxArr[hop1], world.cyArr[hop1])) {
                goalX = world.cxArr[hop1]; goalY = world.cyArr[hop1];
              } else { goalX = world.cxArr[selfCell]; goalY = world.cyArr[selfCell]; }
            }
          }
          const navAng = Math.atan2(goalY - s.y, goalX - s.x);

          const concealedRoute = live && mazeDist > 2 &&
            !hasDirectLosNow && !exposed && !coverInfo && !hasReal60 && !hasRealTail && !hasGhost60 && !sUnarmed;
          const routeCell = concealedRoute ? world.cellIdx(goalX, goalY) : -1;
          if (routeCell !== boundaryWaypoint) {
            boundaryWaypoint = routeCell;
            advancedOutside = reversedInside = finishWaypoint = false;
          }
          const outsideRange = distE >= C.mmDist;
          if (!finishWaypoint && reversedInside && outsideRange && stuckTicks >= 35 &&
              mazePathDist(world, s.x, s.y, e.x, e.y, false) >= C.mmDist) finishWaypoint = true;
          const imminentTrade = proj.imminentKill && (hasReal60 || hasRealTail);
          const inMinimaxZone = live && (imminentTrade || (!finishWaypoint &&
            (distE < C.mmDist || mazeDist <= 2 || (sUnarmed && !enemyEmpty && (distE < 390 || exposed)))));
          const bankInfo = (inMinimaxZone && !sUnarmed)
            ? findSafeBankPocketsV2(world, s, e)
            : null;
          const enemyBankLanes = (inMinimaxZone && !enemyEmpty && (C.enBankPenW ?? 1.15) > 0)
            ? findMirrorBankThreatsV2(world, e, s, bankInfo ? bankInfo.nearFX : null, bankInfo ? bankInfo.nearFY : null)
            : null;

          function evalShotDetailed(px, py, ang) {
            return evalShotApex60(s, e, px, py, ang);
          }

          let aimAng = navAng, baseMove = 0;
          const keepW = C.keepAimBonus ?? 6.0;
          const endgameRampT = C.endgameRampT ?? 11;

          let stalledBankCandidates;
          if (live && !sUnarmed) {
            const effScanPeriod = (distE < 225 || hasDirectLosNow || !hasLocked)
              ? (C.scanPeriod || 1)
              : (C.farScanPeriod || C.scanPeriod || 3);
            if (tick - lastScanTick >= effScanPeriod || (!hasLocked && tick - lastScanTick >= 2)) {
              lastScanTick = tick;
              const tL = clamp(Math.round((distE - 20) / (V2_CFG.bulletSpeed * DT)), 1, h60 - 2);
              const leadX = ep60x[tL];
              const leadY = ep60y[tL];
              const halfT = Math.max(1, tL >> 1);
              const halfX = ep60x[halfT];
              const halfY = ep60y[halfT];

              const cands = [lockedAim, s.angle, directAng];
              cands.push(Math.atan2(leadY - s.y, leadX - s.x));
              cands.push(Math.atan2(halfY - s.y, halfX - s.x));
              if (bankInfo && bankInfo.bestPocket && Math.hypot(bankInfo.bestPocket.x - s.x, bankInfo.bestPocket.y - s.y) < 34) {
                cands.push(bankInfo.bestPocket.ang);
              }

              const nFX = [], nFY = [];
              if (C.mirror1) {
                for (let i = 0; i < world.facesX.length; i++) {
                  const f = world.facesX[i];
                  if ((s.x - f) * (e.x - f) > 0 && Math.abs(s.x - f) + Math.abs(e.x - f) <= 560) {
                    cands.push(Math.atan2(e.y - s.y, 2 * f - e.x - s.x));
                    if (tL >= 4 && (s.x - f) * (leadX - f) > 0) cands.push(Math.atan2(leadY - s.y, 2 * f - leadX - s.x));
                    if (C.mirror2 && Math.abs(s.x - f) + Math.abs(e.x - f) <= 360) nFX.push(f);
                  }

                }
                for (let i = 0; i < world.facesY.length; i++) {
                  const f = world.facesY[i];
                  if ((s.y - f) * (e.y - f) > 0 && Math.abs(s.y - f) + Math.abs(e.y - f) <= 560) {
                    cands.push(Math.atan2(2 * f - e.y - s.y, e.x - s.x));
                    if (tL >= 4 && (s.y - f) * (leadY - f) > 0) cands.push(Math.atan2(2 * f - leadY - s.y, leadX - s.x));
                    if (C.mirror2 && Math.abs(s.y - f) + Math.abs(e.y - f) <= 360) nFY.push(f);
                  }

                }
                if (C.mirror2) {
                  for (let ix = 0; ix < nFX.length && ix < 3; ix++) {
                    const mx = 2 * nFX[ix] - e.x;
                    for (let iy = 0; iy < nFY.length && iy < 3; iy++) cands.push(Math.atan2(2 * nFY[iy] - e.y - s.y, mx - s.x));
                  }
                }
              }

              scanPhase = (scanPhase + 1) % 3;
              const pOff = (scanPhase * TWO_PI) / (C.rayCount * 3);
              for (let i = 0; i < C.rayCount; i++) cands.push(norm(-PI + pOff + (i * TWO_PI) / C.rayCount));

              const rTargets = [
                { id: 'el', x: leadX, y: leadY, radius: e.radius * 0.98 },
                { id: 'ec', x: e.x, y: e.y, radius: e.radius * 0.92 },
                { id: 'self', x: s.x, y: s.y, radius: s.radius + 3, ignoreFirstBounce: true },
              ];

              const hitList = [];
              for (let i = 0; i < cands.length; i++) {
                const a = cands[i], muz = world.muzzleExact(s.x, s.y, a);
                const r = world.traceTargets(muz.x, muz.y, a, 1080, 4, 3.5, rTargets);
                if (r && r.hitTarget.id !== 'self') {
                  const cpPen = r.hitTarget.id === 'cp' ? 8 : 0;
                  hitList.push({ a, bounces: r.bounces, q: 340 - r.dist * 0.22 - r.bounces * 20 - cpPen - Math.abs(angleDiff(s.angle, a)) * 30 });
                }
              }

              hitList.sort((a, b) => b.q - a.q);
              if (stationaryVetoTicks >= 35 && !eMuzPeek) {
                stalledBankCandidates = [];
                for (const hit of hitList) {
                  if (hit.bounces !== 1 || stalledBankCandidates.some(a => Math.abs(angleDiff(a, hit.a)) < 0.007)) continue;
                  stalledBankCandidates.push(hit.a);
                  if (stalledBankCandidates.length >= C.shotEvalTop) break;
                }
              }

              let bestA = navAng, bestS = -1;
              const seenA = [];
              for (let i = 0; i < hitList.length && seenA.length < C.shotEvalTop; i++) {
                const a = norm(hitList[i].a);
                if (seenA.some((x) => Math.abs(angleDiff(x, a)) < 0.007)) continue;
                seenA.push(a);
                const d = evalShotDetailed(s.x, s.y, a);
                const keepB = (keepW > 0 && hasLocked && Math.abs(angleDiff(a, lockedAim)) < 0.14) ? keepW : 0;
                const sc = d.sc + keepB - Math.abs(angleDiff(s.angle, a)) * 12;
                if (sc > bestS) { bestS = sc; bestA = a; }
              }

              if (bestS > 0) {
                const center = bestA;
                for (let k = -C.fineSteps; k <= C.fineSteps; k++) {
                  if (k === 0) continue;
                  const a = norm(center + k * 0.0055);
                  const d = evalShotDetailed(s.x, s.y, a);
                  const keepB = (keepW > 0 && hasLocked && Math.abs(angleDiff(a, lockedAim)) < 0.14) ? keepW : 0;
                  const sc = d.sc + keepB - Math.abs(angleDiff(s.angle, a)) * 12;
                  if (sc > bestS) { bestS = sc; bestA = a; }
                }
              }
              lockedAim = bestA; lockedScore = bestS; hasLocked = bestS > 44;
            }

            const forceAntiDrawNav = staleP > 0.15 && !hasDirectLosNow;
            const canStandSnipe = (!hasReal60 && !forceAntiDrawNav && state.time < endgameRampT + 3 && lockedScore > 130) || (hasDirectLosNow && !hasReal60);
            if (hasLocked && (lockedScore > 118 || distE < 205 || (C.antiCamp && state.time > 8 && s.activeBullets <= 3 && lockedScore > 72))) {
              if ((!hasDirectLosNow && state.time > endgameRampT + 3 && lockedScore < 145)
                || (forceAntiDrawNav && !(lockedScore > 150 && Math.abs(angleDiff(lockedAim, navAng)) < 0.75))) {
                aimAng = navAng;
                baseMove = Math.abs(angleDiff(navAng, s.angle)) < 1.18 ? 1 : 0;
              } else {
                aimAng = lockedAim;
                baseMove = (Math.abs(angleDiff(aimAng, navAng)) < 0.85 && distE > 135) || !canStandSnipe ? 1 : 0;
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

          const enAimErrNow = live ? Math.abs(angleDiff(e.angle, norm(directAng + PI))) : PI;
          const myAimErrNow = live ? Math.abs(angleDiff(s.angle, directAng)) : 0;
          const losingDrawNow = live && hasDirectLosNow && enAimErrNow < 0.32 && myAimErrNow > 0.45;
          const suppressGhost = inMinimaxZone && distE < (C.ghostSuppressDist || 185) && !sUnarmed;
          const useGhostSurv = hasGhost60 && !suppressGhost;
          const survExposed = suppressGhost ? false : exposed;

          function evalFullBullet60(a, m, policy) {
            if (!hasReal60 && !hasRealTail) return { cost: 0, firstHitT: 999, maxRisk: 0 };
            const end = realTail60 && hasRealTail ? N60_TOTAL : h60;
            const st = evalHeading60HzV2(false, s.x, s.y, s.angle, sSpd, sOmg, a, m,
              1, end, 999, 0, 0, 0, false, false, contact, fullReal60, policy);
            let cost = st.maxRisk + st.sumRisk * 0.024;
            if (st.firstHitT <= h60) {
              cost = 2600 - 34 * st.firstHitT + st.maxRisk * 0.3;
            } else if (st.firstHitT <= end) {
              cost = Math.max(220, 2600 - 24 * st.firstHitT) + st.maxRisk * 0.3;
            } else if (hasRealTail && !realTail60) {
              const tail = evalTail30V2(st.x, st.y, st.ang, st.spd, st.omega, a, m, st.maxRisk, st.sumRisk);
              return { cost: tail.maxRisk + tail.sumRisk * 0.024, firstHitT: 999, maxRisk: tail.maxRisk };
            }
            return { cost, firstHitT: st.firstHitT, maxRisk: st.maxRisk };
          }

          function evalSurvRollout60(a1, m1, sw60, m2, off2) {
            let st;
            if (sw60 > h60) {
              st = evalHeading60HzV2(useGhostSurv, s.x, s.y, s.angle, sSpd, sOmg, a1, m1, 1, h60, 999, 0, 0, 0, survExposed, sUnarmed, contact);
            } else {
              const p1 = evalHeading60HzV2(useGhostSurv, s.x, s.y, s.angle, sSpd, sOmg, a1, m1, 1, sw60, 999, 0, 0, 0, survExposed, sUnarmed, contact);
              if (p1.firstHitT <= h60) st = p1;
              else st = evalHeading60HzV2(useGhostSurv, p1.x, p1.y, p1.ang, p1.spd, p1.omega, norm(a1 + off2), m2, sw60 + 1, h60, p1.firstHitT, p1.maxRisk, p1.sumRisk, p1.nearMax, survExposed, sUnarmed, contact);
            }
            const aTail = sw60 > h60 ? a1 : norm(a1 + off2);
            const mTail = sw60 > h60 ? m1 : m2;
            const cost = scoreSurvivalTail60(st, aTail, mTail);
            return { cost, ...st };
          }

          function scoreSurvivalTail60(st, aTail, mTail) {
            if (st.firstHitT > h60 && hasRealTail) {
              if (realTail60) {
                const tail = evalHeading60HzV2(false, st.x, st.y, st.ang, st.spd, st.omega, aTail, mTail, h60 + 1, N60_TOTAL, 999, st.maxRisk, st.sumRisk, st.nearMax, false, false, false, realTail60);
                st.maxRisk = tail.maxRisk; st.sumRisk = tail.sumRisk;
                if (tail.firstHitT <= N60_TOTAL) {
                  st.firstHitT = tail.firstHitT;
                  return Math.max(220, 2600 - 24 * tail.firstHitT) + st.maxRisk * 0.3 + st.nearMax;
                }
              } else {
                const tail = evalTail30V2(st.x, st.y, st.ang, st.spd, st.omega, aTail, mTail, st.maxRisk, st.sumRisk);
                st.maxRisk = tail.maxRisk; st.sumRisk = tail.sumRisk;
              }
            }
            return scoreSurvState(st);
          }

          let chosenAng = aimAng, chosenMove = baseMove;
          let bestBeamHitT = 999, bestBeamMaxRisk = 0;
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

          const needSurv = hasReal60 || hasRealTail || useGhostSurv;
          if (needSurv) {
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
              if (C.useSwitch2 && (bestBeamHitT <= h60 || bestCost > 20) && hasReal60) {
                const ba = chosenAng;
                const swList = [10, 22, 36];
                for (const sw60 of swList) {
                  for (const mm of [-1, 1]) {
                    const pairList = [[0, 0], [-mm, 0], [mm, 1.57], [mm, -1.57]];
                    for (const a of [s.angle, ba, norm(s.angle - 1.25), norm(s.angle + 1.25)]) {
                      for (const [m2, off2] of pairList) {
                        const res = scorePlan60(a, mm, sw60, m2, off2);
                        if (res.v < bestCost) {
                          bestCost = res.v; chosenAng = a; chosenMove = mm;
                          bestBeamHitT = res.r.firstHitT; bestBeamMaxRisk = res.r.maxRisk;
                        }
                      }
                    }
                  }
                }
                const off2List = [0];
                for (const a of [norm(s.angle + 1.57), norm(s.angle - 1.57), norm(s.angle + 1.02), norm(s.angle - 1.02)]) {
                  for (const m2 of [1, -1]) {
                    for (const off2 of off2List) {
                      const res = scorePlan60(a, 0, 10, m2, off2);
                      if (res.v < bestCost) {
                        bestCost = res.v; chosenAng = a; chosenMove = 0;
                        bestBeamHitT = res.r.firstHitT; bestBeamMaxRisk = res.r.maxRisk;
                      }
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
                    const seg = evalHeading60HzV2(useGhostSurv, s.x, s.y, s.angle, sSpd, sOmg, sd.a, sd.mm, 1, stageBounds[1], 999, 0, 0, 0, survExposed, sUnarmed, contact);
                    all0.push({ ...seg, a0: sd.a, m0: sd.mm, aCur: sd.a, sc: scoreSurvState(seg) });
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
                      const seg = evalHeading60HzV2(useGhostSurv, nd.x, nd.y, nd.ang, nd.spd, nd.omega, aNext, mv, tStart, tEnd, nd.firstHitT, nd.maxRisk, nd.sumRisk, nd.nearMax, survExposed, sUnarmed, contact);
                      const safeC = isLast && hasRealTail ? scoreSurvivalTail60(seg, aNext, mv) : scoreSurvState(seg);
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
              if (bestCost < baseRes.cost) { heldAng = chosenAng; heldMove = chosenMove; heldTick = tick; }
            }
          }

          let multiStageRescue = false;
          let survivalWin = false;
          const pReq7 = C.pReq7 ?? 0.985;
          const dReq7 = C.dReq7 ?? 34;
          const pReq6 = C.pReq6 ?? 0.82;
          const b7PKill = C.b7PKill ?? 0.78;
          const b7FastHit = C.b7FastHit ?? 12;
          const cqbReserveDist = C.cqbReserveDist ?? 185;

          const routeClear = inMinimaxZone
            && !hasDirectLosNow && !exposed && !coverInfo && !sUnarmed && !hasReal60
            && !hasRealTail && !hasGhost60 && chosenAng === navAng && selfCell !== enemyCell;
          const waypointCell = routeClear ? world.cellIdx(goalX, goalY) : -1;
          if (waypointCell !== reverseWaypoint) reverseWaypoint = -1;
          const tryReverseNav = routeClear && (reverseWaypoint === waypointCell || stuckTicks >= 35);
          if (inMinimaxZone) {
            const curSingle = hasReal60 || hasRealTail ? evalFullBullet60(chosenAng, chosenMove) : { firstHitT: 999, maxRisk: 0 };
            multiStageRescue = (hasReal60 && bestBeamHitT > h60 && curSingle.firstHitT <= h60);
            {
              safeRoots.sort((p, q) => {
                const through = N60_TOTAL;
                const ps = p.firstHitT > through ? 0 : 1, qs = q.firstHitT > through ? 0 : 1;
                if (ps !== qs) return ps - qs;
                return p.c - q.c;
              });
              const curMuzD = muzzleDirectHitDistV2(world, s.x, s.y, s.angle, e.x, e.y, e.radius + V2_CFG.bulletRadius - 0.5, 60);
              const curPChk = evalUndodgeableShotV2(world, s.x, s.y, s.angle, s.activeBullets, sCdSteps, e.x, e.y, e.angle, eSpd, true);
              const hasGuaranteedKill = canFireThisTick && curMuzD > 0
                && (curMuzD <= dReq7 || (curPChk >= pReq7 && curMuzD <= 60));
              const mm = solveCoupledMinimaxV3({
                projectedTicks: N60_TOTAL,
                world, s, sSpd, sOmg, e, eSpd, eOmg,
                real60, opp60, hasReal60, hasRealTail, hasOpp60, aimAng,
                observedRounds: state.bullets,
                safeRoots: safeRoots.slice(0, 14), bankInfo, enemyBankLanes, coverInfo, hasGuaranteedKill,
                sCdSteps, eCdSteps,
                myActiveBullets: s.activeBullets,
                enemyActiveBullets: enemyBulCnt,
                minMyBulRem: minSelfBulRem,
                eShotReady60: Math.max(1, enemyLastShotTick + 1 + PINCER_DELAY60 - tick),
                eReloadRem: enemyEmpty ? minEnemyBulRem : 0,
                sSlotReady60: proj.sSlotReady60,
                eSlotReady60: proj.eSlotReady60,
                eSecondSlotReady60: proj.eSecondSlotReady60,
                time: state.time, staleTicks, stuckTicks, tryReverseNav, tier: C, evalFullBullet60,
              });
              reverseWaypoint = mm.safeReverseNav ? waypointCell : -1;

              if (mm.survivalWin) {
                survivalWin = true;
                chosenAng = mm.ang;
                chosenMove = mm.move;
              } else if (mm.firstHitT > N60_TOTAL || mm.firstHitT >= Math.max(curSingle.firstHitT, bestBeamHitT)) {
                chosenAng = mm.ang;
                chosenMove = mm.move;
                multiStageRescue = false;
                if (mm.isMultiStage && hasReal60) {
                  const straightHit = evalFullBullet60(mm.ang, mm.move).firstHitT;
                  multiStageRescue = straightHit <= h60 && straightHit < mm.firstHitT;
                }
              }
            }
          }

          let vetoTriggered = false;
          if (hasReal60 && !survivalWin) {
            const cur60 = evalHeading60HzV2(false, s.x, s.y, s.angle, sSpd, sOmg, chosenAng, chosenMove, 1, h60, 999, 0, 0, 0, false, false, contact);
            const needVeto = multiStageRescue ? (cur60.firstHitT <= 4) : (cur60.firstHitT <= h60);
            if (needVeto) {
              vetoTriggered = true;
              multiStageRescue = false;
              const scoreSafeTie = (r60, ra, rm) => {
                let sc = -r60.maxRisk * 1.4 - Math.abs(angleDiff(ra, chosenAng)) * 4.0;
                if (hasRealTail) {
                  const tl = evalTail30V2(r60.x, r60.y, r60.ang, r60.spd, r60.omega, ra, rm, r60.maxRisk, r60.sumRisk);
                  sc -= Math.max(0, tl.maxRisk - r60.maxRisk) * 1.8;
                }
                if (live && !enemyEmpty) {
                  const dx = r60.x - e.x, dy = r60.y - e.y, d = Math.hypot(dx, dy);
                  if (d < 290) {
                    const hasL = world.los(e.x, e.y, r60.x, r60.y, V2_CFG.bulletRadius);
                    if (hasL) {
                      const eErr = Math.abs(angleDiff(e.angle, Math.atan2(dy, dx)));
                      if (eErr < 0.34 && d < 265) sc -= (sUnarmed ? 72 : 36);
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
                }
                return sc;
              };
              const res = runFinalSafetyVetoShared({
                cur60, s, h60, chosenAng, chosenMove, coverInfo,
                emPlans: [[0, 8, 1], [0, 8, -1], [1, 10, -1], [-1, 10, 1], [1, 10, 0], [-1, 10, 0]],
                evalSingle: (ra, rm) => evalHeading60HzV2(false, s.x, s.y, s.angle, sSpd, sOmg, ra, rm, 1, h60, 999, 0, 0, 0, false, false, contact),
                evalSeg2: (ea1, m1, sw, m2) => {
                  const p1 = evalHeading60HzV2(false, s.x, s.y, s.angle, sSpd, sOmg, ea1, m1, 1, sw, 999, 0, 0, 0, false, false, contact);
                  return p1.firstHitT <= h60 ? p1 : evalHeading60HzV2(false, p1.x, p1.y, p1.ang, p1.spd, p1.omega, ea1, m2, sw + 1, h60, p1.firstHitT, p1.maxRisk, p1.sumRisk, p1.nearMax, false, false, contact);
                },
                scoreSafeTie,
              });
              chosenAng = res.chosenAng;
              chosenMove = res.chosenMove;
            }
          }

          let turnCmd = v2HeadingTurnCmd(s.angle, sOmg, chosenAng);
          const stepPoseV2 = (tCmd) => {
            const st = { x: s.x, y: s.y, ang: s.angle, spd: sSpd, omega: sOmg };
            stepV2Tank60(world, st, chosenMove, tCmd);
            return st;
          };
          const stNext = stepPoseV2(turnCmd);
          let selfVeto = false;

          function evalFireAt(stShot, checkChosenFollow = false) {
            if (s.activeBullets >= V2_CFG.maxActiveBullets) return false;
            const x = stShot.x, y = stShot.y, ang = stShot.ang;
            const ab = s.activeBullets;
            const ammoDeficit = (enemyBulCnt - ab) <= -2;
            const enemyWellArmed = enemyBulCnt <= 4;
            const cqbArmed = !enemyEmpty && distE < cqbReserveDist;

            const pCheckmate = evalUndodgeableShotV2(world, x, y, ang, ab, 0, e.x, e.y, e.angle, eSpd, true);
            const muzHitD = muzzleDirectHitDistV2(world, x, y, ang, e.x, e.y, e.radius + V2_CFG.bulletRadius - 0.5, 220);
            let detCache = null;
            const getDet = () => detCache || (detCache = evalShotDetailed(x, y, ang));
            let wantFire = false;

            if (ab >= 7) {
              if (muzHitD > 0 && muzHitD <= dReq7) {
                wantFire = true;
              } else if (pCheckmate >= pReq7 && muzHitD > 0 && muzHitD <= 64) {
                const det = getDet();
                if (det.pKill >= 0.85 || det.fracKilled >= 0.85) wantFire = true;
              } else {
                const det = getDet();
                if (det.sc > 0 && det.fracKilled >= 0.99 && det.fastHit <= 12) {
                  wantFire = true;
                } else if (enemyEmpty && minEnemyBulRem >= 1.8 && det.sc > 0 && det.pKill >= 0.88 && det.fastHit <= 10) {
                  wantFire = true;
                }
              }
            } else if (ab === 6) {
              const pReq = (ammoDeficit || cqbArmed) ? Math.min(0.92, pReq6 + 0.06) : pReq6;
              const dReq = cqbArmed ? 52 : (enemyWellArmed ? 58 : (ammoDeficit ? 60 : 72));
              if (pCheckmate >= pReq || (muzHitD > 0 && muzHitD <= dReq)) {
                wantFire = true;
              } else {
                const det = getDet();
                if (det.sc > 0) {
                  if (enemyEmpty) {
                    wantFire = det.fastHit <= 18 && (det.pKill >= 0.62 || det.fracKilled >= 0.62);
                  } else {
                    const reqPK = (ammoDeficit || cqbArmed) ? Math.min(0.86, b7PKill + 0.06) : b7PKill;
                    wantFire = (det.fracKilled >= 0.92 && det.fastHit <= 20)
                      || (det.pKill >= reqPK && det.fracKilled >= 0.70 && det.fastHit <= 16)
                      || (!ammoDeficit && !cqbArmed && det.fastHit <= b7FastHit && det.pKill >= 0.60 && det.minimaxClear <= 12);
                  }
                }
              }
            } else {
              const isMidMag = ab >= 4;
              const pReq = isMidMag ? (cqbArmed ? 0.62 : 0.54) : (ab >= 2 && cqbArmed ? 0.50 : 0.44);
              const dReq = isMidMag ? (cqbArmed ? 92 : 108) : (ab >= 2 ? 128 : 160);
              if (pCheckmate >= pReq) {
                wantFire = true;
              } else if (muzHitD > 0 && muzHitD <= dReq) {
                if (muzHitD <= 78) {
                  wantFire = true;
                } else {
                  const det = getDet();
                  if (det.pKill >= 0.14 || det.fracKilled >= 0.15 || det.minimaxClear <= 18) wantFire = true;
                }
              }
              if (!wantFire) {
                const det = getDet();
                if (det.sc > 0) {
                  if ((det.fracKilled >= 0.92 && det.fastHit <= 28) || (det.minimaxClear <= 6.0 && det.fracKilled >= 0.60 && det.fastHit <= 22)) {
                    wantFire = true;
                  }
                  if (!wantFire) {
                    const lateFlush = (state.time > endgameRampT + 3 || staleP > 0.25) && ab <= 3 && !hasDirectLosNow;
                    const thresh = ab >= 5 ? 74 : ab >= 3 ? 52 : (lateFlush ? 34 : 38);
                    wantFire = det.sc > thresh;
                  }
                }
              }
            }
            if (!wantFire) return false;
            if (!verifyShotSelfSafe60V2(stShot, chosenMove, ang, contact, selfSafeTicks, e, state.bullets)
              || (checkChosenFollow && Math.abs(angleDiff(ang, chosenAng)) > 0.025
                && !verifyShotSelfSafe60V2(stShot, chosenMove, chosenAng, contact, selfSafeTicks, e, state.bullets))) {
              selfVeto = true;
              return false;
            }
            return true;
          }

          const directAim = true
            && live && !contact && !hasReal60 && !hasRealTail && !multiStageRescue && !vetoTriggered
            && Math.abs(angleDiff(chosenAng, directAng)) < Math.atan2(e.radius, distE)
            && (hasDirectLosNow || muzzleDirectHitDistV2(world, stNext.x, stNext.y, directAng,
              e.x, e.y, e.radius + V2_CFG.bulletRadius, distE) > 0);
          if (directAim && (!stationaryVetoTicks || Math.hypot(s.x - vetoSelfX, s.y - vetoSelfY) > s.radius / 2
            || Math.hypot(e.x - vetoEnemyX, e.y - vetoEnemyY) > e.radius / 2)) {
            stationaryVetoTicks = 0;
            vetoSelfX = s.x; vetoSelfY = s.y; vetoEnemyX = e.x; vetoEnemyY = e.y;
          }
          if (!directAim || eMuzPeek || !stationaryVetoTicks) stalledBankAim = null;
          let shoot = false;
          if (live && canFireThisTick && !survivalWin) {
            shoot = evalFireAt(stNext, false);
            if (!shoot && !multiStageRescue && !vetoTriggered && s.activeBullets < V2_CFG.maxActiveBullets) {
              const minNextOmg = Math.max(-V2_CFG.turnSpeed, sOmg - MAX_DO);
              const maxNextOmg = Math.min(V2_CFG.turnSpeed, sOmg + MAX_DO);
              const baseBul = hasReal60 || hasRealTail ? evalFullBullet60(chosenAng, chosenMove) : { firstHitT: 999, maxRisk: 0 };
              const tL = clamp(Math.round((distE - 20) / (V2_CFG.bulletSpeed * DT)), 1, h60 - 2);
              const leadA = Math.atan2(ep60y[tL] - s.y, ep60x[tL] - s.x);
              const snapTargets = [];
              if (hasLocked) snapTargets.push(lockedAim);
              snapTargets.push(directAng, leadA);

              for (let si = 0; si < snapTargets.length; si++) {
                const ta = snapTargets[si];
                if (!Number.isFinite(ta)) continue;
                const reqOmg = angleDiff(s.angle, ta) / DT;
                if (reqOmg < minNextOmg - 1e-4 || reqOmg > maxNextOmg + 1e-4) continue;
                if (Math.abs(angleDiff(ta, stNext.ang)) < 0.004) continue;
                if (hasReal60 || hasRealTail) {
                  const s60 = evalFullBullet60(ta, chosenMove);
                  if (s60.firstHitT <= h60 || s60.maxRisk > Math.max(14, baseBul.maxRisk + 4)) continue;
                }
                const snapCmd = clamp(reqOmg / V2_CFG.turnSpeed, -1, 1);
                const stSnap = stepPoseV2(snapCmd);
                if (evalFireAt(stSnap, true)) {
                  turnCmd = snapCmd;
                  shoot = true;
                  break;
                }
              }
            }
            if (!shoot && stationaryVetoTicks >= 35 && directAim && (selfVeto || stalledBankAim !== null)) {
              const edge = Math.asin(Math.min(1, (e.radius + V2_CFG.bulletRadius) / distE));
              const aimProbes = [-0.75, 0.75, -0.5, 0.5, -0.95, 0.95].map(frac => directAng + edge * frac);
              if (stalledBankCandidates) {
                aimProbes.push(...stalledBankCandidates);
                if (C.fineSteps > 0) {
                  const offset = (1 + Math.floor(tick / C.fineSteps) % C.fineSteps) * 0.0055;
                  for (const a of stalledBankCandidates) aimProbes.push(a - offset, a + offset);
                }
              }
              if (stalledBankAim !== null) aimProbes.unshift(stalledBankAim);
              stalledBankAim = null;
              for (const aim of aimProbes) {
                const probe = { ...stNext, ang: aim };
                if (!evalFireAt(probe, true)) continue;
                if (Math.abs(angleDiff(aim, directAng)) > edge) stalledBankAim = aim;
                turnCmd = v2HeadingTurnCmd(s.angle, sOmg, aim);
                shoot = evalFireAt(stepPoseV2(turnCmd), true);
                break;
              }
            }
          }
          if (concealedRoute && !finishWaypoint) {
            if (Math.abs(distE - C.mmDist) > 2 * V2_CFG.forwardSpeed * DT) {
              advancedOutside = reversedInside = false;
            } else if (outsideRange) {
              advancedOutside = chosenMove === 1;
              reversedInside = false;
            } else if (advancedOutside && chosenMove === -1) {
              reversedInside = true;
            }
          }
          if (shoot) noShotTicks = 0;
          stationaryVetoTicks = directAim && (selfVeto || stalledBankAim !== null) && !shoot ? stationaryVetoTicks + 1 : 0;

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
