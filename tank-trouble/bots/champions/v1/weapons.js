// V1 Offensive Physics: 17-Escape 60Hz Checkmate, 10-Tick 2-Shot Pincer, Zero-SK Verifier,
// Exact-Barrel Ammo Lock & Special Weapons (Laser / Gatling / Frag).

import {
  PI, TWO_PI, HALF_PI, V1_CFG, DT, TURN60, FWD60, REV60, BUL_SPD60,
  clamp, norm, angleDiff, segmentD2, forecastBulletExact, bulletRisk60, muzzleDirectHitDist,
} from './phys60.js';
import { findCoverTarget } from './geom_bfs.js';
import { unavoidableDirectImpact } from '../shared/exact_world.js';

export const ESC_H60 = 60;
export const ESC_STRIDE = ESC_H60 + 1;
export const NUM_ESC = 17;
export const PINCER_DELAY60 = 10;
export const PINCER_MAX_TURN = PINCER_DELAY60 * TURN60;

export function createOffenseWorkspace() {
  return {
    escX: new Float64Array(NUM_ESC * ESC_STRIDE),
    escY: new Float64Array(NUM_ESC * ESC_STRIDE),
    escAlive: new Uint8Array(NUM_ESC),
    escProb: new Float64Array(NUM_ESC),
    escCost: new Float64Array(NUM_ESC),
    escIsCover: new Uint8Array(NUM_ESC),
    escClear: new Float64Array(NUM_ESC),
    bx1: new Float64Array(64),
    by1: new Float64Array(64),
    bdx: new Float64Array(64),
    bdy: new Float64Array(64),
    binv: new Float64Array(64),
  };
}

export function evalUndodgeableShot(world, ax, ay, aAng, aBullets, aCdSteps, bx, by, bAng, bVx = 0, bVy = 0, exactBarrel = false) {
  if (aBullets >= V1_CFG.maxActiveBullets || aCdSteps > 0) return 0;
  const dx = bx - ax, dy = by - ay;
  const d2 = dx * dx + dy * dy;
  if (d2 > 215 * 215) return 0;
  const d = Math.sqrt(d2);
  if (d < 1e-3) return 1.0;

  let hitDist = muzzleDirectHitDist(world, ax, ay, aAng, bx, by);
  let aimErr = 0;
  let shotA = aAng;
  if (hitDist < 0) {
    if (exactBarrel) return 0;
    shotA = Math.atan2(dy, dx);
    aimErr = Math.abs(angleDiff(aAng, shotA));
    if (aimErr > 0.17) return 0;
    hitDist = muzzleDirectHitDist(world, ax, ay, shotA, bx, by);
    if (hitDist < 0) return 0;
  }

  const vClosing = clamp(-(bVx * dx + bVy * dy) / d, -95, 135);
  const vRel = Math.max(150, V1_CFG.bulletSpeed + vClosing * 0.85);
  const tFly = Math.max(0.01, hitDist / vRel);

  const offPerp = Math.min(
    Math.abs(angleDiff(bAng, shotA + HALF_PI)),
    Math.abs(angleDiff(bAng, shotA - HALF_PI)),
  );
  const alpha0 = Math.max(0, HALF_PI - offPerp);
  const midAlpha = Math.min(HALF_PI, alpha0 + 1.65 * tFly);
  const maxPerpTravel = Math.sin(midAlpha) * V1_CFG.forwardSpeed * tFly;
  const aimPen = aimErr > 0.055 ? (aimErr - 0.055) * 42 : 0;
  const effTravel = maxPerpTravel + aimPen;

  if (effTravel <= 15.6) return 1.0;
  if (effTravel >= 26.5) return 0.0;
  return (26.5 - effTravel) / 10.9;
}

export function buildEnemyEscapes60Hz(ws, world, s, e, evx, evy, ep60x, ep60y, opp60, hasOpp60, h60) {
  const toSelfA = Math.atan2(s.y - e.y, s.x - e.x);
  const distE = Math.hypot(e.x - s.x, e.y - s.y);
  const enemyCover = distE < 380 ? findCoverTarget(world, e.x, e.y, s.x, s.y) : null;
  const covAng = enemyCover ? enemyCover.ang : norm(toSelfA + PI);
  const covBreaks = !!(enemyCover && enemyCover.breaksLos);

  const moves = [
    0, 0, -1, 1, 1, -1,
    1, 1, -1, -1,
    1, 1, -1, -1,
    1, -1, 1,
  ];
  const targets = [
    e.angle, e.angle, e.angle, e.angle,
    covAng, norm(covAng + PI),
    norm(toSelfA + HALF_PI), norm(toSelfA - HALF_PI),
    norm(toSelfA + HALF_PI), norm(toSelfA - HALF_PI),
    norm(toSelfA + 0.78), norm(toSelfA - 0.78),
    norm(toSelfA + 0.78), norm(toSelfA - 0.78),
    norm(toSelfA + PI), toSelfA, toSelfA,
  ];
  const priors = [
    -3.5, 0.0, -2.0, -1.0,
    covBreaks ? -4.5 : -0.5, covBreaks ? -4.5 : -0.5,
    -2.5, -2.5, -2.0, -2.0,
    -1.5, -1.5, -1.5, -1.5,
    -1.5, -2.5, 4.0,
  ];

  const { escX, escY, escAlive, escProb, escCost, escIsCover } = ws;
  let minAliveC = 1e9;
  let minAllC = 1e9;
  let survCnt = 0;

  for (let oi = 0; oi < NUM_ESC; oi++) {
    const base = oi * ESC_STRIDE;
    escX[base] = e.x;
    escY[base] = e.y;
    escIsCover[oi] = (covBreaks && (oi === 4 || oi === 5)) ? 1 : 0;

    let px = e.x, py = e.y, pa = e.angle;
    let alive = 1, maxR = 0, sumR = 0;
    const mv = moves[oi];
    const tgt = targets[oi];
    const sp60 = mv === 1 ? FWD60 : mv === -1 ? REV60 : 0;

    if (oi === 0) {
      const copyEnd = Math.min(ESC_H60, h60);
      for (let t = 1; t <= copyEnd; t++) {
        px = ep60x[t]; py = ep60y[t];
        escX[base + t] = px; escY[base + t] = py;
        if (hasOpp60 && alive && opp60[t].length > 0) {
          const r = bulletRisk60(opp60[t], px, py, false);
          if (r < 0) alive = 0;
          else {
            const dr = r / (1 + t * 0.03);
            if (dr > maxR) maxR = dr;
            sumR += dr;
          }
        }
      }
      for (let t = copyEnd + 1; t <= ESC_H60; t++) {
        world.resolve(px + evx * DT, py + evy * DT, e.radius);
        px = world.x; py = world.y;
        escX[base + t] = px; escY[base + t] = py;
      }
    } else if (oi === 1) {
      for (let t = 1; t <= ESC_H60; t++) {
        escX[base + t] = px; escY[base + t] = py;
        if (hasOpp60 && alive && t <= h60 && opp60[t].length > 0) {
          const r = bulletRisk60(opp60[t], px, py, false);
          if (r < 0) alive = 0;
          else {
            const dr = r / (1 + t * 0.03);
            if (dr > maxR) maxR = dr;
            sumR += dr;
          }
        }
      }
    } else {
      for (let t = 1; t <= ESC_H60; t++) {
        const da = clamp(angleDiff(pa, tgt), -TURN60, TURN60);
        pa = norm(pa + da);
        if (sp60 !== 0) {
          world.resolve(px + Math.cos(pa) * sp60, py + Math.sin(pa) * sp60, e.radius);
          px = world.x; py = world.y;
        }
        escX[base + t] = px; escY[base + t] = py;
        if (hasOpp60 && alive && t <= h60 && opp60[t].length > 0) {
          const r = bulletRisk60(opp60[t], px, py, false);
          if (r < 0) alive = 0;
          else {
            const dr = r / (1 + t * 0.03);
            if (dr > maxR) maxR = dr;
            sumR += dr;
          }
        }
      }
    }

    escAlive[oi] = alive;
    const c = (alive ? maxR + sumR * 0.025 : 450) + priors[oi];
    escCost[oi] = c;
    if (c < minAllC) minAllC = c;
    if (alive) {
      survCnt++;
      if (c < minAliveC) minAliveC = c;
    }
  }

  let sw = 0;
  if (survCnt > 0) {
    for (let oi = 0; oi < NUM_ESC; oi++) {
      const w = escAlive[oi] ? Math.exp(-Math.min(18, (escCost[oi] - minAliveC) / 14.0)) : 0;
      escProb[oi] = w; sw += w;
    }
  } else {
    for (let oi = 0; oi < NUM_ESC; oi++) {
      const w = Math.exp(-Math.min(18, (escCost[oi] - minAllC) / 16.0));
      escProb[oi] = w; sw += w;
    }
  }
  const invSw = 1 / Math.max(1e-9, sw);
  for (let oi = 0; oi < NUM_ESC; oi++) escProb[oi] *= invSw;

  let tLead60 = clamp(Math.round((distE - 20) / BUL_SPD60), 1, ESC_H60 - 2);
  for (let it = 0; it < 2; it++) {
    const lx = escX[tLead60] - s.x;
    const ly = escY[tLead60] - s.y;
    tLead60 = clamp(Math.round((Math.hypot(lx, ly) - 20) / BUL_SPD60), 1, ESC_H60 - 2);
  }

  const lastLosAngles = [];
  const coverPocketPts = [];
  const bRad = V1_CFG.bulletRadius;
  const hasLosNow = distE < 360 && world.los(s.x, s.y, e.x, e.y, bRad);

  if (hasLosNow && distE < 290) {
    const checkList = covBreaks ? [0, 4, 5] : [0];
    for (let ci = 0; ci < checkList.length; ci++) {
      const oi = checkList[ci];
      if (survCnt > 0 && !escAlive[oi]) continue;
      const base = oi * ESC_STRIDE;
      const x12 = escX[base + 12], y12 = escY[base + 12];
      if (!world.los(s.x, s.y, x12, y12, bRad)) {
        let tLast = 1;
        for (let t = 11; t >= 1; t--) {
          if (world.los(s.x, s.y, escX[base + t], escY[base + t], bRad)) {
            tLast = t;
            break;
          }
        }
        const lx = escX[base + tLast], ly = escY[base + tLast];
        const aLast = Math.atan2(ly - s.y, lx - s.x);
        if (!lastLosAngles.some((x) => Math.abs(angleDiff(x, aLast)) < 0.03)) {
          lastLosAngles.push(aLast);
        }
        if (coverPocketPts.length < 2) {
          coverPocketPts.push({ x: escX[base + 18], y: escY[base + 18] });
        }
      }
    }
  } else if (covBreaks && distE < 320) {
    const oiPref = (survCnt === 0 || escAlive[5]) ? 5 : 4;
    const base = oiPref * ESC_STRIDE;
    coverPocketPts.push({ x: escX[base + 18], y: escY[base + 18] });
  }
  if (covBreaks && coverPocketPts.length === 0 && distE < 290) {
    const base = 5 * ESC_STRIDE;
    const cx = escX[base + 20], cy = escY[base + 20];
    if (!world.los(s.x, s.y, cx, cy, bRad)) {
      coverPocketPts.push({ x: cx, y: cy });
    }
  }

  return {
    nSurvBefore: Math.max(1, survCnt), rawSurvCnt: survCnt,
    enemyCover, covBreaks, tLead60, lastLosAngles, coverPocketPts,
  };
}

export function evalShotCheckmate(ws, world, s, e, escInfo, px, py, ang, ep60x, ep60y) {
  const muz = world.muzzle(px, py, ang);
  const bf = forecastBulletExact(
    world, muz.x, muz.y,
    Math.cos(ang) * V1_CFG.bulletSpeed, Math.sin(ang) * V1_CFG.bulletSpeed,
    V1_CFG.bulletRadius, 0, 1.05, s.id, s.id, ESC_H60, 0, 0,
  );
  const bn = bf.n;
  const { bx1, by1, bdx, bdy, binv, escX, escY, escAlive, escProb, escIsCover, escClear } = ws;

  let selfUnsafe = 9999;
  const selfR = s.radius + V1_CFG.bulletRadius + 4.9;
  const selfR2 = selfR * selfR;

  for (let t = 0; t < bn; t++) {
    const ax = bf.x1[t], ay = bf.y1[t];
    const dx = bf.x2[t] - ax, dy = bf.y2[t] - ay;
    const len2 = dx * dx + dy * dy;
    const inv = len2 > 1e-10 ? 1 / len2 : 0;
    bx1[t] = ax; by1[t] = ay; bdx[t] = dx; bdy[t] = dy; binv[t] = inv;
    if (selfUnsafe === 9999 && bf.active[t]) {
      if (Math.abs(px - ax) <= 28 && Math.abs(py - ay) <= 28) {
        if (segmentD2(px, py, ax, ay, dx, dy, inv) <= selfR2) selfUnsafe = t + 1;
      }
    }
  }

  const hitR = e.radius + V1_CFG.bulletRadius - 0.6;
  const hitR2 = hitR * hitR;
  let hitLeadT = -1, hitHalfT = -1, hitCurT = -1, fastHit = 999, hitB = 5;

  for (let t = 0; t < bn; t++) {
    const ax = bx1[t], ay = by1[t], dx = bdx[t], dy = bdy[t], inv = binv[t];
    const t1 = t + 1;
    const tx = escX[t1], ty = escY[t1];
    if (hitLeadT < 0 && Math.abs(tx - ax) <= 26 && Math.abs(ty - ay) <= 26) {
      if (segmentD2(tx, ty, ax, ay, dx, dy, inv) <= hitR2) {
        hitLeadT = t1;
        if (t1 < fastHit) { fastHit = t1; hitB = bf.bounces[t]; }
      }
    }
    const th = t1 >> 1;
    const hx = escX[th], hy = escY[th];
    if (hitHalfT < 0 && Math.abs(hx - ax) <= 26 && Math.abs(hy - ay) <= 26) {
      if (segmentD2(hx, hy, ax, ay, dx, dy, inv) <= hitR2) {
        hitHalfT = t1;
        if (t1 < fastHit) { fastHit = t1; hitB = bf.bounces[t]; }
      }
    }
    if (hitCurT < 0 && Math.abs(e.x - ax) <= 26 && Math.abs(e.y - ay) <= 26) {
      if (segmentD2(e.x, e.y, ax, ay, dx, dy, inv) <= hitR2) {
        hitCurT = t1;
        if (t1 < fastHit) { fastHit = t1; hitB = bf.bounces[t]; }
      }
    }
  }

  const checkAll = escInfo.rawSurvCnt === 0;
  let pKill = 0, hitEscCnt = 0, hitMask = 0, hitCoverEsc = false;
  let minimaxClear = 0, bestClearOi = -1;

  for (let oi = 0; oi < NUM_ESC; oi++) {
    if (!checkAll && !escAlive[oi]) {
      escClear[oi] = -1;
      continue;
    }
    const base = oi * ESC_STRIDE;
    let minD2 = 1e9;
    let killed = false;
    for (let t = 0; t < bn; t++) {
      const idx = base + t + 1;
      const ex = escX[idx], ey = escY[idx];
      const ax = bx1[t], ay = by1[t];
      if (Math.abs(ex - ax) > 46 || Math.abs(ey - ay) > 46) continue;
      const d2 = segmentD2(ex, ey, ax, ay, bdx[t], bdy[t], binv[t]);
      if (d2 <= hitR2) {
        killed = true;
        hitMask |= (1 << oi);
        pKill += escProb[oi];
        hitEscCnt++;
        if (escIsCover[oi]) hitCoverEsc = true;
        if (t + 1 < fastHit) { fastHit = t + 1; hitB = bf.bounces[t]; }
        break;
      }
      if (d2 < minD2) minD2 = d2;
    }
    if (killed) {
      escClear[oi] = 0;
    } else {
      const clear = minD2 < 1e8 ? Math.max(0, Math.sqrt(minD2) - hitR) : 40;
      escClear[oi] = clear;
      if (clear > minimaxClear) {
        minimaxClear = clear;
        bestClearOi = oi;
      }
    }
  }

  if (fastHit === 999 || (selfUnsafe < fastHit && selfUnsafe < 44)) {
    return {
      sc: -1, pKill: 0, fracKilled: 0, minimaxClear: 40, survLeft: escInfo.nSurvBefore,
      fastHit: 999, hitB: 5, hitEscCnt: 0, hitMask: 0, hitCoverEsc: false, selfUnsafe, bestClearOi: -1,
    };
  }

  const nSurv = escInfo.nSurvBefore;
  const fracKilled = hitEscCnt / nSurv;
  const survLeft = Math.max(0, nSurv - hitEscCnt);
  if (survLeft === 0) minimaxClear = 0;

  let sc = 96 - fastHit * 1.65 - hitB * 7.5 + pKill * 44 + fracKilled * 42;
  if (survLeft === 0 && escInfo.rawSurvCnt > 0) {
    sc += 58;
  } else {
    const squeeze = clamp((22 - minimaxClear) / 22, 0, 1);
    sc += squeeze * squeeze * 36;
    if (minimaxClear > 24 && fracKilled < 0.30 && fastHit > 16) sc -= 18;
  }
  if (s.activeBullets >= 1 && s.activeBullets <= 3 && nSurv <= 11 && hitEscCnt > 0) {
    sc += fracKilled * 32;
  }
  if (hitCoverEsc) sc += 14;
  if (hitLeadT > 0) sc += 14;
  if (hitHalfT > 0) sc += 8;
  if (hitCurT > 0) sc += 6;
  if (selfUnsafe < 36) sc -= 80;
  else if (selfUnsafe < 58) sc -= 18;

  const clearArr = (survLeft >= 1 && survLeft <= 8) ? Float64Array.from(escClear) : null;
  return {
    sc, pKill, fracKilled, minimaxClear, survLeft,
    fastHit, hitB, hitEscCnt, hitMask, hitCoverEsc, selfUnsafe, bestClearOi, clearArr,
  };
}
export { evalShotCheckmate as evalShotCheckmate60 };

export function evalPincer(ws, world, s, e, escInfo, bankInfo, px, py, a1, d1, maxA2 = 5) {
  const emptyRes = {
    combFrac: d1.fracKilled, gainFrac: 0, pincerProb: d1.pKill,
    pincerGain: 0, combMinimaxClear: d1.minimaxClear, followAim: a1,
  };
  if (
    s.activeBullets > 2 || d1.sc <= 0 || d1.fastHit > 44
    || d1.survLeft < 1 || d1.survLeft > 8
    || (d1.fracKilled < 0.35 && d1.pKill < 0.28)
    || d1.fracKilled >= 0.99
  ) {
    return emptyRes;
  }

  const { escX, escY, escAlive, escProb, escIsCover, bx1, by1, bdx, bdy, binv } = ws;
  const checkAll = escInfo.rawSurvCnt === 0;
  const survList = [];
  let survProb = 0, topProb = -1, topOi = -1;
  let coverSurvOi = -1;

  for (let oi = 0; oi < NUM_ESC; oi++) {
    if ((!checkAll && !escAlive[oi]) || (d1.hitMask & (1 << oi))) continue;
    survList.push(oi);
    survProb += escProb[oi];
    if (escProb[oi] > topProb) { topProb = escProb[oi]; topOi = oi; }
    if (escIsCover[oi] && coverSurvOi < 0) coverSurvOi = oi;
  }
  if (survList.length === 0 || topOi < 0 || survProb < 0.10) return emptyRes;

  const distE = Math.hypot(e.x - px, e.y - py);
  const t2Base = clamp(PINCER_DELAY60 + Math.round((distE - 20) / BUL_SPD60), PINCER_DELAY60 + 4, ESC_H60 - 2);
  const t2Late = clamp(t2Base + 7, PINCER_DELAY60 + 6, ESC_H60);

  const leadEsc2 = (oi, extraT = 0) => {
    const base = oi * ESC_STRIDE;
    let t = clamp(t2Base + extraT, PINCER_DELAY60 + 2, ESC_H60);
    for (let it = 0; it < 2; it++) {
      const d = Math.hypot(escX[base + t] - px, escY[base + t] - py);
      t = clamp(PINCER_DELAY60 + Math.round((d - 20) / BUL_SPD60) + extraT, PINCER_DELAY60 + 2, ESC_H60);
    }
    return Math.atan2(escY[base + t] - py, escX[base + t] - px);
  };

  let meanX = 0, meanY = 0;
  for (let si = 0; si < survList.length; si++) {
    const oi = survList[si];
    const idx = oi * ESC_STRIDE + t2Base;
    meanX += escX[idx] * escProb[oi];
    meanY += escY[idx] * escProb[oi];
  }
  meanX /= survProb;
  meanY /= survProb;
  const meanA2 = Math.atan2(meanY - py, meanX - px);

  const rawA2 = [];
  if (d1.bestClearOi >= 0 && !(d1.hitMask & (1 << d1.bestClearOi))) {
    rawA2.push(leadEsc2(d1.bestClearOi, 0), leadEsc2(d1.bestClearOi, 5));
  }
  rawA2.push(leadEsc2(topOi, 0), meanA2, norm(meanA2 + 0.09), norm(meanA2 - 0.09), leadEsc2(topOi, 6));
  if (coverSurvOi >= 0) {
    const idx = coverSurvOi * ESC_STRIDE + t2Late;
    const cx = escX[idx], cy = escY[idx];
    for (let i = 0; i < world.facesX.length; i++) {
      const f = world.facesX[i];
      if ((px - f) * (cx - f) > 0 && Math.abs(px - f) + Math.abs(cx - f) <= 360) {
        const ba = Math.atan2(cy - py, 2 * f - cx - px);
        if (Math.abs(angleDiff(a1, ba)) <= PINCER_MAX_TURN) rawA2.push(ba);
      }
    }
    for (let i = 0; i < world.facesY.length; i++) {
      const f = world.facesY[i];
      if ((py - f) * (cy - f) > 0 && Math.abs(py - f) + Math.abs(cy - f) <= 360) {
        const ba = Math.atan2(2 * f - cy - py, cx - px);
        if (Math.abs(angleDiff(a1, ba)) <= PINCER_MAX_TURN) rawA2.push(ba);
      }
    }
  }
  if (bankInfo && bankInfo.bestPocket && Math.abs(angleDiff(a1, bankInfo.bestPocket.ang)) <= PINCER_MAX_TURN) {
    rawA2.push(bankInfo.bestPocket.ang);
  }

  const a2List = [];
  for (let i = 0; i < rawA2.length && a2List.length < maxA2; i++) {
    const a2 = norm(rawA2[i]);
    if (Math.abs(angleDiff(a1, a2)) > PINCER_MAX_TURN) continue;
    if (a2List.some((x) => Math.abs(angleDiff(x, a2)) < 0.03)) continue;
    a2List.push(a2);
  }
  if (!a2List.length) return emptyRes;

  const hitR = e.radius + V1_CFG.bulletRadius - 0.6;
  const hitR2 = hitR * hitR;
  const selfR = s.radius + V1_CFG.bulletRadius + 4.7;
  const selfR2 = selfR * selfR;
  const nSurv = escInfo.nSurvBefore;

  let bestScore = -1;
  let bestRes = emptyRes;

  for (let ci = 0; ci < a2List.length; ci++) {
    const a2 = a2List[ci];
    const muz2 = world.muzzle(px, py, a2);
    const bf2 = forecastBulletExact(
      world, muz2.x, muz2.y,
      Math.cos(a2) * V1_CFG.bulletSpeed, Math.sin(a2) * V1_CFG.bulletSpeed,
      V1_CFG.bulletRadius, 0, 0.95, s.id, s.id, ESC_H60, PINCER_DELAY60, 0,
    );
    if (bf2.n > PINCER_DELAY60 + 1 && (bf2.bounces[PINCER_DELAY60] > 0 || bf2.bounces[PINCER_DELAY60 + 1] > 0)) continue;

    let unsafe = false;
    const safeEnd = Math.min(bf2.n, PINCER_DELAY60 + 34);
    for (let t = PINCER_DELAY60; t < bf2.n; t++) {
      const ax = bf2.x1[t], ay = bf2.y1[t];
      const dx = bf2.x2[t] - ax, dy = bf2.y2[t] - ay;
      const len2 = dx * dx + dy * dy;
      const inv = len2 > 1e-10 ? 1 / len2 : 0;
      bx1[t] = ax; by1[t] = ay; bdx[t] = dx; bdy[t] = dy; binv[t] = inv;
      if (t < safeEnd && bf2.active[t] && Math.abs(px - ax) <= 28 && Math.abs(py - ay) <= 28) {
        if (segmentD2(px, py, ax, ay, dx, dy, inv) <= selfR2) {
          unsafe = true;
          break;
        }
      }
    }
    if (unsafe) continue;

    let gainProb = 0, gainCnt = 0, combMinimaxClear = 0;
    for (let si = 0; si < survList.length; si++) {
      const oi = survList[si];
      const base = oi * ESC_STRIDE;
      let killed = false, minD2 = 1e9;
      for (let t = PINCER_DELAY60; t < bf2.n; t++) {
        const idx = base + t + 1;
        const ex = escX[idx], ey = escY[idx];
        const ax = bx1[t], ay = by1[t];
        if (Math.abs(ex - ax) > 46 || Math.abs(ey - ay) > 46) continue;
        const d2 = segmentD2(ex, ey, ax, ay, bdx[t], bdy[t], binv[t]);
        if (d2 <= hitR2) {
          killed = true;
          gainProb += escProb[oi];
          gainCnt++;
          break;
        }
        if (d2 < minD2) minD2 = d2;
      }
      if (!killed) {
        const c2 = minD2 < 1e8 ? Math.max(0, Math.sqrt(minD2) - hitR) : 40;
        const c1 = d1.clearArr && d1.clearArr[oi] >= 0 ? d1.clearArr[oi] : 40;
        const effC = c1 < c2 ? c1 : c2;
        if (effC > combMinimaxClear) combMinimaxClear = effC;
      }
    }

    const combFrac = (d1.hitEscCnt + gainCnt) / nSurv;
    const gainFrac = gainCnt / nSurv;
    const pincerProb = Math.min(1.0, d1.pKill + gainProb * 0.92);
    const rankScore = combFrac * 100 + gainProb * 60 + clamp((20 - combMinimaxClear) / 20, 0, 1) * 18;
    if (gainCnt > 0 && rankScore > bestScore) {
      bestScore = rankScore;
      bestRes = { combFrac, gainFrac, pincerProb, pincerGain: gainProb, combMinimaxClear, followAim: a2 };
    }
  }

  return bestRes;
}
export { evalPincer as evalPincer60 };

export function verifyShotSelfSafe60(world, ep60x, ep60y, px, py, ang, followMove, followAng, contact, bulSpd = V1_CFG.bulletSpeed, bulRad = V1_CFG.bulletRadius, maxTicks = 145, enemyOpt = null, existingRounds = []) {
  const ux = Math.cos(ang), uy = Math.sin(ang);
  
  const muz = world.muzzle(px, py, ang);
  const bf = forecastBulletExact(
    world, muz.x, muz.y,
    ux * bulSpd, uy * bulSpd,
    bulRad, 0, maxTicks * DT + 0.05, 'self', 'self', maxTicks, 0, 0,
  );
  if (bf.n > 1 && (bf.bounces[0] > 0 || bf.bounces[1] > 0)) return false;
  
  let x = px, y = py, a = ang;
  const baseHitR = V1_CFG.tankRadius + bulRad + 0.65;
  const enemyHit = enemyOpt
    ? unavoidableDirectImpact(world, px, py, enemyOpt, bf, V1_CFG, existingRounds, false) : Infinity;
  let minClearMove = Infinity, minClearStill = Infinity;
  for (let t = 0; t < bf.n; t++) {
    if (t > 0 && t < 48) {
      const da = clamp(angleDiff(a, followAng), -TURN60, TURN60);
      a = norm(a + da);
      const sp = followMove > 0 ? FWD60 : followMove < 0 ? REV60 : 0;
      if (sp !== 0) {
        world.resolve(x + Math.cos(a) * sp, y + Math.sin(a) * sp, V1_CFG.tankRadius);
        x = world.x; y = world.y;
      }
      if (contact && t <= 20) {
        const cdx = x - ep60x[t], cdy = y - ep60y[t], cd2 = cdx * cdx + cdy * cdy;
        if (cd2 < 676 && cd2 > 1e-12) {
          const f = 13 / Math.sqrt(cd2) - 0.5;
          x += cdx * f; y += cdy * f;
        }
      }
    }
    const dxB = bf.x2[t] - bf.x1[t], dyB = bf.y2[t] - bf.y1[t];
    const len2 = dxB * dxB + dyB * dyB;
    const inv = len2 > 1e-10 ? 1 / len2 : 0;
    if (t === enemyHit) break;
    if (!bf.active[t]) continue;
    const bncPad = 0;
    const hitR = baseHitR + bncPad;
    const dMove = Math.sqrt(segmentD2(x, y, bf.x1[t], bf.y1[t], dxB, dyB, inv)) - hitR;
    if (dMove < minClearMove) minClearMove = dMove;
    const dStill = Math.sqrt(segmentD2(px, py, bf.x1[t], bf.y1[t], dxB, dyB, inv)) - hitR;
    if (dStill < minClearStill) minClearStill = dStill;
    if (minClearMove < 6.2) return false;
  }
  return minClearMove >= 7.2 && !(minClearStill < 3.0 && minClearMove < 13.5);
}

export function evalFireNormalAmmoLock({
  world, s, e, x, y, ang, evx, evy, distE, enemyBulCnt, enemyEmpty, minEnemyBulRem,
  hasDirectLosNow, staleP, time, endgameRampT, hasPendingPincer, pendingPincerAim,
  lockedPincer, lockedAim, chosenMove, chosenAng, contact, checkChosenFollow,
  C, selfSafeTicks, ep60x, ep60y,
  ensureEscapes, evalShotDetailed, evalPincerFollowUp, pincerOut, doomedTicks = 999, existingRounds = [],
}) {
  if (s.activeBullets >= V1_CFG.maxActiveBullets) return false;
  const pReq4 = C.pReq4 ?? 0.995;
  const dReq4 = C.dReq4 ?? 22;
  const pReq3 = C.pReq3 ?? 0.84;
  const b4PKill = C.b4PKill ?? 0.82;
  const b4FastHit = C.b4FastHit ?? 12;
  const strictAmmo = true;
  const cqbReserveDist = C.cqbReserveDist ?? 150;

  const ab = s.activeBullets;
  const ammoDeficit = (enemyBulCnt - ab) <= -1;
  const enemyWellArmed = enemyBulCnt <= 2;
  const cqbArmed = !enemyEmpty && distE < cqbReserveDist;

  const pCheckmate = evalUndodgeableShot(world, x, y, ang, ab, 0, e.x, e.y, e.angle, evx, evy, true);
  const muzHitD = muzzleDirectHitDist(world, x, y, ang, e.x, e.y, e.radius + V1_CFG.bulletRadius - 0.5, 165);
  let detCache = null;
  const getDet = () => detCache || (detCache = evalShotDetailed(x, y, ang));
  let wantFire = false;

  if (ab >= 4) {
    if (muzHitD > 0 && muzHitD <= dReq4) {
      wantFire = true;
    } else if (pCheckmate >= pReq4 && muzHitD > 0 && muzHitD <= 46) {
      const det = getDet();
      if (det.pKill >= 0.88 || det.fracKilled >= 0.88) wantFire = true;
    } else {
      const det = getDet();
      if (det.sc > 0 && det.fracKilled >= 0.99 && det.fastHit <= 14) {
        wantFire = true;
      } else if (enemyEmpty && minEnemyBulRem >= 2.3 && det.sc > 0 && det.pKill >= 0.90 && det.fastHit <= 10) {
        wantFire = true;
      }
    }
  } else if (ab === 3) {
    const pReq = (ammoDeficit || cqbArmed) ? Math.min(0.92, pReq3 + 0.06) : pReq3;
    const dReq = cqbArmed ? 38 : (enemyWellArmed ? 42 : (ammoDeficit ? 44 : 54));
    if (pCheckmate >= pReq || (muzHitD > 0 && muzHitD <= dReq)) {
      wantFire = true;
    } else {
      const det = getDet();
      if (det.sc > 0) {
        if (enemyEmpty) {
          wantFire = det.fastHit <= 20 && (det.pKill >= 0.65 || det.fracKilled >= 0.65);
        } else {
          const reqPK = (ammoDeficit || cqbArmed) ? Math.min(0.88, b4PKill + 0.06) : b4PKill;
          wantFire = (det.fracKilled >= 0.94 && det.fastHit <= 22)
            || (det.pKill >= reqPK && det.fracKilled >= 0.72 && det.fastHit <= 17)
            || (!ammoDeficit && !cqbArmed && det.fastHit <= b4FastHit && det.pKill >= (strictAmmo ? 0.64 : 0.56) && det.minimaxClear <= 12);
        }
      }
    }
  } else {
    const pReq = (ab === 2 && cqbArmed) ? 0.52 : 0.44;
    const dReq = ab === 2 ? (strictAmmo || cqbArmed ? 82 : 94) : (strictAmmo ? 116 : 126);
    if (pCheckmate >= pReq) {
      wantFire = true;
    } else if (muzHitD > 0 && muzHitD <= dReq) {
      if (muzHitD <= 58) {
        wantFire = true;
      } else {
        const det = getDet();
        if (det.pKill >= 0.14 || det.fracKilled >= 0.15 || det.minimaxClear <= 18) wantFire = true;
      }
    }
    if (!wantFire) {
      const det = getDet();
      if (det.sc > 0) {
        const ei = ensureEscapes();
        const nSurv = ei.nSurvBefore;
        if ((det.fracKilled >= 0.94 && det.fastHit <= 30) || (det.minimaxClear <= 5.5 && det.fracKilled >= 0.62 && det.fastHit <= 24)) {
          wantFire = true;
        }
        if (!wantFire && hasPendingPincer && Math.abs(angleDiff(ang, pendingPincerAim)) < 0.14 && det.sc > 45) {
          if (det.fracKilled >= 0.45 || det.pKill >= 0.42 || det.minimaxClear <= 8.0) wantFire = true;
        }
        let pincerQual = false;
        if (!wantFire && ab <= 2 && (det.fracKilled >= 0.35 || det.pKill >= 0.28) && det.fastHit <= (ab === 2 ? 26 : 34)) {
          const pinc = (lockedPincer && Math.abs(angleDiff(ang, lockedAim)) < 0.03)
            ? lockedPincer
            : evalPincerFollowUp(x, y, ang, det);
          if (
            (pinc.combFrac >= 0.88 && pinc.gainFrac >= 0.20)
            || (pinc.pincerProb >= (ab === 2 ? 0.86 : 0.80) && pinc.pincerGain >= 0.24)
          ) {
            pincerQual = true;
            pincerOut.followAim = pinc.followAim;
          }
        }
        if (!wantFire) {
          const lateFlush = (time > endgameRampT + 3 || staleP > 0.25) && ab <= 1 && !hasDirectLosNow;
          if (ab === 0) {
            wantFire = (det.sc > (lateFlush ? 38 : 44) && (
              det.pKill >= (lateFlush ? 0.18 : 0.24)
              || det.fracKilled >= 0.28
              || (det.fastHit <= 26 && det.minimaxClear <= 14)
              || (lateFlush && det.fastHit <= 34)
            )) || pincerQual;
          } else if (ab === 1) {
            wantFire = (det.sc > 54 && (
              det.pKill >= 0.38
              || det.fracKilled >= 0.45
              || (det.fastHit <= 20 && det.minimaxClear <= 12)
              || (nSurv <= 7 && det.fracKilled >= 0.35)
            )) || pincerQual;
          } else {
            wantFire = (det.sc > 66 && (
              det.pKill >= (ammoDeficit || cqbArmed ? 0.62 : 0.54)
              || det.fracKilled >= (ammoDeficit || cqbArmed ? 0.64 : 0.56)
              || (det.fastHit <= 15 && det.minimaxClear <= 10)
              || (enemyEmpty && det.fastHit <= 24 && det.pKill >= 0.42)
            )) || pincerQual;
          }
        }
      }
    }
  }
  if (!wantFire) return false;
  const useL3Safe = true;
  if (!verifyShotSelfSafe60(world, ep60x, ep60y, x, y, ang, chosenMove, ang, contact, V1_CFG.bulletSpeed, V1_CFG.bulletRadius, selfSafeTicks, e, existingRounds)) return false;
  if (checkChosenFollow && Math.abs(angleDiff(ang, chosenAng)) > 0.025) {
    if (!verifyShotSelfSafe60(world, ep60x, ep60y, x, y, ang, chosenMove, chosenAng, contact, V1_CFG.bulletSpeed, V1_CFG.bulletRadius, selfSafeTicks, e, existingRounds)) return false;
  }
  return true;
}
