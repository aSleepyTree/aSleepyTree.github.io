// Shared Bit-Exact Tactical Geometry Primitives for V1 and V2 (Zero Legacy Switches).
// Deduplicates findCoverTarget, findSafeBankPockets, and findMirrorBankThreats with exact engine parameters.

import { clamp, norm, angleDiff, segmentD2, tankWaypointClear } from './exact_world.js';

export const TACTICS_V1 = {
  tankRadius: 13,
  bulletRadius: 3.5,
  coverLosPen: -185,
  coverHideBon: 195,
  coverDistCap: 260,
  coverDistW: 0.62,
  pocketFaceS: 210,
  pocketFaceE: 230,
  pocketMaxS: 125,
  pocketPeekMax: 235,
  pocketSumMax: 290,
  pocketTraceLim: 310,
  pocketBestLim: 295,
  pocketBase: 150,
  pocketDistW: 0.34,
  mirrorD0Max: 320,
  mirrorMaxTotal: 260,
  mirrorFastDist: 170,
  mirrorSlowDiv: 90,
  useExactMuzzle: false,
};

export const TACTICS_V2 = {
  tankRadius: 13,
  bulletRadius: 3.5,
  coverLosPen: -190,
  coverHideBon: 200,
  coverDistCap: 300,
  coverDistW: 0.60,
  pocketFaceS: 250,
  pocketFaceE: 270,
  pocketMaxS: 130,
  pocketPeekMax: 285,
  pocketSumMax: 370,
  pocketTraceLim: 390,
  pocketBestLim: 370,
  pocketBase: 165,
  pocketDistW: 0.28,
  mirrorD0Max: 400,
  mirrorMaxTotal: 345,
  mirrorFastDist: 220,
  mirrorSlowDiv: 125,
  useExactMuzzle: true,
};

export function findCoverTargetShared(world, sx, sy, ex, ey, cfg, navPadOverride = undefined, forceClearanceCheck = false) {
  const sCell = world.cellIdx(sx, sy);
  const eCell = world.cellIdx(ex, ey);
  const n = world.nCells;
  const pad = cfg.bulletRadius;
  let bestCell = -1, bestSc = -1e9;
  for (let k = 0; k < n; k++) {
    const mySteps = world.distMatrix[sCell * n + k];
    if (mySteps < 1 || mySteps > 3) continue;
    const cx = world.cxArr[k], cy = world.cyArr[k];
    const hasL = world.los(cx, cy, ex, ey, pad);
    const dE = Math.hypot(cx - ex, cy - ey);
    const enSteps = world.distMatrix[eCell * n + k];
    const sc = (hasL ? cfg.coverLosPen : cfg.coverHideBon)
      - mySteps * 52
      + Math.min(cfg.coverDistCap, dE) * cfg.coverDistW
      + (enSteps >= mySteps ? 30 : -36)
      + world.exits[k] * 18;
    if (sc > bestSc) { bestSc = sc; bestCell = k; }
  }
  if (bestCell < 0) {
    const away = norm(Math.atan2(sy - ey, sx - ex));
    return { ang: away, x: sx + Math.cos(away) * 80, y: sy + Math.sin(away) * 80, cell: sCell, breaksLos: false };
  }
  const hop1 = world.nextHop[sCell * n + bestCell];
  let gx = world.cxArr[bestCell], gy = world.cyArr[bestCell];
  if (hop1 >= 0 && (hop1 !== bestCell || forceClearanceCheck)) {
    const reachable = (cell) => tankWaypointClear(world, sx, sy, world.cxArr[cell], world.cyArr[cell], cfg.tankRadius, navPadOverride);
    if (!reachable(bestCell)) {
      const waypoint = hop1 !== bestCell && reachable(hop1) ? hop1 : sCell;
      gx = world.cxArr[waypoint]; gy = world.cyArr[waypoint];
    }
  }
  const breaksLos = !world.los(world.cxArr[bestCell], world.cyArr[bestCell], ex, ey, pad);
  return { ang: Math.atan2(gy - sy, gx - sx), x: world.cxArr[bestCell], y: world.cyArr[bestCell], cell: bestCell, breaksLos };
}

export function findSafeBankPocketsShared(world, s, e, cfg, muzzleHitFn) {
  const nearFX = [], nearFY = [];
  for (let i = 0; i < world.facesX.length; i++) {
    const f = world.facesX[i];
    if (Math.abs(s.x - f) <= cfg.pocketFaceS && Math.abs(e.x - f) <= cfg.pocketFaceE) nearFX.push(f);
  }
  for (let i = 0; i < world.facesY.length; i++) {
    const f = world.facesY[i];
    if (Math.abs(s.y - f) <= cfg.pocketFaceS && Math.abs(e.y - f) <= cfg.pocketFaceE) nearFY.push(f);
  }

  const sCell = world.cellIdx(s.x, s.y);
  const r0 = (sCell / world.cols) | 0, c0 = sCell - r0 * world.cols;
  const candPts = [{ x: s.x, y: s.y, distFromS: 0 }];
  const nb = [[0, -1], [1, 0], [0, 1], [-1, 0]];
  for (let d = 0; d < 4; d++) {
    const nc = c0 + nb[d][0], nr = r0 + nb[d][1];
    if (nc < 0 || nc >= world.cols || nr < 0 || nr >= world.rows) continue;
    const nk = nr * world.cols + nc;
    if (world.distMatrix[sCell * world.nCells + nk] !== 1) continue;
    const cx = world.cxArr[nk], cy = world.cyArr[nk];
    candPts.push({ x: cx, y: cy, distFromS: Math.hypot(cx - s.x, cy - s.y) });
    const mx = 0.5 * (s.x + cx), my = 0.5 * (s.y + cy);
    candPts.push({ x: mx, y: my, distFromS: Math.hypot(mx - s.x, my - s.y) });
  }

  const pockets = [];
  const eRad = e.radius * 0.92, selfRad = s.radius + 3.2;
  const getMuz = cfg.useExactMuzzle ? world.muzzleExact : world.muzzle;

  for (let pi = 0; pi < candPts.length; pi++) {
    const pt = candPts[pi];
    if (pt.distFromS > cfg.pocketMaxS) continue;
    if (pt.distFromS > 8 && !tankWaypointClear(world, s.x, s.y, pt.x, pt.y, cfg.tankRadius)) continue;
    if (world.los(e.x, e.y, pt.x, pt.y, cfg.bulletRadius)) continue;
    const aES = Math.atan2(pt.y - e.y, pt.x - e.x);
    if (Math.hypot(pt.x - e.x, pt.y - e.y) < cfg.pocketPeekMax
      && muzzleHitFn(world, e.x, e.y, aES, pt.x, pt.y, s.radius + 4.5, cfg.pocketPeekMax) > 0) continue;

    const tgts = [
      { id: 'e', x: e.x, y: e.y, radius: eRad },
      { id: 'self', x: pt.x, y: pt.y, radius: selfRad, ignoreFirstBounce: true },
    ];
    let bestBankDist = 999, bestBankAng = 0;
    for (let i = 0; i < nearFX.length; i++) {
      const f = nearFX[i];
      if ((pt.x - f) * (e.x - f) <= 0 || Math.abs(pt.x - f) + Math.abs(e.x - f) > cfg.pocketSumMax) continue;
      const ba = Math.atan2(e.y - pt.y, 2 * f - e.x - pt.x);
      const muz = getMuz(pt.x, pt.y, ba);
      const r = world.traceTargets(muz.x, muz.y, ba, cfg.pocketTraceLim, 1, cfg.bulletRadius, tgts);
      if (r && r.hitTarget.id === 'e' && r.bounces === 1 && r.dist < bestBankDist) {
        bestBankDist = r.dist; bestBankAng = ba;
      }
    }
    for (let i = 0; i < nearFY.length; i++) {
      const f = nearFY[i];
      if ((pt.y - f) * (e.y - f) <= 0 || Math.abs(pt.y - f) + Math.abs(e.y - f) > cfg.pocketSumMax) continue;
      const ba = Math.atan2(2 * f - e.y - pt.y, e.x - pt.x);
      const muz = getMuz(pt.x, pt.y, ba);
      const r = world.traceTargets(muz.x, muz.y, ba, cfg.pocketTraceLim, 1, cfg.bulletRadius, tgts);
      if (r && r.hitTarget.id === 'e' && r.bounces === 1 && r.dist < bestBankDist) {
        bestBankDist = r.dist; bestBankAng = ba;
      }
    }
    if (bestBankDist < cfg.pocketBestLim) {
      const sc = cfg.pocketBase - bestBankDist * cfg.pocketDistW - pt.distFromS * 0.42 - Math.abs(angleDiff(s.angle, bestBankAng)) * 18;
      pockets.push({ x: pt.x, y: pt.y, ang: bestBankAng, dist: bestBankDist, score: sc });
    }
  }
  pockets.sort((a, b) => b.score - a.score);
  const topPockets = pockets.slice(0, 3);
  return { bestPocket: topPockets[0] || null, pockets: topPockets, nearFX, nearFY };
}

export function findMirrorBankThreatsShared(world, e, s, cfg, nearFX = null, nearFY = null) {
  const lanes = [];
  if (Math.hypot(s.x - e.x, s.y - e.y) > cfg.mirrorD0Max) return lanes;

  const pad = cfg.bulletRadius + world.half;
  const maxTotal = cfg.mirrorMaxTotal;
  const getMuz = cfg.useExactMuzzle ? world.muzzleExact : world.muzzle;

  const fxSrc = nearFX && nearFX.length ? nearFX : world.facesX;
  const fySrc = nearFY && nearFY.length ? nearFY : world.facesY;
  const fxCand = [], fyCand = [];
  for (let i = 0; i < fxSrc.length; i++) {
    const f = fxSrc[i];
    if ((e.x - f) * (s.x - f) <= 0) continue;
    const sumD = Math.abs(e.x - f) + Math.abs(s.x - f);
    if (sumD <= maxTotal) fxCand.push({ f, sumD });
  }
  fxCand.sort((a, b) => a.sumD - b.sumD);
  for (let i = 0; i < fySrc.length; i++) {
    const f = fySrc[i];
    if ((e.y - f) * (s.y - f) <= 0) continue;
    const sumD = Math.abs(e.y - f) + Math.abs(s.y - f);
    if (sumD <= maxTotal) fyCand.push({ f, sumD });
  }
  fyCand.sort((a, b) => a.sumD - b.sumD);

  const tryMirrorAngle = (a, expectedAxis) => {
    if (lanes.length >= 4) return;
    const muz = getMuz(e.x, e.y, a);
    const ux = Math.cos(a), uy = Math.sin(a);
    const d1 = world.ray(muz.x, muz.y, ux, uy, maxTotal - 16, pad);
    if (world.axis !== expectedAxis || d1 < 4 || d1 >= maxTotal - 18) return;
    const bx = muz.x + ux * Math.max(0, d1 - 1e-3);
    const by = muz.y + uy * Math.max(0, d1 - 1e-3);
    const rux = expectedAxis === 1 ? -ux : ux;
    const ruy = expectedAxis === 2 ? -uy : uy;
    const d2 = world.ray(bx, by, rux, ruy, maxTotal - d1, pad);
    if (d2 < 12) return;
    const ex2 = bx + rux * d2, ey2 = by + ruy * d2;
    const sdx = ex2 - bx, sdy = ey2 - by;
    const len2 = sdx * sdx + sdy * sdy;
    const invLen2 = len2 > 1e-9 ? 1 / len2 : 0;

    if (segmentD2(s.x, s.y, bx, by, sdx, sdy, invLen2) > 95 * 95) return;
    const tProj = clamp(((s.x - bx) * sdx + (s.y - by) * sdy) * invLen2, 0, 1);
    const flightDist = d1 + Math.sqrt(len2) * tProj;
    if (flightDist > maxTotal) return;

    const aimDelta = Math.abs(angleDiff(e.angle, a));
    const speedW = flightDist <= cfg.mirrorFastDist ? 1.0 : Math.max(0.30, (maxTotal - flightDist) / cfg.mirrorSlowDiv);
    const aimW = aimDelta < 0.25 ? 1.40 : aimDelta < 0.55 ? 1.05 : 0.72;
    const weight = speedW * aimW;

    const m1x = bx + sdx * tProj, m1y = by + sdy * tProj;
    for (let li = 0; li < lanes.length; li++) {
      const L = lanes[li];
      if (segmentD2(m1x, m1y, L.bx, L.by, L.dx, L.dy, L.invLen2) < 14 * 14) {
        if (weight > L.weight) {
          L.bx = bx; L.by = by; L.dx = sdx; L.dy = sdy; L.invLen2 = invLen2; L.weight = weight; L.flightDist = flightDist;
        }
        return;
      }
    }
    lanes.push({ bx, by, dx: sdx, dy: sdy, invLen2, weight, flightDist });
  };

  for (let i = 0; i < fxCand.length && i < 4; i++) {
    const mx = 2 * fxCand[i].f - e.x;
    const a = Math.atan2(s.y - e.y, 2 * fxCand[i].f - s.x - e.x);
    tryMirrorAngle(a, 1);
    if (Math.abs(angleDiff(e.angle, a)) < 0.35 && Math.hypot(s.x - mx, s.y - e.y) < maxTotal) tryMirrorAngle(e.angle, 1);
  }
  for (let i = 0; i < fyCand.length && i < 4; i++) {
    const my = 2 * fyCand[i].f - e.y;
    const a = Math.atan2(2 * fyCand[i].f - s.y - e.y, s.x - e.x);
    tryMirrorAngle(a, 2);
    if (Math.abs(angleDiff(e.angle, a)) < 0.35 && Math.hypot(s.x - e.x, s.y - my) < maxTotal) tryMirrorAngle(e.angle, 2);
  }
  return lanes;
}

export function evalMirrorBankDangerShared(sx, sy, lanes) {
  let best = 0;
  for (let i = 0; i < lanes.length; i++) {
    const L = lanes[i];
    const d2 = segmentD2(sx, sy, L.bx, L.by, L.dx, L.dy, L.invLen2);
    if (d2 < 1024) {
      const d = Math.sqrt(d2);
      const v = L.weight * (d <= 18 ? 1.0 : (32 - d) / 14);
      if (v > best) best = v;
    }
  }
  return best;
}

export function runFinalSafetyVetoShared({
  cur60, s, h60, chosenAng, chosenMove, coverInfo, emPlans, evalSingle, evalSeg2, scoreSafeTie,
}) {
  let best60 = cur60, bestA60 = chosenAng, bestM60 = chosenMove, bestTie60 = -1e9;
  const rescues = [
    chosenAng, s.angle, norm(s.angle + 0.55), norm(s.angle - 0.55),
    norm(s.angle + 1.15), norm(s.angle - 1.15), norm(s.angle + 1.75), norm(s.angle - 1.75),
    norm(s.angle + 2.45), norm(s.angle - 2.45),
  ];
  if (coverInfo) rescues.push(coverInfo.ang, norm(coverInfo.ang + Math.PI));
  for (const rm of [0, 1, -1]) {
    for (let ri = 0; ri < rescues.length; ri++) {
      const ra = rescues[ri];
      const r60 = evalSingle(ra, rm);
      if (r60.firstHitT > best60.firstHitT) {
        best60 = r60; bestA60 = ra; bestM60 = rm;
        bestTie60 = r60.firstHitT > h60 ? scoreSafeTie(r60, ra, rm) : -1e9;
      } else if (r60.firstHitT === best60.firstHitT) {
        if (r60.firstHitT > h60 && r60.maxRisk < 20 && best60.maxRisk < 20) {
          const tSc = scoreSafeTie(r60, ra, rm);
          if (tSc > bestTie60) { best60 = r60; bestA60 = ra; bestM60 = rm; bestTie60 = tSc; }
        } else if (r60.maxRisk < best60.maxRisk - 1.0) {
          best60 = r60; bestA60 = ra; bestM60 = rm;
          bestTie60 = r60.firstHitT > h60 ? scoreSafeTie(r60, ra, rm) : -1e9;
        }
      }
    }
  }
  if (best60.firstHitT <= h60) {
    const emAngles = [
      s.angle, norm(s.angle + 0.9), norm(s.angle - 0.9),
      norm(s.angle + 1.7), norm(s.angle - 1.7), norm(s.angle + Math.PI),
    ];
    for (let ai = 0; ai < emAngles.length; ai++) {
      const ea1 = emAngles[ai];
      for (let pi = 0; pi < emPlans.length; pi++) {
        const [m1, sw, m2] = emPlans[pi];
        const r60 = evalSeg2(ea1, m1, sw, m2);
        if (r60.firstHitT > best60.firstHitT || (r60.firstHitT === best60.firstHitT && r60.maxRisk < best60.maxRisk - 1.0)) {
          best60 = r60; bestA60 = ea1; bestM60 = m1;
        }
      }
    }
  }
  return { best60, chosenAng: bestA60, chosenMove: bestM60 };
}

export function hasFastMirrorBankShared(world, ex, ey, sx, sy, nearFX, nearFY, maxLen = 300, maxChecksX = 2, maxChecksTot = 3) {
  const pad = 3.5 + world.half;
  let checks = 0;
  for (let i = 0; i < nearFX.length && checks < maxChecksX; i++) {
    const f = nearFX[i];
    if ((ex - f) * (sx - f) <= 0) continue;
    if (Math.abs(ex - f) + Math.abs(sx - f) > maxLen) continue;
    const mx = 2 * f - sx;
    const dx = mx - ex, dy = sy - ey, len = Math.hypot(dx, dy);
    if (len < 15 || len > maxLen + 15) continue;
    checks++;
    const ux = dx / len, uy = dy / len;
    const dWall = world.ray(ex, ey, ux, uy, len, pad);
    if (world.axis !== 1 || Math.abs((ex + ux * dWall) - f) > pad + 3.5) continue;
    const bx = ex + ux * Math.max(0, dWall - 1e-3), by = ey + uy * Math.max(0, dWall - 1e-3);
    const rem = len - dWall;
    if (world.ray(bx, by, -ux, uy, rem, pad) >= rem - 16) return true;
  }
  for (let i = 0; i < nearFY.length && checks < maxChecksTot; i++) {
    const f = nearFY[i];
    if ((ey - f) * (sy - f) <= 0) continue;
    if (Math.abs(ey - f) + Math.abs(sy - f) > maxLen) continue;
    const my = 2 * f - sy;
    const dx = sx - ex, dy = my - ey, len = Math.hypot(dx, dy);
    if (len < 15 || len > maxLen + 15) continue;
    checks++;
    const ux = dx / len, uy = dy / len;
    const dWall = world.ray(ex, ey, ux, uy, len, pad);
    if (world.axis !== 2 || Math.abs((ey + uy * dWall) - f) > pad + 3.5) continue;
    const bx = ex + ux * Math.max(0, dWall - 1e-3), by = ey + uy * Math.max(0, dWall - 1e-3);
    const rem = len - dWall;
    if (world.ray(bx, by, ux, -uy, rem, pad) >= rem - 16) return true;
  }
  return false;
}
