// V1 60Hz Exact Physics & Bullet Frame Projection (Lossless 0-Diff vs GT-V31C).
import {
  PI, TWO_PI, HALF_PI, V1_CFG, clamp, norm, angleDiff,
  segCircleHit, segCircleHitExact, continuousMazePathDist, buildWorld,
  liveBulletTicks60, guaranteedFirstTickImpact,
  segmentD2, buildExactWorld, pushSeg60, bulletRisk60, bulletPenaltyAfterHorizon,
} from '../shared/exact_world.js';

export {
  PI, TWO_PI, HALF_PI, V1_CFG, clamp, norm, angleDiff,
  segCircleHit, segCircleHitExact, continuousMazePathDist, buildWorld,
  segmentD2, buildExactWorld, pushSeg60, bulletRisk60, bulletPenaltyAfterHorizon,
};

export const DT = V1_CFG.dt;
export const TURN60 = V1_CFG.turnSpeed * DT;
export const FWD60 = V1_CFG.forwardSpeed * DT;
export const REV60 = -V1_CFG.reverseSpeed * DT;
export const INV_TURN_SPD = 1 / V1_CFG.turnSpeed;
export const BUL_SPD60 = V1_CFG.bulletSpeed * DT;

export const H60 = 51;
export const PLY1_MID_TICK = 18;
export const PLY1_END_TICK = 36;
export const PLY2_START_TICK = 19;
export const PLY2_END_TICK = 38;
export const PLY3_START_TICK = 39;
export const PLY3_END_TICK = 60;
export const TREE_H60 = 60;

export const RING = 128;
export const RING_MASK = RING - 1;

export function forecastBulletExact(world, x, y, vx, vy, r, age, remLife, ownerId, selfId, maxTicks, delayTicks = 0, initBounces = 0) {
  const n = Math.min(maxTicks, delayTicks + Math.ceil(Math.max(0, remLife) / DT) + 1);
  const x1 = new Float64Array(n), y1 = new Float64Array(n);
  const x2 = new Float64Array(n), y2 = new Float64Array(n);
  const active = new Uint8Array(n);
  const bounces = new Uint8Array(n);
  const sim = { x, y, vx, vy, r, age, rem: remLife, bounces: initBounces };
  const isOwn = ownerId === selfId;
  let len = 0;
  for (let t = 0; t < n; t++) {
    if (t < delayTicks) { len = t + 1; continue; }
    if (sim.rem <= DT + 1e-9) break;
    const ox = sim.x, oy = sim.y;
    world.stepBulletExact(sim, DT);
    x1[t] = ox; y1[t] = oy; x2[t] = sim.x; y2[t] = sim.y;
    bounces[t] = sim.bounces;
    active[t] = (!isOwn || sim.bounces > 0 || sim.age >= V1_CFG.selfSafeTime - 1e-9) ? 1 : 0;
    len = t + 1;
  }
  return { n: len, x1, y1, x2, y2, active, bounces, r, isOwn };
}

export function muzzleDirectHitDist(world, ax, ay, aAng, bx, by, targetR = V1_CFG.tankRadius + V1_CFG.bulletRadius - 0.5, maxD = 215) {
  const ux = Math.cos(aAng), uy = Math.sin(aAng);
  const dx = bx - ax, dy = by - ay;
  const proj = dx * ux + dy * uy;
  const rPad = targetR + 1e-4;
  if (proj < -rPad || proj > maxD + 24 + rPad) return -1;
  const perp = dx * uy - dy * ux;
  if (perp * perp > rPad * rPad) return -1;
  const muz = world.muzzle(ax, ay, aAng);
  const pad = V1_CFG.bulletRadius + world.half;
  const wDist = world.ray(muz.x, muz.y, ux, uy, maxD, pad);
  const ex = muz.x + ux * wDist, ey = muz.y + uy * wDist;
  const ht = segCircleHitExact(muz.x, muz.y, ex, ey, bx, by, targetR);
  return ht === null ? -1 : Math.max(1e-3, wDist * ht);
}

let _lastAngV1 = NaN, _lastCosV1 = 1, _lastSinV1 = 0;

export function step60PairExact(world, st, uTgt, uMv, vTgt, vMv, enemyAlive = true) {
  const needRes = st.pushed === true;
  const daS = clamp(angleDiff(st.sa, uTgt), -TURN60, TURN60);
  const sa = norm(st.sa + daS);
  let sx = st.sx, sy = st.sy;
  const uSp = uMv === 1 ? FWD60 : uMv === -1 ? REV60 : 0;
  if (uSp !== 0 || needRes) {
    if (sa !== _lastAngV1) { _lastAngV1 = sa; _lastCosV1 = Math.cos(sa); _lastSinV1 = Math.sin(sa); }
    world.resolve(sx + _lastCosV1 * uSp, sy + _lastSinV1 * uSp, V1_CFG.tankRadius);
    sx = world.x; sy = world.y;
  }

  if (!enemyAlive) {
    st.sx = sx; st.sy = sy; st.sa = sa;
    st.pushed = false;
    return;
  }

  const daE = clamp(angleDiff(st.ea, vTgt), -TURN60, TURN60);
  const ea = norm(st.ea + daE);
  let ex = st.ex, ey = st.ey;
  const vSp = vMv === 1 ? FWD60 : vMv === -1 ? REV60 : 0;
  if (vSp !== 0 || needRes) {
    if (ea !== _lastAngV1) { _lastAngV1 = ea; _lastCosV1 = Math.cos(ea); _lastSinV1 = Math.sin(ea); }
    world.resolve(ex + _lastCosV1 * vSp, ey + _lastSinV1 * vSp, V1_CFG.tankRadius);
    ex = world.x; ey = world.y;
  }

  const cdx = ex - sx, cdy = ey - sy;
  const cd2 = cdx * cdx + cdy * cdy;
  if (cd2 < 676 && cd2 > 1e-12) {
    const cd = Math.sqrt(cd2);
    const push = (26 - cd) * 0.5;
    const ux = cdx / cd, uy = cdy / cd;
    sx -= ux * push; sy -= uy * push;
    ex += ux * push; ey += uy * push;
    st.pushed = true;
  } else {
    st.pushed = false;
  }

  st.sx = sx; st.sy = sy; st.sa = sa;
  st.ex = ex; st.ey = ey; st.ea = ea;
}

export function createBulletFrameBuilder({ h60, tailStart30, N30, N60_TOTAL, vetoOwnPad, vetoEnPad, maxPly }) {
  const bulletCache = new Map();
  const real60 = Array.from({ length: h60 + 1 }, () => []);
  const ghost60 = Array.from({ length: h60 + 1 }, () => []);
  const opp60 = Array.from({ length: h60 + 1 }, () => []);
  const extLen = Math.max(0, TREE_H60 - h60);
  const real60Ext = maxPly >= 2 ? Array.from({ length: extLen + 1 }, () => []) : null;
  const opp60Ext = maxPly >= 2 ? Array.from({ length: extLen + 1 }, () => []) : null;
  const realTail30 = Array.from({ length: N30 }, () => []);
  const realTail60 = Array.from({ length: N60_TOTAL + 1 }, () => []);
  let enemyLastShotTick = -100;
  let lastEnemyBulId = 0;

  function reset() {
    bulletCache.clear();
    enemyLastShotTick = -100;
    lastEnemyBulId = 0;
  }

  function projectBullets60(world, state, s, e, live) {
    const now = state.tick;
    for (let t = 1; t <= h60; t++) {
      real60[t].length = 0;
      ghost60[t].length = 0;
      opp60[t].length = 0;
    }
    if (real60Ext) {
      for (let t = 1; t <= extLen; t++) {
        real60Ext[t].length = 0;
        opp60Ext[t].length = 0;
      }
    }
    for (let i = tailStart30 - 1; i < N30; i++) realTail30[i].length = 0;
    if (realTail60) {
      for (let t = h60 + 1; t <= N60_TOTAL; t++) realTail60[t].length = 0;
    }

    let hasReal60 = false, hasRealTail = false, hasOpp60 = false;
    let enemyBulCnt = 0, minEnemyBulRem = 99, minSelfBulRem = 99;
    let sSlotReady60 = Infinity, eSlotReady60 = Infinity, eSecondSlotReady60 = Infinity;
    let secondEnemyBulRem = Infinity;
    const sim = { x: 0, y: 0, vx: 0, vy: 0, r: 3.5, age: 0, rem: 0, bounces: 0 };

    for (let bi = 0; bi < state.bullets.length; bi++) {
      const b = state.bullets[bi];
      const isOwn = b.owner === s.id;
      const isEnemyOwn = live && b.owner === e.id;
      if (!b.kind || b.kind === 'normal') {
        const available = liveBulletTicks60(b.age,b.remainingLife,N60_TOTAL) + 2;
        if (isOwn) sSlotReady60 = Math.min(sSlotReady60,available);
        if (isEnemyOwn) {
          if (available < eSlotReady60) {
            eSecondSlotReady60 = eSlotReady60;
            eSlotReady60 = available;
          } else if (available < eSecondSlotReady60) eSecondSlotReady60 = available;
        }
      }
      if (isOwn && (!b.kind || b.kind === 'normal')) {
        if (b.remainingLife < minSelfBulRem) minSelfBulRem = b.remainingLife;
      }
      if (isEnemyOwn && (!b.kind || b.kind === 'normal')) {
        enemyBulCnt++;
        if (b.remainingLife < minEnemyBulRem) {
          secondEnemyBulRem = minEnemyBulRem;
          minEnemyBulRem = b.remainingLife;
        } else if (b.remainingLife < secondEnemyBulRem) {
          secondEnemyBulRem = b.remainingLife;
        }
        if (b.id > lastEnemyBulId) { lastEnemyBulId = b.id; enemyLastShotTick = now - Math.round(b.age * 60); }
      }

      const dSelf = Math.hypot(b.x - s.x, b.y - s.y);
      const dOpp = live ? Math.hypot(b.x - e.x, b.y - e.y) : 9999;
      if (dSelf > 680 && dOpp > 560) continue;

      const nTicks = Math.min(N60_TOTAL, Math.floor((b.remainingLife - 1e-9) / DT));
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

      const selfHitR = V1_CFG.tankRadius + b.radius + (isOwn ? vetoOwnPad : vetoEnPad);
      const selfHitR2 = selfHitR * selfHitR;
      const oppHitR2 = (V1_CFG.tankRadius + b.radius) * (V1_CFG.tankRadius + b.radius);
      const token = bi + 2;
      const nextSlot = ((now + 1) & RING_MASK) * 6;
      const consumedOnFirst = live && guaranteedFirstTickImpact(
        world, state, s, e, b, p[nextSlot], p[nextSlot + 1], p[nextSlot + 4], V1_CFG);
      const n60 = consumedOnFirst ? 1 : Math.min(h60, nTicks);
      for (let t = 1; t <= n60; t++) {
        const j = ((now + t - 1) & RING_MASK) * 6;
        const l = ((now + t) & RING_MASK) * 6;
        const x1 = p[j], y1 = p[j + 1], x2 = p[l], y2 = p[l + 1];
        const bnc = p[l + 4];
        const ageT = b.age + t * DT;
        const reach = 38 + 2.35 * t;
        const reach2 = reach * reach;

        if (!isOwn || bnc > 0 || ageT >= V1_CFG.selfSafeTime - 1e-9) {
          const dx = x1 - s.x, dy = y1 - s.y;
          if (dx * dx + dy * dy <= reach2) {
            pushSeg60(real60[t], x1, y1, x2, y2, selfHitR2, token);
            hasReal60 = true;
          }
        }
        if (live && (!isEnemyOwn || bnc > 0 || ageT >= V1_CFG.selfSafeTime - 1e-9)) {
          const dx = x1 - e.x, dy = y1 - e.y;
          if (dx * dx + dy * dy <= reach2) {
            pushSeg60(opp60[t], x1, y1, x2, y2, oppHitR2, token);
            hasOpp60 = true;
          }
        }
      }

      if (consumedOnFirst) continue;
      if (real60Ext && nTicks > h60) {
        const nExtEnd = Math.min(TREE_H60, nTicks);
        for (let t = h60 + 1; t <= nExtEnd; t++) {
          const j = ((now + t - 1) & RING_MASK) * 6;
          const l = ((now + t) & RING_MASK) * 6;
          const x1 = p[j], y1 = p[j + 1], x2 = p[l], y2 = p[l + 1];
          const bnc = p[l + 4];
          const ageT = b.age + t * DT;
          const reach = 38 + 2.35 * t;
          const reach2 = reach * reach;
          const eSlot = t - h60;

          if (!isOwn || bnc > 0 || ageT >= V1_CFG.selfSafeTime - 1e-9) {
            const dx = x1 - s.x, dy = y1 - s.y;
            if (dx * dx + dy * dy <= reach2) {
              pushSeg60(real60Ext[eSlot], x1, y1, x2, y2, selfHitR2, token);
            }
          }
          if (live && (!isEnemyOwn || bnc > 0 || ageT >= V1_CFG.selfSafeTime - 1e-9)) {
            const dx = x1 - e.x, dy = y1 - e.y;
            if (dx * dx + dy * dy <= reach2) {
              pushSeg60(opp60Ext[eSlot], x1, y1, x2, y2, oppHitR2, token);
            }
          }
        }
      }

      if (realTail60 && nTicks > h60) {
        const nTailEnd = Math.min(N60_TOTAL, nTicks);
        for (let t = h60 + 1; t <= nTailEnd; t++) {
          const j = ((now + t - 1) & RING_MASK) * 6;
          const l = ((now + t) & RING_MASK) * 6;
          const x1 = p[j], y1 = p[j + 1], x2 = p[l], y2 = p[l + 1];
          const bnc = p[l + 4];
          const ageT = b.age + t * DT;
          if (!isOwn || bnc > 0 || ageT >= V1_CFG.selfSafeTime - 1e-9) {
            const reach = 44 + t * 2.45;
            const dx = x1 - s.x, dy = y1 - s.y;
            if (dx * dx + dy * dy <= reach * reach) {
              pushSeg60(realTail60[t], x1, y1, x2, y2, selfHitR2, token);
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
        if (!isOwn || bnc > 0 || b.age + t * DT >= V1_CFG.selfSafeTime - 1e-9) {
          const reach = 44 + (i + 1) * 4.85;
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
    return { hasReal60, hasRealTail, hasOpp60, enemyBulCnt, minEnemyBulRem, secondEnemyBulRem, minSelfBulRem, enemyLastShotTick,
      sSlotReady60, eSlotReady60, eSecondSlotReady60 };
  }

  function bakeGhost60(world, x0, y0, ang, delay60, weight, maxLen60) {
    const muz = world.muzzle(x0, y0, ang);
    const sim = {
      x: muz.x, y: muz.y,
      vx: Math.cos(ang) * V1_CFG.bulletSpeed, vy: Math.sin(ang) * V1_CFG.bulletSpeed,
      r: V1_CFG.bulletRadius, age: 0, rem: 1.35, bounces: 0,
    };
    let added = false;
    const endT = Math.min(h60, delay60 + maxLen60);
    for (let t = Math.max(1, delay60); t <= endT; t++) {
      const ox = sim.x, oy = sim.y;
      world.stepBulletExact(sim, DT);
      const dx = ox - x0, dy = oy - y0;
      if (dx * dx + dy * dy <= 420 * 420) {
        pushSeg60(ghost60[t], ox, oy, sim.x, sim.y, weight);
        added = true;
      }
      if (sim.bounces > 0 && maxLen60 <= 32) break;
    }
    return added;
  }

  return {
    real60, ghost60, opp60, real60Ext, opp60Ext, realTail30, realTail60,
    reset, projectBullets60, bakeGhost60,
  };
}

export function resolvePolicyAngle(pol, sx, sy, ox, oy, world, stage2 = false) {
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

export function evalHeading60Hz(world, real60, ghost60, ep60x, ep60y, useGhost, x, y, ang, targetAng, move, tStart, tEnd, firstHitT, maxRisk, sumRisk, nearMax, exposed, sUnarmed, contact, policy = null) {
  let sp = move === 1 ? FWD60 : move === -1 ? REV60 : 0;
  const nearR = sUnarmed ? 150 : 96;
  const nearW = sUnarmed ? 1.28 : 0.44;
  for (let t = tStart; t <= tEnd; t++) {
    if (policy && (t & 1)) {
      const switched = !!policy.sw && t > 2 * policy.sw;
      targetAng = resolvePolicyAngle(policy, x, y, ep60x[t - 1], ep60y[t - 1], world, switched);
      const gear = switched ? policy.move2 : policy.move;
      sp = gear === 1 ? FWD60 : gear === -1 ? REV60 : 0;
    }
    const da = clamp(angleDiff(ang, targetAng), -TURN60, TURN60);
    ang = norm(ang + da);
    if (sp !== 0) {
      world.resolve(x + Math.cos(ang) * sp, y + Math.sin(ang) * sp, V1_CFG.tankRadius);
      x = world.x; y = world.y;
    }
    if (contact && t <= 22) {
      const cdx = x - ep60x[t], cdy = y - ep60y[t];
      const cd2 = cdx * cdx + cdy * cdy;
      if (cd2 < 676 && cd2 > 1e-12) {
        const f = 13 / Math.sqrt(cd2) - 0.5;
        x += cdx * f; y += cdy * f;
      }
    }
    if (exposed && t <= 38) {
      const d = Math.hypot(x - ep60x[t], y - ep60y[t]);
      if (d < nearR) {
        const np = ((nearR - d) * nearW) / (1 + t * 0.024);
        if (np > nearMax) nearMax = np;
      }
    }
    if (real60[t].length > 0) {
      const risk = bulletRisk60(real60[t], x, y, false);
      if (risk < 0) {
        if (t < firstHitT) firstHitT = t;
        return { x, y, ang, firstHitT, maxRisk, sumRisk, nearMax };
      }
      const dr = risk / (1 + t * 0.026);
      if (dr > maxRisk) maxRisk = dr;
      sumRisk += dr;
    }
    if (useGhost && ghost60[t].length > 0) {
      const gr = bulletRisk60(ghost60[t], x, y, true) * Math.max(0.22, 1.08 - 0.022 * t);
      if (gr > maxRisk) maxRisk = gr;
      sumRisk += gr * 0.65;
    }
  }
  return { x, y, ang, firstHitT, maxRisk, sumRisk, nearMax };
}

export function evalTail30(world, realTail30, tailStart30, N30, x, y, ang, targetAng, move, maxRisk, sumRisk) {
  const v = move === 1 ? 4.5 : move === -1 ? -95 / 30 : 0;
  for (let i = tailStart30; i < N30; i++) {
    const da = clamp(angleDiff(ang, targetAng), -0.11, 0.11);
    ang = norm(ang + da);
    if (v !== 0) {
      world.resolve(x + Math.cos(ang - 0.25 * da) * v, y + Math.sin(ang - 0.25 * da) * v, V1_CFG.tankRadius);
      x = world.x; y = world.y;
    }
    const f = realTail30[i];
    if (!f.length) continue;
    for (let j = 0; j < f.length; j += 3) {
      const dx = x - f[j], dy = y - f[j + 1], d2 = dx * dx + dy * dy;
      if (d2 > 1024) continue;
      const d = Math.sqrt(d2);
      const raw = d < 18.8 ? 190 + (18.8 - d) * 5.0 : d < 24.5 ? (24.5 - d) * 10.0 : (32.0 - d) * 0.4;
      const k = (raw / (1 + i * 0.075)) * f[j + 2];
      if (k > maxRisk) maxRisk = k;
      sumRisk += k;
    }
  }
  return { maxRisk, sumRisk };
}

export function scoreSurvState(st, h60) {
  if (st.firstHitT <= h60) return 2600 - 34 * st.firstHitT + st.maxRisk * 0.3 + st.nearMax;
  return st.maxRisk + st.sumRisk * 0.024 + st.nearMax;
}
