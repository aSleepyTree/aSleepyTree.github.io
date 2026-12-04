// Shared Bit-Exact Spatial-Grid Maze/Bullet Engine Primitives (Zero Legacy Switches).
// Mathematically and floating-point bit-identical to core_v1/phys60.js and v2_minimax_v3_solver.js,

import {
  PI, TWO_PI, HALF_PI, V1_CFG, clamp, norm, angleDiff,
  segCircleHit, segCircleHitExact, continuousMazePathDist, buildWorld,
  liveBulletTicks60, projectedKiller, otherKillerAfterSelfHit,
  guaranteedFirstTickImpact, unavoidableDirectImpact, tankWaypointClear,
} from '../v1_physics_core.js';

export {
  PI, TWO_PI, HALF_PI, V1_CFG, clamp, norm, angleDiff,
  segCircleHit, segCircleHitExact, continuousMazePathDist, buildWorld,
  liveBulletTicks60, projectedKiller, otherKillerAfterSelfHit,
  guaranteedFirstTickImpact, unavoidableDirectImpact, tankWaypointClear,
};

export function segmentD2(x, y, ax, ay, dx, dy, invLen2) {
  let px = x - ax;
  let py = y - ay;
  const t = clamp((px * dx + py * dy) * invLen2, 0, 1);
  px -= t * dx;
  py -= t * dy;
  return px * px + py * py;
}

export function buildSafeBoxes(cols, rows, minX, minY, maxX, maxY, cw, ch, wx1, wx2, wy1, wy2, nWalls, minDist) {
  const nCells = cols * rows;
  const sx0 = new Float64Array(nCells);
  const sx1 = new Float64Array(nCells);
  const sy0 = new Float64Array(nCells);
  const sy1 = new Float64Array(nCells);
  const eps = 1e-4;
  const pad = minDist + eps;

  for (let r = 0; r < rows; r++) {
    const cy0 = minY + r * ch, cy1 = cy0 + ch, midY = cy0 + 0.5 * ch;
    for (let c = 0; c < cols; c++) {
      const idx = r * cols + c;
      const cx0 = minX + c * cw, cx1 = cx0 + cw, midX = cx0 + 0.5 * cw;
      let x0 = Math.max(cx0, minX + pad), x1 = Math.min(cx1, maxX - pad);
      let y0 = Math.max(cy0, minY + pad), y1 = Math.min(cy1, maxY - pad);

      for (let i = 0; i < nWalls; i++) {
        const ax0 = wx1[i] - pad, ax1 = wx2[i] + pad;
        const ay0 = wy1[i] - pad, ay1 = wy2[i] + pad;
        if (ax1 <= x0 || ax0 >= x1 || ay1 <= y0 || ay0 >= y1) continue;
        const dL = ax1 <= midX ? ax1 - x0 : Infinity;
        const dR = ax0 >= midX ? x1 - ax0 : Infinity;
        const dT = ay1 <= midY ? ay1 - y0 : Infinity;
        const dB = ay0 >= midY ? y1 - ay0 : Infinity;
        const best = Math.min(dL, dR, dT, dB);
        if (!Number.isFinite(best)) { x0 = Infinity; break; }
        if (best === dL) x0 = ax1;
        else if (best === dR) x1 = ax0;
        else if (best === dT) y0 = ay1;
        else y1 = ay0;
        if (x0 >= x1 || y0 >= y1) { x0 = Infinity; break; }
      }
      if (x0 < x1 && y0 < y1) {
        for (let i = 0; i < nWalls; i++) {
          if (wx2[i] + pad > x0 && wx1[i] - pad < x1 && wy2[i] + pad > y0 && wy1[i] - pad < y1) {
            x0 = Infinity;
            break;
          }
        }
      } else {
        x0 = Infinity;
      }
      sx0[idx] = x0; sx1[idx] = x1; sy0[idx] = y0; sy1[idx] = y1;
    }
  }
  return { sx0, sx1, sy0, sy1 };
}

export function buildExactWorld(maze, dtDefault = V1_CFG.dt, turretLenDefault = 19, tankRadiusDefault = 13) {
  const world = buildWorld(maze);
  const half = world.half;
  const walls = maze.walls;
  const nWalls = walls.length;
  const wx1 = new Float64Array(nWalls), wy1 = new Float64Array(nWalls);
  const wx2 = new Float64Array(nWalls), wy2 = new Float64Array(nWalls);
  const wh = new Uint8Array(nWalls);
  const wBox = new Float64Array(nWalls * 4);
  for (let i = 0; i < nWalls; i++) {
    const w = walls[i];
    const x1 = Math.min(w.x1, w.x2), x2 = Math.max(w.x1, w.x2);
    const y1 = Math.min(w.y1, w.y2), y2 = Math.max(w.y1, w.y2);
    wx1[i] = x1; wx2[i] = x2; wy1[i] = y1; wy2[i] = y2;
    wh[i] = w.orientation === 'H' ? 1 : 0;
    const o = i * 4;
    wBox[o] = x1; wBox[o + 1] = x2; wBox[o + 2] = y1; wBox[o + 3] = y2;
  }

  const cols = world.cols, rows = world.rows;
  const minX = world.minX, minY = world.minY, maxX = world.maxX, maxY = world.maxY;
  const cw = world.cellW, ch = world.cellH;
  const nCells = cols * rows;
  const maxPad = half + 18;
  const mkBins = (bw, bh, gc, gr) => {
    const g = Array.from({ length: gc * gr }, () => []);
    for (let i = 0; i < nWalls; i++) {
      const c0 = clamp(Math.floor((wx1[i] - maxPad - minX) / bw), 0, gc - 1);
      const c1 = clamp(Math.floor((wx2[i] + maxPad - minX) / bw), 0, gc - 1);
      const r0 = clamp(Math.floor((wy1[i] - maxPad - minY) / bh), 0, gr - 1);
      const r1 = clamp(Math.floor((wy2[i] + maxPad - minY) / bh), 0, gr - 1);
      for (let r = r0; r <= r1; r++) for (let c = c0; c <= c1; c++) g[r * gc + c].push(i);
    }
    return g.map((a) => Int32Array.from(a));
  };
  const cellBins = mkBins(cw, ch, cols, rows);
  const allWallIds = Int32Array.from({ length: nWalls }, (_, i) => i);
  const bSize = 48, gCols = Math.ceil((maxX - minX) / bSize) + 2, gRows = Math.ceil((maxY - minY) / bSize) + 2;
  const fineBins = mkBins(bSize, bSize, gCols, gRows);

  const tankSafe = buildSafeBoxes(cols, rows, minX, minY, maxX, maxY, cw, ch, wx1, wx2, wy1, wy2, nWalls, tankRadiusDefault + half);
  const bulSafe = buildSafeBoxes(cols, rows, minX, minY, maxX, maxY, cw, ch, wx1, wx2, wy1, wy2, nWalls, 3.5 + half);
  const tsx0 = tankSafe.sx0, tsx1 = tankSafe.sx1, tsy0 = tankSafe.sy0, tsy1 = tankSafe.sy1;
  const bsx0 = bulSafe.sx0, bsx1 = bulSafe.sx1, bsy0 = bulSafe.sy0, bsy1 = bulSafe.sy1;
  const invCw = 1 / cw, invCh = 1 / ch;

  world.resolve = function fastResolve(x, y, radius) {
    if (radius === tankRadiusDefault) {
      const c = ((x - minX) * invCw) | 0;
      const r = ((y - minY) * invCh) | 0;
      if (x >= minX && y >= minY && c < cols && r < rows) {
        const idx = r * cols + c;
        if (x >= tsx0[idx] && x <= tsx1[idx] && y >= tsy0[idx] && y <= tsy1[idx]) {
          world.x = x;
          world.y = y;
          world.collided = false;
          return;
        }
      }
    }
    const minDist = radius + half, minDist2 = minDist * minDist;
    let cx = x, cy = y, col = false;
    for (let pass = 0; pass < 3; pass++) {
      const c = clamp(Math.floor((cx - minX) / bSize), 0, gCols - 1);
      const r = clamp(Math.floor((cy - minY) / bSize), 0, gRows - 1);
      const list = fineBins[r * gCols + c];
      let any = false;
      for (let i = 0; i < list.length; i++) {
        const j = list[i], o = j * 4;
        const x1 = wBox[o], x2 = wBox[o + 1], y1 = wBox[o + 2], y2 = wBox[o + 3];
        const dx = cx - (cx < x1 ? x1 : cx > x2 ? x2 : cx);
        const dy = cy - (cy < y1 ? y1 : cy > y2 ? y2 : cy);
        const d2 = dx * dx + dy * dy;
        if (d2 >= minDist2) continue;
        col = true; any = true;
        if (d2 > 1e-12) {
          const d = Math.sqrt(d2), p = (minDist - d) / d;
          cx += dx * p; cy += dy * p;
        } else if (wh[j]) cy += minDist;
        else cx += minDist;
      }
      if (!any) break;
    }
    world.x = cx < minX + minDist ? minX + minDist : cx > maxX - minDist ? maxX - minDist : cx;
    world.y = cy < minY + minDist ? minY + minDist : cy > maxY - minDist ? maxY - minDist : cy;
    world.collided = col;
  };

  const rayStamp = new Int32Array(nWalls);
  let stampCur = 0;

  world.ray = function fastRay(x, y, dx, dy, lim, pad) {
    const ix = Math.abs(dx) > 1e-12 ? 1 / dx : 0;
    const iy = Math.abs(dy) > 1e-12 ? 1 / dy : 0;
    let c = clamp(Math.floor((x - minX) / bSize), 0, gCols - 1);
    let r = clamp(Math.floor((y - minY) / bSize), 0, gRows - 1);
    const sx = dx >= 0 ? 1 : -1, sy = dy >= 0 ? 1 : -1;
    let tx = ix ? (minX + (c + (sx > 0 ? 1 : 0)) * bSize - x) * ix : Infinity;
    let ty = iy ? (minY + (r + (sy > 0 ? 1 : 0)) * bSize - y) * iy : Infinity;
    const dtx = ix ? bSize * Math.abs(ix) : Infinity;
    const dty = iy ? bSize * Math.abs(iy) : Infinity;
    let best = lim, bestW = 1e9, axis = 0;
    const d2 = dx * dx + dy * dy;
    const tiny = Math.abs(d2 - 1) < 1e-9 ? 1e-7 : 1e-7 / Math.max(1e-12, Math.sqrt(d2));
    const st = ++stampCur;
    if (st >= 0x7fffffff) { rayStamp.fill(0); stampCur = 1; }
    const mark = stampCur;

    while (c >= 0 && c < gCols && r >= 0 && r < gRows) {
      const list = fineBins[r * gCols + c];
      for (let i = 0; i < list.length; i++) {
        const j = list[i];
        if (rayStamp[j] === mark) continue;
        rayStamp[j] = mark;
        const o = j * 4;
        const x1 = wBox[o] - pad, x2 = wBox[o + 1] + pad;
        const y1 = wBox[o + 2] - pad, y2 = wBox[o + 3] + pad;
        let t = -Infinity, u = Infinity, ax0 = 0;
        if (ix) {
          t = ((ix > 0 ? x1 : x2) - x) * ix;
          u = ((ix > 0 ? x2 : x1) - x) * ix;
          ax0 = 1;
          if (u < 0 || t > best) continue;
        } else if (x < x1 || x > x2) continue;
        if (iy) {
          const a = ((iy > 0 ? y1 : y2) - y) * iy;
          if (a > t) { t = a; ax0 = 2; }
          const b = ((iy > 0 ? y2 : y1) - y) * iy;
          if (b < u) u = b;
        } else if (y < y1 || y > y2) continue;
        if (t > tiny && t <= u && (t < best || (t === best && j < bestW))) {
          best = t; bestW = j; axis = ax0;
        }
      }
      if (best <= (tx < ty ? tx : ty)) break;
      if (tx <= ty) { c += sx; tx += dtx; } else { r += sy; ty += dty; }
    }
    world.axis = axis;
    return best;
  };

  world._cleanGeom = true;
  world.los = function fastLos(x1, y1, x2, y2, radius) {
    const dx = x2 - x1, dy = y2 - y1;
    const d2 = dx * dx + dy * dy;
    if (d2 < 1e-12) return true;
    const c1 = ((x1 - minX) * invCw) | 0, r1 = ((y1 - minY) * invCh) | 0;
    const c2 = ((x2 - minX) * invCw) | 0, r2 = ((y2 - minY) * invCh) | 0;
    if (c1 === c2 && r1 === r2 && x1 >= minX && y1 >= minY && x2 >= minX && y2 >= minY && c1 < cols && r1 < rows) {
      const idx = r1 * cols + c1;
      if (radius <= 3.5) {
        if (x1 >= bsx0[idx] && x1 <= bsx1[idx] && y1 >= bsy0[idx] && y1 <= bsy1[idx]
          && x2 >= bsx0[idx] && x2 <= bsx1[idx] && y2 >= bsy0[idx] && y2 <= bsy1[idx]) return true;
      } else if (radius <= tankRadiusDefault) {
        if (x1 >= tsx0[idx] && x1 <= tsx1[idx] && y1 >= tsy0[idx] && y1 <= tsy1[idx]
          && x2 >= tsx0[idx] && x2 <= tsx1[idx] && y2 >= tsy0[idx] && y2 <= tsy1[idx]) return true;
      }
    }
    const d = Math.sqrt(d2);
    const ux = dx / d, uy = dy / d;
    if (radius > 0) {
      if (world.ray(x1, y1, ux, uy, d, half) < d - 1.0) return false;
      const padCheck = radius + half - 0.35, padCheck2 = padCheck * padCheck;
      for (let k = 0; k < 2; k++) {
        const tS = k === 0 ? Math.min(d * 0.5, 2.0) : d * 0.5;
        const qx = x1 + ux * tS, qy = y1 + uy * tS;
        const qc = clamp(Math.floor((qx - minX) / cw), 0, cols - 1);
        const qr = clamp(Math.floor((qy - minY) / ch), 0, rows - 1);
        const qlist = cellBins[qr * cols + qc];
        for (let i = 0; i < qlist.length; i++) {
          const o = qlist[i] * 4;
          const ddx = qx - clamp(qx, wBox[o], wBox[o + 1]);
          const ddy = qy - clamp(qy, wBox[o + 2], wBox[o + 3]);
          if (ddx * ddx + ddy * ddy < padCheck2) return false;
        }
      }
    }
    return world.ray(x1, y1, ux, uy, d, radius + half) >= d - 1.0;
  };

  world.hitT = 1;
  world.hitAxis = 0;

  world.castExact = function castExact(ox, oy, dx, dy, pad) {
    const invDx = Math.abs(dx) < 1e-9 ? 0 : 1 / dx;
    const invDy = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;
    let c = Math.floor((ox - minX) / cw);
    let r = Math.floor((oy - minY) / ch);
    const outside = c < 0 || c >= cols || r < 0 || r >= rows;
    const sx = invDx < 0 ? -1 : 1;
    const sy = invDy < 0 ? -1 : 1;
    let tx = !invDx ? Infinity : (minX + (c + (sx > 0 ? 1 : 0)) * cw - ox) * invDx;
    let ty = !invDy ? Infinity : (minY + (r + (sy > 0 ? 1 : 0)) * ch - oy) * invDy;
    const stepX = !invDx ? Infinity : Math.abs(cw * invDx);
    const stepY = !invDy ? Infinity : Math.abs(ch * invDy);
    const st = ++stampCur;
    if (st >= 0x7fffffff) { rayStamp.fill(0); stampCur = 1; }
    const mark = stampCur;

    let bestT = 2, bestW = 1e9, bestAxis = 0;
    for (;;) {
      const list = outside ? allWallIds : cellBins[r * cols + c];
      for (let j = 0; j < list.length; j++) {
        const i = list[j];
        if (!outside) {
          if (rayStamp[i] === mark) continue;
          rayStamp[i] = mark;
        }
        const o = i * 4;
        const x1 = wBox[o] - pad, x2 = wBox[o + 1] + pad;
        const y1 = wBox[o + 2] - pad, y2 = wBox[o + 3] + pad;
        if (dx >= 0 ? (ox > x2 || ox + dx < x1) : (ox < x1 || ox + dx > x2)) continue;
        if (dy >= 0 ? (oy > y2 || oy + dy < y1) : (oy < y1 || oy + dy > y2)) continue;

        let tMin = 0, tMax = 1, nx = 0, ny = 0;
        if (invDx === 0) {
          if (ox < x1 || ox > x2) continue;
        } else {
          let t1 = (x1 - ox) * invDx, t2 = (x2 - ox) * invDx, sgn = -1;
          if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; sgn = 1; }
          if (t1 > tMin) { tMin = t1; nx = sgn; ny = 0; }
          if (t2 < tMax) tMax = t2;
          if (tMin > tMax) continue;
        }
        if (invDy === 0) {
          if (oy < y1 || oy > y2) continue;
        } else {
          let t1 = (y1 - oy) * invDy, t2 = (y2 - oy) * invDy, sgn = -1;
          if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; sgn = 1; }
          if (t1 > tMin) { tMin = t1; nx = 0; ny = sgn; }
          if (t2 < tMax) tMax = t2;
          if (tMin > tMax) continue;
        }
        if (tMin <= 1e-7 || tMin > 1) continue;
        if (dx * nx + dy * ny >= 0) continue;
        if (tMin < bestT || (tMin === bestT && i < bestW)) {
          bestT = tMin; bestW = i; bestAxis = nx !== 0 ? 1 : 2;
        }
      }
      if (outside || bestT <= (tx < ty ? tx : ty)) break;
      if (tx <= ty) { c += sx; tx += stepX; if (c < 0 || c >= cols) break; }
      else { r += sy; ty += stepY; if (r < 0 || r >= rows) break; }
    }
    world.hitT = bestAxis ? bestT : 1;
    world.hitAxis = bestAxis;
  };

  world.stepBulletExact = function stepBulletExact(sim, dt = dtDefault) {
    let remDt = dt;
    const pad = sim.r + half;
    for (let iter = 0; iter < 5 && remDt > 1e-6; iter++) {
      const dx = sim.vx * remDt, dy = sim.vy * remDt;
      world.castExact(sim.x, sim.y, dx, dy, pad);
      if (!world.hitAxis) { sim.x += dx; sim.y += dy; break; }
      const adv = Math.max(0, world.hitT - 1e-4);
      sim.x += dx * adv; sim.y += dy * adv;
      if (world.hitAxis === 1) sim.vx = -sim.vx; else sim.vy = -sim.vy;
      sim.bounces += 1;
      remDt *= Math.max(0, 1 - world.hitT);
    }
    sim.age += dt;
    sim.rem -= dt;
  };

  world.muzzle = function fastMuzzle(x, y, ang, radius = V1_CFG.tankRadius, turretLen = V1_CFG.turretLength) {
    const ux = Math.cos(ang), uy = Math.sin(ang);
    const len = turretLen + 2;
    const ex = x + ux * len, ey = y + uy * len;
    const c1 = ((x - minX) * invCw) | 0, r1 = ((y - minY) * invCh) | 0;
    const c2 = ((ex - minX) * invCw) | 0, r2 = ((ey - minY) * invCh) | 0;
    if (c1 === c2 && r1 === r2 && x >= minX && y >= minY && ex >= minX && ey >= minY && c1 < cols && r1 < rows) {
      const idx = r1 * cols + c1;
      if (x >= bsx0[idx] && x <= bsx1[idx] && y >= bsy0[idx] && y <= bsy1[idx]
        && ex >= bsx0[idx] && ex <= bsx1[idx] && ey >= bsy0[idx] && ey <= bsy1[idx]) {
        return { x: ex, y: ey };
      }
    }
    const off = world.ray(x, y, ux, uy, len, 2.5 + half) < len - 1.0 ? radius * 0.6 : len;
    return { x: x + ux * off, y: y + uy * off };
  };

  world.muzzleExact = function muzzleExact(x, y, ang, radius = tankRadiusDefault, turretLen = turretLenDefault) {
    const ux = Math.cos(ang), uy = Math.sin(ang);
    const len = turretLen + 2;
    const ex = x + ux * len, ey = y + uy * len;
    const c1 = ((x - minX) * invCw) | 0, r1 = ((y - minY) * invCh) | 0;
    const c2 = ((ex - minX) * invCw) | 0, r2 = ((ey - minY) * invCh) | 0;
    if (c1 === c2 && r1 === r2 && x >= minX && y >= minY && ex >= minX && ey >= minY && c1 < cols && r1 < rows) {
      const idx = r1 * cols + c1;
      if (x >= bsx0[idx] && x <= bsx1[idx] && y >= bsy0[idx] && y <= bsy1[idx]
        && ex >= bsx0[idx] && ex <= bsx1[idx] && ey >= bsy0[idx] && ey <= bsy1[idx]) {
        return { x: ex, y: ey };
      }
    }
    world.castExact(x, y, ux * len, uy * len, 2.5 + half);
    const totalDist = world.hitAxis ? len * world.hitT : len;
    const off = totalDist < len - 1 ? radius * 0.6 : len;
    return { x: x + ux * off, y: y + uy * off };
  };

  return world;
}

export function pushSeg60(frame, x1, y1, x2, y2, extra, projectileToken = 0) {
  if (projectileToken || frame.projectileTokens) {
    (frame.projectileTokens ??= [])[frame.length / 6] = projectileToken;
  }
  const dx = x2 - x1, dy = y2 - y1;
  const len2 = dx * dx + dy * dy;
  frame.push(x1, y1, dx, dy, len2 > 1e-10 ? 1 / len2 : 0, extra);
}

export const RISK_V1 = { box: 35, gCut: 680, gClose: 289, gBase: 22, rCut: 729, rPad: 100, rBase: 82 };
export const RISK_V2 = { box: 38, gCut: 729, gClose: 300, gBase: 23, rCut: 784, rPad: 115, rBase: 86 };

export function bulletRisk60(frame, x, y, isGhost, consumedToken = 0, p = RISK_V1) {
  let out = 0;
  const { box, gCut, gClose, gBase, rCut, rPad, rBase } = p;
  for (let j = 0; j < frame.length; j += 6) {
    if (consumedToken > 1 && frame.projectileTokens?.[j / 6] === consumedToken) continue;
    const ax = frame[j], ay = frame[j + 1];
    if (Math.abs(x - ax) > box || Math.abs(y - ay) > box) continue;
    const d2 = segmentD2(x, y, ax, ay, frame[j + 2], frame[j + 3], frame[j + 4]);
    if (isGhost) {
      if (d2 < gCut) {
        const v = frame[j + 5] * (d2 <= gClose ? gBase + (gCut - d2) * 0.068 : (gCut - d2) * 0.040);
        if (v > out) out = v;
      }
    } else {
      const hitR2 = frame[j + 5];
      if (d2 <= hitR2 + 0.35) return -1;
      if (d2 < rCut) {
        if (d2 < hitR2 + rPad) out += rBase + (hitR2 + rPad - d2) * 1.25;
        else out += (rCut - d2) * 0.058;
      }
    }
  }
  return out;
}

export function bulletPenaltyAfterHorizon(root, h60, ply) {
  if (root.fullHitT < 999) {
    const delay = root.fullHitT - h60;
    const penalty = Math.max(90, 620 - delay * 10) + root.fullMaxRisk * 0.4;
    if (ply === 2) return penalty * 0.70;
    if (ply === 3) return penalty * 0.55;
    return penalty;
  }
  const high = root.fullMaxRisk > 22;
  if (ply === 2) return high ? 95 + root.fullBulCost * 1.45 : root.fullBulCost * 0.70;
  if (ply === 3) return high ? 85 + root.fullBulCost * 1.25 : root.fullBulCost * 0.55;
  return high ? 140 + root.fullBulCost * 3.0 : root.fullBulCost * 1.45;
}
