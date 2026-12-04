// UniTank Strict-Blind Online-SysID V4 — Part 1: Exact Spatial World + Robust Median Blind SysID.
// STRICT ZERO-CONFIG: NEVER reads state.config, bullet.remainingLife, or zone.effect.
// ZERO hardcoded engine names or lookup tables — 100% online physics identification from observables.

const PI = Math.PI, TWO_PI = PI * 2, HALF_PI = PI * 0.5, DT = 1 / 60;
const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);
const norm = (a) => { a = (a + PI) % TWO_PI; return a < 0 ? a + PI : a - PI; };
const angleDiff = (from, to) => norm(to - from);
const sq = (v) => v * v;

const TIER = {"id": "ut_v46_u1", "name": "SysID-V4.6 U1", "h60": 54, "N30": 48, "stage1HalfK": 7, "useSwitch2": true, "beamSplits60": [], "beamWidths": [], "rayCount": 144, "mirror1": true, "mirror2": false, "shotEvalTop": 10, "fineSteps": 4, "scanPeriod": 2, "useCoupledMM": true, "mmHorizon": 14, "cleanFixV41": true, "cleanFixV42": true, "cleanFixV43": true, "cleanFixV44": true, "cleanFixV45": true, "cleanFixV46": true};
if (TIER.cleanFixV46) TIER.cleanFixV45 = true;
if (TIER.cleanFixV45) TIER.cleanFixV44 = true;
if (TIER.cleanFixV44) TIER.cleanFixV43 = true;
if (TIER.cleanFixV43) TIER.cleanFixV42 = true;
if (TIER.cleanFixV42) TIER.cleanFixV41 = true;

// Event flag bitmask matching UniTank observable state contract
const EV_WALL_HIT = 1;
const EV_WALL_BOUNCE = 2;
const EV_FIRED = 4;
const EV_DIED_WALL_OR_ZONE = 64;
const EV_ZONE_FX = 128;

function segmentD2(x, y, ax, ay, dx, dy, invLen2) {
  let px = x - ax, py = y - ay;
  const t = clamp((px * dx + py * dy) * invLen2, 0, 1);
  px -= t * dx; py -= t * dy;
  return px * px + py * py;
}

function pointSegDistSq(px, py, x1, y1, x2, y2) {
  const dx = x2 - x1, dy = y2 - y1, len2 = dx * dx + dy * dy;
  if (len2 < 1e-9) return sq(px - x1) + sq(py - y1);
  const t = clamp(((px - x1) * dx + (py - y1) * dy) / len2, 0, 1);
  return sq(px - (x1 + t * dx)) + sq(py - (y1 + t * dy));
}

function segCircleHit(x1, y1, x2, y2, cx, cy, r) {
  const dx = x2 - x1, dy = y2 - y1, fx = x1 - cx, fy = y1 - cy;
  const a = dx * dx + dy * dy;
  if (a < 1e-9) return fx * fx + fy * fy <= r * r ? 0 : null;
  const b = 2 * (fx * dx + fy * dy);
  const c = fx * fx + fy * fy - r * r;
  let disc = b * b - 4 * a * c;
  if (disc < 0) return null;
  disc = Math.sqrt(disc);
  const t1 = (-b - disc) / (2 * a);
  const t2 = (-b + disc) / (2 * a);
  if (t2 < 0 || t1 > 1) return null;
  return t1 > 0 ? t1 : 0;
}

function pushSample(buf, val, maxLen = 15) {
  if (!Number.isFinite(val)) return;
  if (buf.length >= maxLen) buf.shift();
  buf.push(val);
}

function medianOf(buf, fallback) {
  const n = buf.length;
  if (n === 0) return fallback;
  if (n === 1) return buf[0];
  const s = buf.slice().sort((a, b) => a - b);
  const m = n >> 1;
  return (n & 1) ? s[m] : 0.5 * (s[m - 1] + s[m]);
}

function buildWorldV4(maze) {
  const half = (maze.wallThickness || 5) * 0.5;
  const cols = maze.cols, rows = maze.rows, nWalls = maze.walls.length;
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  const wx1 = new Float64Array(nWalls), wy1 = new Float64Array(nWalls);
  const wx2 = new Float64Array(nWalls), wy2 = new Float64Array(nWalls);
  const wh = new Uint8Array(nWalls);
  const fxSet = new Set(), fySet = new Set();
  for (let i = 0; i < nWalls; i++) {
    const w = maze.walls[i];
    const x1 = Math.min(w.x1, w.x2), x2 = Math.max(w.x1, w.x2);
    const y1 = Math.min(w.y1, w.y2), y2 = Math.max(w.y1, w.y2);
    wx1[i] = x1; wx2[i] = x2; wy1[i] = y1; wy2[i] = y2;
    wh[i] = w.orientation === 'H' ? 1 : 0;
    if (x1 < minX) minX = x1; if (x2 > maxX) maxX = x2;
    if (y1 < minY) minY = y1; if (y2 > maxY) maxY = y2;
    if (wh[i]) fySet.add(y1); else fxSet.add(x1);
  }
  if (!nWalls) { minX = minY = 0; maxX = cols * (maze.cellSize || 72); maxY = rows * (maze.cellSize || 72); }
  const cellW = (maxX - minX) / cols, cellH = (maxY - minY) / rows;
  const nCells = cols * rows;

  // Cell-aligned wall bins for exact DDA slab cast & fast wall queries
  const cellGrid = Array.from({ length: nCells }, () => []);
  const maxPad = half + (TIER.cleanFixV41 ? 28 : 22);
  for (let i = 0; i < nWalls; i++) {
    const c0 = clamp(Math.floor((wx1[i] - maxPad - minX) / cellW), 0, cols - 1);
    const c1 = clamp(Math.floor((wx2[i] + maxPad - minX) / cellW), 0, cols - 1);
    const r0 = clamp(Math.floor((wy1[i] - maxPad - minY) / cellH), 0, rows - 1);
    const r1 = clamp(Math.floor((wy2[i] + maxPad - minY) / cellH), 0, rows - 1);
    for (let r = r0; r <= r1; r++) for (let c = c0; c <= c1; c++) cellGrid[r * cols + c].push(i);
  }
  const cellBins = cellGrid.map((a) => Int32Array.from(a));
  const allWallIds = Int32Array.from({ length: nWalls }, (_, i) => i);

  // All-pairs BFS shortest path, distance matrix, and cell exit degree (dead-end awareness)
  const nextHop = new Int16Array(nCells * nCells).fill(-1);
  const distMatrix = new Int16Array(nCells * nCells).fill(99);
  const exits = new Uint8Array(nCells);
  const dirs = [['N', 0, -1], ['E', 1, 0], ['S', 0, 1], ['W', -1, 0]];
  const queue = new Int32Array(nCells);
  for (let src = 0; src < nCells; src++) {
    const sr = (src / cols) | 0, sc = src - sr * cols;
    const scell = maze.cells[sr][sc];
    let deg = 0;
    for (let d = 0; d < 4; d++) {
      if (!scell[dirs[d][0]]) {
        const nc = sc + dirs[d][1], nr = sr + dirs[d][2];
        if (nc >= 0 && nc < cols && nr >= 0 && nr < rows) deg++;
      }
    }
    exits[src] = deg;
    const base = src * nCells;
    distMatrix[base + src] = 0;
    nextHop[base + src] = src;
    let h = 0, tl = 0;
    queue[tl++] = src;
    while (h < tl) {
      const cur = queue[h++], r = (cur / cols) | 0, c = cur - r * cols;
      const cell = maze.cells[r][c];
      for (let d = 0; d < 4; d++) {
        if (cell[dirs[d][0]]) continue;
        const nc = c + dirs[d][1], nr = r + dirs[d][2];
        if (nc < 0 || nc >= cols || nr < 0 || nr >= rows) continue;
        const nk = nr * cols + nc;
        if (distMatrix[base + nk] === 99) {
          distMatrix[base + nk] = distMatrix[base + cur] + 1;
          nextHop[base + nk] = cur === src ? nk : nextHop[base + cur];
          queue[tl++] = nk;
        }
      }
    }
  }
  const cxArr = new Float64Array(nCells), cyArr = new Float64Array(nCells);
  for (let i = 0; i < nCells; i++) {
    const r = (i / cols) | 0, c = i - r * cols;
    cxArr[i] = minX + (c + 0.5) * cellW; cyArr[i] = minY + (r + 0.5) * cellH;
  }

  const world = {
    half, minX, minY, maxX, maxY, cellW, cellH, cols, rows, nCells,
    nextHop, distMatrix, exits, cxArr, cyArr,
    facesX: [...fxSet], facesY: [...fySet],
    x: 0, y: 0, collided: false, hitT: 1, hitAxis: 0,
    cellIdx(x, y) {
      return clamp(Math.floor((y - minY) / cellH), 0, rows - 1) * cols + clamp(Math.floor((x - minX) / cellW), 0, cols - 1);
    },
    wallDist(x, y) {
      const c = clamp(Math.floor((x - minX) / cellW), 0, cols - 1);
      const r = clamp(Math.floor((y - minY) / cellH), 0, rows - 1);
      const list = cellBins[r * cols + c];
      let best2 = 1e9;
      for (let i = 0; i < list.length; i++) {
        const j = list[i];
        const dx = x - clamp(x, wx1[j], wx2[j]), dy = y - clamp(y, wy1[j], wy2[j]);
        const d2 = dx * dx + dy * dy;
        if (d2 < best2) best2 = d2;
      }
      return Math.sqrt(best2);
    },
    resolve(x, y, radius) {
      const minD = radius + half, minD2 = minD * minD;
      let cx = x, cy = y, col = false;
      for (let pass = 0; pass < 3; pass++) {
        const c = clamp(Math.floor((cx - minX) / cellW), 0, cols - 1);
        const r = clamp(Math.floor((cy - minY) / cellH), 0, rows - 1);
        const list = cellBins[r * cols + c];
        let any = false;
        for (let i = 0; i < list.length; i++) {
          const j = list[i];
          const dx = cx - clamp(cx, wx1[j], wx2[j]), dy = cy - clamp(cy, wy1[j], wy2[j]);
          const d2 = dx * dx + dy * dy;
          if (d2 >= minD2) continue;
          col = true; any = true;
          if (d2 > 1e-12) { const d = Math.sqrt(d2), p = (minD - d) / d; cx += dx * p; cy += dy * p; }
          else if (wh[j]) cy += minD; else cx += minD;
        }
        if (!any) break;
      }
      world.x = clamp(cx, minX + minD, maxX - minD);
      world.y = clamp(cy, minY + minD, maxY - minD);
      world.collided = col;
    },
    // Bit-exact DDA slab cast matching engine/physics.js intersectRayExpandedSegment over t in (1e-7, 1]
    castExact(ox, oy, dx, dy, pad) {
      if (!Number.isFinite(ox) || !Number.isFinite(oy) || !Number.isFinite(dx) || !Number.isFinite(dy)) {
        world.hitT = 1; world.hitAxis = 0; return;
      }
      const invDx = Math.abs(dx) < 1e-9 ? 0 : 1 / dx;
      const invDy = Math.abs(dy) < 1e-9 ? 0 : 1 / dy;
      let c = Math.floor((ox - minX) / cellW), r = Math.floor((oy - minY) / cellH);
      const outside = c < 0 || c >= cols || r < 0 || r >= rows;
      const sx = invDx < 0 ? -1 : 1, sy = invDy < 0 ? -1 : 1;
      let tx = !invDx ? Infinity : (minX + (c + (sx > 0 ? 1 : 0)) * cellW - ox) * invDx;
      let ty = !invDy ? Infinity : (minY + (r + (sy > 0 ? 1 : 0)) * cellH - oy) * invDy;
      const stepX = !invDx ? Infinity : Math.abs(cellW * invDx);
      const stepY = !invDy ? Infinity : Math.abs(cellH * invDy);
      let bestT = 2, bestW = 1e9, bestAxis = 0;
      const maxIter = cols + rows + 4;
      for (let iter = 0; iter < maxIter; iter++) {
        const list = outside ? allWallIds : cellBins[r * cols + c];
        for (let j = 0; j < list.length; j++) {
          const i = list[j];
          const x1 = wx1[i] - pad, x2 = wx2[i] + pad, y1 = wy1[i] - pad, y2 = wy2[i] + pad;
          if (dx >= 0 ? (ox > x2 || ox + dx < x1) : (ox < x1 || ox + dx > x2)) continue;
          if (dy >= 0 ? (oy > y2 || oy + dy < y1) : (oy < y1 || oy + dy > y2)) continue;
          let tMin = 0, tMax = 1, nx = 0, ny = 0;
          if (invDx === 0) { if (ox < x1 || ox > x2) continue; }
          else {
            let t1 = (x1 - ox) * invDx, t2 = (x2 - ox) * invDx, sgn = -1;
            if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; sgn = 1; }
            if (t1 > tMin) { tMin = t1; nx = sgn; ny = 0; }
            if (t2 < tMax) tMax = t2;
            if (tMin > tMax) continue;
          }
          if (invDy === 0) { if (oy < y1 || oy > y2) continue; }
          else {
            let t1 = (y1 - oy) * invDy, t2 = (y2 - oy) * invDy, sgn = -1;
            if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; sgn = 1; }
            if (t1 > tMin) { tMin = t1; nx = 0; ny = sgn; }
            if (t2 < tMax) tMax = t2;
            if (tMin > tMax) continue;
          }
          if (tMin <= 1e-7 || tMin > 1 || dx * nx + dy * ny >= 0) continue;
          if (tMin < bestT || (tMin === bestT && i < bestW)) {
            bestT = tMin; bestW = i; bestAxis = nx !== 0 ? 1 : 2;
          }
        }
        if (outside || bestT <= Math.min(tx, ty)) break;
        if (tx <= ty) { c += sx; tx += stepX; if (c < 0 || c >= cols) break; }
        else { r += sy; ty += stepY; if (r < 0 || r >= rows) break; }
      }
      world.hitT = bestAxis ? bestT : 1;
      world.hitAxis = bestAxis;
    },
    ray(x, y, dx, dy, lim, pad) {
      world.castExact(x, y, dx * lim, dy * lim, pad);
      return world.hitAxis ? lim * world.hitT : lim;
    },
    los(x1, y1, x2, y2, r) {
      const dx = x2 - x1, dy = y2 - y1, d = Math.hypot(dx, dy);
      if (d < 1e-6) return true;
      if (TIER.cleanFixV41 && r > 0) {
        world.castExact(x1, y1, dx, dy, half);
        if (world.hitAxis && d * world.hitT < d - 1.0) return false;
      }
      world.castExact(x1, y1, dx, dy, r + half);
      return !world.hitAxis || d * world.hitT >= d - 1.0;
    },
    // Tank collision uses round wall ends. A bullet slab cast can reject a
    // legal diagonal at a doorway, or miss a wall when starting inside its slab.
    navLos(ax, ay, bx, by, radius) {
      const clearance = radius + half - 1e-6;
      const rr = clearance * clearance;
      for (let i = 0; i < nWalls; i++) {
        const x = wx1[i], y = wy1[i], u = wx2[i], v = wy2[i];
        if (Math.max(ax, bx) + clearance < x || Math.min(ax, bx) - clearance > u ||
            Math.max(ay, by) + clearance < y || Math.min(ay, by) - clearance > v) continue;
        const t = wh[i] ? (y - ay) / (by - ay) : (x - ax) / (bx - ax);
        if (t >= 0 && t <= 1) {
          const cross = wh[i] ? ax + t * (bx - ax) : ay + t * (by - ay);
          if (cross >= (wh[i] ? x : y) && cross <= (wh[i] ? u : v)) return false;
        }
        if (pointSegDistSq(ax, ay, x,y,u,v) < rr || pointSegDistSq(bx, by, x,y,u,v) < rr ||
            pointSegDistSq(x,y, ax,ay,bx,by) < rr || pointSegDistSq(u,v, ax,ay,bx,by) < rr) return false;
      }
      return true;
    },
    muzzle(x, y, ang, radius = 13) {
      const ux = Math.cos(ang), uy = Math.sin(ang), len = 20;
      world.castExact(x, y, ux * len, uy * len, 2.5 + half);
      const distW = world.hitAxis ? len * world.hitT : len;
      const off = distW < len - 1.0 ? radius * 0.6 : len;
      return { x: x + ux * off, y: y + uy * off };
    },
    traceTargets(sx, sy, ang, maxDist, maxB, bulR, targets, wallMode = 'reflect', tickDistance = 0) {
      let x = sx, y = sy, ux = Math.cos(ang), uy = Math.sin(ang), trav = 0, phased = false;
      const pad = bulR + half;
      const effMaxB = wallMode === 'absorb' ? 0 : maxB;
      for (let b = 0; b <= effMaxB + (wallMode === 'phase1' ? 1 : 0) && trav < maxDist; b++) {
        const rem = maxDist - trav;
        world.castExact(x, y, ux * rem, uy * rem, pad);
        let d = world.hitAxis ? rem * world.hitT : rem;
        const pierces = TIER.cleanFixV44 && world.hitAxis && wallMode === 'phase1' && !phased;
        // Phase spends the rest of this physics tick travelling straight.
        // Scan that whole segment for hull hits before casting the second wall.
        if (pierces) d = Math.min(rem,tickDistance > 0 ?
          Math.ceil(d/tickDistance)*tickDistance+1e-7 : d+1e-7);
        const ex = x + ux * d, ey = y + uy * d;
        let bestT = 2, bestTg = null;
        for (let i = 0; i < targets.length; i++) {
          const tg = targets[i];
          if (tg.ignoreFirstBounce && (b === 0 || (TIER.cleanFixV44 && phased && b === 1))) continue;
          const ht = segCircleHit(x, y, ex, ey, tg.x, tg.y, tg.radius + bulR);
          if (ht !== null && ht < bestT) { bestT = ht; bestTg = tg; }
        }
        if (bestTg) return { hitTarget: bestTg, dist: trav + d * bestT, bounces: phased ? Math.max(0, b - 1) : b };
        trav += d;
        if (!world.hitAxis) break;
        if (wallMode === 'absorb') break;
        if (wallMode === 'phase1' && !phased) {
          if (pierces) { x=ex; y=ey; phased=true; continue; }
          const stepThrough = pad * 2 + 3;
          const nx = ex + ux * stepThrough, ny = ey + uy * stepThrough;
          if (nx <= minX + 2 || nx >= maxX - 2 || ny <= minY + 2 || ny >= maxY - 2) break;
          x = nx; y = ny; phased = true; trav += stepThrough;
          continue;
        }
        const adv = Math.max(0, d - 1e-3);
        x += ux * adv; y += uy * adv;
        if (world.hitAxis === 1) ux = -ux; else uy = -uy;
      }
      return null;
    },
    findCoverTarget(sx, sy, ex, ey, sRad, bRad, bulWallMode, enemyRadius = sRad, tickDistance = 0) {
      const sCell = world.cellIdx(sx, sy), eCell = world.cellIdx(ex, ey);
      const exposedAt = (x,y) => world.los(x,y,ex,ey,bRad) || (TIER.cleanFixV44 && bulWallMode === 'phase1' &&
        muzzleDirectHitAdaptiveV4(world,ex,ey,Math.atan2(y-ey,x-ex),enemyRadius,x,y,sRad+bRad,bRad,
          Math.hypot(x-ex,y-ey)+sRad,bulWallMode,tickDistance) >= 0);
      let bestCell = -1, bestSc = -1e9;
      for (let k = 0; k < nCells; k++) {
        const mySteps = distMatrix[sCell * nCells + k];
        if (mySteps < 1 || mySteps > 3) continue;
        const cx = cxArr[k], cy = cyArr[k];
        const hasL = exposedAt(cx,cy);
        const dE = Math.hypot(cx - ex, cy - ey);
        const enSteps = distMatrix[eCell * nCells + k];
        const sc = (hasL ? -185 : 195) - mySteps * 50 + Math.min(300, dE) * 0.55 + (enSteps >= mySteps ? 28 : -32) + exits[k] * 22;
        if (sc > bestSc) { bestSc = sc; bestCell = k; }
      }
      if (bestCell < 0) {
        const away = norm(Math.atan2(sy - ey, sx - ex));
        return { ang: away, x: sx + Math.cos(away) * 70, y: sy + Math.sin(away) * 70, cell: sCell, breaksLos: false };
      }
      const hop1 = nextHop[sCell * nCells + bestCell];
      let gx = cxArr[bestCell], gy = cyArr[bestCell];
      if (hop1 >= 0 && hop1 !== bestCell) {
        const tPad = TIER.cleanFixV42 ? sRad : sRad + 1.0;
        const clear = TIER.cleanFixV42 ? world.navLos : world.los;
        if (clear(sx, sy, cxArr[bestCell], cyArr[bestCell], tPad)) { gx = cxArr[bestCell]; gy = cyArr[bestCell]; }
        else if (clear(sx, sy, cxArr[hop1], cyArr[hop1], tPad)) { gx = cxArr[hop1]; gy = cyArr[hop1]; }
        else { gx = cxArr[sCell]; gy = cyArr[sCell]; }
      }
      return { ang: Math.atan2(gy - sy, gx - sx), x: cxArr[bestCell], y: cyArr[bestCell], cell: bestCell, breaksLos: !exposedAt(cxArr[bestCell],cyArr[bestCell]) };
    },
  };
  return world;
}

function createSysIdMemV4() {
  return {
    sysRev: 0,
    ...(TIER.cleanFixV44 ? {pullSamples:[]} : {}),
    wallLethal: false, wallBounce: false, estWallBounceRest: 0.82, bounceRestBuf: [],
    estFwd: 145, estRev: 100, fwdBuf: [], revBuf: [],
    estAccel: 420, estBrake: 480, accelBuf: [], brakeBuf: [],
    estTurnSpd: 3.35, estTurnAccel: 22, turnSpdBuf: [], turnAccBuf: [],
    instantMove: false, instantTurn: false,
    instMoveVotes: 0, inerMoveVotes: 0, instTurnVotes: 0, inerTurnVotes: 0,
    estWindVx: 0, estWindVy: 0, windXBuf: [], windYBuf: [],
    estRecoil: 0, recoilBuf: [],
    estMaxBul: 6, maxBulExact: false, estShootCd: 0.13, shootCdBuf: [],
    estSelfSafe: 0.13, selfSafeBuf: [],
    estBulSpd: 320, bulSpdBuf: [], estBulRad: 3.5,
    estBulAccel: 0, bulAccBuf: [], estBounceMul: 1.0, bMulBuf: [],
    estBulCurve: 0, estBulHoming: 0, curveBuf: [], homingBuf: [],
    ...(TIER.cleanFixV42 ? { leftRates: [], rightRates: [], localZone: new Map(), pullGain: 0,
      zoneMultiplier: [1,1,1,1], oldestBullet: 0, safeWallSeen: false } : {}),
    estBulLife: 5.0, bulLifeBuf: [], bulSamples: 0,
    bulWallMode: 'reflect', absorbVotes: 0, reflectVotes: 0, phaseVotes: 0, firstBounceReflectVotes: 0,
    zoneRule: [0, 0, 0, 0, 0, 0], // 0=unk, 1=mine, 2=speed, 3=mud, 4=portal, 5=gravity
  };
}

function onRoundEndSysIdV4(mem, prevState, outcome) {
  if (!outcome) return;
  if (outcome.deathCause === 'wall_lethal') {
    mem.wallLethal = true;
    mem.sysRev++;
  } else if (outcome.deathCause === 'zone_mine') {
    if (TIER.cleanFixV44) {
      if (prevState.contactZone !== undefined) mem.localZone.set(prevState.contactZone,1);
      return;
    }
    if (prevState.lastNearestZoneCid >= 0 && prevState.lastNearestZoneDist < 75) {
      mem.zoneRule[prevState.lastNearestZoneCid] = 1;
      mem.sysRev++;
    }
  } else if (outcome.wallKilled && !outcome.deathCause) {
    if (prevState.lastNearestZoneCid >= 0 && prevState.lastNearestZoneDist < 42) {
      mem.zoneRule[prevState.lastNearestZoneCid] = 1;
    } else if (prevState.lastWallDist < 32) {
      mem.wallLethal = true;
    }
    mem.sysRev++;
  }
}

function observePullV44(mem,zones,from,x,y,vx,vy,dt) {
  const dx = x-from.x-vx*dt, dy = y-from.y-vy*dt, drift = Math.hypot(dx,dy);
  if (drift < 0.12 || drift > 4.5) return;
  let match, gain, nearby = 0;
  for (const z of zones) {
    const zx = z.x-from.x, zy = z.y-from.y, d = Math.hypot(zx,zy);
    if (!d || d >= z.radius*4.5) continue;
    nearby++;
    if ((dx*zx+dy*zy) < 0.9999*drift*d) continue;
    if (match) return;
    match = z; gain = drift*d/dt;
  }
  if (!match) return;
  const d = Math.hypot(match.x-from.x,match.y-from.y);
  if (nearby === 1 && d > match.radius*1.15) {
    pushSample(mem.pullSamples,gain);
    mem.pullGain = medianOf(mem.pullSamples,mem.pullGain);
  } else if (nearby > 1 && (!mem.pullGain || Math.abs(gain/mem.pullGain-1) > 0.04)) return;
  mem.localZone.set(match.id,5);
}

function runUpdateSysIdV4(mem, world, st, prevState) {
  const s = st.self, dt = st.dt || DT, zones = st.zones || [];
  const sRad = s.radius || 13, wp = sRad + world.half;
  const spd = Math.hypot(s.vx || 0, s.vy || 0);
  const signedSpd = (s.speed !== undefined) ? s.speed : ((s.vx || 0) * Math.cos(s.angle) + (s.vy || 0) * Math.sin(s.angle));
  const omg = s.omega ?? (prevState.prevSelf ? angleDiff(prevState.prevSelf.ang, s.angle) / dt : 0);
  const enemies = st.enemies || (st.enemy ? [st.enemy] : []);
  const aliveTanks = [s, ...enemies.filter((x) => x && x.alive)];

  const wd = world.wallDist(s.x, s.y);
  if (TIER.cleanFixV43 && st.tick > 1 && s.alive && ((s.eventFlags & EV_WALL_HIT) ||
      (!TIER.cleanFixV44 && prevState.prevSelf?.tick === st.tick - 1 && prevState.lastWallDist <= wp + 0.5))) mem.safeWallSeen = true;
  prevState.lastWallDist = wd;
  let inAnyZone = false, nearZDist = Infinity, nearZCid = -1;
  for (let i = 0; i < zones.length; i++) {
    const zd = Math.hypot(s.x - zones[i].x, s.y - zones[i].y);
    if (zd < nearZDist) { nearZDist = zd; nearZCid = zones[i].colorId; }
    if (zd <= zones[i].radius + sRad + 2) inAnyZone = true;
  }
  prevState.lastNearestZoneDist = nearZDist;
  prevState.lastNearestZoneCid = nearZCid;
  if (TIER.cleanFixV44) prevState.contactZone = zones.find(z =>
    Math.hypot(s.x-z.x,s.y-z.y) <= z.radius+sRad*0.5)?.id;

  let nearOtherTank = false;
  for (let i = 0; i < enemies.length; i++) {
    const en = enemies[i];
    if (en && en.alive && Math.hypot(en.x - s.x, en.y - s.y) < sRad + (en.radius || 13) + 6) { nearOtherTank = true; break; }
  }

  const ev = s.eventFlags || 0;
  const wallHit = Boolean(ev & EV_WALL_HIT);
  const bouncedWall = Boolean(ev & EV_WALL_BOUNCE);
  const fired = Boolean(ev & EV_FIRED);
  const zoneFx = Boolean(ev & EV_ZONE_FX);
  if (bouncedWall) mem.wallBounce = true;
  if (TIER.cleanFixV42 && wallHit && s.alive && st.tick > 1) mem.safeWallSeen = true;

  // Magazine & Cooldown Online ID
  if (s.weapon === 'normal') {
    if (!s.canShoot && (s.shootCooldown || 0) <= 1e-6 && s.activeBullets >= 3) {
      mem.estMaxBul = s.activeBullets;
      mem.maxBulExact = true;
    } else if (!mem.maxBulExact && s.activeBullets + (s.canShoot ? 1 : 0) > mem.estMaxBul) {
      mem.estMaxBul = s.activeBullets + (s.canShoot ? 1 : 0);
    }
    if (fired && (s.shootCooldown || 0) > 0.01) {
      pushSample(mem.shootCdBuf, s.shootCooldown + dt, 11);
      mem.estShootCd = medianOf(mem.shootCdBuf, mem.estShootCd);
    }
  }

  // 1. Exact Wind ID (from vx = cos(ang)*speed + windVx on clean non-zone non-bounce ticks)
  if (wd > wp + 3 && !wallHit && !bouncedWall && !inAnyZone && !zoneFx && s.speed !== undefined && (!TIER.cleanFixV42 || !fired)) {
    const wx = (s.vx || 0) - Math.cos(s.angle) * s.speed;
    const wy = (s.vy || 0) - Math.sin(s.angle) * s.speed;
    if (Math.hypot(wx, wy) < 120) {
      pushSample(mem.windXBuf, wx, 11);
      pushSample(mem.windYBuf, wy, 11);
      const nwx = medianOf(mem.windXBuf, 0), nwy = medianOf(mem.windYBuf, 0);
      const fwx = Math.abs(nwx) < 0.35 ? 0 : nwx;
      const fwy = Math.abs(nwy) < 0.35 ? 0 : nwy;
      if (TIER.cleanFixV41 && (Math.abs(fwx - mem.estWindVx) > 1.5 || Math.abs(fwy - mem.estWindVy) > 1.5)) mem.sysRev++;
      mem.estWindVx = fwx;
      mem.estWindVy = fwy;
    }
  }

  const ps = prevState.prevSelf;
  if (ps) {
    const pc = s.prevCmd || {};
    const pm = pc.move ?? ((pc.forward ? 1 : 0) - (pc.backward ? 1 : 0));
    const pt = typeof pc.turn === 'number' ? pc.turn : ((pc.turnRight ? 1 : 0) - (pc.turnLeft ? 1 : 0));

    // 2. Wall Bounce Restitution ID
    if (bouncedWall && Math.abs(ps.signedSpd) > 25 && ps.signedSpd * signedSpd < 0) {
      pushSample(mem.bounceRestBuf, clamp(-signedSpd / ps.signedSpd, 0.35, 1.35), 9);
      mem.estWallBounceRest = medianOf(mem.bounceRestBuf, mem.estWallBounceRest);
    }

    // 3. Exact Recoil ID (isolated strictly on EV_FIRED ticks, excluding reverse-clamp floor!)
    if (fired && !wallHit && !bouncedWall && !inAnyZone && !nearOtherTank) {
      const tSpd = pm > 0 ? mem.estFwd : pm < 0 ? -mem.estRev : 0;
      const isBrk = (tSpd === 0) || (ps.signedSpd * tSpd < 0);
      const maxDS = mem.instantMove ? 9999 : (isBrk ? mem.estBrake : mem.estAccel) * dt;
      const predPreFire = ps.signedSpd + clamp(tSpd - ps.signedSpd, -maxDS, maxDS);
      // The observed velocity is integrated before firing, signed speed after.
      const rec = TIER.cleanFixV42
        ? (s.vx - mem.estWindVx) * Math.cos(s.angle) + (s.vy - mem.estWindVy) * Math.sin(s.angle) - signedSpd
        : predPreFire - signedSpd;
      if (TIER.cleanFixV42 && ps.weapon === 'normal' && mem.windXBuf.length && !zoneFx) {
        // Reverse saturation censors the impulse from above. A later clamped
        // shot can never reduce a previously observed full normal impulse.
        mem.estRecoil = Math.max(mem.estRecoil, rec > 1e-6 ? rec : 0);
      } else if (!TIER.cleanFixV42 && rec > 12 && rec < 360 && signedSpd > -mem.estRev * 1.42) {
        pushSample(mem.recoilBuf, rec, 11);
        mem.estRecoil = medianOf(mem.recoilBuf, mem.estRecoil);
      }
    } else if (wd > wp + 3 && !wallHit && !bouncedWall && !inAnyZone && !zoneFx && !nearOtherTank && !pc.shoot) {
      // 4. Clean Kinematics ID (median-stabilized, immune to outliers!)
      const dSpd = signedSpd - ps.signedSpd;
      if (pm > 0 && signedSpd > 30) {
        if (Math.abs(dSpd) < (TIER.cleanFixV42 ? 1e-6 : 0.85)) {
          pushSample(mem.fwdBuf, signedSpd, 15);
          mem.estFwd = medianOf(mem.fwdBuf, mem.estFwd);
        } else if (mem.fwdBuf.length === 0 && signedSpd > mem.estFwd && (!TIER.cleanFixV42 || dSpd > 0)) {
          mem.estFwd = signedSpd;
        }
      }
      if (pm < 0 && signedSpd < -30) {
        if (Math.abs(dSpd) < (TIER.cleanFixV42 ? 1e-6 : 0.85)) {
          pushSample(mem.revBuf, -signedSpd, 15);
          mem.estRev = medianOf(mem.revBuf, mem.estRev);
        } else if (mem.revBuf.length === 0 && -signedSpd > mem.estRev && (!TIER.cleanFixV42 || dSpd < 0)) {
          mem.estRev = -signedSpd;
        }
      }
      const targetSpd = pm > 0 ? mem.estFwd : pm < 0 ? -mem.estRev : 0;
      if (TIER.cleanFixV42 && Math.abs(dSpd) > 1e-6 && Math.abs(dSpd) < 28 &&
          (pm === 0 ? signedSpd !== 0 : pm * dSpd > 0)) {
        // A last partial step into cruise/rest is a lower bound. The largest
        // clean slew in each command regime is the actuator rate.
        const braking = pm === 0 || pm * ps.signedSpd < 0;
        const buf = braking ? mem.brakeBuf : mem.accelBuf;
        const rate = Math.abs(dSpd) / dt;
        buf[0] = Math.max(buf[0] || 0, rate);
        if (braking) mem.estBrake = buf[0]; else mem.estAccel = buf[0];
        mem.inerMoveVotes++; mem.instantMove = false;
      } else if ((!TIER.cleanFixV42 || Math.abs(dSpd) >= 28) && Math.abs(dSpd) > 1.0 && Math.abs(targetSpd - ps.signedSpd) > 20) {
        const acc = Math.abs(dSpd) / dt;
        const reachedTarget = Math.abs(signedSpd - targetSpd) < 1.5;
        if (acc > 2200 && reachedTarget) {
          mem.instMoveVotes++;
        } else if (acc < 1600) {
          mem.inerMoveVotes++;
          const brk = pm === 0 || pm * ps.signedSpd < 0;
          if (brk) { pushSample(mem.brakeBuf, clamp(acc, 45, 1500), 15); mem.estBrake = medianOf(mem.brakeBuf, mem.estBrake); }
          else { pushSample(mem.accelBuf, clamp(acc, 45, 1500), 15); mem.estAccel = medianOf(mem.accelBuf, mem.estAccel); }
        }
        mem.instantMove = mem.instMoveVotes >= 3 && mem.instMoveVotes > mem.inerMoveVotes * 2;
      }
      // Clean Turn Speed & Turn Accel ID
      const dOmg = Math.abs(omg - ps.omg);
      if (Math.abs(pt) > 0.92 && dOmg < 0.04 && Math.abs(omg) > 0.8) {
        pushSample(mem.turnSpdBuf, Math.abs(omg) / Math.abs(pt), 13);
        mem.estTurnSpd = medianOf(mem.turnSpdBuf, mem.estTurnSpd);
      } else if (mem.turnSpdBuf.length === 0 && Math.abs(omg) > mem.estTurnSpd) {
        mem.estTurnSpd = Math.abs(omg);
      }
      if (dOmg > 0.10) {
        const ta = dOmg / dt;
        if (ta > 115 && Math.abs(Math.abs(omg) - Math.abs(pt) * mem.estTurnSpd) < 0.12) mem.instTurnVotes++;
        else if (ta < 95) {
          mem.inerTurnVotes++;
          if (TIER.cleanFixV42) {
            // Proportional steering keeps producing fractional terminal steps.
            // The physical slew is the largest observed clean angular increment.
            mem.turnAccBuf[0] = Math.max(mem.turnAccBuf[0] || 0, ta);
            mem.estTurnAccel = mem.turnAccBuf[0];
          } else {
            pushSample(mem.turnAccBuf, clamp(ta, 4.5, 95), 13);
            mem.estTurnAccel = medianOf(mem.turnAccBuf, mem.estTurnAccel);
          }
        }
        mem.instantTurn = mem.instTurnVotes >= 3 && mem.instTurnVotes > mem.inerTurnVotes * 2;
      }
    }

    // 5. Zone Rule ID (portal / speed / mud / gravity)
    const expX = ps.x + (TIER.cleanFixV42 ? s.vx : ps.vx) * dt;
    const expY = ps.y + (TIER.cleanFixV42 ? s.vy : ps.vy) * dt;
    const driftX = s.x - expX, driftY = s.y - expY;
    const driftMag = Math.hypot(driftX, driftY);
    for (let i = 0; i < zones.length; i++) {
      const z = zones[i], zd = Math.hypot(s.x - z.x, s.y - z.y);
      if (TIER.cleanFixV42) {
        if (wallHit || nearOtherTank) continue;
        const d = Math.hypot(ps.x - z.x, ps.y - z.y);
        if (d <= z.radius + sRad * 0.5 && s.alive) {
          // Surviving a full engine step inside this particular zone rules
          // out contact lethality, even when its colour is shared with a mine.
          if (!mem.localZone.has(z.id)) mem.localZone.set(z.id, 6);
          if (Math.hypot(s.x - ps.x, s.y - ps.y) > 55) mem.localZone.set(z.id, 4);
          else if (zoneFx && !fired && Math.abs(signedSpd) > 8) {
            const ratio = Math.hypot(s.vx - mem.estWindVx, s.vy - mem.estWindVy) / Math.abs(signedSpd);
            if (Math.abs(ratio - 1) > 0.15) {
              const rule = ratio > 1 ? 2 : 3;
              mem.localZone.set(z.id, rule);
              mem.zoneMultiplier[rule] = ratio;
            }
          }
        }
        if (!TIER.cleanFixV44 && d > 0 && d < z.radius * 4.5 && driftMag > 0.12 && driftMag < 4.5 &&
            (driftX * (z.x - ps.x) + driftY * (z.y - ps.y)) > 0.999 * driftMag * d &&
            !zones.some(other => other !== z && Math.hypot(ps.x - other.x, ps.y - other.y) < other.radius * 4.5)) {
          mem.localZone.set(z.id, 5);
          mem.pullGain = Math.max(mem.pullGain, driftMag * d / dt);
        }
        continue;
      }
      if (zd <= z.radius + sRad * 0.65) {
        if (Math.hypot(s.x - ps.x, s.y - ps.y) > 55) mem.zoneRule[z.colorId] = 4;
        else if (spd > Math.max(mem.estFwd, mem.estRev) * 1.28) mem.zoneRule[z.colorId] = 2;
        else if (pm !== 0 && spd > 8 && spd < Math.min(mem.estFwd, mem.estRev) * 0.62 && wd > wp + 4) mem.zoneRule[z.colorId] = 3;
      } else if (wd > wp + 3 && !wallHit && zd > 14 && zd < z.radius * 4.5 && driftMag > 0.25 && driftMag < 4.5) {
        const dot = (driftX * (z.x - ps.x) + driftY * (z.y - ps.y)) / (driftMag * zd);
        if (dot > 0.80 && !mem.zoneRule[z.colorId]) mem.zoneRule[z.colorId] = 5;
      }
    }
    if (TIER.cleanFixV44 && zones.length && !wallHit && !nearOtherTank)
      observePullV44(mem,zones,ps,s.x,s.y,s.vx,s.vy,dt);
  }
  prevState.prevSelf = { x: s.x, y: s.y, vx: s.vx || 0, vy: s.vy || 0, ang: s.angle, signedSpd, spd, omg, weapon: s.weapon };
  if (TIER.cleanFixV43) prevState.prevSelf.tick = st.tick;

  // 6. Enemy Death & Zone Observation
  if (TIER.cleanFixV44 && !mem.wallLethal) {
    for (const [id, pe] of prevState.prevEnemies) {
      if (!pe.alive || pe.tick !== st.tick-1) continue;
      const en = enemies.find(t => t.id === id);
      if (en?.alive) continue;
      const x = en?.x ?? pe.x, y = en?.y ?? pe.y, r = pe.radius;
      if (world.wallDist(x,y) > r + world.half + 4.5) continue;
      if (zoneFx) {
        // The shared event bit can mean either a kill or our own zone effect.
        const selfEffect = ps && zones.some(z => Math.hypot(ps.x-z.x,ps.y-z.y)<=z.radius+sRad*0.5 &&
          [2,3,4].includes(observedZoneRuleV42(mem,z)));
        if (!selfEffect || (fired && (ps.weapon==='laser' ||
            Math.hypot(s.x-x,s.y-y)<=sRad+r+mem.estBulSpd*dt+mem.estBulRad+10))) continue;
      }
      if (!en) {
        // A missing contact can also have left sensor range. Require a
        // projected collision still inside the last observed visibility radius.
        world.resolve(x+pe.vx*dt,y+pe.vy*dt,r);
        if (!world.collided || Math.hypot(world.x-s.x,world.y-s.y) > pe.range) continue;
      }
      if (zones.some(z => observedZoneRuleV42(mem,z) <= 1 &&
          Math.hypot(pe.x-z.x,pe.y-z.y) <= z.radius+r*0.5+1)) continue;
      let possibleHit = false;
      for (const [bid,b] of prevState.prevBullets) {
        if (Math.hypot(x-b.x,y-b.y) <= r+b.r+b.spd*dt+1 && !st.bullets.some(cur=>cur.id===bid)) {
          possibleHit = true; break;
        }
      }
      if (!possibleHit) { mem.wallLethal = true; mem.sysRev++; }
    }
  }
  for (let i = 0; i < enemies.length; i++) {
    const e = enemies[i], pe = prevState.prevEnemies.get(e.id);
    if (TIER.cleanFixV43 && st.tick > 1 && !mem.safeWallSeen && e.alive) {
      if (e.eventFlags & EV_WALL_HIT) mem.safeWallSeen = true;
      else if (pe?.alive && pe.tick === st.tick-1 && world.wallDist(pe.x,pe.y) <= (e.radius||13)+world.half+0.5) {
        if (TIER.cleanFixV44) world.resolve(pe.x+e.vx*dt,pe.y+e.vy*dt,e.radius||13);
        mem.safeWallSeen = !TIER.cleanFixV44 || world.collided;
      }
    }
    if (pe && pe.alive && !e.alive && (!TIER.cleanFixV41 || (pe.tick === st.tick - 1 && !zoneFx))) {
      let nearB = false;
      for (let j = 0; j < st.bullets.length; j++) if (Math.hypot(st.bullets[j].x - e.x, st.bullets[j].y - e.y) < 38) { nearB = true; break; }
      if (TIER.cleanFixV41 && !nearB) {
        // The engine consumes a killing round before the next observation. A
        // missing round within one step of the hull makes the death ambiguous.
        for (const [id, b] of prevState.prevBullets) {
          const reach = (e.radius || 13) + b.r + b.spd * dt;
          if (Math.hypot(b.x - e.x, b.y - e.y) <= reach && !st.bullets.some(cur => cur.id === id)) {
            nearB = true;
            break;
          }
        }
      }
      if (!nearB) {
        let hitM = false;
        for (let zi = 0; zi < zones.length; zi++) {
          const z = zones[zi];
          if (TIER.cleanFixV44) {
            if (observedZoneRuleV42(mem,z)<=1 && Math.hypot(pe.x-z.x,pe.y-z.y)<=z.radius+(e.radius||13)*0.5) {
              mem.localZone.set(z.id,1); break;
            }
          } else if (Math.hypot(e.x - z.x, e.y - z.y) <= z.radius + (e.radius || 13) + 8) { mem.zoneRule[z.colorId] = 1; hitM = true; mem.sysRev++; break; }
        }
        if (!TIER.cleanFixV44 && !hitM && world.wallDist(e.x, e.y) <= (e.radius || 13) + world.half + 6) {
          if (TIER.cleanFixV41) world.resolve(pe.x + e.vx * dt, pe.y + e.vy * dt, e.radius || 13);
          if (!TIER.cleanFixV41 || (world.collided && Math.hypot(world.x - e.x, world.y - e.y) < 1e-5)) {
            mem.wallLethal = true; mem.sysRev++;
          }
        }
      }
    }
    if (TIER.cleanFixV42 && pe?.tick === st.tick - 1 && pe.alive && e.alive) {
      if (TIER.cleanFixV44 && zones.length && !nearOtherTank &&
          world.wallDist(e.x,e.y) > (e.radius||13)+world.half+4)
        observePullV44(mem,zones,pe,e.x,e.y,e.vx,e.vy,dt);
      for (const z of zones) {
        if (!mem.localZone.has(z.id) && Math.hypot(pe.x-z.x, pe.y-z.y) <= z.radius) mem.localZone.set(z.id, 6);
      }
    } else if (!TIER.cleanFixV42 && pe && pe.alive && e.alive) {
      const espd = Math.hypot(e.vx || 0, e.vy || 0);
      for (let zi = 0; zi < zones.length; zi++) {
        const z = zones[zi];
        if (Math.hypot(e.x - z.x, e.y - z.y) <= z.radius + 8) {
          if (Math.hypot(e.x - pe.x, e.y - pe.y) > 55) mem.zoneRule[z.colorId] = 4;
          else if (espd > Math.max(mem.estFwd, mem.estRev) * 1.28) mem.zoneRule[z.colorId] = 2;
        }
      }
    }
    prevState.prevEnemies.set(e.id, { x: e.x, y: e.y, alive: e.alive, tick: st.tick });
    if (TIER.cleanFixV44) Object.assign(prevState.prevEnemies.get(e.id), {
      radius:e.radius || 13, vx:e.vx || 0, vy:e.vy || 0, range:Math.hypot(e.x-s.x,e.y-s.y),
    });
  }

  // 7. Bullet Ballistics + Absorb / Phase1 / Homing / Curve / SelfSafeTime / Lifetime ID
  const curIds = new Set();
  let enemyBulSeen = 0;
  for (let i = 0; i < st.bullets.length; i++) {
    const b = st.bullets[i]; curIds.add(b.id);
    if (TIER.cleanFixV42 && b.kind === 'normal') mem.oldestBullet = Math.max(mem.oldestBullet, b.age);
    if (b.owner !== s.id) enemyBulSeen++;
    const bspd = Math.hypot(b.vx, b.vy), bang = Math.atan2(b.vy, b.vx), pb = prevState.prevBullets.get(b.id);
    if (b.radius && b.radius > 1.5 && (b.kind || 'normal') === 'normal') mem.estBulRad = b.radius;
    if (!pb && (b.kind || 'normal') === 'normal' && (b.age || 0) < 0.08 && (b.bounces || 0) === 0 && bspd > 40) {
      if (TIER.cleanFixV44 && b.age > 0 && b.age <= dt+1e-8) {
        // A just-fired projectile may already have spent its pass on the
        // muzzle tick. Only accept a segment anchored at its observed owner.
        const owner = aliveTanks.find(t=>t.id===b.owner);
        if (owner) {
          const muzzle = world.muzzle(owner.x,owner.y,owner.angle,owner.radius);
          if (Math.hypot(muzzle.x+b.vx*dt-b.x,muzzle.y+b.vy*dt-b.y)<1e-4) {
            world.castExact(muzzle.x,muzzle.y,b.vx*dt,b.vy*dt,(b.radius||mem.estBulRad)+world.half);
            if (world.hitAxis) {
              prevState.phasedBullets.add(b.id); mem.phaseVotes++;
              if (mem.bulWallMode!=='phase1') { mem.bulWallMode='phase1'; mem.sysRev++; }
            }
          }
        }
      }
      pushSample(mem.bulSpdBuf, bspd, 15);
      const ns = medianOf(mem.bulSpdBuf, bspd);
      if (Math.abs(ns - mem.estBulSpd) > 8) mem.sysRev++;
      mem.estBulSpd = ns;
      mem.bulSamples++;
    } else if (pb) {
      if (b.owner === s.id && (b.bounces || 0) === 0 && !pb.canHitSelf && b.canHitSelf) {
        pushSample(mem.selfSafeBuf, clamp(b.age || 0.13, 0.05, 0.35), 9);
        mem.estSelfSafe = medianOf(mem.selfSafeBuf, mem.estSelfSafe);
      }
      const bounced = (b.bounces || 0) > pb.bounces;
      if (bounced) {
        mem.reflectVotes++;
        const nearOuter = pb.x <= world.minX + pb.r + 12 || pb.x >= world.maxX - pb.r - 12 || pb.y <= world.minY + pb.r + 12 || pb.y >= world.maxY - pb.r - 12;
        if (pb.bounces === 0 && !pb.phased && !nearOuter) {
          mem.firstBounceReflectVotes++;
          if (mem.firstBounceReflectVotes >= 3 && mem.phaseVotes === 0) mem.bulWallMode = 'reflect';
        }
        if (pb.spd > 40 && (b.bounces - pb.bounces) === 1) {
          pushSample(mem.bMulBuf, clamp(bspd / pb.spd, 0.60, 1.45), 11);
          const nm = medianOf(mem.bMulBuf, 1.0);
          if (Math.abs(nm - mem.estBounceMul) > 0.03) mem.sysRev++;
          mem.estBounceMul = nm;
        }
      } else {
        // Exact Phase1 wall-piercing detection using castExact with bullet+wall pad!
        if (!pb.phased && (b.bounces || 0) === 0 && Math.abs(angleDiff(pb.ang, bang)) < 0.05 && (mem.phaseVotes > 0 || mem.firstBounceReflectVotes < 4)) {
          const ddx = b.x - pb.x, ddy = b.y - pb.y;
          if (ddx * ddx + ddy * ddy > 1.5) {
            world.castExact(pb.x, pb.y, ddx, ddy, pb.r + world.half);
            if (world.hitAxis !== 0) {
              mem.phaseVotes++;
              prevState.phasedBullets.add(b.id);
              if (mem.bulWallMode !== 'phase1') { mem.bulWallMode = 'phase1'; mem.sysRev++; }
            }
          }
        }
        const acc = clamp((bspd - pb.spd) / dt, -110, 110);
        if (Math.abs(acc) > 2.5) {
          pushSample(mem.bulAccBuf, acc, 13);
          const na = medianOf(mem.bulAccBuf, 0);
          if (Math.abs(na - mem.estBulAccel) > 4) mem.sysRev++;
          mem.estBulAccel = na;
        }
        const dA = norm(bang - pb.ang) / dt;
        if (Math.abs(dA) > 0.04 && Math.abs(dA) < 3.2) {
          let bestD = Infinity, bestDir = 0;
          for (let ti = 0; ti < aliveTanks.length; ti++) {
            const tk = aliveTanks[ti];
            if (tk.id === b.owner && (b.age || 0) < mem.estSelfSafe && (b.bounces || 0) === 0) continue;
            const d = Math.hypot(tk.x - pb.x, tk.y - pb.y);
            if (d < bestD && d > 8) { bestD = d; bestDir = angleDiff(pb.ang, Math.atan2(tk.y - pb.y, tk.x - pb.x)); }
          }
          if (TIER.cleanFixV42) {
            // Saturated left/right turns give C+H and C-H independently.
            // Keep both signs across bullets; a median over signed rates makes
            // pure homing appear to be a constant curve.
            if (Math.abs(bestDir) > Math.abs(dA) * dt + 0.035) {
              pushSample(bestDir > 0 ? mem.leftRates : mem.rightRates, dA, 11);
              const left = medianOf(mem.leftRates, NaN), right = medianOf(mem.rightRates, NaN);
              if (mem.leftRates.length >= 2 && mem.rightRates.length >= 2) {
                const h = Math.max(0, (left - right) / 2), c = (left + right) / 2;
                if (Math.abs(h - mem.estBulHoming) + Math.abs(c - mem.estBulCurve) > 0.02) mem.sysRev++;
                mem.estBulHoming = h; mem.estBulCurve = c;
              }
            }
          } else {
            pushSample(mem.curveBuf, dA, 19);
            if (Math.abs(bestDir) > 0.10) pushSample(mem.homingBuf, dA * (bestDir > 0 ? 1 : -1), 19);
            if (mem.curveBuf.length >= 3) {
              const medC = medianOf(mem.curveBuf, 0);
              const medH = medianOf(mem.homingBuf, 0);
              let newH = 0, newC = 0;
              if (mem.homingBuf.length >= 3 && medH > Math.abs(medC) + 0.14 && medH > 0.22) {
                newH = clamp(medH, 0, 2.4);
              } else {
                newC = clamp(medC, -2.0, 2.0);
              }
              if (TIER.cleanFixV41 && (Math.abs(newH - mem.estBulHoming) > 0.08 || Math.abs(newC - mem.estBulCurve) > 0.08)) {
                mem.sysRev++;
              }
              mem.estBulHoming = newH;
              mem.estBulCurve = newC;
            }
          }
        }
      }
    }
    prevState.prevBullets.set(b.id, {
      x: b.x, y: b.y, vx: b.vx, vy: b.vy, spd: bspd, ang: bang, r: b.radius || 3.5,
      bounces: b.bounces || 0, age: b.age || 0, kind: b.kind || 'normal',
      canHitSelf: !!b.canHitSelf, phased: prevState.phasedBullets.has(b.id),
    });
  }
  if (!mem.maxBulExact && enemyBulSeen > mem.estMaxBul) mem.estMaxBul = enemyBulSeen;

  for (const [id, pb] of prevState.prevBullets.entries()) {
    if (!curIds.has(id)) {
      let nearTank = false;
      for (let ti = 0; ti < aliveTanks.length; ti++) {
        if (Math.hypot(aliveTanks[ti].x - pb.x, aliveTanks[ti].y - pb.y) < 38) { nearTank = true; break; }
      }
      if (!nearTank && pb.kind === 'normal' && pb.spd > 40) {
        world.castExact(pb.x, pb.y, pb.vx * dt * 2.2, pb.vy * dt * 2.2, pb.r + world.half);
        const hitWall = world.hitAxis !== 0;
        if (hitWall && pb.age < 2.2 && pb.bounces === 0 && mem.bulWallMode !== 'phase1') {
          mem.absorbVotes++;
          if (mem.absorbVotes >= 2 && mem.reflectVotes === 0 && mem.bulWallMode !== 'absorb') {
            mem.bulWallMode = 'absorb';
            mem.sysRev++;
          }
        } else if (!hitWall && pb.age > 1.0) {
          pushSample(mem.bulLifeBuf, clamp(pb.age + dt, 1.1, 14.0), 11);
          mem.estBulLife = medianOf(mem.bulLifeBuf, mem.estBulLife);
        }
      }
      prevState.prevBullets.delete(id);
      prevState.phasedBullets.delete(id);
    }
  }
}

// UniTank Strict-Blind Online-SysID V4 — Part 2: Adaptive 60Hz Swept-Segment Physics + Coupled Minimax.
// Concatenated between `unitank_sysid_v4_core.js` and `unitank_sysid_v4_planner.js`.

function headingTurnCmdV4(mem, ang, omega, targetAng) {
  const diff = angleDiff(ang, targetAng);
  if (mem.instantTurn) return clamp(diff / (Math.max(0.5, mem.estTurnSpd) * DT), -1, 1);
  if (TIER.cleanFixV42) {
    // Invert the discrete stopping angle: w, w-dw, ..., 0. Command the
    // largest next angular speed that can still stop exactly on this bearing.
    const dw = mem.estTurnAccel * DT, angle = Math.abs(diff);
    const n = Math.max(1,Math.ceil((Math.sqrt(1 + 8 * angle / (DT * dw)) - 1) / 2));
    const w = angle / (n * DT) + dw * (n - 1) / 2;
    return clamp(Math.sign(diff) * w / mem.estTurnSpd,-1,1);
  }
  const stopDist = (omega * Math.abs(omega)) / (2 * Math.max(4.5, mem.estTurnAccel));
  if (Math.abs(diff) < 0.012 && Math.abs(omega) < 0.32) return 0;
  return clamp((diff - stopDist) / 0.085, -1, 1);
}

function observedZoneRuleV42(mem, z) {
  return mem.localZone.get(z.id) ?? (mem.zoneRule[z.colorId] === 1 ? 1 : 0);
}

function zoneRuleV4(mem, z) {
  return TIER.cleanFixV42 ? (z.identifiedRule ?? observedZoneRuleV42(mem, z)) : (mem.zoneRule[z.colorId] || 0);
}

function stepAdaptiveTank60V4(world, mem, st, moveDir, turnRate, sRad, zones) {
  const tOmg = clamp(turnRate, -1, 1) * mem.estTurnSpd;
  if (mem.instantTurn) st.omega = tOmg;
  else { const mdo = mem.estTurnAccel * DT; st.omega += clamp(tOmg - st.omega, -mdo, mdo); }
  st.ang = norm(st.ang + st.omega * DT);

  const tSpd = moveDir > 0 ? mem.estFwd : moveDir < 0 ? -mem.estRev : 0;
  if (mem.instantMove) st.spd = tSpd;
  else {
    const brk = (tSpd === 0) || (st.spd * tSpd < 0);
    const mds = (brk ? mem.estBrake : mem.estAccel) * DT;
    st.spd += clamp(tSpd - st.spd, -mds, mds);
  }

  let speedMult = 1.0, gx = 0, gy = 0;
  if (zones && zones.length) {
    for (let zi = 0; zi < zones.length; zi++) {
      const z = zones[zi], rr = zoneRuleV4(mem, z);
      if (rr !== 2 && rr !== 3 && rr !== 5) continue;
      const zd = TIER.cleanFixV42 ? Math.sqrt(sq(st.x-z.x) + sq(st.y-z.y)) : Math.hypot(st.x - z.x, st.y - z.y);
      if (rr === 2 && zd <= z.radius + sRad * 0.5) speedMult = TIER.cleanFixV42 ? mem.zoneMultiplier[rr] : 1.55;
      else if (rr === 3 && zd <= z.radius + sRad * 0.5) speedMult = TIER.cleanFixV42 ? mem.zoneMultiplier[rr] : 0.45;
      else if (rr === 5 && zd > 12 && zd < z.radius * 4.5) {
        const pull = TIER.cleanFixV42 ? mem.pullGain * DT / Math.max(24, zd) : (120 * DT / Math.max(24, zd)) * 18;
        gx += ((z.x - st.x) / zd) * pull;
        gy += ((z.y - st.y) / zd) * pull;
      }
    }
  }

  const ox = st.x, oy = st.y;
  const candX = ox + gx + (Math.cos(st.ang) * st.spd * speedMult + mem.estWindVx) * DT;
  const candY = oy + gy + (Math.sin(st.ang) * st.spd * speedMult + mem.estWindVy) * DT;
  world.resolve(candX, candY, sRad);
  if (world.collided && !mem.instantMove) {
    if (mem.wallBounce) {
      const rest = mem.estWallBounceRest || 0.85;
      st.spd = clamp(-st.spd * rest, -mem.estRev * 1.4, mem.estFwd * 1.4);
    } else {
      const mv = Math.hypot(world.x - ox, world.y - oy) / DT;
      if (Math.abs(st.spd) > mv + 1) st.spd = Math.sign(st.spd) * mv;
    }
  }
  st.x = world.x; st.y = world.y;
  return world.collided;
}

// Exact 60Hz adaptive bullet step matching unitank_game.js stepUniBulletPhysics!
function stepAdaptiveBullet60V4(world, mem, sim, dt, homingTargets) {
  let bSpd = Math.hypot(sim.vx, sim.vy);
  if (bSpd < 10 || sim.rem <= 0) return;

  let dAng = 0;
  if (Math.abs(mem.estBulCurve) > 0.03) dAng += mem.estBulCurve * dt;
  if (mem.estBulHoming > 0.14 && homingTargets && homingTargets.length) {
    let bestD = Infinity, nearest = null;
    for (let k = 0; k < homingTargets.length; k++) {
      const t = homingTargets[k];
      if (TIER.cleanFixV42 ? ((t.id === sim.owner || (sim.isOwn && t.isSelf)) && sim.age + dt < mem.estSelfSafe - 1e-8 && sim.bounces === 0)
          : (sim.isOwn && t.isSelf && sim.age < mem.estSelfSafe && sim.bounces === 0)) continue;
      const dx = t.x - sim.x, dy = t.y - sim.y;
      const d = TIER.cleanFixV45 ? dx*dx + dy*dy : Math.hypot(dx,dy);
      if (d < bestD && d > (TIER.cleanFixV45 ? 1e-6 : 1e-3)) { bestD = d; nearest = t; }
    }
    if (nearest !== null) {
      const bestAng = Math.atan2(nearest.y-sim.y, nearest.x-sim.x);
      const maxH = mem.estBulHoming * dt;
      dAng += clamp(angleDiff(Math.atan2(sim.vy, sim.vx), bestAng), -maxH, maxH);
    }
  }
  if (dAng !== 0) {
    const cs = Math.cos(dAng), sn = Math.sin(dAng);
    const nvx = sim.vx * cs - sim.vy * sn, nvy = sim.vx * sn + sim.vy * cs;
    sim.vx = nvx; sim.vy = nvy;
  }
  if (Math.abs(mem.estBulAccel) > 2.5) {
    const nsp = clamp(bSpd + mem.estBulAccel * dt, 65, 900);
    const sc = nsp / bSpd;
    sim.vx *= sc; sim.vy *= sc; bSpd = nsp;
  }

  const pad = sim.r + world.half;
  if (mem.bulWallMode === 'phase1' && !sim.phased) {
    const dx = sim.vx * dt, dy = sim.vy * dt;
    world.castExact(sim.x, sim.y, dx, dy, pad);
    if (world.hitAxis !== 0) {
      const nx = sim.x + dx, ny = sim.y + dy;
      sim.x = nx; sim.y = ny; sim.phased = true;
      sim.age += dt; sim.rem -= dt;
      if (nx < world.minX - 10 || nx > world.maxX + 10 || ny < world.minY - 10 || ny > world.maxY + 10) sim.rem = 0;
      return;
    }
    sim.x += dx; sim.y += dy;
    sim.age += dt; sim.rem -= dt;
    return;
  }

  let remDt = dt;
  for (let it = 0; it < 5 && remDt > 1e-6; it++) {
    const dx = sim.vx * remDt, dy = sim.vy * remDt;
    world.castExact(sim.x, sim.y, dx, dy, pad);
    if (!world.hitAxis) {
      sim.x += dx; sim.y += dy; break;
    }
    const adv = Math.max(0, world.hitT - 1e-4);
    sim.x += dx * adv; sim.y += dy * adv;
    if (mem.bulWallMode === 'absorb') { sim.rem = 0; return; }
    if (world.hitAxis === 1) sim.vx = -sim.vx; else sim.vy = -sim.vy;
    sim.bounces++;
    if (Math.abs(mem.estBounceMul - 1.0) > 0.03) {
      const nsp = clamp(bSpd * mem.estBounceMul, 65, 900);
      const sc = nsp / bSpd;
      sim.vx *= sc; sim.vy *= sc; bSpd = nsp;
    }
    remDt *= Math.max(0, 1 - world.hitT);
  }
  sim.age += dt; sim.rem -= dt;
}

// Test the issued input, then release both controls until longitudinal speed
// reaches zero. Keep a short drift lookahead when the observed wind persists.
function canBrakeV42(world, mem, pose, move, turn, radius, zones, guardWalls = mem.wallLethal || !mem.safeWallSeen) {
  const st = { ...pose };
  const stopTicks = mem.instantMove ? 1 : Math.ceil((Math.abs(st.spd) + mem.estAccel * DT) / (mem.estBrake * DT)) + 1;
  const driftTicks = Math.hypot(mem.estWindVx, mem.estWindVy) > 1 ? 28 : 0;
  for (let t = 0; t <= Math.max(stopTicks, driftTicks); t++) {
    const col = stepAdaptiveTank60V4(world, mem, st, t ? 0 : move, t ? 0 : turn, radius, zones);
    if (guardWalls && col) return false;
    for (const z of zones) {
      if (zoneRuleV4(mem, z) <= 1 && Math.hypot(st.x - z.x, st.y - z.y) <= z.radius + radius * 0.5 + 0.25) return false;
    }
    if (t >= driftTicks && st.spd === 0) break;
  }
  return true;
}

function canBrakeUnprovenWallV44(world,mem,pose,move,aim,radius,zones) {
  // With measured actuators and sustained drift, canBrakeV42 already
  // projects the issued command, braking and the subsequent drift. Adding a
  // second powered tick here tests a different stopping position.
  const measuredDrift = TIER.cleanFixV45 && Math.hypot(mem.estWindVx,mem.estWindVy)>1 &&
    (mem.instantMove || (mem.accelBuf.length && mem.brakeBuf.length));
  const turn = headingTurnCmdV4(mem,pose.ang,pose.omega,aim);
  if (!measuredDrift && stepAdaptiveTank60V4(world,mem,pose,move,turn,radius,zones)) return false;
  return canBrakeV42(world,mem,pose,move,turn,radius,zones,true);
}

function bulletLifetimeV42(mem) {
  if (mem.bulLifeBuf.length && mem.oldestBullet <= mem.estBulLife) return mem.estBulLife;
  // While expiry is censored, a projectile still visible at the prior's limit
  // needs a full evasive horizon. Use the same bound before and after launch.
  return Math.max(mem.oldestBullet + 1, mem.estBulLife * 1.25);
}

function shotHorizonV42(mem, speed) {
  const life = bulletLifetimeV42(mem);
  const curved = mem.estBulHoming > 0.14 || Math.abs(mem.estBulCurve) > 0.14;
  const straight = clamp(0.92 + 0.55 * (Math.abs(speed) + mem.estRecoil) / mem.estBrake, 1.04, 1.97);
  return Math.ceil((curved ? life : Math.min(life, straight)) / DT);
}

// The firing pose includes this tick's motion. The projectile takes its first
// step before the shooter gets another control input. A null aim releases turn.
function shotPathSafeV42(world, mem, pose, move, aim, shooter, enemy, zones, speed, radius, ticks) {
  const me = { ...pose, spd: clamp(pose.spd - mem.estRecoil, -mem.estRev * 1.6, mem.estFwd * 1.6) };
  const foe = { x: enemy.x, y: enemy.y, ang: enemy.angle, spd: enemy.speed || 0, omega: enemy.omega || 0 };
  const muzzle = world.muzzle(me.x, me.y, me.ang, shooter.radius);
  const bullet = { ...muzzle, vx: Math.cos(me.ang) * speed, vy: Math.sin(me.ang) * speed,
    r: radius, age: 0, rem: ticks * DT, bounces: 0, isOwn: true, owner: shooter.id };
  const targets = [{ id: shooter.id, isSelf: true }, { id: enemy.id }];
  const foeMove = Math.sign(foe.spd);
  const tight = world.cellW < 64 || speed < 185, homing = mem.estBulHoming > 0.14;
  const margin = aim === null ? (homing ? 3.8 : tight ? 1.9 : 2.5) : (homing ? 8.2 : tight ? 5.3 : 6.2);
  const hitR2 = sq(shooter.radius + radius + (TIER.cleanFixV43 ? 0.55 + margin : 1));
  for (let t = 0; t < ticks; t++) {
    if (t) {
      const turn = aim === null ? 0 : headingTurnCmdV4(mem, me.ang, me.omega, aim);
      const col = stepAdaptiveTank60V4(world, mem, me, move, turn, shooter.radius, zones);
      // The planner already checked the actual movement and the post-recoil
      // stopping envelope. A hypothetical mine several seconds down the
      // continued path is not a consequence of pulling the trigger.
      if (!TIER.cleanFixV44 || mem.estRecoil > 1e-6) {
        if (mem.wallLethal && col && t * DT <= Math.abs(pose.spd - mem.estRecoil) / mem.estBrake) return false;
        for (const z of zones) if (zoneRuleV4(mem,z) <= 1 &&
          Math.hypot(me.x-z.x,me.y-z.y) <= z.radius + shooter.radius * 0.5) return false;
      }
    }
    stepAdaptiveTank60V4(world, mem, foe, foeMove, 0, enemy.radius, zones);
    targets[0].x = me.x; targets[0].y = me.y; targets[1].x = foe.x; targets[1].y = foe.y;
    const x = bullet.x, y = bullet.y;
    stepAdaptiveBullet60V4(world, mem, bullet, DT, targets);
    if (bullet.rem <= 0 && mem.bulWallMode === 'absorb') return true;
    if (TIER.cleanFixV43 && t <= 1 && bullet.bounces > 0 && mem.bulWallMode !== 'absorb') return false;
    if ((bullet.bounces || bullet.age >= mem.estSelfSafe - 1e-8) &&
        pointSegDistSq(me.x, me.y, x, y, bullet.x, bullet.y) <= hitR2) return false;
    // Only truncate on contact robust to a change in enemy input. A long
    // speculative lead must still be checked for a later return to the owner.
    const sec = (t + 1) * DT;
    const travel = Math.max(mem.estFwd, mem.estRev) * sec;
    const uncertainty = mem.instantMove ? 2 * travel :
      Math.min(2 * travel, (Math.max(mem.estBrake, mem.estAccel) + Math.abs(foe.spd) * mem.estTurnSpd) * sec * (sec + DT));
    const hitRad = enemy.radius + radius - uncertainty;
    if (hitRad > 0 && pointSegDistSq(foe.x, foe.y, x, y, bullet.x, bullet.y) < hitRad * hitRad) return true;
  }
  return true;
}

function firePathsSafeV43(world, mem, pose, move, followAng, snap, shooter, enemy, zones, speed, radius, ticks) {
  const safe = (m, a) => shotPathSafeV42(world, mem, pose, m, a, shooter, enemy, zones, speed, radius, ticks);
  if (!safe(move, followAng)) return false;
  if (snap && followAng !== pose.ang && !safe(move, pose.ang)) return false;
  return (!move && !pose.omega && followAng === pose.ang) || safe(0, null);
}

// Fast 60Hz swept-segment frame risk check (ZERO bullet tunneling at any speed up to 900 px/s!)
// Real tuple: [ax, ay, dx, dy, invLen2, hitR2] -> returns -1 on exact collision, else grazing risk >= 0.
// Ghost tuple: [ax, ay, dx, dy, invLen2, weight] -> returns max ghost risk >= 0.
function bulletRisk60Adaptive(frame, x, y, isGhost, bboxPad, warnAdd2, farR2) {
  let out = 0;
  for (let j = 0; j < frame.length; j += 6) {
    const ax = frame[j], ay = frame[j + 1];
    const dx = frame[j + 2], dy = frame[j + 3];
    // Segment-safe AABB quick reject (never misses fast 12-20px/tick bullets!)
    const minBx = dx >= 0 ? ax : ax + dx, maxBx = dx >= 0 ? ax + dx : ax;
    if (x < minBx - bboxPad || x > maxBx + bboxPad) continue;
    const minBy = dy >= 0 ? ay : ay + dy, maxBy = dy >= 0 ? ay + dy : ay;
    if (y < minBy - bboxPad || y > maxBy + bboxPad) continue;
    const d2 = segmentD2(x, y, ax, ay, dx, dy, frame[j + 4]);
    if (isGhost) {
      if (d2 < farR2) {
        const v = frame[j + 5] * (d2 <= warnAdd2 ? 22 + (farR2 - d2) * 0.062 : (farR2 - d2) * 0.036);
        if (v > out) out = v;
      }
    } else {
      const hitR2 = frame[j + 5];
      if (d2 <= hitR2 + 0.35) return -1;
      if (d2 < farR2) {
        if (d2 < hitR2 + warnAdd2) out += 82 + (hitR2 + warnAdd2 - d2) * 1.15;
        else out += (farR2 - d2) * 0.052;
      }
    }
  }
  return out;
}

function muzzleDirectHitAdaptiveV4(world, ax, ay, aAng, aRad, bx, by, targetR, bRad, maxD, bulWallMode, tickDistance = 0) {
  const muz = world.muzzle(ax, ay, aAng, aRad);
  const ux = Math.cos(aAng), uy = Math.sin(aAng);
  const pad = bRad + world.half;
  if (bulWallMode === 'phase1') {
    const ex = muz.x + ux * maxD, ey = muz.y + uy * maxD;
    const ht = segCircleHit(muz.x, muz.y, ex, ey, bx, by, targetR);
    if (ht === null) return -1;
    const dHit = maxD * ht;
    world.castExact(muz.x, muz.y, ux * dHit, uy * dHit, pad);
    if (!world.hitAxis) return dHit;
    const w1 = dHit * world.hitT;
    const skip = TIER.cleanFixV44 && tickDistance > 0 ?
      Math.ceil(w1/tickDistance)*tickDistance-w1+1e-7 : pad * 2 + 3;
    const px = muz.x + ux * (w1 + skip), py = muz.y + uy * (w1 + skip);
    const rem = dHit - (w1 + skip);
    if (rem <= 0) return dHit;
    world.castExact(px, py, ux * rem, uy * rem, pad);
    return !world.hitAxis ? dHit : -1;
  }
  world.castExact(muz.x, muz.y, ux * maxD, uy * maxD, pad);
  let wDist = world.hitAxis ? maxD * world.hitT : maxD;
  if (TIER.cleanFixV46 && world.hitAxis && bulWallMode==='absorb' && tickDistance>0) {
    // The whole wall-contact step is discarded before the engine tests hulls.
    wDist=Math.max(0,(Math.ceil(wDist/tickDistance)-1)*tickDistance);
  }
  const ht = segCircleHit(muz.x, muz.y, muz.x + ux * wDist, muz.y + uy * wDist, bx, by, targetR);
  return ht === null ? -1 : wDist * ht;
}

function evalAdaptiveUndodgeableShotV4(world, mem, ax, ay, aAng, aRad, aCanFire, bx, by, bAng, bRadTank, bVx, bVy, bSpd, bulRad, exactBarrel = false) {
  if (!aCanFire) return 0;
  const maxCheckD = clamp(bSpd * 0.85, 195, 390);
  const dx = bx - ax, dy = by - ay, d2 = dx * dx + dy * dy;
  if (d2 > maxCheckD * maxCheckD) return 0;
  const d = Math.sqrt(d2);
  if (d < 1e-3) return 1.0;

  const targetR = bRadTank + bulRad - 0.4;
  let hitDist = muzzleDirectHitAdaptiveV4(world, ax, ay, aAng, aRad, bx, by, targetR, bulRad, maxCheckD, mem.bulWallMode,bSpd*DT);
  let aimErr = 0, shotA = aAng;
  if (hitDist < 0) {
    if (exactBarrel) return 0;
    shotA = Math.atan2(dy, dx);
    aimErr = Math.abs(angleDiff(aAng, shotA));
    if (aimErr > 0.18) return 0;
    hitDist = muzzleDirectHitAdaptiveV4(world, ax, ay, shotA, aRad, bx, by, targetR, bulRad, maxCheckD, mem.bulWallMode,bSpd*DT);
    if (hitDist < 0) return 0;
  }

  const maxBSpd = Math.max(mem.estFwd, mem.estRev);
  const vClosing = clamp(-(bVx * dx + bVy * dy) / d, -maxBSpd, maxBSpd);
  const vRel = Math.max(115, bSpd + vClosing * 0.85);
  const tFly = Math.max(0.01, hitDist / vRel);

  const perpV0 = Math.abs(-Math.sin(shotA) * bVx + Math.cos(shotA) * bVy);
  const offPerp = Math.min(Math.abs(angleDiff(bAng, shotA + HALF_PI)), Math.abs(angleDiff(bAng, shotA - HALF_PI)));
  const sinMid = Math.sin(Math.min(HALF_PI, Math.max(0, HALF_PI - offPerp) + mem.estTurnSpd * 0.45 * tFly));
  const maxPerp = mem.instantMove
    ? sinMid * maxBSpd * tFly
    : Math.min(maxBSpd * tFly, perpV0 * tFly + 0.45 * mem.estAccel * tFly * tFly * sinMid);
  const effTravel = maxPerp + (aimErr > 0.055 ? (aimErr - 0.055) * 42 : 0);

  const sureHit = targetR - 0.8;
  const safeClear = targetR + 10.0;
  if (effTravel <= sureHit) return 1.0;
  if (effTravel >= safeClear) return 0.0;
  return (safeClear - effTravel) / (safeClear - sureHit);
}

// 60Hz Swept-Segment Coupled 2-Player Adaptive Minimax
// Compare doorway approaches by the first usable muzzle line on each side.
// Tank centres can still be occluded when a forward muzzle clears the corner.
function approachAbsorbingLaneV46(world, mem, s, e, zones, aim, move, nav, navMove, goalX, goalY, epX, epY) {
  const speed=mem.estBulSpd, radius=mem.estBulRad;
  const initialRange=Math.hypot(e.x-s.x,e.y-s.y);
  const flight=Math.min(epX.length-1,Math.ceil(initialRange/(speed*DT)));
  const lead=Math.atan2(epY[flight]-s.y,epX[flight]-s.x);
  const startGoal=Math.hypot(goalX-s.x,goalY-s.y);
  let best=-Infinity, result={ang:aim,mv:move};
  for (const [angle,mv] of [[aim,move],[lead,0],[lead,1],[lead,-1],
    [nav,navMove],[norm(nav+PI),-navMove]]) {
    const pose={x:s.x,y:s.y,ang:s.angle,omega:s.omega,spd:s.speed};
    let attack=0, danger=0;
    for (let t=1;t<=30;t++) {
      const contact=stepAdaptiveTank60V4(world,mem,pose,mv,
        headingTurnCmdV4(mem,pose.ang,pose.omega,angle),s.radius,zones);
      if (contact && mem.wallLethal) { danger=4; break; }
      if (t!==1 && t%3) continue;
      const idx=Math.min(epX.length-1,t+flight);
      const range=Math.hypot(epX[t]-pose.x,epY[t]-pose.y);
      const maxD=range+world.cellW;
      const line=muzzleDirectHitAdaptiveV4(world,pose.x,pose.y,pose.ang,s.radius,
        epX[idx],epY[idx],e.radius+radius-1,radius,maxD,'absorb',speed*DT);
      if (line>=0 && t*DT >= s.shootCooldown) attack=Math.max(attack,1/(0.18+t*DT+line/speed));
      // The opponent can turn toward us while the hulls are occluded.
      // Price exposure only after the actual muzzle ray clears cover.
      const bearing=Math.atan2(pose.y-epY[t],pose.x-epX[t]);
      const bearingDelta=angleDiff(e.angle,bearing);
      const enemyAngle=e.angle+clamp(bearingDelta,-mem.estTurnSpd*t*DT,mem.estTurnSpd*t*DT);
      const threat=muzzleDirectHitAdaptiveV4(world,epX[t],epY[t],enemyAngle,e.radius,
        pose.x,pose.y,s.radius+radius,radius,maxD,'absorb',speed*DT);
      if (threat>=0) danger=Math.max(danger,1/(0.18+t*DT+threat/speed));
    }
    const progress=startGoal-Math.hypot(goalX-pose.x,goalY-pose.y);
    const value=attack-danger+0.4*progress/world.cellW;
    if (value>best) { best=value; result={ang:angle,mv}; }
  }
  return result;
}

function solveAdaptiveCoupledMinimaxV4({
  world, mem, s, e, sSpd, sOmg, sRad, bRad, bSpdNow, real60, h60,
  aimAng, navAng, goalX, goalY, baseMove, crabMode, zones, pressP,
  horizon30 = 16, bboxPad = 36, warnAdd2 = 125, farR2 = 840,
}) {
  const eRad = e.radius || 13;
  const eSpd0 = e.speed ?? ((e.vx || 0) * Math.cos(e.angle) + (e.vy || 0) * Math.sin(e.angle));
  const eOmg0 = e.omega ?? 0;
  const wp = sRad + world.half;
  const angSE = Math.atan2(e.y - s.y, e.x - s.x);
  const startGoalD = Math.hypot(goalX - s.x, goalY - s.y);
  const myFwd = crabMode ? -1 : 1;
  const fwdAngOff = crabMode ? PI : 0;

  const myPolicies = [
    { kind: 'fixed', ang: aimAng, mv: baseMove, tag: 'base' },
    { kind: 'fixed', ang: aimAng, mv: 0, tag: 'holdAim' },
    { kind: 'track', off: fwdAngOff, mv: myFwd, tag: 'closeTrack' },
    { kind: 'track', off: 0, mv: -1, tag: 'kiteBack' },
    { kind: 'track', off: 0, mv: 1, tag: 'kiteFwd' },
    { kind: 'track', off: HALF_PI, mv: 1, tag: 'strafeL' },
    { kind: 'track', off: -HALF_PI, mv: 1, tag: 'strafeR' },
    { kind: 'track', off: HALF_PI, mv: -1, tag: 'strafeBL' },
    { kind: 'track', off: -HALF_PI, mv: -1, tag: 'strafeBR' },
    { kind: 'fixed', ang: navAng, mv: myFwd, tag: 'nav' },
    { kind: 'fixed', ang: norm(angSE + 1.08), mv: myFwd, tag: 'flankL' },
    { kind: 'fixed', ang: norm(angSE - 1.08), mv: myFwd, tag: 'flankR' },
    { kind: 'track', off: fwdAngOff, mv: myFwd, sw: 7, kind2: 'track', off2: 0, mv2: -1, tag: 'c7_kite' },
    { kind: 'track', off: fwdAngOff, mv: myFwd, sw: 7, kind2: 'track', off2: 0, mv2: 0, tag: 'c7_hold' },
  ];

  const oppPolicies = [
    { kind: 'track', off: fwdAngOff, mv: myFwd },
    { kind: 'track', off: 0, mv: 0 },
    { kind: 'track', off: 0, mv: -1 },
    { kind: 'track', off: HALF_PI, mv: 1 },
    { kind: 'track', off: -HALF_PI, mv: 1 },
  ];

  const sCanFire = !!s.canShoot && (s.activeBullets < mem.estMaxBul);
  const eCanFire = true;
  const idealD = mem.bulWallMode === 'absorb' ? (105 - pressP * 32) : (132 - pressP * 40);

  let bestPol = null, bestVal = -1e12, bestHitT = 0, bestRisk = 999, bestInitAng = aimAng, bestInitMv = baseMove;

  for (let pi = 0; pi < myPolicies.length; pi++) {
    const mp = myPolicies[pi];
    let worstVal = 1e12, worstHitT = 999, worstRisk = 0;

    for (let oi = 0; oi < oppPolicies.length; oi++) {
      const op = oppPolicies[oi];
      const stM = { x: s.x, y: s.y, ang: s.angle, spd: sSpd, omega: sOmg };
      const stE = { x: e.x, y: e.y, ang: e.angle, spd: eSpd0, omega: eOmg0 };

      let firstHitT = 999, myMaxR = 0, mySumR = 0;
      let myBestKill = 0, oppBestKill = 0, myKillStep = 99, oppKillStep = 99;

      for (let i = 0; i < horizon30; i++) {
        const isS2 = (mp.sw !== undefined && i >= mp.sw);
        const mKind = isS2 ? mp.kind2 : mp.kind;
        const mOff = isS2 ? mp.off2 : (mp.off || 0);
        const mMv = isS2 ? mp.mv2 : mp.mv;
        const mTgt = mKind === 'fixed' ? mp.ang : norm(Math.atan2(stE.y - stM.y, stE.x - stM.x) + mOff);
        const oTgt = norm(Math.atan2(stM.y - stE.y, stM.x - stE.x) + (op.off || 0));

        for (let sub = 0; sub < 2; sub++) {
          const t60 = i * 2 + sub + 1;
          const trM = headingTurnCmdV4(mem, stM.ang, stM.omega, mTgt);
          const colM = stepAdaptiveTank60V4(world, mem, stM, mMv, trM, sRad, zones);
          const trE = headingTurnCmdV4(mem, stE.ang, stE.omega, oTgt);
          stepAdaptiveTank60V4(world, mem, stE, op.mv, trE, eRad, zones);

          if (t60 <= h60 && real60[t60].length > 0) {
            const rk = bulletRisk60Adaptive(real60[t60], stM.x, stM.y, false, bboxPad, warnAdd2, farR2);
            if (rk < 0) { if (t60 < firstHitT) firstHitT = t60; break; }
            const dr = rk / (1 + t60 * 0.028);
            if (dr > myMaxR) myMaxR = dr;
            mySumR += dr;
          }
          if (mem.wallLethal) {
            const wd = world.wallDist(stM.x, stM.y);
            if (colM || wd < wp + 1.8) { if (t60 < firstHitT) firstHitT = t60; break; }
            const stopM = mem.instantMove ? 6 : Math.min(34, (stM.spd * stM.spd) / (2 * Math.max(80, mem.estBrake)) * 0.45 + 7);
            if (wd < wp + stopM) {
              const wr = ((wp + stopM - wd) * 16) / (1 + t60 * 0.02);
              if (wr > myMaxR) myMaxR = wr;
            }
          }
          for (let zi = 0; zi < zones.length; zi++) {
            const z = zones[zi], rr = zoneRuleV4(mem, z);
            if (rr === 1 || (TIER.cleanFixV42 && rr === 0)) {
              const zd = Math.hypot(stM.x - z.x, stM.y - z.y);
              if (zd <= z.radius + sRad * 0.72) { if (t60 < firstHitT) firstHitT = t60; break; }
              if (zd < z.radius + sRad + 15) myMaxR = Math.max(myMaxR, (z.radius + sRad + 15 - zd) * 18);
            } else if (rr === 0) {
              const zd = Math.hypot(stM.x - z.x, stM.y - z.y);
              if (zd < z.radius + sRad + 8) myMaxR = Math.max(myMaxR, 65);
            }
          }
        }
        if (firstHitT <= h60) break;

        if ((i & 1) === 0 || i === horizon30 - 1) {
          const mVx = Math.cos(stM.ang) * stM.spd + mem.estWindVx, mVy = Math.sin(stM.ang) * stM.spd + mem.estWindVy;
          const eVx = Math.cos(stE.ang) * stE.spd + mem.estWindVx, eVy = Math.sin(stE.ang) * stE.spd + mem.estWindVy;
          const myK = evalAdaptiveUndodgeableShotV4(world, mem, stM.x, stM.y, stM.ang, sRad, sCanFire, stE.x, stE.y, stE.ang, eRad, eVx, eVy, bSpdNow, bRad, false);
          const opK = evalAdaptiveUndodgeableShotV4(world, mem, stE.x, stE.y, stE.ang, eRad, eCanFire, stM.x, stM.y, stM.ang, sRad, mVx, mVy, bSpdNow, bRad, false);
          if (myK > myBestKill) { myBestKill = myK; if (myK > 0.70 && i < myKillStep) myKillStep = i; }
          if (opK > oppBestKill) { oppBestKill = opK; if (opK > 0.70 && i < oppKillStep) oppKillStep = i; }
        }
      }

      if (firstHitT < worstHitT) worstHitT = firstHitT;
      if (myMaxR > worstRisk) worstRisk = myMaxR;

      let val = 0;
      if (firstHitT <= h60) val -= 2600 - firstHitT * 30;
      else if (myMaxR > 70) val -= (myMaxR - 70) * 4.0 + 35;
      else val -= myMaxR * 0.50;
      val -= mySumR * 0.022;

      const firstStrike = (myKillStep < oppKillStep) ? 145 : (oppKillStep < myKillStep ? -255 : 0);
      val += myBestKill * 320 - oppBestKill * 430 + firstStrike;

      const endD = Math.hypot(stE.x - stM.x, stE.y - stM.y);
      const endLos = world.los(stM.x, stM.y, stE.x, stE.y, bRad)
        || (mem.bulWallMode === 'phase1' && muzzleDirectHitAdaptiveV4(world, stM.x, stM.y, Math.atan2(stE.y - stM.y, stE.x - stM.x), sRad, stE.x, stE.y, eRad + bRad, bRad, 260, 'phase1', bSpdNow*DT) > 0);
      if (endLos) {
        const myAimErr = Math.abs(angleDiff(stM.ang, Math.atan2(stE.y - stM.y, stE.x - stM.x)));
        const oppAimErr = Math.abs(angleDiff(stE.ang, Math.atan2(stM.y - stE.y, stM.x - stE.x)));
        val += (oppAimErr - myAimErr) * 30;
        if (pressP > 0.1 && sCanFire) val -= Math.max(0, endD - idealD) * (0.28 + 0.55 * pressP);
      } else {
        const endGoalD = Math.hypot(goalX - stM.x, goalY - stM.y);
        val += (startGoalD - endGoalD) * (0.45 + 0.95 * pressP);
      }
      if (!sCanFire && endD < 135) val -= (135 - endD) * 1.5;
      if (endD < 56) val -= (56 - endD) * 2.2;

      if (val < worstVal) worstVal = val;
      if (worstVal <= bestVal - 1e-6) break;
    }

    if (worstVal > bestVal) {
      bestVal = worstVal; bestPol = mp; bestHitT = worstHitT; bestRisk = worstRisk;
      bestInitAng = mp.kind === 'fixed' ? mp.ang : norm(angSE + (mp.off || 0));
      bestInitMv = mp.mv;
    }
  }

  return { ang: bestInitAng, mv: bestInitMv, val: bestVal, firstHitT: bestHitT, risk: bestRisk, tag: bestPol ? bestPol.tag : 'none' };
}

// UniTank Strict-Blind Online-SysID V4 — Part 3: 60Hz Swept-Segment Survival, Zero-SK/WK Guard, Anti-Draw & Snap-Fire.
// Concatenated after `unitank_sysid_v4_core.js` + `unitank_sysid_v4_minimax.js`.

export default {
  id: TIER.id,
  name: TIER.name,
  author: 'antigravity-purephys-sysid-v4',
  create() {
    const C = TIER;
    const reducedSearch = C.cleanFixV42 && !C.cleanFixV43;
    const h60 = C.h60 || 54;
    const tailStart30 = (h60 >> 1) + (h60 & 1);
    const RING = 256, RING_MASK = RING - 1;

    const mem = createSysIdMemV4();
    const prevState = {
      prevSelf: null, prevEnemies: new Map(), prevBullets: new Map(), phasedBullets: new Set(),
      lastWallDist: 999, lastNearestZoneDist: 999, lastNearestZoneCid: -1,
    };
    const bulletCache = new Map();
    const real60 = Array.from({ length: h60 + 1 }, () => []);
    const ghost60 = Array.from({ length: h60 + 1 }, () => []);
    const realTail30 = Array.from({ length: 76 }, () => []);
    const ep60x = new Float64Array(h60 + 2);
    const ep60y = new Float64Array(h60 + 2);
    const aimCoastX = C.cleanFixV46 ? new Float64Array(256) : null;
    const aimCoastY = C.cleanFixV46 ? new Float64Array(256) : null;
    let shotTrace = null;

    let world = null, lastMaze = null;
    let lockedAim = 0, lockedScore = -1, lockedDist = 360, hasLocked = false, lastScanTick = -100;
    let lockedEnemy = null;
    let heldAng = 0, heldMove = 0, heldTick = -100;
    let scanPhase = 0, stuckTicks = 0, lastX = 0, lastY = 0;
    let noCloseTicks = 0, noShotTicks = 0;
    let escapeAngle = 0, escapeMove = 0, escapeUntil = -1;
    let firingPosition = null, positionTick = -100;
    let engagementHp = 0, engagementEnemy = null, shotsAtHp = 0, firstShotTick = 0;
    let volleyX=0, volleyY=0;

    function resetTrialMem() {
      Object.assign(mem, createSysIdMemV4());
    }

    function initRound(maze) {
      world = buildWorldV4(maze); lastMaze = maze;
      prevState.prevSelf = null; prevState.prevEnemies.clear();
      prevState.prevBullets.clear(); prevState.phasedBullets.clear();
      prevState.lastWallDist = 999; prevState.lastNearestZoneDist = 999; prevState.lastNearestZoneCid = -1;
      bulletCache.clear();
      lockedAim = 0; lockedScore = -1; lockedDist = 360; hasLocked = false; lastScanTick = -100;
      heldAng = 0; heldMove = 0; heldTick = -100;
      lockedEnemy = null;
      engagementEnemy = null; shotsAtHp = 0;
      stuckTicks = 0; noCloseTicks = 0; noShotTicks = 0;
      if (C.cleanFixV44) { firingPosition = null; positionTick = -100; }
      if (C.cleanFixV42) { mem.localZone.clear(); escapeUntil = -1; }
    }

    function pushSeg60(frame, x1, y1, x2, y2, extra) {
      const dx = x2 - x1, dy = y2 - y1, len2 = dx * dx + dy * dy;
      frame.push(x1, y1, dx, dy, len2 > 1e-10 ? 1 / len2 : 0, extra);
    }

    function forecastAdaptiveBulletV4(x, y, vx, vy, r, age, remEst, isOwn, maxTicks, homingTargets, phasedInit = false, movingTarget = null, coast = false) {
      const n = Math.min(maxTicks, Math.ceil(Math.max(0, remEst) * 60) + 1);
      // The scorer finishes reading one candidate before starting the next.
      let trace = C.cleanFixV42 ? shotTrace : null;
      if (!trace || trace.x1.length < n) {
        const size = C.cleanFixV42 ? Math.max(256, n) : n;
        trace = { x1:new Float64Array(size), y1:new Float64Array(size),
          x2:new Float64Array(size), y2:new Float64Array(size),
          active:new Uint8Array(size), bounces:new Uint8Array(size) };
        if (C.cleanFixV42) shotTrace = trace;
      }
      const {x1,y1,x2,y2,active,bounces} = trace;
      const sim = { x, y, vx, vy, r, age, rem: remEst, bounces: 0, isOwn, phased: phasedInit };
      let len = 0;
      for (let t = 0; t < n; t++) {
        if (sim.rem <= 0) break;
        const ox = sim.x, oy = sim.y;
        if (movingTarget) {
          movingTarget.x = ep60x[Math.min(t+1,h60)];
          movingTarget.y = ep60y[Math.min(t+1,h60)];
        }
        if (coast) {
          homingTargets[0].x=aimCoastX[t];
          homingTargets[0].y=aimCoastY[t];
        }
        stepAdaptiveBullet60V4(world, mem, sim, DT, homingTargets);
        // Absorption removes the round before swept tank hits on this tick.
        if (C.cleanFixV43 && mem.bulWallMode === 'absorb' && sim.rem <= 0) break;
        x1[t] = ox; y1[t] = oy; x2[t] = sim.x; y2[t] = sim.y;
        bounces[t] = sim.bounces;
        active[t] = (!isOwn || sim.bounces > 0 || sim.age >= mem.estSelfSafe - 1e-6) ? 1 : 0;
        len = t + 1;
        if (sim.rem <= 0) break;
      }
      trace.n = len; trace.r = r;
      return trace;
    }

    return {
      onTrialStart() { resetTrialMem(); },
      onRoundStart() { lastMaze = null; },
      onRoundEnd(outcome) { onRoundEndSysIdV4(mem, prevState, outcome); },

      decide(st) {
        const s = st.self;
        if (!s || !s.alive) return {};
        if (!world || st.maze !== lastMaze || (C.cleanFixV42 ? st.tick === 0 : st.tick <= 1)) initRound(st.maze);
        runUpdateSysIdV4(mem, world, st, prevState);

        const tick = st.tick, sRad = s.radius || 13, wp = sRad + world.half;
        const bRad = mem.estBulRad || 3.5;
        const visibleZones = st.zones || [], powerups = st.powerups || [];
        const zones = C.cleanFixV42 ? visibleZones.map(z => ({
          id: z.id, x: z.x, y: z.y, radius: z.radius, colorId: z.colorId,
          identifiedRule: observedZoneRuleV42(mem, z),
        })) : visibleZones;
        const allEnemies = (st.enemies || (st.enemy ? [st.enemy] : [])).filter((x) => x && x.alive && !x.isAlly);
        let e = allEnemies[0] || st.enemy;
        let bestTD = Infinity;
        for (let i = 0; i < allEnemies.length; i++) {
          const cand = allEnemies[i], d = Math.hypot(cand.x - s.x, cand.y - s.y);
          const sc = d - (world.los(s.x, s.y, cand.x, cand.y, bRad) ? 90 : 0);
          if (sc < bestTD) { bestTD = sc; e = cand; }
        }
        const live = !!(e && e.alive);
        if (Math.hypot(s.x - lastX, s.y - lastY) < 0.35) stuckTicks++;
        else { stuckTicks = 0; lastX = s.x; lastY = s.y; }

        const sSpd = s.speed ?? ((s.vx || 0) * Math.cos(s.angle) + (s.vy || 0) * Math.sin(s.angle));
        const guardWalls = mem.wallLethal || (C.cleanFixV42 && !mem.safeWallSeen);
        const sOmg = s.omega ?? (prevState.prevSelf ? prevState.prevSelf.omg : 0);
        const eSpd = live ? (e.speed ?? ((e.vx || 0) * Math.cos(e.angle) + (e.vy || 0) * Math.sin(e.angle))) : 0;
        const eOmg = live ? (e.omega ?? 0) : 0;
        const bSpdNow = Math.max(105, mem.estBulSpd);
        const maxTankSpd = Math.max(mem.estFwd, mem.estRev);
        const isLaser = s.weapon === 'laser', isFrag = s.weapon === 'frag';
        const crabMode = mem.estRev > mem.estFwd * 1.18;
        const tightMaze = world.cellW < 64 || bSpdNow < 185;
        const N30 = clamp(Math.round((860 / bSpdNow) * 30), C.N30 || 48, 72);
        const N60_TOTAL = Math.max(h60, N30 * 2);
        const homingActive = mem.estBulHoming > 0.14;
        const absorbStraight = C.cleanFixV44 && mem.bulWallMode === 'absorb' &&
          !homingActive && Math.abs(mem.estBulCurve) < 0.03;
        const bending = !!C.cleanFixV46 && (homingActive || Math.abs(mem.estBulCurve) > 0.14);
        const scanPeriod = bending ? Math.max(2,C.scanPeriod) : C.scanPeriod;
        const fastRound = C.cleanFixV46 && mem.bulSamples > 0 && !bending && !isLaser &&
          bSpdNow * DT > sRad * 0.65;
        const fieldLife = C.cleanFixV43 || (C.cleanFixV42 && homingActive) ? bulletLifetimeV42(mem) : mem.estBulLife;
        const homingTargets = [{ id: s.id, x: s.x, y: s.y, isSelf: true }, ...allEnemies.map((en) => ({ id: en.id, x: en.x, y: en.y, isSelf: false }))];

        // 1. 60Hz Inertial Enemy Projection
        if (live) {
          const eSt = { x: e.x, y: e.y, ang: e.angle, spd: eSpd, omega: eOmg };
          const eMv = eSpd > 15 ? 1 : eSpd < -15 ? -1 : 0;
          ep60x[0] = e.x; ep60y[0] = e.y;
          for (let t = 1; t <= h60 + 1; t++) {
            const tCmd = t <= 12 ? clamp(eSt.omega / Math.max(0.5, mem.estTurnSpd), -1, 1) : 0;
            stepAdaptiveTank60V4(world, mem, eSt, eMv, tCmd, e.radius || 13, zones);
            ep60x[t] = eSt.x; ep60y[t] = eSt.y;
          }
        }

        // 2. Exact 60Hz Swept-Segment Bullet Field (real60 + ghost60) + Adaptive 30Hz Tail
        for (let t = 1; t <= h60; t++) { real60[t].length = 0; ghost60[t].length = 0; }
        for (let i = tailStart30; i < N30; i++) realTail30[i].length = 0;

        let hasReal60 = false, hasRealTail = false, hasGhost60 = false;
        const maxMoveReach = maxTankSpd + Math.hypot(mem.estWindVx, mem.estWindVy) + 26;
        const vetoOwnPad = tightMaze ? 0.65 : 0.95;
        const vetoEnPad = tightMaze ? 0.25 : 0.40;
        const simTmp = { x: 0, y: 0, vx: 0, vy: 0, r: bRad, age: 0, rem: 0, bounces: 0, isOwn: false, phased: false };

        for (let bi = 0; bi < st.bullets.length; bi++) {
          const b = st.bullets[bi];
          if (Math.hypot(b.x - s.x, b.y - s.y) > Math.max(760, bSpdNow * 1.45)) continue;
          const isOwn = b.owner === s.id;
          const remEst = Math.max(0.18, Math.min(N60_TOTAL * DT + 0.05, fieldLife - (b.age || 0) + 0.12));
          const nTicks = Math.min(N60_TOTAL, Math.ceil(remEst * 60));
          if (nTicks <= 0) continue;
          const bRadCur = b.radius || bRad;
          const selfHitR = sRad + bRadCur + (isOwn ? vetoOwnPad : vetoEnPad);
          const selfHitR2 = selfHitR * selfHitR;
          const initPhased = prevState.phasedBullets.has(b.id);

          if (homingActive) {
            // Homing bullets depend on live tank positions: simulate fresh without ring cache
            simTmp.x = b.x; simTmp.y = b.y; simTmp.vx = b.vx; simTmp.vy = b.vy;
            simTmp.r = bRadCur; simTmp.age = b.age || 0; simTmp.rem = remEst;
            simTmp.bounces = b.bounces || 0; simTmp.isOwn = isOwn; simTmp.phased = initPhased;
            simTmp.owner = b.owner;
            const selfTrack = C.cleanFixV42 ? { x: s.x, y: s.y, ang: s.angle, spd: sSpd, omega: sOmg } : null;
            const targetEnemy = C.cleanFixV42 && live ? homingTargets.find(target => target.id === e.id) : null;
            for (let t = 1; t <= nTicks && simTmp.rem > 0; t++) {
              const ox = simTmp.x, oy = simTmp.y;
              if (selfTrack) {
                stepAdaptiveTank60V4(world, mem, selfTrack, t <= 12 ? s.prevCmd.move : 0,
                  t <= 12 ? s.prevCmd.turn : 0, sRad, zones);
                homingTargets[0].x = selfTrack.x; homingTargets[0].y = selfTrack.y;
              }
              if (targetEnemy) {
                targetEnemy.x = ep60x[Math.min(t,h60)]; targetEnemy.y = ep60y[Math.min(t,h60)];
              }
              stepAdaptiveBullet60V4(world, mem, simTmp, DT, homingTargets);
              const canHit = !isOwn || b.canHitSelf || simTmp.bounces > 0 || simTmp.age >= mem.estSelfSafe - 1e-6;
              if (!canHit) continue;
              const reach = 44 + (maxMoveReach * DT) * t;
              const dx = ox - s.x, dy = oy - s.y;
              if (t <= h60) {
                if (dx * dx + dy * dy <= reach * reach) { pushSeg60(real60[t], ox, oy, simTmp.x, simTmp.y, selfHitR2); hasReal60 = true; }
              } else if ((t & 1) === 1) {
                const i30 = t >> 1;
                if (i30 >= tailStart30 && i30 < N30 && dx * dx + dy * dy <= (reach + 16) * (reach + 16)) {
                  realTail30[i30].push(simTmp.x, simTmp.y, isOwn ? 1.2 : 1.0); hasRealTail = true;
                }
              }
            }
            if (targetEnemy) { targetEnemy.x = e.x; targetEnemy.y = e.y; }
            if (selfTrack) { homingTargets[0].x = s.x; homingTargets[0].y = s.y; }
          } else {
            let tr = bulletCache.get(b.id);
            if (!tr) { tr = { p: new Float64Array(RING * 6), end: -1, seen: tick, rev: mem.sysRev, ph: initPhased }; bulletCache.set(b.id, tr); }
            const p = tr.p, curSlot = (tick & RING_MASK) * 6, curBnc = b.bounces || 0;
            if (tr.rev !== mem.sysRev || tr.ph !== initPhased || tr.seen < tick - 1 || tr.end < tick
              || Math.abs(p[curSlot] - b.x) + Math.abs(p[curSlot + 1] - b.y) > 1e-4
              || Math.abs(p[curSlot + 2] - b.vx) + Math.abs(p[curSlot + 3] - b.vy) > 1e-3 || p[curSlot + 4] !== curBnc) {
              p[curSlot] = b.x; p[curSlot + 1] = b.y; p[curSlot + 2] = b.vx; p[curSlot + 3] = b.vy;
              p[curSlot + 4] = curBnc; p[curSlot + 5] = initPhased ? 1 : 0;
              tr.end = tick; tr.rev = mem.sysRev; tr.ph = initPhased;
            }
            tr.seen = tick;
            const targetEnd = tick + nTicks;
            for (let tk = tr.end + 1; tk <= targetEnd; tk++) {
              const pi = ((tk - 1) & RING_MASK) * 6, ni = (tk & RING_MASK) * 6;
              simTmp.x = p[pi]; simTmp.y = p[pi + 1]; simTmp.vx = p[pi + 2]; simTmp.vy = p[pi + 3];
              simTmp.bounces = p[pi + 4]; simTmp.phased = p[pi + 5] > 0.5;
              simTmp.r = bRadCur; simTmp.age = (b.age || 0) + (tk - 1 - tick) * DT;
              simTmp.rem = p[pi + 2] === 0 && p[pi + 3] === 0 ? 0 : 1.0;
              simTmp.isOwn = isOwn;
              if (simTmp.rem > 0) stepAdaptiveBullet60V4(world, mem, simTmp, DT, null);
              if (simTmp.rem <= 0) { simTmp.vx = 0; simTmp.vy = 0; }
              p[ni] = simTmp.x; p[ni + 1] = simTmp.y; p[ni + 2] = simTmp.vx; p[ni + 3] = simTmp.vy;
              p[ni + 4] = simTmp.bounces; p[ni + 5] = simTmp.phased ? 1 : 0;
            }
            if (targetEnd > tr.end) tr.end = targetEnd;

            const n60 = Math.min(h60, nTicks);
            for (let t = 1; t <= n60; t++) {
              const j = ((tick + t - 1) & RING_MASK) * 6, l = ((tick + t) & RING_MASK) * 6;
              if (p[j + 2] === 0 && p[j + 3] === 0) break;
              if (absorbStraight && !p[l+2] && !p[l+3]) break;
              const bnc = p[l + 4], ageT = (b.age || 0) + t * DT;
              if (isOwn && !b.canHitSelf && bnc === 0 && ageT < mem.estSelfSafe - 1e-6) continue;
              const reach = 44 + (maxMoveReach * DT) * t;
              const dx = p[j] - s.x, dy = p[j + 1] - s.y;
              if (dx * dx + dy * dy <= reach * reach) { pushSeg60(real60[t], p[j], p[j + 1], p[l], p[l + 1], selfHitR2); hasReal60 = true; }
            }
            for (let i = tailStart30; i < N30; i++) {
              const t = i * 2 + 1;
              if (t > nTicks) break;
              const l = ((tick + t) & RING_MASK) * 6;
              if (p[l + 2] === 0 && p[l + 3] === 0) break;
              if (isOwn && !b.canHitSelf && p[l + 4] === 0 && (b.age || 0) + t * DT < mem.estSelfSafe - 1e-6) continue;
              const reach = 50 + (i + 1) * (maxMoveReach / 30);
              const dx = p[l] - s.x, dy = p[l + 1] - s.y;
              if (dx * dx + dy * dy <= reach * reach) { realTail30[i].push(p[l], p[l + 1], isOwn ? 1.2 : 1.0); hasRealTail = true; }
            }
          }
        }
        for (const [id, tr] of bulletCache) if (tr.seen < tick - 2) bulletCache.delete(id);

        // Stalemate & Endgame Anti-Draw Ramp
        const distE = live ? Math.hypot(e.x - s.x, e.y - s.y) : 999;
        const directAng = live ? Math.atan2(e.y - s.y, e.x - s.x) : s.angle;
        const physicalLos = live && world.los(s.x,s.y,e.x,e.y,bRad);
        const hasDirectLosNow = physicalLos || (C.cleanFixV44 && live && mem.bulWallMode==='phase1' &&
          muzzleDirectHitAdaptiveV4(world,s.x,s.y,directAng,sRad,e.x,e.y,e.radius+bRad,bRad,
            distE+sRad,'phase1',bSpdNow*DT)>=0);
        if (C.cleanFixV45) {
          if (!live || e.id!==engagementEnemy || e.hp!==engagementHp ||
              (bending && shotsAtHp && Math.hypot(s.x-volleyX,s.y-volleyY)>world.cellW*0.6)) {
            engagementEnemy=live ? e.id : null; engagementHp=live ? e.hp : 0; shotsAtHp=0;
          } else if (s.eventFlags & EV_FIRED) {
            if (!shotsAtHp) {
              firstShotTick=tick;
              if (bending) { volleyX=s.x; volleyY=s.y; }
            }
            shotsAtHp++;
          }
        }
        // Multiple hits are needed against an armoured hull. If a volley
        // from cover produces no observed damage, seek an actual firing lane.
        const engagementRange = Math.max(world.cellW*1.5,bSpdNow*0.42);
        const missesInLane = bending && live && e.maxHp>1 && shotsAtHp>=3 &&
          tick-firstShotTick > (distE/bSpdNow+2*mem.estShootCd)/DT;
        const relocate = C.cleanFixV45 && live && s.weapon==='normal' && e.maxHp>1 &&
          (!hasDirectLosNow || distE>engagementRange || missesInLane) &&
          ((shotsAtHp>=2 && tick-firstShotTick>Math.max(60,distE/(bSpdNow*DT)+30)) ||
           noShotTicks>(PI/mem.estTurnSpd + distE/bSpdNow + 1)/DT);
        const sUnarmed = s.weapon === 'normal' && !s.canShoot && (s.shootCooldown || 0) <= 1e-6;
        if (live) {
          if (hasDirectLosNow && distE < 195) noCloseTicks = 0;
          else noCloseTicks++;
          noShotTicks++;
        }
        const staleTicks = Math.max(noCloseTicks, noShotTicks);
        const staleStart = mem.bulWallMode === 'absorb' ? 200 : 285;
        const staleSpan = mem.bulWallMode === 'absorb' ? 240 : 340;
        const staleP = (live && !sUnarmed && staleTicks > staleStart) ? clamp((staleTicks - staleStart) / staleSpan, 0, 1) : 0;
        const endgameP = (live && !sUnarmed && st.time > 14) ? clamp((st.time - 14) / 14, 0, 1) : 0;
        const pressP = Math.max(staleP, endgameP);
        const searchBankLane = C.cleanFixV44 && crabMode && mem.bulWallMode==='reflect' &&
          !homingActive && Math.abs(mem.estBulCurve)<0.03 && noShotTicks>36 && s.weapon==='normal';

        // Enemy exposure & 60Hz ghost bullets (accurate for phase1 too!)
        let exposed = false, imminentBarrel = false;
        for (let i = 0; i < allEnemies.length; i++) {
          const en = allEnemies[i], ed = Math.hypot(en.x - s.x, en.y - s.y);
          const enVisDist = clamp(bSpdNow * 0.90, 260, 460);
          const angToMe = Math.atan2(s.y - en.y, s.x - en.x);
          const canHitMe = ed < enVisDist && (
            world.los(en.x, en.y, s.x, s.y, bRad)
            || (mem.bulWallMode === 'phase1' && muzzleDirectHitAdaptiveV4(world, en.x, en.y, angToMe, en.radius || 13, s.x, s.y, sRad + bRad + 2, bRad, enVisDist, 'phase1', bSpdNow*DT) > 0)
          );
          if ((fastRound || (C.cleanFixV46 && absorbStraight)) && en.weapon==='normal' && ed < bSpdNow*0.9) {
            // Test the observed barrel even when the line between hull centres
            // is blocked. A muzzle can clear the corner or reach us off a bank.
            let since=Infinity;
            for (const b of st.bullets) if (b.owner===en.id && b.kind==='normal') since=Math.min(since,b.age);
            const delay=clamp(Math.ceil((mem.estShootCd-since)/DT)-1,0,h60);
            const fireT=delay+1;
            if (fireT<=h60) {
              const a=norm(en.angle+(en.omega||0)*DT*fireT);
              const ex=en===e ? ep60x[fireT] : en.x, ey=en===e ? ep60y[fireT] : en.y;
              const muzzle=world.muzzle(ex,ey,a,en.radius);
              const ghost={...muzzle,vx:bSpdNow*Math.cos(a),vy:bSpdNow*Math.sin(a),
                r:bRad,age:0,rem:fieldLife,bounces:0,isOwn:false,phased:false};
              for (let t=fireT;t<=Math.min(h60,fireT+35) && ghost.rem>0;t++) {
                const x=ghost.x,y=ghost.y;
                stepAdaptiveBullet60V4(world,mem,ghost,DT,null);
                if (ghost.rem<=0) break;
                if (pointSegDistSq(s.x,s.y,x,y,ghost.x,ghost.y)>sq(sRad+bRad+maxMoveReach*t*DT)) continue;
                pushSeg60(ghost60[t],x,y,ghost.x,ghost.y,1.2);
                hasGhost60=true;
                if (pointSegDistSq(s.x+s.vx*t*DT,s.y+s.vy*t*DT,x,y,ghost.x,ghost.y)<sq(sRad+bRad+4))
                  imminentBarrel=true;
              }
            }
          }
          if (canHitMe) {
            exposed = true;
            if (Math.abs(angleDiff(en.angle, angToMe)) < 0.44) {
              const muz = world.muzzle(en.x, en.y, en.angle, en.radius || 13);
              simTmp.x = muz.x; simTmp.y = muz.y; simTmp.vx = Math.cos(en.angle) * bSpdNow; simTmp.vy = Math.sin(en.angle) * bSpdNow;
              simTmp.r = bRad; simTmp.age = 0; simTmp.rem = 0.85; simTmp.bounces = 0; simTmp.isOwn = false; simTmp.phased = false;
              const gw = clamp(0.46 * (1 - pressP * 0.45), 0.20, 0.50);
              for (let t = 2; t <= Math.min(h60, 34) && simTmp.rem > 0; t++) {
                const ox = simTmp.x, oy = simTmp.y;
                stepAdaptiveBullet60V4(world, mem, simTmp, DT, null);
                pushSeg60(ghost60[t], ox, oy, simTmp.x, simTmp.y, gw);
                hasGhost60 = true;
                if (simTmp.bounces > 0 && t > 20) break;
              }
            }
          }
        }

        // 3. Strategic Maze BFS Navigation + Cover + Powerups
        // Aim forecasts may advance the target. Keep their working positions
        // separate from the observed poses used by the trigger/survival gates.
        const aimTargets = C.cleanFixV45 && homingActive && live ?
          homingTargets.map(t => ({...t})) : homingTargets;
        const steeringTarget = aimTargets !== homingTargets ? aimTargets.find(t=>t.id===e.id) : null;
        if (bending && steeringTarget) {
          const pose={x:s.x,y:s.y,ang:s.angle,spd:sSpd,omega:sOmg};
          for (let t=0;t<aimCoastX.length;t++) {
            stepAdaptiveTank60V4(world,mem,pose,0,0,sRad,zones);
            aimCoastX[t]=pose.x; aimCoastY[t]=pose.y;
          }
        }
        let navTarget = live ? e : s;
        const hazards = C.cleanFixV42 ? zones.filter(z => z.identifiedRule <= 1) : [];
        const safeLeg = (ax, ay, bx, by) => hazards.every(z =>
          pointSegDistSq(z.x, z.y, ax, ay, bx, by) > sq(z.radius + sRad * 0.5 + 1));
        if (s.weapon === 'normal' && powerups.length > 0) {
          let bestP = null, bestPD = Infinity;
          for (const p of powerups) {
            if (!safeLeg(p.x, p.y, p.x, p.y)) continue;
            const pd = Math.hypot(p.x - s.x, p.y - s.y);
            if (relocate && (pd>world.cellW*1.5 || !world.navLos(s.x,s.y,p.x,p.y,sRad))) continue;
            if (pd < bestPD) { bestPD = pd; bestP = p; }
          }
          if (bestP && (bestPD < 260 || bestPD < distE * 0.82)) navTarget = bestP;
        }
        const selfCell = world.cellIdx(s.x, s.y);
        const enemyCell = live ? world.cellIdx(e.x, e.y) : selfCell;
        const mazeDist = live ? world.distMatrix[selfCell * world.nCells + enemyCell] : 99;
        if ((absorbStraight || (C.cleanFixV44 && crabMode) || relocate) &&
            navTarget === e && live && (!hasDirectLosNow || relocate)) {
          if (tick-positionTick >= 8 || (C.cleanFixV45 && firingPosition && firingPosition.enemy !== e.id)) {
            const previous = firingPosition;
            positionTick = tick; firingPosition = null;
            let best = Infinity;
            for (let k=0;k<world.nCells;k++) {
              const steps = world.distMatrix[selfCell*world.nCells+k];
              if (steps > mazeDist || steps > 6) continue;
              const dx = world.cellW/2-wp-2, dy = world.cellH/2-wp-2;
              for (const [u,v] of [[0,0],[-dx,-dy],[-dx,dy],[dx,-dy],[dx,dy]]) {
                const x = world.cxArr[k]+u, y = world.cyArr[k]+v;
                if (missesInLane && Math.hypot(x-s.x,y-s.y)<world.cellW*0.6) continue;
                const bearing = Math.atan2(e.y-y,e.x-x);
                const range = Math.hypot(e.x-x,e.y-y);
                if (relocate && range>engagementRange) continue;
                const approach = Math.atan2(y-s.y,x-s.x);
                const keep = C.cleanFixV45 && previous?.enemy === e.id && previous.x === x && previous.y === y;
                const cost = Math.max(0,steps-1)*world.cellW + Math.hypot(x-s.x,y-s.y) +
                  range*0.16 + Math.abs(angleDiff(approach,bearing))*maxTankSpd/mem.estTurnSpd -
                  (keep ? world.cellW * 0.18 : 0);
                if (cost >= best || !safeLeg(x,y,x,y) ||
                    (k === selfCell && !world.navLos(s.x,s.y,x,y,sRad))) continue;
                let bankCost=0;
                if (muzzleDirectHitAdaptiveV4(world,x,y,bearing,sRad,e.x,e.y,e.radius+bRad-1,
                    bRad,bSpdNow*fieldLife,mem.bulWallMode) < 0) {
                  if (!crabMode || mem.bulWallMode!=='reflect' || (C.cleanFixV45 && staleP > 0.5)) continue;
                  bankCost=Infinity;
                  const targets=[{x:e.x,y:e.y,radius:e.radius},{x,y,radius:sRad,ignoreFirstBounce:true}];
                  const tryBank = a => {
                    const muzzle=world.muzzle(x,y,a,sRad);
                    const hit=world.traceTargets(muzzle.x,muzzle.y,a,bSpdNow*1.65,1,bRad,targets);
                    if (hit?.hitTarget===targets[0]) bankCost=Math.min(bankCost,world.cellW/2+hit.dist*0.12);
                  };
                  for (const line of world.facesX) {
                    const face=line+Math.sign(x-line)*(bRad+world.half);
                    if ((x-face)*(e.x-face)>0) tryBank(Math.atan2(e.y-y,2*face-e.x-x));
                  }
                  for (const line of world.facesY) {
                    const face=line+Math.sign(y-line)*(bRad+world.half);
                    if ((y-face)*(e.y-face)>0) tryBank(Math.atan2(2*face-e.y-y,e.x-x));
                  }
                }
                if (relocate && Math.abs(mem.estBulCurve)>0.14) {
                  const lead=clamp(Math.round(range/(bSpdNow*DT)),1,h60);
                  const bend=0.5*mem.estBulCurve*lead*DT;
                  const ahead=Math.atan2(ep60y[lead]-y,ep60x[lead]-x);
                  if (scoreShotAt(x,y,ahead-bend,range)<=32 && scoreShotAt(x,y,bearing-bend,range)<=32) continue;
                }
                if (cost+bankCost < best) { best=cost+bankCost; firingPosition=C.cleanFixV45 ? {x,y,enemy:e.id} : {x,y}; }
              }
            }
          }
          if (firingPosition) navTarget = firingPosition;
        } else if (C.cleanFixV45) {
          firingPosition = null; positionTick = -100;
        }
        const tgtCell = world.cellIdx(navTarget.x,navTarget.y);
        let goalX = navTarget.x, goalY = navTarget.y;
        const navPad = C.cleanFixV42 ? sRad : mem.wallLethal ? sRad + 11.0 : sRad + 2.5;
        const navLos = C.cleanFixV42 ? world.navLos : world.los;
        if (tgtCell !== selfCell && !(navTarget === firingPosition &&
            navLos(s.x,s.y,goalX,goalY,navPad) && safeLeg(s.x,s.y,goalX,goalY))) {
          let h1 = world.nextHop[selfCell * world.nCells + tgtCell];
          let h2 = h1 < 0 ? -1 : world.nextHop[h1 * world.nCells + tgtCell];
          if (hazards.length) {
            // Ordinary maze distances route straight through a mine's cell.
            // Seek the nearest reachable approach if the target itself is blocked.
            const parent = new Int16Array(world.nCells).fill(-1), queue = [selfCell];
            parent[selfCell] = selfCell;
            for (let i = 0; i < queue.length; i++) {
              const k = queue[i];
              if (k === tgtCell) break;
              for (const n of [k-1,k+1,k-world.cols,k+world.cols]) {
                if (n < 0 || n >= world.nCells || parent[n] >= 0 || world.distMatrix[k * world.nCells + n] !== 1) continue;
                if (!safeLeg(k === selfCell ? s.x : world.cxArr[k], k === selfCell ? s.y : world.cyArr[k],
                  world.cxArr[n], world.cyArr[n])) continue;
                parent[n] = k; queue.push(n);
              }
            }
            let approach = tgtCell;
            if (parent[approach] < 0) {
              // An inaccessible pickup must not keep overriding the enemy.
              approach = selfCell;
              let best = Infinity;
              for (const k of queue) {
                const steps = world.distMatrix[k * world.nCells + enemyCell];
                const seesEnemy = live && world.los(world.cxArr[k],world.cyArr[k],e.x,e.y,bRad);
                const cost = steps - (seesEnemy ? world.nCells : 0);
                if (cost < best) { best = cost; approach = k; }
              }
            }
            h1 = h2 = approach;
            while (parent[h1] !== selfCell) { h2 = h1; h1 = parent[h1]; }
          }
          if (h1 >= 0) {
            if (h2 >= 0 && h2 !== h1 && navLos(s.x, s.y, world.cxArr[h2], world.cyArr[h2], navPad) && safeLeg(s.x,s.y,world.cxArr[h2],world.cyArr[h2])) {
              goalX = world.cxArr[h2]; goalY = world.cyArr[h2];
            } else if (navLos(s.x, s.y, world.cxArr[h1], world.cyArr[h1], navPad) && safeLeg(s.x,s.y,world.cxArr[h1],world.cyArr[h1])) {
              goalX = world.cxArr[h1]; goalY = world.cyArr[h1];
            } else { goalX = world.cxArr[selfCell]; goalY = world.cyArr[selfCell]; }
          }
        }
        const rawNavAng = Math.atan2(goalY - s.y, goalX - s.x);
        // Compare turn plus travel time before turning the barrel away from a doorway.
        const reverseNav = (crabMode || relocate) && (!C.cleanFixV44 ||
          (PI-2*Math.abs(angleDiff(s.angle,rawNavAng)))/mem.estTurnSpd <
          Math.hypot(goalX-s.x,goalY-s.y)*(1/mem.estFwd-1/mem.estRev));
        let navAng = reverseNav ? norm(rawNavAng + PI) : rawNavAng;
        const navMove = reverseNav ? -1 : 1;
        if (C.cleanFixV45 && mem.pullGain>0 && zones.some(z=>z.identifiedRule===5)) {
          // Choose a thrust direction whose net velocity follows the leg.
          // The zero-thrust step includes the observed field and wall contact.
          const drift={x:s.x,y:s.y,ang:s.angle,spd:0,omega:0};
          stepAdaptiveTank60V4(world,mem,drift,0,0,sRad,zones);
          const cross=((drift.y-s.y)*Math.cos(rawNavAng)-(drift.x-s.x)*Math.sin(rawNavAng))/DT;
          navAng=norm(navAng-Math.asin(clamp(cross/(reverseNav ? mem.estRev : mem.estFwd),-1,1)));
        }
        const coverInfo = (live && (sUnarmed || (distE < 195 && exposed)))
          ? world.findCoverTarget(s.x, s.y, e.x, e.y, sRad, bRad, mem.bulWallMode,e.radius,bSpdNow*DT)
          : null;

        // 4. Scale-Invariant Adaptive Shot Scorer (works from 145px/s to 720px/s!)
        function scoreShotAt(px, py, ang, distHint = 360, near = null, timing = null) {
          if (!live) return -1;
          const muz = world.muzzle(px, py, ang, sRad);
          if (isLaser) {
            const targets = [{ id: 'e', x: e.x, y: e.y, radius: (e.radius || 13) * 0.92 }, { id: 's', x: px, y: py, radius: sRad + 3, ignoreFirstBounce: true }];
            const r = world.traceTargets(muz.x, muz.y, ang, 1350, 5, 2.5, targets, 'reflect');
            return (r && r.hitTarget.id === 'e') ? (188 - r.bounces * 11 - r.dist * 0.04) : -1;
          }
          const bankSpeed = searchBankLane ? bSpdNow*Math.min(1,mem.estBounceMul**2) : bSpdNow;
          const simTicks = clamp(Math.ceil(((distHint + 85) / bankSpeed) * 60), 38, tightMaze || searchBankLane ? 255 : 130);
          const remH = Math.min(mem.estBulLife * 0.78, simTicks * DT + 0.05);
          const coast = bending && steeringTarget && Math.hypot(px-s.x,py-s.y)<=maxMoveReach*DT;
          if (bending && steeringTarget && !coast) { aimTargets[0].x=px; aimTargets[0].y=py; }
          const bf = forecastAdaptiveBulletV4(muz.x, muz.y, Math.cos(ang) * bSpdNow, Math.sin(ang) * bSpdNow, bRad, 0, remH, true, simTicks, aimTargets, false, steeringTarget, coast);
          let selfUnsafe = 9999;
          const selfR = sRad + bRad + (tightMaze ? 2.2 : 4.2), selfR2 = selfR * selfR;
          const hitR = (e.radius || 13) + (isFrag ? 11.0 : bRad - 0.5), hitR2 = hitR * hitR;
          let leadMargin = 0;
          let hitLeadT = -1, hitHalfT = -1, hitCurT = -1, fastHit = 999, hitB = 6;
          let laneGap = Infinity, laneTick = 0;
          for (let t = 0; t < bf.n; t++) {
            const ax = bf.x1[t], ay = bf.y1[t], dx = bf.x2[t] - ax, dy = bf.y2[t] - ay;
            const len2 = dx * dx + dy * dy, inv = len2 > 1e-10 ? 1 / len2 : 0;
            if (selfUnsafe === 9999 && bf.active[t] && segmentD2(px, py, ax, ay, dx, dy, inv) <= selfR2) selfUnsafe = t + 1;
            const t1 = t + 1, tIdx = Math.min(h60, t1), th = Math.min(h60, t1 >> 1);
            const leadD2 = hitLeadT < 0 ? segmentD2(ep60x[tIdx], ep60y[tIdx], ax, ay, dx, dy, inv) : Infinity;
            if (near && leadD2>hitR2 && leadD2<near.d2 && t1<selfUnsafe) {
              near.d2=leadD2; near.ang=ang; near.range=t1*DT*bSpdNow+sRad;
            }
            if (leadD2 <= hitR2) {
              hitLeadT = t1; if (t1 < fastHit) { fastHit = t1; hitB = bf.bounces[t]; }
              if (C.cleanFixV45 && !absorbStraight && len2 > 0) {
                // A grazing lead is much less robust to the next turn than
                // a trajectory passing through the centre of the moving hull.
                const cross = (ep60x[tIdx]-ax)*dy - (ep60y[tIdx]-ay)*dx;
                leadMargin = 1 - Math.min(1,cross*cross*inv/hitR2);
              }
            }
            if (hitHalfT < 0 && segmentD2(ep60x[th], ep60y[th], ax, ay, dx, dy, inv) <= hitR2) {
              hitHalfT = t1; if (t1 < fastHit) { fastHit = t1; hitB = bf.bounces[t]; }
            }
            if (hitCurT < 0 && segmentD2(e.x, e.y, ax, ay, dx, dy, inv) <= hitR2) {
              hitCurT = t1; if (t1 < fastHit) { fastHit = t1; hitB = bf.bounces[t]; }
            }
            if (searchBankLane && fastHit===999 && bf.bounces[t]>0 &&
                world.cellIdx(bf.x2[t],bf.y2[t])===enemyCell) {
              const gap = segmentD2(e.x,e.y,ax,ay,dx,dy,inv);
              if (gap<laneGap) { laneGap=gap; laneTick=t1; }
            }
          }
          if (fastHit === 999) {
            if (!searchBankLane || selfUnsafe <= laneTick) return -1;
            // Lead a moving hull into the lane. A stationary target outside
            // the swept radius cannot be hit by repeatedly firing this bank.
            const laneReach = C.cleanFixV45 ? Math.min(world.cellW*0.45,
              Math.hypot(ep60x[Math.min(laneTick,h60)]-e.x,ep60y[Math.min(laneTick,h60)]-e.y)) : world.cellW*0.45;
            if (laneGap < sq(hitR+laneReach)) {
              return 85-Math.max(0,Math.sqrt(laneGap)-hitR)-laneTick*0.14;
            }
            return -1;
          }
          if (C.cleanFixV42 && selfUnsafe > fastHit) selfUnsafe = 9999;
          if (selfUnsafe < fastHit && selfUnsafe < 44) return -1;
          if (timing) timing.flight = (hitLeadT > 0 ? hitLeadT : fastHit) * DT;
          const tFly = fastHit * DT, travelDist = tFly * bSpdNow;
          let sc = 132 - travelDist * (tightMaze ? 0.088 : 0.105) - tFly * maxTankSpd * (tightMaze ? 0.14 : 0.22) - hitB * (tightMaze ? 3.2 : 6.2);
          if (C.cleanFixV42) {
            // Lead/half/current agreement measures observed target motion.
            // Learning a higher cruise speed must not devalue a shot against
            // a stationary opponent on exactly the same trajectory.
            const drift = Math.hypot(ep60x[Math.min(fastHit,h60)] - e.x, ep60y[Math.min(fastHit,h60)] - e.y);
            // In narrow corridors slow rounds can spend seconds on a short
            // bank shot. Price the observed target motion and travel distance.
            const flightCost = C.cleanFixV43 && tightMaze ? Math.min(tFly * 36,
              travelDist * 0.088 + tFly * Math.abs(eSpd) * 0.14) : tFly * 36;
            sc = 132 - flightCost - drift * 0.18 - hitB * (tightMaze ? 3.2 : 6.2);
          }
          if (hitLeadT > 0) sc += 24;
          if (hitHalfT > 0) sc += 10;
          if (hitCurT > 0) sc += 8;
          if (selfUnsafe < 32) sc -= 82; else if (selfUnsafe < 50) sc -= 16;
          if (fastRound && hitLeadT>0) {
            const flight=hitLeadT*DT;
            const drift=mem.instantMove ? maxTankSpd*flight : Math.min(maxTankSpd*flight,
              0.5*(mem.estAccel+Math.abs(eSpd)*mem.estTurnSpd)*flight*flight);
            leadMargin*=clamp(drift/hitR,0,1);
          }
          return sc + leadMargin * 12;
        }

        let aimAng = navAng, baseMove = 0, aligningShot = false;
        if (live && !sUnarmed) {
          if (tick - lastScanTick >= scanPeriod || (!hasLocked && tick - lastScanTick >= 2)) {
            const lastLockScan = lastScanTick;
            lastScanTick = tick;
            const tLead = clamp(Math.round(distE / (bSpdNow * DT)), 1, h60);
            const cands = [lockedAim, s.angle, directAng];
            cands.push(Math.atan2(ep60y[tLead] - s.y, ep60x[tLead] - s.x));
            cands.push(Math.atan2(ep60y[tLead >> 1] - s.y, ep60x[tLead >> 1] - s.x));
            if (Math.abs(mem.estBulCurve) > 0.14) {
              const tEst = clamp(distE / bSpdNow, 0.1, 1.3);
              const dA = Math.atan2(ep60y[tLead] - s.y, ep60x[tLead] - s.x);
              cands.push(norm(dA - 0.5 * mem.estBulCurve * tEst), norm(dA - 0.35 * mem.estBulCurve * tEst));
            }
            if (C.mirror1 && mem.bulWallMode !== 'absorb') {
              const nFX = [], nFY = [];
              for (let i = 0; i < world.facesX.length; i++) {
                const line = world.facesX[i];
                const f = C.cleanFixV43 && (mem.bulWallMode === 'reflect' || (C.cleanFixV44 && mem.bulWallMode==='phase1')) ? line + Math.sign(s.x-line) * (bRad+world.half) : line;
                if ((s.x - f) * (e.x - f) > 0 && Math.abs(s.x - f) + Math.abs(e.x - f) <= 560) {
                  cands.push(Math.atan2(e.y - s.y, 2 * f - e.x - s.x));
                  if (C.mirror2 && Math.abs(s.x - f) + Math.abs(e.x - f) <= 360) nFX.push(f);
                }
              }
              for (let i = 0; i < world.facesY.length; i++) {
                const line = world.facesY[i];
                const f = C.cleanFixV43 && (mem.bulWallMode === 'reflect' || (C.cleanFixV44 && mem.bulWallMode==='phase1')) ? line + Math.sign(s.y-line) * (bRad+world.half) : line;
                if ((s.y - f) * (e.y - f) > 0 && Math.abs(s.y - f) + Math.abs(e.y - f) <= 560) {
                  cands.push(Math.atan2(2 * f - e.y - s.y, e.x - s.x));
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
            // Straight ricochet rays are only proposals when the projectile
            // bends. Spend the remaining scans on the actual curved paths.
            const stride = bending ? Math.max(1,Math.ceil(C.rayCount/90)) :
              reducedSearch ? Math.max(1, Math.ceil(C.rayCount / 180)) : 1;
            if (absorbStraight && !isLaser) {
              // With zero banks, only bearings intersecting the target's
              // swept hull can score. Sample both tangents at a doorway.
              for (const t of [0,tLead>>1,tLead]) {
                const dx=ep60x[t]-s.x, dy=ep60y[t]-s.y;
                const center=Math.atan2(dy,dx), width=Math.asin(Math.min(1,(e.radius+bRad)/Math.max(1,Math.hypot(dx,dy))));
                for (const f of [-0.95,-0.6,-0.3,0.3,0.6,0.95]) cands.push(center+width*f);
              }
            } else for (let i = C.cleanFixV42 ? tick % stride : 0; i < C.rayCount; i += stride) cands.push(norm(-PI + pOff + (i * TWO_PI) / C.rayCount));

            const rTargets = [
              { id: 'el', x: ep60x[tLead], y: ep60y[tLead], radius: (e.radius || 13) * 0.98 },
              { id: 'ec', x: e.x, y: e.y, radius: (e.radius || 13) * 0.92 + (searchBankLane ? world.cellW*0.45 : 0) },
              { id: 'self', x: s.x, y: s.y, radius: sRad + 3, ignoreFirstBounce: true },
            ];
            const hitList = [];
            if (fastRound && mem.bulWallMode==='reflect') {
              // A bank travels farther than the direct line. Lead the observed
              // hull at the bank's own arrival time before the straight-ray
              // shortlist discards the bearing for missing the current hull.
              const leadBank=(face,vertical)=>{
                let x=e.x,y=e.y,a=0,range=0;
                for (let pass=0;pass<2;pass++) {
                  const dx=(vertical ? 2*face-x : x)-s.x;
                  const dy=(vertical ? y : 2*face-y)-s.y;
                  range=Math.hypot(dx,dy);
                  if (range>bSpdNow*h60*DT) return;
                  a=Math.atan2(dy,dx);
                  const j=clamp(Math.round((range-sRad)/(bSpdNow*DT)),1,h60);
                  x=ep60x[j]; y=ep60y[j];
                }
                const muzzle=world.muzzle(s.x,s.y,a,sRad);
                const hit=world.traceTargets(muzzle.x,muzzle.y,a,range+2*sRad,1,bRad,
                  [{x,y,radius:e.radius}],mem.bulWallMode,bSpdNow*DT);
                if (hit?.bounces===1) hitList.push({a,d:hit.dist,q:330-hit.dist*0.20-20-Math.abs(angleDiff(s.angle,a))*28});
              };
              for (const x of world.facesX) if ((s.x-x)*(e.x-x)>0) leadBank(x+Math.sign(s.x-x)*(world.half+bRad),true);
              for (const y of world.facesY) if ((s.y-y)*(e.y-y)>0) leadBank(y+Math.sign(s.y-y)*(world.half+bRad),false);
            }
            if (absorbStraight) rTargets.push({id:'half',x:ep60x[tLead>>1],y:ep60y[tLead>>1],radius:e.radius});
            const maxRayL = isLaser ? 1350 : clamp(bSpdNow * Math.min(5.2, mem.estBulLife * 0.74), 580, 1120);
            const maxB = mem.bulWallMode === 'absorb' ? 0 : (searchBankLane ? 8 : tightMaze ? 6 : 4);
            for (let i = 0; i < cands.length; i++) {
              const a = cands[i], muz = world.muzzle(s.x, s.y, a, sRad);
              const r = world.traceTargets(muz.x, muz.y, a, maxRayL, maxB, isLaser ? 2.5 : bRad, rTargets,
                C.cleanFixV44 && isLaser ? 'reflect' : mem.bulWallMode, bSpdNow*DT);
              if (r && r.hitTarget.id !== 'self') {
                hitList.push({ a, d: r.dist, q: 330 - r.dist * 0.20 - r.bounces * (tightMaze ? 10 : 20) - Math.abs(angleDiff(s.angle, a)) * 28 });
              }
            }
            if (Math.abs(mem.estBulCurve) > 0.14 || homingActive) {
              for (let i = 0; i < 6 && i < cands.length; i++) hitList.push({ a: cands[i], d: distE + 60, q: 195 });
            }
            hitList.sort((a, b) => b.q - a.q);

            let bestA = navAng, bestS = -1, bestDistHint = distE;
            let bestRank = -1;
            let checkedAim=NaN;
            const keepLock = C.cleanFixV45 && hasLocked && lockedEnemy === e.id &&
              tick - lastLockScan <= scanPeriod;
            const timing = fastRound ? {flight:Infinity} : null;
            function consider(a, hint, near = null) {
              const turn = Math.abs(angleDiff(s.angle,a));
              if (timing) timing.flight=Infinity;
              const score = scoreShotAt(s.x,s.y,a,hint,near,timing) - turn*10;
              let rank = keepLock && score > (tightMaze ? 20 : 32) ?
                score + 8 * clamp((0.22-Math.abs(angleDiff(lockedAim,a))) /
                  (absorbStraight ? 0.22 : 0.14),0,1) : score;
              if (timing && score > (tightMaze ? 20 : 32)) {
                // Charge the lock for both slewing and flight. Its continuity
                // bonus otherwise buys the same delay even in a one-tick lane.
                const slew = Math.max(0,turn/mem.estTurnSpd-DT,s.shootCooldown || 0);
                // Keep all credible shots above the rejection band.
                rank += 90 - 60 * Math.min(1.5,slew+timing.flight);
              }
              if (rank > bestRank) {
                if (bending && !isLaser && score>32 && a!==checkedAim) {
                  // The trigger also checks a stopped hull. Discard a lock
                  // that would steer a round back into that hull.
                  const pose={x:s.x,y:s.y,ang:a,spd:sSpd,omega:0};
                  if (!shotPathSafeV42(world,mem,pose,0,null,s,e,zones,bSpdNow,bRad,
                      shotHorizonV42(mem,sSpd))) return;
                  checkedAim=a;
                }
                bestRank = rank; bestS = score; bestA = a; bestDistHint = hint;
              }
            }
            const seenA = [];
            if (keepLock) consider(lockedAim, lockedDist);
            if (steeringTarget && !isLaser) {
              // Interleave real steering trajectories. A bank that bends
              // around a corner can miss every straight shortlist ray.
              const count = 12, hint = Math.min(bSpdNow*1.5,distE+world.cellW*3);
              const sector=bending ? Math.floor(tick/scanPeriod)%4 : tick%4;
              for (let i=0;i<count;i++) consider(norm(s.angle+(i+sector/4)*TWO_PI/count),hint);
            }
            if (C.cleanFixV44 && !isLaser && Math.abs(mem.estBulCurve) > 0.14) {
              // A curved bank can miss every straight ray in the shortlist.
              // Sweep actual trajectories in interleaved angular sectors.
              const count = 32, hint = Math.min(bSpdNow*1.5,distE+world.cellW*3);
              const near = C.cleanFixV45 ? {d2:sq(2*(e.radius+bRad)),range:0,ang:0} : null;
              if (keepLock) {
                // The intercept can slide off the previous curved ray as the
                // hulls move. Track both sides within one apparent hull width.
                const width = Math.min(0.12,(e.radius+bRad)/Math.max(sRad,distE));
                for (const offset of [-width,width]) consider(norm(lockedAim+offset),lockedDist);
              }
              for (let i=-1;i<count;i++) {
                const origin = C.cleanFixV45 ? directAng : s.angle;
                const sector=bending ? Math.floor(tick/scanPeriod)%4 : tick%4;
                const a = i<0 ? lockedAim : norm(origin + (i + sector/4)*TWO_PI/count);
                consider(a,hint,near);
              }
              if (near?.range) {
                // A narrow curved bank can fall between two scan rays.
                // Try angular corrections on both sides of its closest pass.
                const correction=Math.min(PI/count,Math.sqrt(near.d2)/near.range);
                for (const scale of [-1,-0.5,0.5,1]) consider(norm(near.ang+scale*correction),hint);
              }
            }
            for (let i = 0; i < hitList.length && seenA.length < C.shotEvalTop; i++) {
              const a = norm(hitList[i].a);
              if (seenA.some((x) => Math.abs(angleDiff(x, a)) < 0.007)) continue;
              seenA.push(a);
              consider(a,hitList[i].d);
            }
            if (bestS > 0) {
              const center = bestA;
              for (let k = -C.fineSteps; k <= C.fineSteps; k++) {
                if (k === 0) continue;
                const a = norm(center + k * 0.006);
                consider(a,bestDistHint);
              }
            }
            lockedAim = bestA; lockedScore = bestS; lockedDist = bestDistHint; hasLocked = bestS > (tightMaze ? 20 : 32);
            if (C.cleanFixV45) lockedEnemy = e.id;
          }
          // A bank shot or a shot through a doorway can require facing away
          // from the next waypoint. Give a reachable firing solution time to
          // align, then resume navigation if the safety gate keeps rejecting it.
          aligningShot = C.cleanFixV43 && (mem.bulWallMode === 'reflect' || absorbStraight ||
            (C.cleanFixV44 && mem.bulWallMode === 'phase1')) && hasLocked &&
            (Math.abs(angleDiff(s.angle, lockedAim)) > 0.05 || noShotTicks < 60);
          const takeBank = hasLocked && lockedScore>100 && Math.abs(angleDiff(s.angle,lockedAim))<0.65;
          const forceAntiDrawNav = (relocate && (!takeBank || (missesInLane && firingPosition))) || (pressP > 0.14 && !hasDirectLosNow && !aligningShot &&
            !(lockedScore > 132 && Math.abs(angleDiff(lockedAim, rawNavAng)) < 0.72));
          if (hasLocked && !forceAntiDrawNav) {
            aimAng = lockedAim;
            const closeLim = mem.bulWallMode === 'absorb' ? (105 - pressP * 30) : (165 - pressP * 55);
            baseMove = (Math.abs(angleDiff(aimAng, rawNavAng)) < 0.72 && distE > closeLim && lockedScore < 126) ? 1 : 0;
          } else {
            aimAng = navAng;
            baseMove = Math.abs(angleDiff(navAng, s.angle)) < 1.18 ? navMove : 0;
            if (relocate && hasLocked && Math.abs(angleDiff(lockedAim,navAng))<0.45) aimAng=lockedAim;
          }
        } else if (live && sUnarmed && coverInfo) {
          const cAng = crabMode ? norm(coverInfo.ang + PI) : coverInfo.ang;
          aimAng = cAng;
          baseMove = Math.abs(angleDiff(cAng, s.angle)) < 1.18 ? navMove : 0;
        }
        if (C.cleanFixV42) {
          if (stuckTicks > 36 && noShotTicks > 36 && tick > escapeUntil) {
            // Fix a world-space destination for the whole turn-and-drive phase.
            // Prefer the shortest turn, including backing through the doorway.
            escapeAngle = rawNavAng;
            escapeMove = Math.abs(angleDiff(s.angle, escapeAngle)) > HALF_PI ? -1 : 1;
            if (escapeMove < 0) escapeAngle = norm(escapeAngle + PI);
            escapeUntil = tick + Math.ceil(60 * (0.45 + HALF_PI / mem.estTurnSpd));
          }
          if (tick <= escapeUntil && !hasDirectLosNow && !aligningShot) {
            aimAng = escapeAngle;
            baseMove = Math.abs(angleDiff(s.angle, aimAng)) < 0.42 ? escapeMove : 0;
          }
        } else if (stuckTicks > 36) { aimAng = norm(s.angle + 1.45); baseMove = -navMove; }

        // With absorbing walls, the first clear line at a doorway may be
        // shorter than our turn time. Roll forward to that line and compare
        // turning now with finishing part of the approach before turning.
        let aimingAroundCorner = false;
        if (absorbStraight && live && !sUnarmed && !hasLocked && !hasDirectLosNow &&
            distE < bSpdNow && Math.cos(angleDiff(navAng,directAng)) > 0.45) {
          // Prime the barrel while moving behind cover. The centre of the
          // waypoint can be occluded even when the edge offers a firing lane.
          const pose = {x:s.x,y:s.y,ang:s.angle,spd:sSpd,omega:sOmg};
          const lead = Math.min(h60,Math.ceil(distE/(DT*bSpdNow)));
          const bearing = Math.atan2(ep60y[lead]-s.y,ep60x[lead]-s.x);
          for (let t=1;t<=h60;t++) {
            const col = stepAdaptiveTank60V4(world,mem,pose,navMove,
              headingTurnCmdV4(mem,pose.ang,pose.omega,bearing),sRad,zones);
            if (guardWalls && col) break;
            if (t%3) continue;
            const j = Math.min(h60,t+lead);
            if (muzzleDirectHitAdaptiveV4(world,pose.x,pose.y,pose.ang,sRad,ep60x[j],ep60y[j],
                e.radius+bRad,bRad,bSpdNow,'absorb') >= 0) {
              aimAng = bearing; baseMove = navMove; aimingAroundCorner = true; break;
            }
          }
        }
        if (C.cleanFixV43 && mem.bulWallMode === 'absorb' && live && !sUnarmed && !hasLocked &&
            !aimingAroundCorner && !hasDirectLosNow && (navTarget === e || navTarget === firingPosition) && distE < bSpdNow &&
            Math.hypot(goalX-s.x,goalY-s.y) < maxTankSpd && world.los(goalX,goalY,e.x,e.y,bRad)) {
          let bestTime = Infinity;
          for (const delay of [0,6,12,18,24,30]) {
            const pose = {x:s.x,y:s.y,ang:s.angle,spd:sSpd,omega:sOmg};
            let exposure = 0;
            for (let t=1;t<=h60;t++) {
              const bearing = Math.atan2(ep60y[t]-pose.y,ep60x[t]-pose.x);
              const target = t<=delay ? navAng : bearing;
              const col = stepAdaptiveTank60V4(world,mem,pose,t<=delay ? navMove : 1,
                headingTurnCmdV4(mem,pose.ang,pose.omega,target),sRad,zones);
              if (col && (C.cleanFixV44 ? guardWalls : mem.wallLethal)) break;
              if (!world.los(pose.x,pose.y,ep60x[t],ep60y[t],bRad)) continue;
              exposure++;
              if (muzzleDirectHitAdaptiveV4(world,pose.x,pose.y,pose.ang,sRad,ep60x[t],ep60y[t],
                  e.radius+bRad,bRad,bSpdNow,'absorb') >= 0) {
                if (t+exposure < bestTime) { bestTime = t+exposure; aimingAroundCorner = delay===0; }
                break;
              }
            }
          }
          if (aimingAroundCorner) { aimAng = directAng; baseMove = 1; }
        }

        if (C.cleanFixV46 && absorbStraight && live && !sUnarmed && s.weapon === 'normal' &&
            distE < bSpdNow*0.9 && (hasDirectLosNow || mazeDist<=3)) {
          const lane=approachAbsorbingLaneV46(world,mem,s,e,zones,aimAng,baseMove,navAng,navMove,
            goalX,goalY,ep60x,ep60y);
          aimAng=lane.ang; baseMove=lane.mv; aimingAroundCorner=true;
        }

        // 5. True 60Hz Swept-Segment Survival + Lethal Wall Stopping Envelope + Dead-End Awareness
        const bboxPad = sRad + bRad + 16;
        const warnAdd2 = tightMaze ? 85 : 125;
        const farR2 = sq(sRad + bRad + (tightMaze ? 11.5 : 15.5));
        const hasLethalOrUnkZone = zones.some((z) => zoneRuleV4(mem,z) <= 1);

        function evalHeading60V4(useGhost, x, y, ang, spd, omega, targetAng, move, tStart, tEnd, firstHitT, maxRisk, sumRisk, nearMax, checkCommonField=true) {
          const stS = { x, y, ang, spd, omega };
          let prevWall = C.cleanFixV44 && mem.wallLethal ? world.wallDist(x,y) : 0;
          for (let t = tStart; t <= tEnd; t++) {
            const tr = headingTurnCmdV4(mem, stS.ang, stS.omega, targetAng);
            const col = stepAdaptiveTank60V4(world, mem, stS, move, tr, sRad, zones);

            if (mem.wallLethal) {
              const wd = world.wallDist(stS.x, stS.y);
              if (col || (!C.cleanFixV44 && wd < wp + 1.8)) {
                if (t < firstHitT) firstHitT = t;
                return { x: stS.x, y: stS.y, ang: stS.ang, spd: stS.spd, omega: stS.omega, firstHitT, maxRisk, sumRisk, nearMax };
              }
              const stopM = mem.instantMove ? 6.5 : Math.min(38, (stS.spd * stS.spd) / (2 * Math.max(70, mem.estBrake)) * 0.50 + 7.5);
              if (wd < wp + stopM && (!C.cleanFixV44 || wd < prevWall-1e-6)) {
                const wr = ((wp + stopM - wd) * 18) / (1 + t * 0.022);
                if (wr > maxRisk) maxRisk = wr;
                sumRisk += wr * 0.45;
              }
              prevWall = wd;
            }
            for (let zi = 0; zi < zones.length; zi++) {
              const z = zones[zi], rr = zoneRuleV4(mem,z);
              if (rr === 2 || rr === 4 || rr === 5) continue;
              const zd = C.cleanFixV42 ? Math.sqrt(sq(stS.x-z.x) + sq(stS.y-z.y)) : Math.hypot(stS.x - z.x, stS.y - z.y);
              if (rr === 1 || (C.cleanFixV42 && rr === 0)) {
                if (zd <= z.radius + sRad * 0.72) {
                  if (t < firstHitT) firstHitT = t;
                  return { x: stS.x, y: stS.y, ang: stS.ang, spd: stS.spd, omega: stS.omega, firstHitT, maxRisk, sumRisk, nearMax };
                }
                if (zd < z.radius + sRad + 16) {
                  const mr = ((z.radius + sRad + 16 - zd) * 20) / (1 + t * 0.025);
                  if (mr > maxRisk) maxRisk = mr;
                }
              } else if (rr === 0 && zd < z.radius + sRad + 9) {
                const ur = ((z.radius + sRad + 9 - zd) * 8.5 + 38) / (1 + t * 0.02);
                if (ur > maxRisk) maxRisk = ur;
              } else if (rr === 3 && zd < z.radius + 10) {
                sumRisk += 4;
              }
            }
            if (exposed && t <= 36 && pressP < 0.65) {
              const d = Math.hypot(stS.x - ep60x[t], stS.y - ep60y[t]);
              if (d < 92) {
                const np = ((92 - d) * 0.42 * (1 - pressP * 0.6)) / (1 + t * 0.025);
                if (np > nearMax) nearMax = np;
              }
            }
            if (checkCommonField && real60[t].length > 0) {
              const rk = bulletRisk60Adaptive(real60[t], stS.x, stS.y, false, bboxPad, warnAdd2, farR2);
              if (rk < 0) {
                if (t < firstHitT) firstHitT = t;
                return { x: stS.x, y: stS.y, ang: stS.ang, spd: stS.spd, omega: stS.omega, firstHitT, maxRisk, sumRisk, nearMax };
              }
              const dr = rk * (absorbStraight ? 0.12 : 1) / (1 + t * 0.026);
              if (dr > maxRisk) maxRisk = dr;
              sumRisk += dr;
            }
            if (useGhost && ghost60[t].length > 0) {
              const gr = bulletRisk60Adaptive(ghost60[t], stS.x, stS.y, true, bboxPad, warnAdd2, farR2) * Math.max(0.20, 1.05 - 0.022 * t);
              if (gr > maxRisk) maxRisk = gr;
              sumRisk += gr * 0.55;
            }
          }
          if (hasReal60 && world.exits[world.cellIdx(stS.x, stS.y)] <= 1) sumRisk += tightMaze ? 140 : 60;
          return { x: stS.x, y: stS.y, ang: stS.ang, spd: stS.spd, omega: stS.omega, firstHitT, maxRisk, sumRisk, nearMax };
        }

        function evalTail30V4(x, y, ang, spd, omega, targetAng, move, maxRisk, sumRisk) {
          const stS = { x, y, ang, spd, omega };
          const hPad = sRad + bRad + (tightMaze ? 2.2 : 3.2), wPad = hPad + 5.0, fPad = wPad + 7.5, fPad2 = fPad * fPad;
          for (let i = tailStart30; i < N30; i++) {
            stepAdaptiveTank60V4(world, mem, stS, move, headingTurnCmdV4(mem, stS.ang, stS.omega, targetAng), sRad, zones);
            stepAdaptiveTank60V4(world, mem, stS, move, headingTurnCmdV4(mem, stS.ang, stS.omega, targetAng), sRad, zones);
            const f = realTail30[i];
            if (!f.length) continue;
            for (let j = 0; j < f.length; j += 3) {
              const dx = stS.x - f[j], dy = stS.y - f[j + 1], d2 = dx * dx + dy * dy;
              if (d2 > fPad2) continue;
              const d = Math.sqrt(d2);
              const raw = d < hPad ? 220 + (hPad - d) * 5.5 : d < wPad ? (wPad - d) * 11.5 : (fPad - d) * 0.45;
              const k = (raw / (1 + i * 0.072)) * f[j + 2];
              if (k > maxRisk) maxRisk = k;
              sumRisk += k;
            }
          }
          return { maxRisk, sumRisk };
        }

        function scoreSurv(r) {
          if (r.firstHitT <= h60) return 2600 - 34 * r.firstHitT + r.maxRisk * 0.3 + r.nearMax;
          return r.maxRisk + r.sumRisk * 0.024 + r.nearMax;
        }

        const mmHasEngage = hasDirectLosNow
          || (mem.bulWallMode === 'phase1' && distE < 240)
          || (mem.bulWallMode === 'absorb' && mazeDist <= 1 && distE < 210)
          || (mem.bulWallMode === 'reflect' && mazeDist <= 2 && distE < 220);
        const mmEligible = !!(C.useCoupledMM && live && allEnemies.length === 1 && !tightMaze && mmHasEngage && !aimingAroundCorner
          && !(C.cleanFixV44 && hasLocked && (absorbStraight || crabMode || (mem.bulWallMode === 'phase1' && !physicalLos)))
          && !(pressP > 0.25 && !hasDirectLosNow)
          && Math.abs(mem.estBulCurve) < 0.12 && !homingActive && mem.bulSamples >= 4
          && distE < clamp(bSpdNow * 0.88, 255, 360) && stuckTicks <= 22);
        const useGhostSurv = imminentBarrel || (hasGhost60 && !(mmEligible && distE < 195 && !sUnarmed) && pressP < 0.72);

        function evalRollout60(useG, a1, m1, sw60, m2, off2) {
          let r;
          if (sw60 > h60) r = evalHeading60V4(useG, s.x, s.y, s.angle, sSpd, sOmg, a1, m1, 1, h60, 999, 0, 0, 0);
          else {
            const p1 = evalHeading60V4(useG, s.x, s.y, s.angle, sSpd, sOmg, a1, m1, 1, sw60, 999, 0, 0, 0);
            r = p1.firstHitT <= h60 ? p1 : evalHeading60V4(useG, p1.x, p1.y, p1.ang, p1.spd, p1.omega, norm(a1 + off2), m2, sw60 + 1, h60, p1.firstHitT, p1.maxRisk, p1.sumRisk, p1.nearMax);
          }
          if (r.firstHitT > h60 && hasRealTail) {
            const tl = evalTail30V4(r.x, r.y, r.ang, r.spd, r.omega, sw60 > h60 ? a1 : norm(a1 + off2), sw60 > h60 ? m1 : m2, r.maxRisk, r.sumRisk);
            r.maxRisk = tl.maxRisk; r.sumRisk = tl.sumRisk;
          }
          return { cost: scoreSurv(r), ...r };
        }

        let chosenAng = aimAng, chosenMove = baseMove, bestHitT = 999, bestSurvCost = 0, isMsRescue = false;
        // Between waypoints the next turn is replanned every tick. A wall at
        // the far end of a safe corridor should not veto entering it.
        const navBrakeSafe = C.cleanFixV42 && !hasReal60 && !hasRealTail && !useGhostSurv &&
          brakeSafeCheck(aimAng, baseMove);
        const hasHaz = !navBrakeSafe && (hasReal60 || hasRealTail || useGhostSurv || guardWalls || hasLethalOrUnkZone);
        if (hasHaz) {
          const baseRes = evalRollout60(useGhostSurv, aimAng, baseMove, 999, 0, 0);
          bestHitT = baseRes.firstHitT; bestSurvCost = baseRes.cost;
          if (baseRes.firstHitT <= h60 || baseRes.cost > 3.0) {
            let bestCost = baseRes.cost;
            const stickBonus = (tick - heldTick < 5);
            const scorePlan = (a, mm, sw60, m2, off2) => {
              const r = evalRollout60(useGhostSurv, a, mm, sw60, m2, off2);
              let v = r.cost + 1.4 + 0.55 * Math.abs(angleDiff(a, aimAng)) + (mm === baseMove ? 0 : 0.8);
              if (stickBonus) v += (mm !== heldMove ? 1.8 : 0) + 0.45 * Math.abs(angleDiff(a, heldAng));
              return { v, r };
            };
            const s1Seeds = [];
            const tryS1 = (a, mm) => {
              const res = scorePlan(a, mm, 999, 0, 0);
              if (res.v < bestCost) { bestCost = res.v; chosenAng = a; chosenMove = mm; bestHitT = res.r.firstHitT; }
              s1Seeds.push({ a, mm });
            };
            const halfK = reducedSearch ? Math.min(4,C.stage1HalfK) : C.stage1HalfK, dStep = PI / (halfK + 0.5);
            tryS1(aimAng, 0); tryS1(s.angle, 0);
            for (const mm of [-1, 1]) {
              tryS1(aimAng, mm); tryS1(navAng, mm); tryS1(s.angle, mm); tryS1(heldAng, mm);
              for (let k = 1; k <= halfK; k++) { tryS1(norm(s.angle + k * dStep), mm); tryS1(norm(s.angle - k * dStep), mm); }
            }
            const s1BestHitT = bestHitT;
            let multiStageRescue = false;
            if (C.useSwitch2 && (bestHitT <= h60 || (!reducedSearch && bestCost > 22)) && (hasReal60 || mem.wallLethal)) {
              const ba = chosenAng;
              switches: for (const sw60 of [10, 22, 36]) {
                for (const mm of [-1, 1]) {
                  for (const a of [s.angle, ba, norm(s.angle - 1.25), norm(s.angle + 1.25)]) {
                    for (const [m2, off2] of [[0, 0], [-mm, 0], [mm, 1.57], [mm, -1.57]]) {
                      const res = scorePlan(a, mm, sw60, m2, off2);
                      if (res.v < bestCost) {
                        bestCost = res.v; chosenAng = a; chosenMove = mm; bestHitT = res.r.firstHitT;
                        if (C.cleanFixV41 && s1BestHitT <= h60 && bestHitT > h60) multiStageRescue = true;
                        if (reducedSearch && bestHitT > h60 && bestCost < 12) break switches;
                      }
                    }
                  }
                }
              }
            }
            const splits = C.beamSplits60, widths = C.beamWidths;
            if (splits && splits.length > 0 && (bestHitT <= h60 || (!bending && !reducedSearch && bestCost > 14)) && (hasReal60 || mem.wallLethal)) {
              const stageBounds = [0, ...splits, h60], nStages = stageBounds.length - 1;
              let curBeam = [];
              {
                const all0 = [];
                for (let i = 0; i < s1Seeds.length; i++) {
                  const sd = s1Seeds[i];
                  const seg = evalHeading60V4(useGhostSurv, s.x, s.y, s.angle, sSpd, sOmg, sd.a, sd.mm, 1, stageBounds[1], 999, 0, 0, 0);
                  all0.push({ ...seg, a0: sd.a, m0: sd.mm, aCur: sd.a, sc: scoreSurv(seg) });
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
              for (let stIdx = 1; stIdx < nStages; stIdx++) {
                const tStart = stageBounds[stIdx] + 1, tEnd = stageBounds[stIdx + 1], isLast = stIdx === nStages - 1;
                const nextAll = [];
                for (let bi = 0; bi < curBeam.length; bi++) {
                  const nd = curBeam[bi];
                  if (nd.firstHitT <= h60) continue;
                  for (let ai = 0; ai < acts.length; ai++) {
                    const [mv, off] = acts[ai], aNext = norm(nd.aCur + off);
                    const seg = evalHeading60V4(useGhostSurv, nd.x, nd.y, nd.ang, nd.spd, nd.omega, aNext, mv, tStart, tEnd, nd.firstHitT, nd.maxRisk, nd.sumRisk, nd.nearMax);
                    const safeC = scoreSurv(seg);
                    if (isLast) {
                      let v = safeC + 1.6 + 0.55 * Math.abs(angleDiff(nd.a0, aimAng)) + (nd.m0 === baseMove ? 0 : 0.8);
                      if (stickBonus) v += (nd.m0 !== heldMove ? 1.8 : 0) + 0.45 * Math.abs(angleDiff(nd.a0, heldAng));
                      if (v < bestCost) {
                        bestCost = v; chosenAng = nd.a0; chosenMove = nd.m0; bestHitT = seg.firstHitT;
                        if (C.cleanFixV41 && s1BestHitT <= h60 && bestHitT > h60) multiStageRescue = true;
                      }
                    } else nextAll.push({ ...seg, a0: nd.a0, m0: nd.m0, aCur: aNext, sc: safeC });
                  }
                }
                if (!isLast) {
                  nextAll.sort((p, q) => p.sc - q.sc);
                  const wKeep = widths[stIdx], pruned = [], seen = new Set();
                  for (let i = 0; i < nextAll.length && pruned.length < wKeep; i++) {
                    const nd = nextAll[i], bk = `${(nd.x / 18) | 0}_${(nd.y / 18) | 0}`;
                    if (seen.has(bk) && pruned.length >= 4) continue;
                    seen.add(bk); pruned.push(nd);
                  }
                  curBeam = pruned;
                }
              }
            }
            bestSurvCost = bestCost;
            if (bestCost < baseRes.cost) { heldAng = chosenAng; heldMove = chosenMove; heldTick = tick; }
            if (C.cleanFixV41 && multiStageRescue) {
              isMsRescue = true;
            }
          }
        }

        // 5.5 60Hz Swept-Segment Coupled Minimax Override (strict safety lock!)
        if (!isMsRescue && !imminentBarrel && mmEligible && bestHitT > h60 && bestSurvCost < 34) {
          const mm = solveAdaptiveCoupledMinimaxV4({
            world, mem, s, e, sSpd, sOmg, sRad, bRad, bSpdNow, real60, h60,
            aimAng, navAng, goalX, goalY, baseMove, crabMode, zones, pressP,
            horizon30: C.mmHorizon || 16, bboxPad, warnAdd2, farR2,
          });
          if (mm.firstHitT > h60 && mm.risk < 48) {
            const ver = (hasReal60 || hasRealTail || mem.wallLethal || hasLethalOrUnkZone)
              ? evalRollout60(false, mm.ang, mm.mv, 999, 0, 0) : { firstHitT: 999, cost: 0 };
            if (ver.firstHitT > h60 && ver.cost <= Math.max(10, bestSurvCost + 5)) {
              chosenAng = mm.ang; chosenMove = mm.mv;
            }
          }
        }

        // Test a short approach followed by a stop. Constant-speed rollouts
        // can reject every step toward a doorway solely because of its far wall.
        let approachTicks = 0;
        if (C.cleanFixV44 && live && (absorbStraight || crabMode) && !isMsRescue &&
            (chosenMove !== baseMove || Math.abs(angleDiff(chosenAng,aimAng)) > 0.12) &&
            brakeSafeCheck(aimAng,baseMove)) {
          const advance = Math.min(10,h60);
          const plan = evalRollout60(useGhostSurv,aimAng,baseMove,advance,0,0);
          if (plan.firstHitT > h60 && plan.cost <= Math.max(6,bestSurvCost+3)) {
            chosenAng = aimAng; chosenMove = baseMove; approachTicks = advance;
          }
        }

        // 5.8 Final Full-H60 Hard Safety Veto (Real Bullets + Lethal Walls + Mine Zones + Brake Envelope!)
        const coupledSteering = bending && homingActive;
        const coupledTicks = coupledSteering ? h60 : Math.min(h60, 30);
        // Enemy homing rounds also steer toward each candidate escape pose,
        // including during the grace period after their owner is eliminated.
        const returning = C.cleanFixV42 && homingActive ? st.bullets.filter(b => (C.cleanFixV45 || b.owner === s.id) &&
          Math.hypot(b.x-s.x, b.y-s.y) <= sRad + b.radius +
            (Math.hypot(b.vx,b.vy) + maxMoveReach) * coupledTicks * DT +
            (coupledSteering ? 0.5*Math.max(0,mem.estBulAccel)*sq(coupledTicks*DT) : 0)) : [];
        function returningHit(a, move, sw = 999, nextMove = move) {
          if (!returning.length) return 999;
          const pose = { x:s.x, y:s.y, ang:s.angle, spd:sSpd, omega:sOmg };
          const targets = homingTargets.map(target => ({ ...target }));
          const foe = live && targets.find(target => target.id === e.id);
          const rounds = returning.map(b => ({ x:b.x, y:b.y, vx:b.vx, vy:b.vy, age:b.age, rem:fieldLife-b.age,
            r:b.radius, owner:b.owner, isOwn:b.owner===s.id, bounces:b.bounces, phased:prevState.phasedBullets.has(b.id) }));
          // Each escape command gives the returning projectile a different
          // steering target. The common bullet field only ranks initial plans.
          for (let t = 1; t <= coupledTicks; t++) {
            stepAdaptiveTank60V4(world, mem, pose, t <= sw ? move : nextMove,
              headingTurnCmdV4(mem, pose.ang, pose.omega, a), sRad, zones);
            targets[0].x = pose.x; targets[0].y = pose.y;
            if (foe) { foe.x = ep60x[t]; foe.y = ep60y[t]; }
            for (const b of rounds) {
              if (b.rem <= 0) continue;
              const ox = b.x, oy = b.y;
              stepAdaptiveBullet60V4(world, mem, b, DT, targets);
              if ((!b.isOwn || b.bounces || b.age >= mem.estSelfSafe - 1e-8) &&
                  pointSegDistSq(pose.x, pose.y, ox, oy, b.x, b.y) <= sq(sRad + b.r + 1)) return t;
            }
          }
          return 999;
        }

        function brakeSafeCheck(a, m, walls = guardWalls) {
          if (!walls && !hasLethalOrUnkZone) return true;
          const stB = { x: s.x, y: s.y, ang: s.angle, spd: sSpd, omega: sOmg };
          if (C.cleanFixV44 && walls && !mem.wallLethal && !mem.safeWallSeen && !hasReal60 &&
              m && Math.abs(sSpd) > sRad && (st.trialMeta?.roundIndex ?? 0) === 0) {
            return canBrakeUnprovenWallV44(world,mem,stB,m,a,sRad,zones);
          }
          if (C.cleanFixV42) return canBrakeV42(world, mem, stB, m, headingTurnCmdV4(mem,s.angle,sOmg,a), sRad, zones, walls);
          const col0 = stepAdaptiveTank60V4(world, mem, stB, m, headingTurnCmdV4(mem, stB.ang, stB.omega, a), sRad, zones);
          if (mem.wallLethal && (col0 || world.wallDist(stB.x, stB.y) < wp + 1.8)) return false;
          for (let t = 0; t < 28 && (Math.abs(stB.spd) > 4 || Math.hypot(mem.estWindVx, mem.estWindVy) > 1); t++) {
            const col = stepAdaptiveTank60V4(world, mem, stB, 0, 0, sRad, zones);
            if (mem.wallLethal && (col || world.wallDist(stB.x, stB.y) < wp + 1.8)) return false;
            for (let zi = 0; zi < zones.length; zi++) {
              const z = zones[zi];
              if (mem.zoneRule[z.colorId] === 1 && Math.hypot(stB.x - z.x, stB.y - z.y) <= z.radius + sRad * 0.72) return false;
            }
          }
          return true;
        }

        let vetoTriggered = false;
        if (hasReal60 || guardWalls || hasLethalOrUnkZone || returning.length) {
          const cur60 = approachTicks ? evalRollout60(false,chosenAng,chosenMove,approachTicks,0,0) :
            evalHeading60V4(false, s.x, s.y, s.angle, sSpd, sOmg, chosenAng, chosenMove, 1, h60, 999, 0, 0, 0, !coupledSteering);
          const brakeOk = brakeSafeCheck(chosenAng, chosenMove);
          const ownHit = returningHit(chosenAng, chosenMove);
          cur60.firstHitT = Math.min(cur60.firstHitT, ownHit);
          const needVeto = !brakeOk || ownHit <= coupledTicks || (!(navBrakeSafe && !hasReal60) && cur60.firstHitT <= (isMsRescue ? 10 : h60));
          if (needVeto) {
            vetoTriggered = true;
            let best60 = cur60, bestBrk = brakeOk, bestA60 = chosenAng, bestM60 = chosenMove;
            // A failed stop at an unclassified wall only breaks ties. When
            // zones coexist, test their stopping envelope independently.
            const hardBrakeOk = (ok, a, m) => ok || (!mem.wallLethal && brakeSafeCheck(a, m, false));
            let bestHard = C.cleanFixV43 && hardBrakeOk(brakeOk, chosenAng, chosenMove);
            function considerRescue(r, a, m, ok) {
              const hard = hardBrakeOk(ok, a, m);
              let better;
              if (hard !== bestHard) better = hard;
              else if (r.firstHitT !== best60.firstHitT) better = r.firstHitT > best60.firstHitT;
              else if (ok !== bestBrk) better = ok;
              else better = r.maxRisk < best60.maxRisk - 1;
              if (better) {
                best60 = r; bestBrk = ok; bestHard = hard; bestA60 = a; bestM60 = m;
              }
            }
            const rescues = [
              chosenAng, s.angle, norm(s.angle + 0.55), norm(s.angle - 0.55),
              norm(s.angle + 1.15), norm(s.angle - 1.15), norm(s.angle + 1.75), norm(s.angle - 1.75),
              norm(s.angle + 2.45), norm(s.angle - 2.45),
            ];
            if (coverInfo) rescues.push(coverInfo.ang, norm(coverInfo.ang + PI));
            for (const rm of [0, 1, -1]) {
              for (let ri = 0; ri < rescues.length; ri++) {
                const ra = rescues[ri];
                const r60 = evalHeading60V4(false, s.x, s.y, s.angle, sSpd, sOmg, ra, rm, 1, h60, 999, 0, 0, 0, !coupledSteering);
                if (returning.length) r60.firstHitT = Math.min(r60.firstHitT, returningHit(ra, rm));
                const bOk = brakeSafeCheck(ra, rm);
                if (C.cleanFixV43) { considerRescue(r60, ra, rm, bOk); continue; }
                const better = (r60.firstHitT > best60.firstHitT)
                  || (r60.firstHitT === best60.firstHitT && bOk && !bestBrk)
                  || (r60.firstHitT === best60.firstHitT && bOk === bestBrk && r60.maxRisk < best60.maxRisk - 1.0);
                if (C.cleanFixV42 && bOk !== bestBrk ? bOk : better) { best60 = r60; bestBrk = bOk; bestA60 = ra; bestM60 = rm; }
              }
            }
            if (best60.firstHitT <= h60) {
              const emAngles = [s.angle, norm(s.angle + 0.9), norm(s.angle - 0.9), norm(s.angle + 1.7), norm(s.angle - 1.7), norm(s.angle + PI)];
              const emPlans = [[0, 8, 1], [0, 8, -1], [1, 10, -1], [-1, 10, 1], [1, 10, 0], [-1, 10, 0]];
              for (let ai = 0; ai < emAngles.length; ai++) {
                for (let pi = 0; pi < emPlans.length; pi++) {
                  const [m1, sw, m2] = emPlans[pi];
                  if (C.cleanFixV42 && !C.cleanFixV43 && bestBrk && !brakeSafeCheck(emAngles[ai],m1)) continue;
                  const p1 = evalHeading60V4(false, s.x, s.y, s.angle, sSpd, sOmg, emAngles[ai], m1, 1, sw, 999, 0, 0, 0, !coupledSteering);
                  const r60 = p1.firstHitT <= h60 ? p1 : evalHeading60V4(false, p1.x, p1.y, p1.ang, p1.spd, p1.omega, emAngles[ai], m2, sw + 1, h60, p1.firstHitT, p1.maxRisk, p1.sumRisk, p1.nearMax, !coupledSteering);
                  if (returning.length) r60.firstHitT = Math.min(r60.firstHitT, returningHit(emAngles[ai], m1, sw, m2));
                  if (C.cleanFixV43) {
                    considerRescue(r60, emAngles[ai], m1, brakeSafeCheck(emAngles[ai], m1));
                    continue;
                  }
                  if (r60.firstHitT > best60.firstHitT || (r60.firstHitT === best60.firstHitT && r60.maxRisk < best60.maxRisk - 1.0)) {
                    best60 = r60; bestA60 = emAngles[ai]; bestM60 = m1;
                  }
                }
              }
            }
            chosenAng = bestA60; chosenMove = bestM60;
          }
        }

        // 6. Online-Identified Zero-SK & Zero-WK Fire Gate + 1-Tick Inertial Snap-Fire
        let turnCmd = headingTurnCmdV4(mem, s.angle, sOmg, chosenAng);
        const stepPose60 = (tCmd) => {
          const stN = { x: s.x, y: s.y, ang: s.angle, spd: sSpd, omega: sOmg };
          stepAdaptiveTank60V4(world, mem, stN, chosenMove, tCmd, sRad, zones);
          return stN;
        };
        const stNext = stepPose60(turnCmd);

        function verifyShotSelfSafe60V4(stShot, followMove, followAng, snap = false, longBank = false) {
          if (isLaser) return true;
          if (C.cleanFixV42) {
            const ticks = longBank ? Math.ceil(fieldLife/DT) : shotHorizonV42(mem, stShot.spd);
            if (mem.estRecoil && (guardWalls || hasLethalOrUnkZone)) {
              const recoilPose = { ...stShot, spd:clamp(stShot.spd-mem.estRecoil, -mem.estRev*1.6, mem.estFwd*1.6) };
              if (!canBrakeV42(world, mem, recoilPose, 0, 0, sRad, zones)) return false;
            }
            if (C.cleanFixV43) return firePathsSafeV43(world, mem, stShot, followMove, followAng, snap,
              s, e, zones, bSpdNow, bRad, ticks);
            if (!shotPathSafeV42(world, mem, stShot, followMove, followAng, s, e, zones, bSpdNow, bRad, ticks)) return false;
            return (!followMove && Math.abs(angleDiff(stShot.ang,followAng)) < 0.01 && !stShot.omega) ||
              shotPathSafeV42(world, mem, stShot, 0, null, s, e, zones, bSpdNow, bRad, ticks);
          }
          const muz = world.muzzle(stShot.x, stShot.y, stShot.ang, sRad);
          const brakeT = mem.instantMove ? 0.15 : (maxTankSpd + mem.estRecoil) / Math.max(70, mem.estBrake);
          const curveActive = Math.abs(mem.estBulCurve) > 0.22;
          const selfTicks = homingActive ? 140 : curveActive ? 124 : clamp(Math.ceil((0.92 + brakeT * 0.55) * 60), 62, 118);
          const brakeCheckTicks = homingActive ? 115 : curveActive ? 92 : clamp(Math.ceil((0.72 + brakeT * 0.42) * 60), 46, 78);
          const remS = Math.min(mem.estBulLife, selfTicks * DT + 0.05);
          const recSpd = clamp(stShot.spd - mem.estRecoil, -mem.estRev * 1.6, mem.estFwd * 1.6);
          const simM = { x: stShot.x, y: stShot.y, ang: stShot.ang, spd: recSpd, omega: stShot.omega };
          const simB = { x: stShot.x, y: stShot.y, ang: stShot.ang, spd: recSpd, omega: stShot.omega };
          const bSim = { x: muz.x, y: muz.y, vx: Math.cos(stShot.ang) * bSpdNow, vy: Math.sin(stShot.ang) * bSpdNow, r: bRad, age: 0, rem: remS, bounces: 0, isOwn: true, phased: false };
          const hitR = sRad + bRad + 0.55;
          const minReqM = homingActive ? 8.2 : tightMaze ? 5.3 : 6.2;
          const minReqB = homingActive ? 3.8 : tightMaze ? 1.9 : 2.5;
          const dynTargets = homingActive ? [{ x: simM.x, y: simM.y, isSelf: true }, ...homingTargets.slice(1)] : null;
          let minMove = Infinity, minBrake = Infinity;

          for (let t = 0; t < selfTicks && bSim.rem > 0; t++) {
            if (t < 52) {
              const colM = stepAdaptiveTank60V4(world, mem, simM, followMove, headingTurnCmdV4(mem, simM.ang, simM.omega, followAng), sRad, zones);
              const colB = (Math.abs(simB.spd) > 1e-3 || Math.abs(simB.omega) > 1e-3 || Math.hypot(mem.estWindVx, mem.estWindVy) > 1)
                ? stepAdaptiveTank60V4(world, mem, simB, 0, 0, sRad, zones) : false;
              if (mem.wallLethal && (colM || colB || world.wallDist(simM.x, simM.y) < wp + 2.2 || world.wallDist(simB.x, simB.y) < wp + 2.0)) return false;
              for (let zi = 0; zi < zones.length; zi++) {
                const z = zones[zi];
                if (mem.zoneRule[z.colorId] === 1 && (Math.hypot(simM.x - z.x, simM.y - z.y) <= z.radius + sRad * 0.85 || Math.hypot(simB.x - z.x, simB.y - z.y) <= z.radius + sRad * 0.85)) return false;
              }
            }
            if (dynTargets) { dynTargets[0].x = simM.x; dynTargets[0].y = simM.y; }
            const ox = bSim.x, oy = bSim.y;
            stepAdaptiveBullet60V4(world, mem, bSim, DT, dynTargets);
            if (t <= 1 && bSim.bounces > 0 && mem.bulWallMode !== 'absorb') return false;
            if (bSim.bounces === 0 && bSim.age < mem.estSelfSafe - 1e-6) continue;
            const dxB = bSim.x - ox, dyB = bSim.y - oy, len2 = dxB * dxB + dyB * dyB, inv = len2 > 1e-10 ? 1 / len2 : 0;
            const dM = Math.sqrt(segmentD2(simM.x, simM.y, ox, oy, dxB, dyB, inv)) - hitR;
            if (dM < minMove) minMove = dM;
            if (t < brakeCheckTicks) {
              const dB = Math.sqrt(segmentD2(simB.x, simB.y, ox, oy, dxB, dyB, inv)) - hitR;
              if (dB < minBrake) minBrake = dB;
              if (minBrake < minReqB - 0.5) return false;
            }
            if (minMove < minReqM - 0.6) return false;
          }
          return minMove >= minReqM && (tightMaze && mem.estRecoil < 20 ? true : !(minBrake < minReqB + 1.0 && minMove < 11.2));
        }

        function evalFirePose(stShot, checkFollow = false) {
          const hintD = Math.max(distE + 140, (hasLocked && Math.abs(angleDiff(stShot.ang, lockedAim)) < 0.10) ? lockedDist + 60 : (tightMaze ? 520 : 380));
          const qNow = scoreShotAt(stShot.x, stShot.y, stShot.ang, hintD);
          const undodgeNow = (!homingActive && Math.abs(mem.estBulCurve) < 0.14)
            ? evalAdaptiveUndodgeableShotV4(world, mem, stShot.x, stShot.y, stShot.ang, sRad, true, e.x, e.y, e.angle, e.radius || 13, e.vx || 0, e.vy || 0, bSpdNow, bRad, true)
            : 0;
          const cap = Math.max(4, mem.estMaxBul);
          const ab = s.activeBullets;
          const reserveLast = (!isLaser && ab >= cap - 1 && distE > 105 && undodgeNow < 0.68);
          const lateFlush = pressP > 0.25 && ab <= Math.max(2, cap - 3);
          const homingPad = (homingActive && ab >= 2 && distE > 170) ? 18 : 0;
          const thresh = (isLaser ? 34 : (
            reserveLast ? (mem.bulWallMode === 'absorb' ? 78 : 104)
              : mem.bulWallMode === 'absorb' ? (ab >= cap - 2 ? 42 : 18)
                : tightMaze ? (ab >= cap - 2 ? 52 : ab >= 6 ? 32 : 20)
                  : (ab >= cap - 2 ? 66 : ab >= 3 ? 48 : (lateFlush ? 24 : 32))
          )) + homingPad;
          if (!(qNow > thresh || (undodgeNow >= 0.72 && qNow > 22))) {
            if (!absorbStraight || isLaser || isFrag || ab >= cap-2) return false;
            // Cover the edge of a doorway as the opponent enters it. A miss
            // into the far side of a wall cannot deny the opponent this space.
            const muzzle = world.muzzle(stShot.x,stShot.y,stShot.ang,sRad);
            const ux = Math.cos(stShot.ang), uy = Math.sin(stShot.ang);
            const along = (e.x-muzzle.x)*ux+(e.y-muzzle.y)*uy;
            if (along <= 0 || along > bSpdNow) return false;
            const step = bSpdNow*DT, limit = along+e.radius+bRad;
            const wall = world.ray(muzzle.x,muzzle.y,ux,uy,limit,world.half+bRad);
            const usable = wall < limit ? Math.floor((wall-1e-7)/step)*step : limit;
            const reach = Math.min(along,usable);
            const x = muzzle.x+ux*reach, y = muzzle.y+uy*reach;
            const gap = Math.hypot(x-e.x,y-e.y);
            if (gap > e.radius+bRad+Math.min(world.cellW/3,maxTankSpd*reach/bSpdNow) ||
                !world.los(e.x,e.y,x,y,0)) return false;
          }
          if (!verifyShotSelfSafe60V4(stShot, chosenMove, C.cleanFixV42 ? chosenAng : stShot.ang,
              checkFollow, searchBankLane && qNow<=85)) return false;
          if (!C.cleanFixV42 && checkFollow && Math.abs(angleDiff(stShot.ang, chosenAng)) > 0.025) {
            if (!verifyShotSelfSafe60V4(stShot, chosenMove, chosenAng)) return false;
          }
          return true;
        }

        let shoot = false;
        const readyOnStep = C.cleanFixV46 && (fastRound || absorbStraight || bending) &&
          s.shootCooldown > 0 && s.shootCooldown <= DT && s.activeBullets < mem.estMaxBul;
        if (live && (s.canShoot || readyOnStep)) {
          shoot = evalFirePose(stNext, false);
          if (!shoot && (!vetoTriggered || absorbStraight || fastRound)) {
            const maxDO = mem.instantTurn ? mem.estTurnSpd * 2 : mem.estTurnAccel * DT;
            const minNextOmg = Math.max(-mem.estTurnSpd, sOmg - maxDO);
            const maxNextOmg = Math.min(mem.estTurnSpd, sOmg + maxDO);
            const tLead = clamp(Math.round(distE / (bSpdNow * DT)), 1, h60);
            const leadA = Math.atan2(ep60y[tLead] - s.y, ep60x[tLead] - s.x);
            const snaps = hasLocked ? [lockedAim, directAng, leadA] : [directAng, leadA];
            if (fastRound || (C.cleanFixV46 && absorbStraight)) {
              snaps.push(s.angle, s.angle+minNextOmg*DT, s.angle+maxNextOmg*DT);
            }
            for (let si = 0; si < snaps.length; si++) {
              const ta = snaps[si];
              if (!Number.isFinite(ta)) continue;
              const reqOmg = angleDiff(s.angle, ta) / DT;
              if (reqOmg < minNextOmg - 1e-4 || reqOmg > maxNextOmg + 1e-4) continue;
              if (Math.abs(angleDiff(ta, stNext.ang)) < 0.004) continue;
              const snapCmd = clamp(reqOmg / Math.max(0.5, mem.estTurnSpd), -1, 1);
              if (hasReal60 || guardWalls || hasLethalOrUnkZone) {
                const s60 = evalHeading60V4(false, s.x, s.y, s.angle, sSpd, sOmg, ta, chosenMove, 1, h60, 999, 0, 0, 0, !coupledSteering);
                if (s60.firstHitT <= h60 || !brakeSafeCheck(ta, chosenMove) || returningHit(ta, chosenMove) <= coupledTicks) continue;
              }
              const stSnap = stepPose60(snapCmd);
              if (evalFirePose(stSnap, true)) { turnCmd = snapCmd; shoot = true; break; }
            }
          }
          if (!shoot && C.cleanFixV46 && absorbStraight && hasLocked &&
              Math.abs(angleDiff(s.angle,lockedAim)) < mem.estTurnSpd*DT+(e.radius+bRad)/Math.max(sRad,distE)) {
            // Crossing a doorway can take just one movement step. Evaluate
            // alternate launch poses with their own movement and brake paths.
            const oldMove=chosenMove, oldAng=chosenAng;
            const aimCmd=headingTurnCmdV4(mem,s.angle,sOmg,lockedAim);
            for (const move of [0,1,-1]) {
              if (move===oldMove && aimCmd===turnCmd) continue;
              if (!brakeSafeCheck(lockedAim,move)) continue;
              const safe=evalRollout60(useGhostSurv,lockedAim,move,999,0,0);
              if (safe.firstHitT<=h60 || safe.cost>Math.max(6,bestSurvCost+2)) continue;
              chosenMove=move; chosenAng=lockedAim;
              if (evalFirePose(stepPose60(aimCmd))) {
                turnCmd=aimCmd; shoot=true; break;
              }
              chosenMove=oldMove; chosenAng=oldAng;
            }
          }
        }
        if (shoot) noShotTicks = 0;

        return { turn: turnCmd, forward: chosenMove === 1, backward: chosenMove === -1, shoot };
      },
    };
  },
};
