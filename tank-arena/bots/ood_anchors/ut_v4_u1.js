// UniTank Strict-Blind Online-SysID V4 — Part 1: Exact Spatial World + Robust Median Blind SysID.
// STRICT ZERO-CONFIG: NEVER reads state.config, bullet.remainingLife, or zone.effect.
// ZERO hardcoded engine names or lookup tables — 100% online physics identification from observables.

const PI = Math.PI, TWO_PI = PI * 2, HALF_PI = PI * 0.5, DT = 1 / 60;
const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);
const norm = (a) => { a = (a + PI) % TWO_PI; return a < 0 ? a + PI : a - PI; };
const angleDiff = (from, to) => norm(to - from);
const sq = (v) => v * v;

const TIER = {"id": "ut_v4_u1", "name": "SysID-V4 U1", "h60": 54, "N30": 48, "stage1HalfK": 7, "useSwitch2": true, "beamSplits60": [], "beamWidths": [], "rayCount": 144, "mirror1": true, "mirror2": false, "shotEvalTop": 10, "fineSteps": 4, "scanPeriod": 2, "useCoupledMM": true, "mmHorizon": 14};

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
  const maxPad = half + 22;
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
      world.castExact(x1, y1, dx, dy, r + half);
      return !world.hitAxis || d * world.hitT >= d - 1.0;
    },
    muzzle(x, y, ang, radius = 13) {
      const ux = Math.cos(ang), uy = Math.sin(ang), len = 20;
      world.castExact(x, y, ux * len, uy * len, 2.5 + half);
      const distW = world.hitAxis ? len * world.hitT : len;
      const off = distW < len - 1.0 ? radius * 0.6 : len;
      return { x: x + ux * off, y: y + uy * off };
    },
    traceTargets(sx, sy, ang, maxDist, maxB, bulR, targets, wallMode = 'reflect') {
      let x = sx, y = sy, ux = Math.cos(ang), uy = Math.sin(ang), trav = 0, phased = false;
      const pad = bulR + half;
      const effMaxB = wallMode === 'absorb' ? 0 : maxB;
      for (let b = 0; b <= effMaxB + (wallMode === 'phase1' ? 1 : 0) && trav < maxDist; b++) {
        const rem = maxDist - trav;
        world.castExact(x, y, ux * rem, uy * rem, pad);
        const d = world.hitAxis ? rem * world.hitT : rem;
        const ex = x + ux * d, ey = y + uy * d;
        let bestT = 2, bestTg = null;
        for (let i = 0; i < targets.length; i++) {
          const tg = targets[i];
          if (tg.ignoreFirstBounce && b === 0) continue;
          const ht = segCircleHit(x, y, ex, ey, tg.x, tg.y, tg.radius + bulR);
          if (ht !== null && ht < bestT) { bestT = ht; bestTg = tg; }
        }
        if (bestTg) return { hitTarget: bestTg, dist: trav + d * bestT, bounces: phased ? Math.max(0, b - 1) : b };
        trav += d;
        if (!world.hitAxis) break;
        if (wallMode === 'absorb') break;
        if (wallMode === 'phase1' && !phased) {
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
    findCoverTarget(sx, sy, ex, ey, sRad, bRad, bulWallMode) {
      const sCell = world.cellIdx(sx, sy), eCell = world.cellIdx(ex, ey);
      let bestCell = -1, bestSc = -1e9;
      for (let k = 0; k < nCells; k++) {
        const mySteps = distMatrix[sCell * nCells + k];
        if (mySteps < 1 || mySteps > 3) continue;
        const cx = cxArr[k], cy = cyArr[k];
        const hasL = world.los(cx, cy, ex, ey, bRad);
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
        const tPad = sRad + 1.0;
        if (world.los(sx, sy, cxArr[bestCell], cyArr[bestCell], tPad)) { gx = cxArr[bestCell]; gy = cyArr[bestCell]; }
        else if (world.los(sx, sy, cxArr[hop1], cyArr[hop1], tPad)) { gx = cxArr[hop1]; gy = cyArr[hop1]; }
        else { gx = cxArr[sCell]; gy = cyArr[sCell]; }
      }
      return { ang: Math.atan2(gy - sy, gx - sx), x: cxArr[bestCell], y: cyArr[bestCell], cell: bestCell, breaksLos: !world.los(cxArr[bestCell], cyArr[bestCell], ex, ey, bRad) };
    },
  };
  return world;
}

function createSysIdMemV4() {
  return {
    sysRev: 0,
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

function runUpdateSysIdV4(mem, world, st, prevState) {
  const s = st.self, dt = st.dt || DT, zones = st.zones || [];
  const sRad = s.radius || 13, wp = sRad + world.half;
  const spd = Math.hypot(s.vx || 0, s.vy || 0);
  const signedSpd = (s.speed !== undefined) ? s.speed : ((s.vx || 0) * Math.cos(s.angle) + (s.vy || 0) * Math.sin(s.angle));
  const omg = s.omega ?? (prevState.prevSelf ? angleDiff(prevState.prevSelf.ang, s.angle) / dt : 0);
  const enemies = st.enemies || (st.enemy ? [st.enemy] : []);
  const aliveTanks = [s, ...enemies.filter((x) => x && x.alive)];

  const wd = world.wallDist(s.x, s.y);
  prevState.lastWallDist = wd;
  let inAnyZone = false, nearZDist = Infinity, nearZCid = -1;
  for (let i = 0; i < zones.length; i++) {
    const zd = Math.hypot(s.x - zones[i].x, s.y - zones[i].y);
    if (zd < nearZDist) { nearZDist = zd; nearZCid = zones[i].colorId; }
    if (zd <= zones[i].radius + sRad + 2) inAnyZone = true;
  }
  prevState.lastNearestZoneDist = nearZDist;
  prevState.lastNearestZoneCid = nearZCid;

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
  if (wd > wp + 3 && !wallHit && !bouncedWall && !inAnyZone && !zoneFx && s.speed !== undefined) {
    const wx = (s.vx || 0) - Math.cos(s.angle) * s.speed;
    const wy = (s.vy || 0) - Math.sin(s.angle) * s.speed;
    if (Math.hypot(wx, wy) < 120) {
      pushSample(mem.windXBuf, wx, 11);
      pushSample(mem.windYBuf, wy, 11);
      const nwx = medianOf(mem.windXBuf, 0), nwy = medianOf(mem.windYBuf, 0);
      mem.estWindVx = Math.abs(nwx) < 0.35 ? 0 : nwx;
      mem.estWindVy = Math.abs(nwy) < 0.35 ? 0 : nwy;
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
      const rec = predPreFire - signedSpd;
      if (rec > 12 && rec < 360 && signedSpd > -mem.estRev * 1.42) {
        pushSample(mem.recoilBuf, rec, 11);
        mem.estRecoil = medianOf(mem.recoilBuf, mem.estRecoil);
      }
    } else if (wd > wp + 3 && !wallHit && !bouncedWall && !inAnyZone && !zoneFx && !nearOtherTank && !pc.shoot) {
      // 4. Clean Kinematics ID (median-stabilized, immune to outliers!)
      const dSpd = signedSpd - ps.signedSpd;
      if (pm > 0 && signedSpd > 30) {
        if (Math.abs(dSpd) < 0.85) {
          pushSample(mem.fwdBuf, signedSpd, 15);
          mem.estFwd = medianOf(mem.fwdBuf, mem.estFwd);
        } else if (mem.fwdBuf.length === 0 && signedSpd > mem.estFwd) {
          mem.estFwd = signedSpd;
        }
      }
      if (pm < 0 && signedSpd < -30) {
        if (Math.abs(dSpd) < 0.85) {
          pushSample(mem.revBuf, -signedSpd, 15);
          mem.estRev = medianOf(mem.revBuf, mem.estRev);
        } else if (mem.revBuf.length === 0 && -signedSpd > mem.estRev) {
          mem.estRev = -signedSpd;
        }
      }
      const targetSpd = pm > 0 ? mem.estFwd : pm < 0 ? -mem.estRev : 0;
      if (Math.abs(dSpd) > 1.0 && Math.abs(targetSpd - ps.signedSpd) > 20) {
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
          pushSample(mem.turnAccBuf, clamp(ta, 4.5, 95), 13);
          mem.estTurnAccel = medianOf(mem.turnAccBuf, mem.estTurnAccel);
        }
        mem.instantTurn = mem.instTurnVotes >= 3 && mem.instTurnVotes > mem.inerTurnVotes * 2;
      }
    }

    // 5. Zone Rule ID (portal / speed / mud / gravity)
    const expX = ps.x + ps.vx * dt, expY = ps.y + ps.vy * dt;
    const driftX = s.x - expX, driftY = s.y - expY;
    const driftMag = Math.hypot(driftX, driftY);
    for (let i = 0; i < zones.length; i++) {
      const z = zones[i], zd = Math.hypot(s.x - z.x, s.y - z.y);
      if (zd <= z.radius + sRad * 0.65) {
        if (Math.hypot(s.x - ps.x, s.y - ps.y) > 55) mem.zoneRule[z.colorId] = 4;
        else if (spd > Math.max(mem.estFwd, mem.estRev) * 1.28) mem.zoneRule[z.colorId] = 2;
        else if (pm !== 0 && spd > 8 && spd < Math.min(mem.estFwd, mem.estRev) * 0.62 && wd > wp + 4) mem.zoneRule[z.colorId] = 3;
      } else if (wd > wp + 3 && !wallHit && zd > 14 && zd < z.radius * 4.5 && driftMag > 0.25 && driftMag < 4.5) {
        const dot = (driftX * (z.x - ps.x) + driftY * (z.y - ps.y)) / (driftMag * zd);
        if (dot > 0.80 && !mem.zoneRule[z.colorId]) mem.zoneRule[z.colorId] = 5;
      }
    }
  }
  prevState.prevSelf = { x: s.x, y: s.y, vx: s.vx || 0, vy: s.vy || 0, ang: s.angle, signedSpd, spd, omg };

  // 6. Enemy Death & Zone Observation
  for (let i = 0; i < enemies.length; i++) {
    const e = enemies[i], pe = prevState.prevEnemies.get(e.id);
    if (pe && pe.alive && !e.alive) {
      let nearB = false;
      for (let j = 0; j < st.bullets.length; j++) if (Math.hypot(st.bullets[j].x - e.x, st.bullets[j].y - e.y) < 38) { nearB = true; break; }
      if (!nearB) {
        let hitM = false;
        for (let zi = 0; zi < zones.length; zi++) {
          const z = zones[zi];
          if (Math.hypot(e.x - z.x, e.y - z.y) <= z.radius + (e.radius || 13) + 8) { mem.zoneRule[z.colorId] = 1; hitM = true; mem.sysRev++; break; }
        }
        if (!hitM && world.wallDist(e.x, e.y) <= (e.radius || 13) + world.half + 6) { mem.wallLethal = true; mem.sysRev++; }
      }
    }
    if (pe && pe.alive && e.alive) {
      const espd = Math.hypot(e.vx || 0, e.vy || 0);
      for (let zi = 0; zi < zones.length; zi++) {
        const z = zones[zi];
        if (Math.hypot(e.x - z.x, e.y - z.y) <= z.radius + 8) {
          if (Math.hypot(e.x - pe.x, e.y - pe.y) > 55) mem.zoneRule[z.colorId] = 4;
          else if (espd > Math.max(mem.estFwd, mem.estRev) * 1.28) mem.zoneRule[z.colorId] = 2;
        }
      }
    }
    prevState.prevEnemies.set(e.id, { x: e.x, y: e.y, alive: e.alive });
  }

  // 7. Bullet Ballistics + Absorb / Phase1 / Homing / Curve / SelfSafeTime / Lifetime ID
  const curIds = new Set();
  let enemyBulSeen = 0;
  for (let i = 0; i < st.bullets.length; i++) {
    const b = st.bullets[i]; curIds.add(b.id);
    if (b.owner !== s.id) enemyBulSeen++;
    const bspd = Math.hypot(b.vx, b.vy), bang = Math.atan2(b.vy, b.vx), pb = prevState.prevBullets.get(b.id);
    if (b.radius && b.radius > 1.5 && (b.kind || 'normal') === 'normal') mem.estBulRad = b.radius;
    if (!pb && (b.kind || 'normal') === 'normal' && (b.age || 0) < 0.08 && (b.bounces || 0) === 0 && bspd > 40) {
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
          pushSample(mem.curveBuf, dA, 19);
          if (Math.abs(bestDir) > 0.10) pushSample(mem.homingBuf, dA * (bestDir > 0 ? 1 : -1), 19);
          if (mem.curveBuf.length >= 3) {
            const medC = medianOf(mem.curveBuf, 0);
            const medH = medianOf(mem.homingBuf, 0);
            if (mem.homingBuf.length >= 3 && medH > Math.abs(medC) + 0.14 && medH > 0.22) {
              mem.estBulHoming = clamp(medH, 0, 2.4);
              mem.estBulCurve = 0;
            } else {
              mem.estBulCurve = clamp(medC, -2.0, 2.0);
              mem.estBulHoming = 0;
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
  const stopDist = (omega * Math.abs(omega)) / (2 * Math.max(4.5, mem.estTurnAccel));
  if (Math.abs(diff) < 0.012 && Math.abs(omega) < 0.32) return 0;
  return clamp((diff - stopDist) / 0.085, -1, 1);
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
      const z = zones[zi], rr = mem.zoneRule[z.colorId] || 0;
      if (rr !== 2 && rr !== 3 && rr !== 5) continue;
      const zd = Math.hypot(st.x - z.x, st.y - z.y);
      if (rr === 2 && zd <= z.radius + sRad * 0.5) speedMult = 1.55;
      else if (rr === 3 && zd <= z.radius + sRad * 0.5) speedMult = 0.45;
      else if (rr === 5 && zd > 12 && zd < z.radius * 4.5) {
        const pull = (120 * DT / Math.max(24, zd)) * 18;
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
    let bestD = Infinity, bestAng = null;
    for (let k = 0; k < homingTargets.length; k++) {
      const t = homingTargets[k];
      if (sim.isOwn && t.isSelf && sim.age < mem.estSelfSafe && sim.bounces === 0) continue;
      const d = Math.hypot(t.x - sim.x, t.y - sim.y);
      if (d < bestD && d > 1e-3) { bestD = d; bestAng = Math.atan2(t.y - sim.y, t.x - sim.x); }
    }
    if (bestAng !== null) {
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

function muzzleDirectHitAdaptiveV4(world, ax, ay, aAng, aRad, bx, by, targetR, bRad, maxD, bulWallMode) {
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
    const skip = pad * 2 + 3;
    const px = muz.x + ux * (w1 + skip), py = muz.y + uy * (w1 + skip);
    const rem = dHit - (w1 + skip);
    if (rem <= 0) return dHit;
    world.castExact(px, py, ux * rem, uy * rem, pad);
    return !world.hitAxis ? dHit : -1;
  }
  world.castExact(muz.x, muz.y, ux * maxD, uy * maxD, pad);
  const wDist = world.hitAxis ? maxD * world.hitT : maxD;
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
  let hitDist = muzzleDirectHitAdaptiveV4(world, ax, ay, aAng, aRad, bx, by, targetR, bulRad, maxCheckD, mem.bulWallMode);
  let aimErr = 0, shotA = aAng;
  if (hitDist < 0) {
    if (exactBarrel) return 0;
    shotA = Math.atan2(dy, dx);
    aimErr = Math.abs(angleDiff(aAng, shotA));
    if (aimErr > 0.18) return 0;
    hitDist = muzzleDirectHitAdaptiveV4(world, ax, ay, shotA, aRad, bx, by, targetR, bulRad, maxCheckD, mem.bulWallMode);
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
            const z = zones[zi], rr = mem.zoneRule[z.colorId] || 0;
            if (rr === 1) {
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
        || (mem.bulWallMode === 'phase1' && muzzleDirectHitAdaptiveV4(world, stM.x, stM.y, Math.atan2(stE.y - stM.y, stE.x - stM.x), sRad, stE.x, stE.y, eRad + bRad, bRad, 260, 'phase1') > 0);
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

    let world = null, lastMaze = null;
    let lockedAim = 0, lockedScore = -1, lockedDist = 360, hasLocked = false, lastScanTick = -100;
    let heldAng = 0, heldMove = 0, heldTick = -100;
    let scanPhase = 0, stuckTicks = 0, lastX = 0, lastY = 0;
    let noCloseTicks = 0, noShotTicks = 0;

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
      stuckTicks = 0; noCloseTicks = 0; noShotTicks = 0;
    }

    function pushSeg60(frame, x1, y1, x2, y2, extra) {
      const dx = x2 - x1, dy = y2 - y1, len2 = dx * dx + dy * dy;
      frame.push(x1, y1, dx, dy, len2 > 1e-10 ? 1 / len2 : 0, extra);
    }

    function forecastAdaptiveBulletV4(x, y, vx, vy, r, age, remEst, isOwn, maxTicks, homingTargets, phasedInit = false) {
      const n = Math.min(maxTicks, Math.ceil(Math.max(0, remEst) * 60) + 1);
      const x1 = new Float64Array(n), y1 = new Float64Array(n);
      const x2 = new Float64Array(n), y2 = new Float64Array(n);
      const active = new Uint8Array(n), bounces = new Uint8Array(n);
      const sim = { x, y, vx, vy, r, age, rem: remEst, bounces: 0, isOwn, phased: phasedInit };
      let len = 0;
      for (let t = 0; t < n; t++) {
        if (sim.rem <= 0) break;
        const ox = sim.x, oy = sim.y;
        stepAdaptiveBullet60V4(world, mem, sim, DT, homingTargets);
        x1[t] = ox; y1[t] = oy; x2[t] = sim.x; y2[t] = sim.y;
        bounces[t] = sim.bounces;
        active[t] = (!isOwn || sim.bounces > 0 || sim.age >= mem.estSelfSafe - 1e-6) ? 1 : 0;
        len = t + 1;
        if (sim.rem <= 0) break;
      }
      return { n: len, x1, y1, x2, y2, active, bounces, r };
    }

    return {
      onTrialStart() { resetTrialMem(); },
      onRoundStart() { lastMaze = null; },
      onRoundEnd(outcome) { onRoundEndSysIdV4(mem, prevState, outcome); },

      decide(st) {
        const s = st.self;
        if (!s || !s.alive) return {};
        if (!world || st.maze !== lastMaze || st.tick <= 1) initRound(st.maze);
        runUpdateSysIdV4(mem, world, st, prevState);

        const tick = st.tick, sRad = s.radius || 13, wp = sRad + world.half;
        const bRad = mem.estBulRad || 3.5;
        const zones = st.zones || [], powerups = st.powerups || [];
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
        const homingTargets = [{ x: s.x, y: s.y, isSelf: true }, ...allEnemies.map((en) => ({ x: en.x, y: en.y, isSelf: false }))];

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
          const remEst = Math.max(0.18, Math.min(N60_TOTAL * DT + 0.05, mem.estBulLife - (b.age || 0) + 0.12));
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
            for (let t = 1; t <= nTicks && simTmp.rem > 0; t++) {
              const ox = simTmp.x, oy = simTmp.y;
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
        const hasDirectLosNow = live && world.los(s.x, s.y, e.x, e.y, bRad);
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

        // Enemy exposure & 60Hz ghost bullets (accurate for phase1 too!)
        let exposed = false;
        for (let i = 0; i < allEnemies.length; i++) {
          const en = allEnemies[i], ed = Math.hypot(en.x - s.x, en.y - s.y);
          const enVisDist = clamp(bSpdNow * 0.90, 260, 460);
          const angToMe = Math.atan2(s.y - en.y, s.x - en.x);
          const canHitMe = ed < enVisDist && (
            world.los(en.x, en.y, s.x, s.y, bRad)
            || (mem.bulWallMode === 'phase1' && muzzleDirectHitAdaptiveV4(world, en.x, en.y, angToMe, en.radius || 13, s.x, s.y, sRad + bRad + 2, bRad, enVisDist, 'phase1') > 0)
          );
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
        let navTarget = live ? e : s;
        if (s.weapon === 'normal' && powerups.length > 0) {
          let bestP = null, bestPD = Infinity;
          for (const p of powerups) {
            const pd = Math.hypot(p.x - s.x, p.y - s.y);
            if (pd < bestPD) { bestPD = pd; bestP = p; }
          }
          if (bestP && (bestPD < 260 || bestPD < distE * 0.82)) navTarget = bestP;
        }
        const selfCell = world.cellIdx(s.x, s.y), tgtCell = world.cellIdx(navTarget.x, navTarget.y);
        const enemyCell = live ? world.cellIdx(e.x, e.y) : selfCell;
        const mazeDist = live ? world.distMatrix[selfCell * world.nCells + enemyCell] : 99;
        let goalX = navTarget.x, goalY = navTarget.y;
        const navPad = mem.wallLethal ? sRad + 11.0 : sRad + 2.5;
        if (tgtCell !== selfCell) {
          const h1 = world.nextHop[selfCell * world.nCells + tgtCell];
          if (h1 >= 0) {
            const h2 = world.nextHop[h1 * world.nCells + tgtCell];
            if (h2 >= 0 && h2 !== h1 && world.los(s.x, s.y, world.cxArr[h2], world.cyArr[h2], navPad)) {
              goalX = world.cxArr[h2]; goalY = world.cyArr[h2];
            } else if (world.los(s.x, s.y, world.cxArr[h1], world.cyArr[h1], navPad)) {
              goalX = world.cxArr[h1]; goalY = world.cyArr[h1];
            } else { goalX = world.cxArr[selfCell]; goalY = world.cyArr[selfCell]; }
          }
        }
        const rawNavAng = Math.atan2(goalY - s.y, goalX - s.x);
        const navAng = crabMode ? norm(rawNavAng + PI) : rawNavAng;
        const navMove = crabMode ? -1 : 1;
        const coverInfo = (live && (sUnarmed || (distE < 195 && exposed)))
          ? world.findCoverTarget(s.x, s.y, e.x, e.y, sRad, bRad, mem.bulWallMode)
          : null;

        // 4. Scale-Invariant Adaptive Shot Scorer (works from 145px/s to 720px/s!)
        function scoreShotAt(px, py, ang, distHint = 360) {
          if (!live) return -1;
          const muz = world.muzzle(px, py, ang, sRad);
          if (isLaser) {
            const targets = [{ id: 'e', x: e.x, y: e.y, radius: (e.radius || 13) * 0.92 }, { id: 's', x: px, y: py, radius: sRad + 3, ignoreFirstBounce: true }];
            const r = world.traceTargets(muz.x, muz.y, ang, 1350, 5, 2.5, targets, 'reflect');
            return (r && r.hitTarget.id === 'e') ? (188 - r.bounces * 11 - r.dist * 0.04) : -1;
          }
          const simTicks = clamp(Math.ceil(((distHint + 85) / bSpdNow) * 60), 38, tightMaze ? 255 : 130);
          const remH = Math.min(mem.estBulLife * 0.78, simTicks * DT + 0.05);
          const bf = forecastAdaptiveBulletV4(muz.x, muz.y, Math.cos(ang) * bSpdNow, Math.sin(ang) * bSpdNow, bRad, 0, remH, true, simTicks, homingTargets, false);
          let selfUnsafe = 9999;
          const selfR = sRad + bRad + (tightMaze ? 2.2 : 4.2), selfR2 = selfR * selfR;
          const hitR = (e.radius || 13) + (isFrag ? 11.0 : bRad - 0.5), hitR2 = hitR * hitR;
          let hitLeadT = -1, hitHalfT = -1, hitCurT = -1, fastHit = 999, hitB = 6;
          for (let t = 0; t < bf.n; t++) {
            const ax = bf.x1[t], ay = bf.y1[t], dx = bf.x2[t] - ax, dy = bf.y2[t] - ay;
            const len2 = dx * dx + dy * dy, inv = len2 > 1e-10 ? 1 / len2 : 0;
            if (selfUnsafe === 9999 && bf.active[t] && segmentD2(px, py, ax, ay, dx, dy, inv) <= selfR2) selfUnsafe = t + 1;
            const t1 = t + 1, tIdx = Math.min(h60, t1), th = Math.min(h60, t1 >> 1);
            if (hitLeadT < 0 && segmentD2(ep60x[tIdx], ep60y[tIdx], ax, ay, dx, dy, inv) <= hitR2) {
              hitLeadT = t1; if (t1 < fastHit) { fastHit = t1; hitB = bf.bounces[t]; }
            }
            if (hitHalfT < 0 && segmentD2(ep60x[th], ep60y[th], ax, ay, dx, dy, inv) <= hitR2) {
              hitHalfT = t1; if (t1 < fastHit) { fastHit = t1; hitB = bf.bounces[t]; }
            }
            if (hitCurT < 0 && segmentD2(e.x, e.y, ax, ay, dx, dy, inv) <= hitR2) {
              hitCurT = t1; if (t1 < fastHit) { fastHit = t1; hitB = bf.bounces[t]; }
            }
          }
          if (fastHit === 999) return -1;
          if (selfUnsafe < fastHit && selfUnsafe < 44) return -1;
          const tFly = fastHit * DT, travelDist = tFly * bSpdNow;
          let sc = 132 - travelDist * (tightMaze ? 0.088 : 0.105) - tFly * maxTankSpd * (tightMaze ? 0.14 : 0.22) - hitB * (tightMaze ? 3.2 : 6.2);
          if (hitLeadT > 0) sc += 24;
          if (hitHalfT > 0) sc += 10;
          if (hitCurT > 0) sc += 8;
          if (selfUnsafe < 32) sc -= 82; else if (selfUnsafe < 50) sc -= 16;
          return sc;
        }

        let aimAng = navAng, baseMove = 0;
        if (live && !sUnarmed) {
          if (tick - lastScanTick >= C.scanPeriod || (!hasLocked && tick - lastScanTick >= 2)) {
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
                const f = world.facesX[i];
                if ((s.x - f) * (e.x - f) > 0 && Math.abs(s.x - f) + Math.abs(e.x - f) <= 560) {
                  cands.push(Math.atan2(e.y - s.y, 2 * f - e.x - s.x));
                  if (C.mirror2 && Math.abs(s.x - f) + Math.abs(e.x - f) <= 360) nFX.push(f);
                }
              }
              for (let i = 0; i < world.facesY.length; i++) {
                const f = world.facesY[i];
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
            for (let i = 0; i < C.rayCount; i++) cands.push(norm(-PI + pOff + (i * TWO_PI) / C.rayCount));

            const rTargets = [
              { id: 'el', x: ep60x[tLead], y: ep60y[tLead], radius: (e.radius || 13) * 0.98 },
              { id: 'ec', x: e.x, y: e.y, radius: (e.radius || 13) * 0.92 },
              { id: 'self', x: s.x, y: s.y, radius: sRad + 3, ignoreFirstBounce: true },
            ];
            const hitList = [];
            const maxRayL = isLaser ? 1350 : clamp(bSpdNow * Math.min(5.2, mem.estBulLife * 0.74), 580, 1120);
            const maxB = mem.bulWallMode === 'absorb' ? 0 : (tightMaze ? 6 : 4);
            for (let i = 0; i < cands.length; i++) {
              const a = cands[i], muz = world.muzzle(s.x, s.y, a, sRad);
              const r = world.traceTargets(muz.x, muz.y, a, maxRayL, maxB, isLaser ? 2.5 : bRad, rTargets, mem.bulWallMode);
              if (r && r.hitTarget.id !== 'self') {
                hitList.push({ a, d: r.dist, q: 330 - r.dist * 0.20 - r.bounces * (tightMaze ? 10 : 20) - Math.abs(angleDiff(s.angle, a)) * 28 });
              }
            }
            if (Math.abs(mem.estBulCurve) > 0.14 || homingActive) {
              for (let i = 0; i < 6 && i < cands.length; i++) hitList.push({ a: cands[i], d: distE + 60, q: 195 });
            }
            hitList.sort((a, b) => b.q - a.q);

            let bestA = navAng, bestS = -1, bestDistHint = distE;
            const seenA = [];
            for (let i = 0; i < hitList.length && seenA.length < C.shotEvalTop; i++) {
              const a = norm(hitList[i].a);
              if (seenA.some((x) => Math.abs(angleDiff(x, a)) < 0.007)) continue;
              seenA.push(a);
              const sc = scoreShotAt(s.x, s.y, a, hitList[i].d) - Math.abs(angleDiff(s.angle, a)) * 10;
              if (sc > bestS) { bestS = sc; bestA = a; bestDistHint = hitList[i].d; }
            }
            if (bestS > 0) {
              const center = bestA;
              for (let k = -C.fineSteps; k <= C.fineSteps; k++) {
                if (k === 0) continue;
                const a = norm(center + k * 0.006);
                const sc = scoreShotAt(s.x, s.y, a, bestDistHint) - Math.abs(angleDiff(s.angle, a)) * 10;
                if (sc > bestS) { bestS = sc; bestA = a; }
              }
            }
            lockedAim = bestA; lockedScore = bestS; lockedDist = bestDistHint; hasLocked = bestS > (tightMaze ? 20 : 32);
          }
          const forceAntiDrawNav = pressP > 0.14 && !hasDirectLosNow && !(lockedScore > 132 && Math.abs(angleDiff(lockedAim, rawNavAng)) < 0.72);
          if (hasLocked && !forceAntiDrawNav) {
            aimAng = lockedAim;
            const closeLim = mem.bulWallMode === 'absorb' ? (105 - pressP * 30) : (165 - pressP * 55);
            baseMove = (Math.abs(angleDiff(aimAng, rawNavAng)) < 0.72 && distE > closeLim && lockedScore < 126) ? 1 : 0;
          } else {
            aimAng = navAng;
            baseMove = Math.abs(angleDiff(navAng, s.angle)) < 1.18 ? navMove : 0;
          }
        } else if (live && sUnarmed && coverInfo) {
          const cAng = crabMode ? norm(coverInfo.ang + PI) : coverInfo.ang;
          aimAng = cAng;
          baseMove = Math.abs(angleDiff(cAng, s.angle)) < 1.18 ? navMove : 0;
        }
        if (stuckTicks > 36) { aimAng = norm(s.angle + 1.45); baseMove = -navMove; }

        // 5. True 60Hz Swept-Segment Survival + Lethal Wall Stopping Envelope + Dead-End Awareness
        const bboxPad = sRad + bRad + 16;
        const warnAdd2 = tightMaze ? 85 : 125;
        const farR2 = sq(sRad + bRad + (tightMaze ? 11.5 : 15.5));
        const hasLethalOrUnkZone = zones.some((z) => { const r = mem.zoneRule[z.colorId] || 0; return r === 0 || r === 1; });

        function evalHeading60V4(useGhost, x, y, ang, spd, omega, targetAng, move, tStart, tEnd, firstHitT, maxRisk, sumRisk, nearMax) {
          const stS = { x, y, ang, spd, omega };
          for (let t = tStart; t <= tEnd; t++) {
            const tr = headingTurnCmdV4(mem, stS.ang, stS.omega, targetAng);
            const col = stepAdaptiveTank60V4(world, mem, stS, move, tr, sRad, zones);

            if (mem.wallLethal) {
              const wd = world.wallDist(stS.x, stS.y);
              if (col || wd < wp + 1.8) {
                if (t < firstHitT) firstHitT = t;
                return { x: stS.x, y: stS.y, ang: stS.ang, spd: stS.spd, omega: stS.omega, firstHitT, maxRisk, sumRisk, nearMax };
              }
              const stopM = mem.instantMove ? 6.5 : Math.min(38, (stS.spd * stS.spd) / (2 * Math.max(70, mem.estBrake)) * 0.50 + 7.5);
              if (wd < wp + stopM) {
                const wr = ((wp + stopM - wd) * 18) / (1 + t * 0.022);
                if (wr > maxRisk) maxRisk = wr;
                sumRisk += wr * 0.45;
              }
            }
            for (let zi = 0; zi < zones.length; zi++) {
              const z = zones[zi], rr = mem.zoneRule[z.colorId] || 0;
              if (rr === 2 || rr === 4 || rr === 5) continue;
              const zd = Math.hypot(stS.x - z.x, stS.y - z.y);
              if (rr === 1) {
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
            if (real60[t].length > 0) {
              const rk = bulletRisk60Adaptive(real60[t], stS.x, stS.y, false, bboxPad, warnAdd2, farR2);
              if (rk < 0) {
                if (t < firstHitT) firstHitT = t;
                return { x: stS.x, y: stS.y, ang: stS.ang, spd: stS.spd, omega: stS.omega, firstHitT, maxRisk, sumRisk, nearMax };
              }
              const dr = rk / (1 + t * 0.026);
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
        const mmEligible = !!(C.useCoupledMM && live && allEnemies.length === 1 && !tightMaze && mmHasEngage
          && !(pressP > 0.25 && !hasDirectLosNow)
          && Math.abs(mem.estBulCurve) < 0.12 && !homingActive && mem.bulSamples >= 4
          && distE < clamp(bSpdNow * 0.88, 255, 360) && stuckTicks <= 22);
        const useGhostSurv = hasGhost60 && !(mmEligible && distE < 195 && !sUnarmed) && pressP < 0.72;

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

        let chosenAng = aimAng, chosenMove = baseMove, bestHitT = 999, bestSurvCost = 0;
        const hasHaz = hasReal60 || hasRealTail || useGhostSurv || mem.wallLethal || hasLethalOrUnkZone;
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
            const halfK = C.stage1HalfK, dStep = PI / (halfK + 0.5);
            tryS1(aimAng, 0); tryS1(s.angle, 0);
            for (const mm of [-1, 1]) {
              tryS1(aimAng, mm); tryS1(navAng, mm); tryS1(s.angle, mm); tryS1(heldAng, mm);
              for (let k = 1; k <= halfK; k++) { tryS1(norm(s.angle + k * dStep), mm); tryS1(norm(s.angle - k * dStep), mm); }
            }
            if (C.useSwitch2 && (bestHitT <= h60 || bestCost > 22) && (hasReal60 || mem.wallLethal)) {
              const ba = chosenAng;
              for (const sw60 of [10, 22, 36]) {
                for (const mm of [-1, 1]) {
                  for (const a of [s.angle, ba, norm(s.angle - 1.25), norm(s.angle + 1.25)]) {
                    for (const [m2, off2] of [[0, 0], [-mm, 0], [mm, 1.57], [mm, -1.57]]) {
                      const res = scorePlan(a, mm, sw60, m2, off2);
                      if (res.v < bestCost) { bestCost = res.v; chosenAng = a; chosenMove = mm; bestHitT = res.r.firstHitT; }
                    }
                  }
                }
              }
            }
            const splits = C.beamSplits60, widths = C.beamWidths;
            if (splits && splits.length > 0 && (bestHitT <= h60 || bestCost > 14) && (hasReal60 || mem.wallLethal)) {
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
                      if (v < bestCost) { bestCost = v; chosenAng = nd.a0; chosenMove = nd.m0; bestHitT = seg.firstHitT; }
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
          }
        }

        // 5.5 60Hz Swept-Segment Coupled Minimax Override (strict safety lock!)
        if (mmEligible && bestHitT > h60 && bestSurvCost < 34) {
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

        // 5.8 Final Full-H60 Hard Safety Veto (Real Bullets + Lethal Walls + Mine Zones + Brake Envelope!)
        function brakeSafeCheck(a, m) {
          if (!mem.wallLethal && !hasLethalOrUnkZone) return true;
          const stB = { x: s.x, y: s.y, ang: s.angle, spd: sSpd, omega: sOmg };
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
        if (hasReal60 || mem.wallLethal || hasLethalOrUnkZone) {
          const cur60 = evalHeading60V4(false, s.x, s.y, s.angle, sSpd, sOmg, chosenAng, chosenMove, 1, h60, 999, 0, 0, 0);
          const brakeOk = brakeSafeCheck(chosenAng, chosenMove);
          if (cur60.firstHitT <= h60 || !brakeOk) {
            vetoTriggered = true;
            let best60 = cur60, bestBrk = brakeOk, bestA60 = chosenAng, bestM60 = chosenMove;
            const rescues = [
              chosenAng, s.angle, norm(s.angle + 0.55), norm(s.angle - 0.55),
              norm(s.angle + 1.15), norm(s.angle - 1.15), norm(s.angle + 1.75), norm(s.angle - 1.75),
              norm(s.angle + 2.45), norm(s.angle - 2.45),
            ];
            if (coverInfo) rescues.push(coverInfo.ang, norm(coverInfo.ang + PI));
            for (const rm of [0, 1, -1]) {
              for (let ri = 0; ri < rescues.length; ri++) {
                const ra = rescues[ri];
                const r60 = evalHeading60V4(false, s.x, s.y, s.angle, sSpd, sOmg, ra, rm, 1, h60, 999, 0, 0, 0);
                const bOk = brakeSafeCheck(ra, rm);
                const better = (r60.firstHitT > best60.firstHitT)
                  || (r60.firstHitT === best60.firstHitT && bOk && !bestBrk)
                  || (r60.firstHitT === best60.firstHitT && bOk === bestBrk && r60.maxRisk < best60.maxRisk - 1.0);
                if (better) { best60 = r60; bestBrk = bOk; bestA60 = ra; bestM60 = rm; }
              }
            }
            if (best60.firstHitT <= h60) {
              const emAngles = [s.angle, norm(s.angle + 0.9), norm(s.angle - 0.9), norm(s.angle + 1.7), norm(s.angle - 1.7), norm(s.angle + PI)];
              const emPlans = [[0, 8, 1], [0, 8, -1], [1, 10, -1], [-1, 10, 1], [1, 10, 0], [-1, 10, 0]];
              for (let ai = 0; ai < emAngles.length; ai++) {
                for (let pi = 0; pi < emPlans.length; pi++) {
                  const [m1, sw, m2] = emPlans[pi];
                  const p1 = evalHeading60V4(false, s.x, s.y, s.angle, sSpd, sOmg, emAngles[ai], m1, 1, sw, 999, 0, 0, 0);
                  const r60 = p1.firstHitT <= h60 ? p1 : evalHeading60V4(false, p1.x, p1.y, p1.ang, p1.spd, p1.omega, emAngles[ai], m2, sw + 1, h60, p1.firstHitT, p1.maxRisk, p1.sumRisk, p1.nearMax);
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

        function verifyShotSelfSafe60V4(stShot, followMove, followAng) {
          if (isLaser) return true;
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
          if (!(qNow > thresh || (undodgeNow >= 0.72 && qNow > 22))) return false;
          if (!verifyShotSelfSafe60V4(stShot, chosenMove, stShot.ang)) return false;
          if (checkFollow && Math.abs(angleDiff(stShot.ang, chosenAng)) > 0.025) {
            if (!verifyShotSelfSafe60V4(stShot, chosenMove, chosenAng)) return false;
          }
          return true;
        }

        let shoot = false;
        if (live && s.canShoot) {
          shoot = evalFirePose(stNext, false);
          if (!shoot && !vetoTriggered) {
            const maxDO = mem.instantTurn ? mem.estTurnSpd * 2 : mem.estTurnAccel * DT;
            const minNextOmg = Math.max(-mem.estTurnSpd, sOmg - maxDO);
            const maxNextOmg = Math.min(mem.estTurnSpd, sOmg + maxDO);
            const tLead = clamp(Math.round(distE / (bSpdNow * DT)), 1, h60);
            const leadA = Math.atan2(ep60y[tLead] - s.y, ep60x[tLead] - s.x);
            const snaps = hasLocked ? [lockedAim, directAng, leadA] : [directAng, leadA];
            for (let si = 0; si < snaps.length; si++) {
              const ta = snaps[si];
              if (!Number.isFinite(ta)) continue;
              const reqOmg = angleDiff(s.angle, ta) / DT;
              if (reqOmg < minNextOmg - 1e-4 || reqOmg > maxNextOmg + 1e-4) continue;
              if (Math.abs(angleDiff(ta, stNext.ang)) < 0.004) continue;
              const snapCmd = clamp(reqOmg / Math.max(0.5, mem.estTurnSpd), -1, 1);
              if (hasReal60 || mem.wallLethal || hasLethalOrUnkZone) {
                const s60 = evalHeading60V4(false, s.x, s.y, s.angle, sSpd, sOmg, ta, chosenMove, 1, h60, 999, 0, 0, 0);
                if (s60.firstHitT <= h60 || !brakeSafeCheck(ta, chosenMove)) continue;
              }
              const stSnap = stepPose60(snapCmd);
              if (evalFirePose(stSnap, true)) { turnCmd = snapCmd; shoot = true; break; }
            }
          }
        }
        if (shoot) noShotTicks = 0;

        return { turn: turnCmd, forward: chosenMove === 1, backward: chosenMove === -1, shoot };
      },
    };
  },
};
