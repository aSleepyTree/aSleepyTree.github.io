// V1 Strategic Maze Geometry, 2-Core Topology, Dual-Source Voronoi BFS & Mirror-Bank Analysis.
// Single-responsibility module extracted with 100% bit-identity from GT-V22A / GT-V23.1.

import { tankWaypointClear } from '../shared/exact_world.js';
import {
  TACTICS_V1, findCoverTargetShared, findSafeBankPocketsShared,
  findMirrorBankThreatsShared, evalMirrorBankDangerShared, hasFastMirrorBankShared,
} from '../shared/tactics.js';
import {
  V1_CFG, clamp, norm, angleDiff, muzzleDirectHitDist, continuousMazePathDist,
} from './phys60.js';

export function ensureGeoTopo(world) {
  if (world.geoTopo) return world.geoTopo;
  const n = world.nCells;
  const cols = world.cols;
  const rows = world.rows;
  const distM = world.distMatrix;

  const adj = new Int16Array(n * 4);
  const adjLen = new Uint8Array(n);
  const dirs = [[0, -1], [1, 0], [0, 1], [-1, 0]];

  for (let idx = 0; idx < n; idx++) {
    const r = (idx / cols) | 0;
    const c = idx - r * cols;
    const base = idx * n;
    let cnt = 0;
    for (let d = 0; d < 4; d++) {
      const nc = c + dirs[d][0];
      const nr = r + dirs[d][1];
      if (nc < 0 || nc >= cols || nr < 0 || nr >= rows) continue;
      const nk = nr * cols + nc;
      if (distM[base + nk] === 1) {
        adj[idx * 4 + cnt] = nk;
        cnt++;
      }
    }
    adjLen[idx] = cnt;
  }

  const remDeg = new Int8Array(n);
  const peeled = new Uint8Array(n);
  const peelParent = new Int16Array(n).fill(-1);
  const q = new Int32Array(n);
  let head = 0, tail = 0;
  for (let i = 0; i < n; i++) {
    remDeg[i] = adjLen[i];
    if (remDeg[i] === 1) q[tail++] = i;
  }
  while (head < tail) {
    const u = q[head++];
    if (peeled[u] || remDeg[u] !== 1) continue;
    peeled[u] = 1;
    const off = u * 4;
    const len = adjLen[u];
    for (let k = 0; k < len; k++) {
      const v = adj[off + k];
      if (!peeled[v]) {
        peelParent[u] = v;
        remDeg[v]--;
        if (remDeg[v] === 1) q[tail++] = v;
        break;
      }
    }
  }

  let coreCount = 0;
  for (let i = 0; i < n; i++) if (!peeled[i]) coreCount++;

  const isDeadBranch = new Uint8Array(n);
  const pocketRoot = new Int16Array(n).fill(-1);
  const pocketDepth = new Uint8Array(n);

  if (coreCount > 0) {
    for (let i = 0; i < n; i++) {
      if (!peeled[i]) continue;
      let cur = i;
      let depth = 0;
      while (cur >= 0 && peeled[cur] && depth < 16) {
        cur = peelParent[cur];
        depth++;
      }
      if (cur >= 0 && !peeled[cur] && depth <= 5) {
        isDeadBranch[i] = 1;
        pocketRoot[i] = cur;
        pocketDepth[i] = depth;
      }
    }
  } else {
    for (let i = 0; i < n; i++) {
      if (adjLen[i] === 1) {
        isDeadBranch[i] = 1;
        pocketRoot[i] = adj[i * 4];
        pocketDepth[i] = 1;
      }
    }
    for (let i = 0; i < n; i++) {
      if (adjLen[i] === 2) {
        const a = adj[i * 4], b = adj[i * 4 + 1];
        if (adjLen[a] === 1 && adjLen[b] >= 2) {
          isDeadBranch[i] = 1; pocketRoot[i] = b; pocketDepth[i] = 1;
          pocketRoot[a] = b; pocketDepth[a] = 2;
        } else if (adjLen[b] === 1 && adjLen[a] >= 2) {
          isDeadBranch[i] = 1; pocketRoot[i] = a; pocketDepth[i] = 1;
          pocketRoot[b] = a; pocketDepth[b] = 2;
        }
      }
    }
  }

  const ws = {
    stamp: 0,
    cellStamp: new Int32Array(n),
    losStamp: new Int32Array(n),
    losVal: new Uint8Array(n),
    bankVal: new Uint8Array(n),
    peekVal: new Uint8Array(n),
    vorShare: new Float64Array(n),
    powScore: new Float64Array(n),
    bfs2List: new Int16Array(n),
  };

  world.geoTopo = { adj, adjLen, isDeadBranch, pocketRoot, pocketDepth, coreCount, ws };
  return world.geoTopo;
}

export function computeSafeEscapeDegree(world, topo, cell, oppCell) {
  const n = world.nCells;
  const distM = world.distMatrix;
  const d0 = distM[cell * n + oppCell];
  const off = cell * 4;
  const len = topo.adjLen[cell];
  let safeEsc = 0;
  let onlyNb = -1;
  for (let k = 0; k < len; k++) {
    const nb = topo.adj[off + k];
    if (nb === oppCell) continue;
    const dn = distM[nb * n + oppCell];
    if (dn >= d0) {
      safeEsc++;
      onlyNb = nb;
    }
  }
  return { safeEsc, onlyNb, d0 };
}

export const evalMirrorBankDanger = evalMirrorBankDangerShared;

export const hasFastMirrorBank = hasFastMirrorBankShared;

export function buildStrategicField(world, s, e, powerups, nearFX, nearFY, sBullets, eBullets, staleP) {
  const topo = ensureGeoTopo(world);
  const ws = topo.ws;
  const n = world.nCells;
  const distM = world.distMatrix;
  const sCell = world.cellIdx(s.x, s.y);
  const eCell = world.cellIdx(e.x, e.y);

  ws.stamp++;
  const stamp = ws.stamp;
  const { cellStamp, losStamp, losVal, bankVal, peekVal, vorShare, powScore, bfs2List } = ws;

  let bfs2Cnt = 0;
  const sBase = sCell * n;
  for (let c = 0; c < n; c++) {
    const dm = distM[sBase + c];
    if (dm >= 0 && dm <= 2) {
      bfs2List[bfs2Cnt++] = c;
      cellStamp[c] = stamp;
      bankVal[c] = 0;
      peekVal[c] = 0;
    }
  }

  const hasPowerups = !!(powerups && powerups.length > 0 && (s.weapon || 'normal') === 'normal');
  const pCells = hasPowerups ? new Int16Array(powerups.length) : null;
  const pWeights = hasPowerups ? new Float64Array(powerups.length) : null;
  if (hasPowerups) {
    for (let pi = 0; pi < powerups.length; pi++) {
      const p = powerups[pi];
      pCells[pi] = world.cellIdx(p.x, p.y);
      pWeights[pi] = p.type === 'laser' ? 1.55 : p.type === 'gatling' ? 1.0 : 0.72;
    }
  }

  const bRad = V1_CFG.bulletRadius;
  const getCellLosToE = (c) => {
    if (losStamp[c] === stamp) return losVal[c];
    losStamp[c] = stamp;
    const v = world.los(world.cxArr[c], world.cyArr[c], e.x, e.y, bRad) ? 1 : 0;
    losVal[c] = v;
    return v;
  };

  const eBase = eCell * n;
  const invN = 1 / Math.max(1, n);
  const myAmmo = Math.max(0, V1_CFG.maxActiveBullets - sBullets);
  const enAmmo = Math.max(0, V1_CFG.maxActiveBullets - eBullets);

  let bestCornerPt = null, bestCornerSc = -1e9;
  let bestEscapePt = null, bestEscapeSc = -1e9;
  const fxList = nearFX && nearFX.length ? nearFX : world.facesX;
  const fyList = nearFY && nearFY.length ? nearFY : world.facesY;

  for (let i = 0; i < bfs2Cnt; i++) {
    const sc = bfs2List[i];
    const scBase = sc * n;

    let win = 0;
    for (let k = 0; k < n; k++) {
      const dm = distM[scBase + k];
      if (dm < 0) continue;
      const de = distM[eBase + k];
      if (dm < de) win += 1.0;
      else if (dm === de) win += 0.5;
    }
    vorShare[sc] = win * invN;

    let pSc = 0;
    if (hasPowerups) {
      for (let pi = 0; pi < pCells.length; pi++) {
        const pc = pCells[pi];
        const dm = distM[scBase + pc];
        const de = distM[eBase + pc];
        if (dm >= 0 && dm <= 6 && dm <= de + 1) {
          pSc += pWeights[pi] * Math.max(0, 6.5 - dm) * (dm < de ? 0.36 : 0.18);
        }
      }
    }
    powScore[sc] = pSc;

    const dCellE = distM[scBase + eCell];
    const cx = world.cxArr[sc], cy = world.cyArr[sc];
    const dEuclidE = Math.hypot(cx - e.x, cy - e.y);
    let hasL = 0;
    if (dCellE <= 3 || dEuclidE < 270) {
      hasL = getCellLosToE(sc);
      if (!hasL && dCellE <= 3 && dEuclidE < 275) {
        if (hasFastMirrorBank(world, cx, cy, e.x, e.y, fxList, fyList, 295)) {
          bankVal[sc] = 1;
        }
        const off = sc * 4;
        const deg = topo.adjLen[sc];
        for (let k = 0; k < deg; k++) {
          const nb = topo.adj[off + k];
          if (nb === eCell || getCellLosToE(nb)) {
            peekVal[sc] = 1;
            break;
          }
        }
      }
    }

    if (sc !== sCell) {
      const dmSelf = distM[sBase + sc];
      const reachable = (dmSelf === 1 && world.tankNavClearance == null) ||
        (dmSelf <= 2 && tankWaypointClear(world, s.x, s.y, cx, cy, V1_CFG.tankRadius));
      if (reachable) {
        const esc = computeSafeEscapeDegree(world, topo, sc, eCell);
        const notDead = !topo.isDeadBranch[sc] && topo.adjLen[sc] >= 2;
        if (!hasL && dCellE <= 3 && notDead && esc.safeEsc >= 1 && (bankVal[sc] || peekVal[sc])) {
          const cSc = (bankVal[sc] ? 62 : 34) + esc.safeEsc * 14 + (vorShare[sc] - 0.5) * 30
            - dmSelf * 18 - Math.abs(dEuclidE - 135) * 0.22;
          if (cSc > bestCornerSc) {
            bestCornerSc = cSc;
            bestCornerPt = { cell: sc, x: cx, y: cy, hasBank: !!bankVal[sc] };
          }
        }
        if (esc.safeEsc >= 1 && notDead) {
          const eSc = (hasL ? -65 : 75) + esc.safeEsc * 24 + Math.min(240, dEuclidE) * 0.30
            + vorShare[sc] * 30 - dmSelf * 20;
          if (eSc > bestEscapeSc) {
            bestEscapeSc = eSc;
            bestEscapePt = { cell: sc, x: cx, y: cy };
          }
        }
      }
    }
  }

  return {
    topo, stamp, sCell, eCell, hasPowerups,
    vorShareBase: vorShare[sCell], powScoreBase: powScore[sCell],
    myAmmo, enAmmo, staleP, bestCornerPt, bestEscapePt,
  };
}

export function evalStrategicLeaf({
  world, stratField, sc, ec, dEnd, pathD, hasLos250, myCanHit,
  myAimErr, enAimErr, tMyAim, tEnAim, enBankDanger,
  sBullets, eBullets, sUnarmed, eUnarmed, sReloadLose, eReloadLose,
  staleP, dist0, time, endgameRampT, tier,
}) {
  const geoW = tier.geoW ?? 1.0;
  const voronoiW = tier.voronoiW ?? 1.0;
  const antiCqbW = tier.antiCqbW ?? 1.0;
  const cornerDomW = tier.cornerDomW ?? 1.0;
  const ammoTempoW = tier.ammoTempoW ?? 1.0;
  const cqbSafeDist = tier.cqbSafeDist ?? 96;
  const cqbDangerDist = tier.cqbDangerDist ?? 78;

  const myAmmo = Math.max(0, V1_CFG.maxActiveBullets - sBullets);
  const enAmmo = Math.max(0, V1_CFG.maxActiveBullets - eBullets);
  const lowMagMode = myAmmo <= 1 && enAmmo >= 2 && !eUnarmed;
  const highMagPress = myAmmo >= 4 && enAmmo <= 1 && !sUnarmed;
  const decisiveAdv = eReloadLose || eUnarmed || (myAmmo >= 2 && (tMyAim + 0.08 < tEnAim) && myCanHit);

  const lateT = (time > endgameRampT && sBullets <= 3 && !sUnarmed)
    ? clamp((time - endgameRampT) / 12, 0, 1)
    : 0;
  const effP = staleP > lateT ? staleP : lateT;
  const staleFade = Math.max(0, 1 - Math.max(staleP * 1.15, lateT * 0.78));
  const farFade = dist0 > 280 ? Math.max(0.15, 1 - (dist0 - 280) / 140) : 1.0;
  const highMagFade = highMagPress ? 0.55 : 1.0;
  const cqbGuardScale = (eReloadLose || eUnarmed) ? 0 : staleFade * farFade * highMagFade;

  const topo = stratField.topo;
  const ws = topo.ws;
  const n = world.nCells;
  const distM = world.distMatrix;

  const myEsc = computeSafeEscapeDegree(world, topo, sc, ec);
  const enEsc = computeSafeEscapeDegree(world, topo, ec, sc);
  const dCell = myEsc.d0;

  let geoTrapTerm = 0;
  if (geoW > 0 && dCell <= 4) {
    const trapMult = (eReloadLose ? 0 : (1 - 0.65 * effP)) * (lowMagMode ? 1.50 : 1.0) * geoW;
    if (trapMult > 0.01) {
      const deg = topo.adjLen[sc];
      if (deg === 1) {
        const exNb = topo.adj[sc * 4];
        const enControlsExit = distM[ec * n + exNb] <= distM[sc * n + exNb] + 1;
        geoTrapTerm -= (enControlsExit ? 56 : (dCell <= 3 ? 22 : 8)) * trapMult;
      } else if (topo.isDeadBranch[sc]) {
        const root = topo.pocketRoot[sc];
        const enControlsRoot = root >= 0 && distM[ec * n + root] <= distM[sc * n + root] + 1;
        geoTrapTerm -= (enControlsRoot ? 44 : (dCell <= 3 ? 15 : 5)) * trapMult;
      } else if (myEsc.safeEsc === 0 && dCell <= 3) {
        geoTrapTerm -= 30 * trapMult;
      } else if (myEsc.safeEsc === 1 && myEsc.onlyNb >= 0 && dCell <= 3) {
        if (topo.adjLen[myEsc.onlyNb] === 1 || topo.isDeadBranch[myEsc.onlyNb]) {
          geoTrapTerm -= 20 * trapMult;
        }
      }
      geoTrapTerm += (Math.min(myEsc.safeEsc, 3) - 1) * (lowMagMode ? 16.0 : 8.5) * geoW * (1 - 0.55 * effP);
    }
    if (dCell <= 3 && !sUnarmed && enEsc.safeEsc <= 1) {
      if (topo.adjLen[ec] === 1 || topo.isDeadBranch[ec]) {
        geoTrapTerm += (highMagPress ? 24 : 13) * geoW;
      }
    }
  }

  let voronoiTerm = 0;
  let powerupTerm = 0;
  if (voronoiW > 0 && ws.cellStamp[sc] === stratField.stamp) {
    const vorDelta = ws.vorShare[sc] - stratField.vorShareBase;
    voronoiTerm = vorDelta * 54 * voronoiW * (1 - 0.70 * effP);
    if (stratField.hasPowerups) {
      powerupTerm = (ws.powScore[sc] - stratField.powScoreBase) * 28 * voronoiW;
    }
  }

  let antiCqbTerm = 0;
  if (antiCqbW > 0 && hasLos250 && !decisiveAdv && dEnd < cqbSafeDist && cqbGuardScale > 0.01) {
    let pen = 0;
    if (dEnd >= cqbDangerDist) {
      pen = ((cqbSafeDist - dEnd) / Math.max(1, cqbSafeDist - cqbDangerDist)) * 26;
    } else {
      pen = 26 + ((cqbDangerDist - dEnd) / 33) * 76;
    }
    const enFaceScale = enAimErr < 0.55 ? 1.15 : (enAimErr < 0.95 ? 0.85 : 0.45);
    antiCqbTerm = -pen * enFaceScale * antiCqbW * cqbGuardScale;
  }

  let cornerDomTerm = 0;
  if (cornerDomW > 0 && !hasLos250 && dCell <= 3 && dEnd < 245 && !sUnarmed && enBankDanger < 0.45) {
    const cornerFade = Math.max(0, 1 - Math.max(staleP * 1.15, lateT * 0.95));
    if (cornerFade > 0.02 && myEsc.safeEsc >= 1 && topo.adjLen[sc] >= 2 && !topo.isDeadBranch[sc]) {
      const inStamp = ws.cellStamp[sc] === stratField.stamp;
      const hasBankHere = inStamp && ws.bankVal[sc] === 1 && (ec === stratField.eCell || dCell <= 2);
      const hasPeekHere = inStamp && ws.peekVal[sc] === 1;
      if (hasBankHere) {
        cornerDomTerm = 44 * cornerDomW * cornerFade;
      } else if (hasPeekHere && dCell <= 2 && dEnd < 185) {
        cornerDomTerm = (24 + Math.max(0, 0.9 - myAimErr) * 14) * cornerDomW * cornerFade;
      }
    }
  }

  let ammoTempoTerm = 0;
  if (ammoTempoW > 0) {
    if (lowMagMode && !sReloadLose) {
      ammoTempoTerm = (hasLos250 ? -(215 - Math.min(dEnd, 215)) * 0.34 - 24 : 34) * ammoTempoW;
    } else if (highMagPress && !eReloadLose) {
      ammoTempoTerm = (-pathD * 0.52 + (enEsc.safeEsc <= 1 && dCell <= 3 ? 28 : 0)) * ammoTempoW;
    }
  }

  return {
    geoTrapTerm, voronoiTerm, powerupTerm, antiCqbTerm, cornerDomTerm, ammoTempoTerm,
    decisiveAdv, cqbGuardScale, highMagPress, lowMagMode, cqbSafeDist,
  };
}

export function findCoverTarget(world, sx, sy, ex, ey, useNavClearance = false) {
  return findCoverTargetShared(world, sx, sy, ex, ey, TACTICS_V1, useNavClearance ? V1_CFG.tankRadius - 0.5 : null, useNavClearance);
}

export function findSafeBankPockets(world, s, e) {
  return findSafeBankPocketsShared(world, s, e, TACTICS_V1, muzzleDirectHitDist);
}

export function findMirrorBankThreats(world, e, s, nearFX = null, nearFY = null) {
  return findMirrorBankThreatsShared(world, e, s, TACTICS_V1, nearFX, nearFY);
}

export function mazePathDist(world, sx, sy, ex, ey, hasDirectLos) {
  return continuousMazePathDist(world, sx, sy, ex, ey, hasDirectLos);
}

export function fastLocalCoverAngle(world, topo, sx, sy, ex, ey) {
  const sc = world.cellIdx(sx, sy);
  const off = sc * 4;
  const len = topo.adjLen[sc];
  let bestAng = norm(Math.atan2(sy - ey, sx - ex));
  let bestSc = -1e9;
  const pad = V1_CFG.bulletRadius;
  for (let k = 0; k < len; k++) {
    const nk = topo.adj[off + k];
    const cx = world.cxArr[nk], cy = world.cyArr[nk];
    const noLos = !world.los(cx, cy, ex, ey, pad);
    const deadPen = (topo.adjLen[nk] === 1 || topo.isDeadBranch[nk]) ? -40 : 0;
    const scVal = (noLos ? 160 : 0) + Math.hypot(cx - ex, cy - ey) + world.exits[nk] * 18 + deadPen;
    if (scVal > bestSc) {
      bestSc = scVal;
      bestAng = Math.atan2(cy - sy, cx - sx);
    }
  }
  return bestAng;
}
