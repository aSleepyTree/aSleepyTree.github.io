export default {
  id: 'llm_v1_t1_g',
  name: 'LLM Bot (llm_v1_t1_g)',
  author: 'anonymous-llm',
  create() {
    const DT = 1 / 60;
    const TR = 13;
    const TS = 3.3;
    const FS = 135;
    const RS = 95;
    const BS = 245;
    const H = 36;

    let lastTick = -1;
    let lastScan = -100;
    let scanCache = null;
    let bounceHold = 0;
    let pathCache = null;
    let lastPath = -100;
    let posMark = null;
    let markTick = 0;
    let wantCount = 0;
    let escapeTicks = 0;
    let escapeTurn = 1;

    const clamp = (v, a, b) => (v < a ? a : v > b ? b : v);

    function reset() {
      lastScan = -100;
      scanCache = null;
      bounceHold = 0;
      pathCache = null;
      lastPath = -100;
      posMark = null;
      markTick = 0;
      wantCount = 0;
      escapeTicks = 0;
    }

    function out(f, t, shoot) {
      return {
        forward: f > 0,
        backward: f < 0,
        turnLeft: t < -0.01,
        turnRight: t > 0.01,
        turn: clamp(t, -1, 1),
        shoot: !!shoot,
      };
    }

    function closestPt(px, py, x1, y1, x2, y2) {
      const dx = x2 - x1;
      const dy = y2 - y1;
      const l = dx * dx + dy * dy;
      if (l < 1e-9) return [x1, y1];
      const t = clamp(((px - x1) * dx + (py - y1) * dy) / l, 0, 1);
      return [x1 + t * dx, y1 + t * dy];
    }

    function resolve(x, y, walls, thick) {
      const minDist = TR + thick * 0.5;
      let cx = x;
      let cy = y;
      for (let pass = 0; pass < 3; pass++) {
        let any = false;
        for (let i = 0; i < walls.length; i++) {
          const w = walls[i];
          const cp = closestPt(cx, cy, w.x1, w.y1, w.x2, w.y2);
          const dx = cx - cp[0];
          const dy = cy - cp[1];
          const d = Math.hypot(dx, dy);
          if (d < minDist) {
            any = true;
            if (d > 1e-6) {
              const p = minDist - d;
              cx += (dx / d) * p;
              cy += (dy / d) * p;
            } else if (w.orientation === 'H') cy += minDist;
            else cx += minDist;
          }
        }
        if (!any) break;
      }
      return [cx, cy];
    }

    function posAt(pts, d) {
      let rem = d;
      for (let i = 1; i < pts.length; i++) {
        const ax = pts[i - 1].x;
        const ay = pts[i - 1].y;
        const bx = pts[i].x;
        const by = pts[i].y;
        const sl = Math.hypot(bx - ax, by - ay);
        if (rem <= sl) {
          const t = sl > 1e-9 ? rem / sl : 0;
          return [ax + (bx - ax) * t, ay + (by - ay) * t];
        }
        rem -= sl;
      }
      const l = pts[pts.length - 1];
      return [l.x, l.y];
    }

    function think(state, h) {
      const me = state.self;
      const en = state.enemy;
      if (!me.alive || !en.alive) return out(0, 0, false);
      if (state.tick < lastTick) reset();
      lastTick = state.tick;
      const maze = state.maze;
      const tick = state.tick;

      const dxe = en.x - me.x;
      const dye = en.y - me.y;
      const dE = Math.hypot(dxe, dye);
      const los = h.hasLineOfSight(maze, me.x, me.y, en.x, en.y, 3.5);

      // ---- lead point
      let lead = { x: en.x, y: en.y };
      {
        const px = dxe;
        const py = dye;
        const vx = en.vx || 0;
        const vy = en.vy || 0;
        const a = vx * vx + vy * vy - BS * BS;
        const b = 2 * (px * vx + py * vy);
        const c = px * px + py * py;
        const disc = b * b - 4 * a * c;
        if (disc >= 0 && Math.abs(a) > 1e-6) {
          const s = Math.sqrt(disc);
          const t1 = (-b - s) / (2 * a);
          const t2 = (-b + s) / (2 * a);
          let t = Infinity;
          if (t1 > 0) t = Math.min(t, t1);
          if (t2 > 0) t = Math.min(t, t2);
          if (t < Infinity) {
            t = Math.min(t, 1.2);
            const lx = en.x + vx * t;
            const ly = en.y + vy * t;
            if (h.hasLineOfSight(maze, me.x, me.y, lx, ly, 3.5)) lead = { x: lx, y: ly };
          }
        }
      }

      const traceFor = (ang, ex, ey, er, maxB, maxD) =>
        h.traceRay(maze, me.x, me.y, ang, {
          maxDist: maxD,
          maxBounces: maxB,
          bulletRadius: 3.5,
          targets: [
            { id: 'e', x: ex, y: ey, radius: er },
            { id: 's', x: me.x, y: me.y, radius: TR, ignoreFirstBounce: true },
          ],
        });

      function scanBounce() {
        const N = 120;
        const cands = [];
        for (let i = 0; i < N; i++) {
          const a = -Math.PI + ((i + 0.5) * 2 * Math.PI) / N;
          const r = traceFor(a, en.x, en.y, 20, 2, 900);
          if (r.hitTarget && r.hitTarget.id === 'e') {
            cands.push({ a, d: Math.abs(h.angleDiff(me.angle, a)) });
          }
        }
        if (!cands.length) return null;
        cands.sort((p, q) => p.d - q.d);
        for (let k = 0; k < Math.min(3, cands.length); k++) {
          const hits = [];
          for (let j = -5; j <= 5; j++) {
            const a = cands[k].a + j * 0.01;
            const r = traceFor(a, en.x, en.y, 12, 2, 900);
            if (r.hitTarget && r.hitTarget.id === 'e') hits.push(a);
          }
          if (hits.length) return hits[Math.floor(hits.length / 2)];
        }
        return null;
      }

      let aimAngle = null;
      let mode = 'path';
      if (los) {
        aimAngle = Math.atan2(lead.y - me.y, lead.x - me.x);
        mode = 'direct';
        bounceHold = 0;
      } else {
        if (tick - lastScan >= 4) {
          scanCache = scanBounce();
          lastScan = tick;
        }
        if (bounceHold >= 150) {
          bounceHold++;
          if (bounceHold > 210) bounceHold = 0;
        } else if (scanCache !== null) {
          aimAngle = scanCache;
          mode = 'bounce';
          bounceHold++;
        }
      }

      // ---- desired control
      let f = 0;
      let t = 0;
      if (escapeTicks > 0) {
        escapeTicks--;
        f = -1;
        t = escapeTurn;
      } else if (aimAngle !== null) {
        const diff = h.angleDiff(me.angle, aimAngle);
        t = clamp(diff / (TS * DT), -1, 1);
        f = 0;
        if (mode === 'direct' && dE > 300 && Math.abs(diff) < 0.5) f = 1;
      } else {
        if (!pathCache || tick - lastPath >= 5) {
          pathCache = h.findMazePath(maze, me.x, me.y, en.x, en.y);
          lastPath = tick;
        }
        const wps = pathCache || [];
        let tgt = { x: en.x, y: en.y };
        if (wps.length) {
          let pick = 0;
          for (let i = Math.min(3, wps.length - 1); i >= 1; i--) {
            if (h.hasLineOfSight(maze, me.x, me.y, wps[i].x, wps[i].y, 15)) {
              pick = i;
              break;
            }
          }
          if (pick === 0 && wps.length > 1 && Math.hypot(wps[0].x - me.x, wps[0].y - me.y) < 8) pick = 1;
          tgt = wps[pick];
        }
        const ang = Math.atan2(tgt.y - me.y, tgt.x - me.x);
        const diff = h.angleDiff(me.angle, ang);
        t = clamp(diff / (TS * DT), -1, 1);
        f = Math.abs(diff) < 0.9 ? 1 : 0;
      }

      // ---- stuck detection
      if (f > 0 && escapeTicks === 0) wantCount++;
      if (!posMark || tick - markTick >= 30) {
        if (posMark && wantCount >= 22 && Math.hypot(me.x - posMark.x, me.y - posMark.y) < 5) {
          escapeTicks = 22;
          escapeTurn = (tick >> 5) % 2 === 0 ? 1 : -1;
        }
        posMark = { x: me.x, y: me.y };
        markTick = tick;
        wantCount = 0;
      }

      // ---- bullet dodging
      const bulls = [];
      for (const b of state.bullets) {
        if (!b.canHitSelf) continue;
        const sp = Math.hypot(b.vx, b.vy);
        if (sp < 1) continue;
        if (Math.hypot(b.x - me.x, b.y - me.y) > 270) continue;
        const r = h.traceRay(maze, b.x, b.y, Math.atan2(b.vy, b.vx), {
          maxDist: sp * (H * DT + 0.02),
          maxBounces: 4,
          bulletRadius: b.radius,
          targets: [],
        });
        bulls.push({ pts: r.points, sp, r: b.radius });
      }

      if (bulls.length) {
        const bp = [];
        for (let k = 1; k <= H; k++) {
          const row = [];
          for (const b of bulls) {
            const p = posAt(b.pts, b.sp * k * DT);
            row.push(p[0], p[1], b.r);
          }
          bp.push(row);
        }
        const thick = maze.wallThickness;
        const local = [];
        for (const w of maze.walls) {
          const cp = closestPt(me.x, me.y, w.x1, w.y1, w.x2, w.y2);
          if (Math.hypot(cp[0] - me.x, cp[1] - me.y) < 135) local.push(w);
        }
        const evalCtrl = (ff, tt) => {
          let x = me.x;
          let y = me.y;
          let a = me.angle;
          let minC = 1e9;
          for (let k = 0; k < H; k++) {
            a += tt * TS * DT;
            const sp = ff > 0 ? FS : ff < 0 ? -RS : 0;
            const rp = resolve(x + Math.cos(a) * sp * DT, y + Math.sin(a) * sp * DT, local, thick);
            x = rp[0];
            y = rp[1];
            const row = bp[k];
            for (let j = 0; j < row.length; j += 3) {
              const c = Math.hypot(row[j] - x, row[j + 1] - y) - (TR + row[j + 2]);
              if (c < minC) minC = c;
            }
            if (minC < 0) return -10 + k * 0.1;
          }
          return minC;
        };
        const c0 = evalCtrl(f, t);
        if (c0 < 8) {
          let bestS = c0;
          let bf = f;
          let bt = t;
          for (const ff of [1, 0, -1]) {
            for (const tt of [-1, 0, 1]) {
              const c = Math.min(30, evalCtrl(ff, tt));
              let s = c;
              if (ff === f) s += 1.5;
              if (ff > 0) s += 0.5;
              if (s > bestS) {
                bestS = s;
                bf = ff;
                bt = tt;
              }
            }
          }
          f = bf;
          t = bt;
        }
      }

      // ---- shooting
      let shoot = false;
      if (me.canShoot) {
        const na = me.angle + t * TS * DT;
        const okHit = (r, limitBounce) => {
          if (!r.hitTarget || r.hitTarget.id !== 'e') return false;
          if (r.hitTarget.bounces > limitBounce) return false;
          if (r.hitTarget.bounces > 0 && me.activeBullets >= 3) return false;
          return true;
        };
        const r1 = traceFor(na, en.x, en.y, 12, 3, 1000);
        if (okHit(r1, 3)) shoot = true;
        else if (lead.x !== en.x || lead.y !== en.y) {
          const r2 = traceFor(na, lead.x, lead.y, 12, 3, 1000);
          if (okHit(r2, 3)) shoot = true;
        }
      }

      return out(f, t, shoot);
    }

    return {
      decide(state, helpers) {
        try {
          return think(state, helpers);
        } catch (e) {
          return { forward: false, backward: false, turnLeft: false, turnRight: false, shoot: false };
        }
      },
    };
  },
};