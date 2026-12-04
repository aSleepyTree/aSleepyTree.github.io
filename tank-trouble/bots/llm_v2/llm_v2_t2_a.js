export default {
  id: 'llm_v2_t2_a',
  name: 'LLM Bot (llm_v2_t2_a)',
  author: 'anonymous-llm',
  create() {
    let prevAim = null;
    let scanPhase = 0;
    let noSol = 0;
    let flee = 0;
    let strafe = 1;
    let strafeTimer = 0;

    return {
      decide(state, H) {
        const out = {};
        if (!state || !state.self || !state.self.alive) return out;
        const self = state.self;
        const enemy = state.enemy;
        if (!enemy || !enemy.alive) return out;
        const maze = state.maze;
        const cfg = state.config;
        const dt = state.dt || 1 / 60;
        const turnRate = (cfg.turnSpeed || 3.3) * dt;
        const bSpeed = cfg.bulletSpeed || 245;
        const bRad = cfg.bulletRadius || 3.5;
        const pad = bRad + maze.wallThickness * 0.5;
        const clamp1 = (v) => (v > 1 ? 1 : v < -1 ? -1 : v);

        scanPhase += 0.10472;
        if (scanPhase > 6.28319) scanPhase -= 6.28319;
        if (flee > 0) flee -= 1;
        if (strafeTimer > 0) strafeTimer -= 1;
        else { strafeTimer = 40 + ((scanPhase * 37) | 0) % 50; strafe = -strafe; }

        // ---------------- 1. incoming-bullet threat scan ----------------
        let threat = null;
        const bullets = state.bullets || [];
        for (let i = 0; i < bullets.length; i++) {
          const b = bullets[i];
          if (!b.canHitSelf) continue;
          const sp = Math.hypot(b.vx, b.vy);
          if (sp < 1) continue;
          const res = H.traceRay(maze, b.x, b.y, Math.atan2(b.vy, b.vx), {
            maxDist: sp * b.remainingLife + 8,
            maxBounces: 5,
            bulletRadius: b.radius,
            targets: [{ id: 'me', x: self.x, y: self.y, radius: self.radius }],
          });
          if (!res || !res.hitTarget) continue;
          const t = res.hitTarget.dist / sp;
          const lim = b.owner === self.id ? 0.34 : 0.55;
          if (t > lim) continue;
          if (!threat || t < threat.t) {
            const pts = res.points;
            const pv = pts.length >= 2 ? pts[pts.length - 2] : { x: b.x, y: b.y };
            threat = { t: t, hx: res.hitTarget.x, hy: res.hitTarget.y, px: pv.x, py: pv.y };
          }
        }

        if (threat) {
          let ix = threat.hx - threat.px;
          let iy = threat.hy - threat.py;
          const il = Math.hypot(ix, iy);
          if (il < 1e-6) { ix = 1; iy = 0; } else { ix /= il; iy /= il; }
          const inDir = Math.atan2(iy, ix);
          const cands2 = [inDir + Math.PI * 0.5, inDir - Math.PI * 0.5, inDir + Math.PI];
          let esc = null;
          for (let k = 0; k < cands2.length; k++) {
            const a = cands2[k];
            const clr = H.traceRay(maze, self.x, self.y, a, {
              maxDist: 75,
              maxBounces: 0,
              bulletRadius: self.radius,
            }).totalDist;
            const s = clr - (k === 2 ? 25 : 0);
            if (!esc || s > esc.s) esc = { a: a, s: s };
          }
          const df = Math.abs(H.angleDiff(self.angle, esc.a));
          const db = Math.abs(H.angleDiff(self.angle, esc.a + Math.PI));
          const useBack = db + 0.35 < df;
          const wantA = useBack ? esc.a + Math.PI : esc.a;
          const diff = H.angleDiff(self.angle, wantA);
          out.turn = clamp1(diff / turnRate);
          if (Math.abs(diff) < 1.05) {
            if (useBack) out.backward = true;
            else out.forward = true;
          }
          return out;
        }

        // ---------------- 2. aim solving ----------------
        const dxE = enemy.x - self.x;
        const dyE = enemy.y - self.y;
        const dE = Math.hypot(dxE, dyE);
        const predT = Math.min(0.9, dE / bSpeed);
        let tx = enemy.x + (enemy.vx || 0) * predT;
        let ty = enemy.y + (enemy.vy || 0) * predT;
        tx = Math.max(12, Math.min(maze.width - 12, tx));
        ty = Math.max(12, Math.min(maze.height - 12, ty));
        const eTgt = [{ id: 'e', x: tx, y: ty, radius: enemy.radius }];
        const meTgt = [{ id: 'me', x: self.x, y: self.y, radius: self.radius }];
        const directAng = Math.atan2(ty - self.y, tx - self.x);

        const cands = [directAng];
        const wc = [];
        const walls = maze.walls;
        for (let i = 0; i < walls.length; i++) {
          const w = walls[i];
          if (w.orientation === 'H') {
            const d = Math.abs(self.y - w.y1);
            if (d > 700) continue;
            const yw = w.y1 + (self.y >= w.y1 ? pad : -pad);
            wc.push({ d: d, a: Math.atan2(2 * yw - ty - self.y, tx - self.x) });
          } else {
            const d = Math.abs(self.x - w.x1);
            if (d > 700) continue;
            const xw = w.x1 + (self.x >= w.x1 ? pad : -pad);
            wc.push({ d: d, a: Math.atan2(ty - self.y, 2 * xw - tx - self.x) });
          }
        }
        wc.sort((A, B) => A.d - B.d);
        const nW = Math.min(wc.length, 20);
        for (let i = 0; i < nW; i++) cands.push(wc[i].a);
        for (let i = 0; i < 12; i++) cands.push(scanPhase + i * 0.5236);

        const scored = [];
        for (let i = 0; i < cands.length; i++) {
          const a = cands[i];
          const r = H.traceRay(maze, self.x, self.y, a, {
            maxDist: 1500,
            maxBounces: 3,
            bulletRadius: bRad,
            targets: eTgt,
          });
          const ht = r && r.hitTarget;
          if (!ht || ht.id !== 'e') continue;
          const rot = Math.abs(H.angleDiff(self.angle, a));
          let sc = ht.dist + 300 * ht.bounces + 130 * rot;
          if (prevAim !== null && Math.abs(H.angleDiff(prevAim, a)) < 0.05) sc -= 110;
          scored.push({ sc: sc, a: a, dist: ht.dist, bounces: ht.bounces });
        }
        scored.sort((A, B) => A.sc - B.sc);

        let best = null;
        let shootAng = null;
        const nTry = Math.min(scored.length, 6);
        for (let i = 0; i < nTry; i++) {
          const cand = scored[i];
          const a = cand.a;
          const mx = self.x + Math.cos(a) * 20;
          const my = self.y + Math.sin(a) * 20;
          const los = H.hasLineOfSight(maze, self.x, self.y, mx, my, 2.5);
          const ox = los ? mx : self.x + Math.cos(a) * (self.radius * 0.6);
          const oy = los ? my : self.y + Math.sin(a) * (self.radius * 0.6);
          const r2 = H.traceRay(maze, ox, oy, a, {
            maxDist: 1500,
            maxBounces: 3,
            bulletRadius: bRad,
            targets: eTgt,
          });
          if (!r2 || !r2.hitTarget || r2.hitTarget.id !== 'e') continue;
          const eDist = r2.hitTarget.dist;
          const rs = H.traceRay(maze, ox, oy, a, {
            maxDist: 1600,
            maxBounces: 3,
            bulletRadius: bRad,
            targets: meTgt,
          });
          if (rs && rs.hitTarget) {
            const sDist = rs.hitTarget.dist;
            // any trajectory that can come back to us must hit the enemy clearly earlier
            if (sDist < eDist * 1.35 + 25) continue;
          }
          best = { a: a, dist: eDist };
          break;
        }

        if (best) {
          prevAim = best.a;
          const a = best.a;
          const mx = self.x + Math.cos(a) * 20;
          const my = self.y + Math.sin(a) * 20;
          if (H.hasLineOfSight(maze, self.x, self.y, mx, my, 2.5)) shootAng = a;
        } else {
          prevAim = null;
        }

        let wantAng;
        let pursue = false;
        if (best) {
          noSol = 0;
          wantAng = best.a;
        } else {
          noSol += 1;
          if (noSol > 10) {
            pursue = true;
            let wp = null;
            try {
              const path = H.findMazePath(maze, self.x, self.y, enemy.x, enemy.y);
              if (path && path.length > 0) wp = path[0];
            } catch (e) { wp = null; }
            wantAng = wp ? Math.atan2(wp.y - self.y, wp.x - self.x) : directAng;
          } else {
            wantAng = directAng;
          }
        }

        const diff = H.angleDiff(self.angle, wantAng);
        out.turn = clamp1(diff / turnRate);
        const step = Math.max(-turnRate, Math.min(turnRate, diff));
        const aligned = Math.abs(diff - step) < 1e-9;

        if (best && aligned && shootAng !== null && self.canShoot) {
          out.shoot = true;
          flee = 45;
        }

        // ---------------- 3. reposition ----------------
        let mv = 0;
        let ang = self.angle + step;
        if (flee > 0 && best) {
          ang = best.a + Math.PI * 0.5 * strafe;
          mv = 1;
        } else if (best) {
          if (dE > 330) mv = 1;
          else if (dE < 140) mv = -1;
        } else if (pursue) {
          mv = 1;
        } else if (dE > 110) {
          mv = 1;
        }

        if (mv !== 0) {
          const needTurn = Math.abs(H.angleDiff(self.angle, mv > 0 ? ang : ang + Math.PI));
          if (flee > 0 || needTurn < 0.9) {
            const mAng = mv > 0 ? ang : ang + Math.PI;
            const clr = H.traceRay(maze, self.x, self.y, mAng, {
              maxDist: 46,
              maxBounces: 0,
              bulletRadius: self.radius + 1,
            }).totalDist;
            if (clr >= 44) {
              if (mv > 0) out.forward = true;
              else out.backward = true;
            } else {
              strafe = -strafe;
              strafeTimer = 0;
            }
          }
        }

        return out;
      },
    };
  },
};