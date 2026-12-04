// TankTrouble bot: "llm [high] #0"
// Strategy: exact ricochet aiming via traceRay sampling + lead prediction,
// multi-bounce bullet threat detection with escape-direction scan,
// BFS path-following navigation, standoff positioning, stuck recovery,
// and self-return shot filtering. Fully defensive against exceptions.
export default {
  id: 'llm_v1_t2_f',
  name: 'LLM Bot (llm_v1_t2_f)',
  author: 'anonymous-llm',
  create() {
    const TURRET = 20; // turretLength(18) + 2

    const mem = {
      aim: null,        // { ang, dist, bounces, score }
      aimTick: -9999,
      path: [],
      pathTick: -9999,
      lastX: null,
      lastY: null,
      stuck: 0,
      reverseUntil: -9999,
    };

    function norm(a) {
      while (a > Math.PI) a -= Math.PI * 2;
      while (a < -Math.PI) a += Math.PI * 2;
      return a;
    }
    function clamp(v, lo, hi) {
      return v < lo ? lo : (v > hi ? hi : v);
    }

    // Sample many firing angles (including bounces) and pick the best
    // firing solution against current + lead-predicted enemy positions.
    function computeAim(state, traceRay) {
      const self = state.self;
      const enemy = state.enemy;
      const maze = state.maze;
      if (!enemy || !enemy.alive) return null;

      const mx = self.x + Math.cos(self.angle) * TURRET;
      const my = self.y + Math.sin(self.angle) * TURRET;
      const dDirect = Math.hypot(enemy.x - self.x, enemy.y - self.y);
      const t0 = dDirect / 245;
      const t1 = (dDirect * 1.7) / 245;
      const evx = enemy.vx || 0;
      const evy = enemy.vy || 0;
      const targets = [
        { id: 'a', x: enemy.x, y: enemy.y, radius: enemy.radius },
        { id: 'b', x: enemy.x + evx * t0, y: enemy.y + evy * t0, radius: enemy.radius },
        { id: 'c', x: enemy.x + evx * t1, y: enemy.y + evy * t1, radius: enemy.radius },
      ];

      let best = null;
      function testAngle(ang) {
        const res = traceRay(maze, mx, my, ang, {
          maxDist: 1100,
          maxBounces: 2,
          bulletRadius: 3.5,
          targets,
        });
        if (res && res.hitTarget) {
          const score = res.hitTarget.dist + res.hitTarget.bounces * 90;
          if (best === null || score < best.score) {
            best = { ang, dist: res.hitTarget.dist, bounces: res.hitTarget.bounces, score };
          }
        }
      }

      const N = 96;
      for (let k = 0; k < N; k++) testAngle((k / N) * Math.PI * 2 - Math.PI);
      // Exact direct-aim candidates (guarantees precision for close shots)
      testAngle(Math.atan2(enemy.y - my, enemy.x - mx));
      testAngle(Math.atan2(targets[1].y - my, targets[1].x - mx));
      testAngle(Math.atan2(targets[2].y - my, targets[2].x - mx));
      return best;
    }

    return {
      decide(state, helpers) {
        const out = { forward: false, backward: false, turnLeft: false, turnRight: false, shoot: false, turn: 0 };
        try {
          const self = state.self;
          const enemy = state.enemy;
          const maze = state.maze;
          if (!self || !self.alive || !maze) return out;

          const traceRay = helpers && helpers.traceRay;
          const hasLoS = helpers && helpers.hasLineOfSight;
          const findPath = helpers && helpers.findMazePath;
          if (typeof traceRay !== 'function') return out;

          // ---------- aim refresh (every 4 ticks) ----------
          if (enemy && enemy.alive && state.tick - mem.aimTick >= 4) {
            mem.aim = computeAim(state, traceRay);
            mem.aimTick = state.tick;
          }
          if (!enemy || !enemy.alive) mem.aim = null;

          // ---------- bullet threat detection (with reflections) ----------
          const threats = [];
          const bullets = state.bullets || [];
          for (let i = 0; i < bullets.length; i++) {
            const b = bullets[i];
            if (b.owner === self.id && !b.canHitSelf) continue;
            const spd = Math.hypot(b.vx, b.vy);
            if (spd < 1) continue;
            const life = (b.remainingLife !== undefined) ? b.remainingLife : 1;
            const reach = Math.min(spd * Math.min(life, 1.4), 500);
            const res = traceRay(maze, b.x, b.y, Math.atan2(b.vy, b.vx), {
              maxDist: reach,
              maxBounces: 2,
              bulletRadius: b.radius || 3.5,
              targets: [{ id: 'me', x: self.x, y: self.y, radius: self.radius + 26 }],
            });
            if (res && res.hitTarget) {
              const t = res.hitTarget.dist / spd;
              if (t < 1.1) threats.push({ x: b.x, y: b.y, vx: b.vx, vy: b.vy, t });
            }
          }

          let fwd = false;
          let bwd = false;
          let turnCmd = 0;

          if (threats.length > 0) {
            // ---------- dodge: pick escape direction maximizing clearance ----------
            threats.sort((p, q) => p.t - q.t);
            let bestA = self.angle;
            let bestScore = -1e9;
            for (let k = 0; k < 12; k++) {
              const a = (k * Math.PI) / 6;
              let score = 1e9;
              for (let j = 0; j < threats.length; j++) {
                const th = threats[j];
                for (let ti = 0; ti < 4; ti++) {
                  const t = 0.15 + ti * 0.2;
                  const px = self.x + Math.cos(a) * 135 * t;
                  const py = self.y + Math.sin(a) * 135 * t;
                  const bx = th.x + th.vx * t;
                  const by = th.y + th.vy * t;
                  const d = Math.hypot(px - bx, py - by);
                  if (d < score) score = d;
                }
              }
              score += Math.cos(norm(a - self.angle)) * 6;
              if (score > bestScore) { bestScore = score; bestA = a; }
            }
            const diff = norm(bestA - self.angle);
            turnCmd = clamp(diff / 0.11, -1, 1);
            const c = Math.cos(diff);
            if (c > 0.15) fwd = true;
            else if (c < -0.15) bwd = true;
          } else if (enemy && enemy.alive) {
            // ---------- combat / navigation ----------
            const aim = mem.aim;
            const distE = Math.hypot(enemy.x - self.x, enemy.y - self.y);
            const los = (typeof hasLoS === 'function') &&
                        hasLoS(maze, self.x, self.y, enemy.x, enemy.y, 2.5);

            // Path direction toward enemy (BFS, refreshed periodically)
            let pathDir = Math.atan2(enemy.y - self.y, enemy.x - self.x);
            if (typeof findPath === 'function') {
              if (state.tick - mem.pathTick >= 15 || mem.path.length === 0) {
                const p = findPath(maze, self.x, self.y, enemy.x, enemy.y);
                mem.path = (p && p.length) ? p : [];
                mem.pathTick = state.tick;
              }
              while (mem.path.length > 0 &&
                     Math.hypot(mem.path[0].x - self.x, mem.path[0].y - self.y) < 20) {
                mem.path.shift();
              }
              if (mem.path.length > 0) {
                const wp = mem.path[0];
                pathDir = Math.atan2(wp.y - self.y, wp.x - self.x);
              }
            }

            let desired;
            let wantMove = true;
            const bulletsFull = (self.activeBullets || 0) >= 4;
            if (los && distE < 95) {
              // Standoff: hold position, rotate to aim and fire
              desired = aim ? aim.ang : pathDir;
              wantMove = false;
            } else if (aim && !bulletsFull) {
              // Face firing solution; keep moving if it doesn't hurt progress
              desired = aim.ang;
              wantMove = Math.cos(norm(aim.ang - pathDir)) > -0.15;
            } else {
              desired = pathDir;
            }

            const diff = norm(desired - self.angle);
            turnCmd = clamp(diff / 0.11, -1, 1);
            if (wantMove && Math.cos(diff) > 0.25) fwd = true;

            // ---------- stuck detection / unstick ----------
            if (mem.lastX !== null) {
              const moved = Math.hypot(self.x - mem.lastX, self.y - mem.lastY);
              if (fwd && moved < 0.8) mem.stuck += 1;
              else mem.stuck = 0;
            }
            mem.lastX = self.x;
            mem.lastY = self.y;
            if (mem.stuck > 40) {
              mem.reverseUntil = state.tick + 32;
              mem.stuck = 0;
              mem.path = [];
            }
            if (state.tick < mem.reverseUntil) {
              fwd = false;
              bwd = true;
              turnCmd = 0.7;
            }
          }

          // ---------- shooting ----------
          if (self.canShoot && enemy && enemy.alive && mem.aim) {
            const aim = mem.aim;
            const tol = Math.max(0.045, 0.85 * Math.atan2(enemy.radius + 3.5, Math.max(60, aim.dist)));
            const adiff = Math.abs(norm(aim.ang - self.angle));
            if (adiff < tol) {
              const mx = self.x + Math.cos(self.angle) * TURRET;
              const my = self.y + Math.sin(self.angle) * TURRET;
              let muzzleOk = true;
              if (typeof hasLoS === 'function') {
                muzzleOk = hasLoS(maze, self.x, self.y, mx, my, 2.5);
              }
              if (muzzleOk) {
                // Avoid shots that bounce straight back onto us
                const res = traceRay(maze, mx, my, self.angle, {
                  maxDist: 300,
                  maxBounces: 3,
                  bulletRadius: 3.5,
                  targets: [{
                    id: 's',
                    x: self.x,
                    y: self.y,
                    radius: self.radius,
                    ignoreFirstBounce: true,
                  }],
                });
                if (!(res && res.hitTarget && res.hitTarget.dist < 150)) {
                  out.shoot = true;
                }
              }
            }
          }

          out.forward = fwd;
          out.backward = bwd;
          out.turn = turnCmd;
          return out;
        } catch (e) {
          return { forward: false, backward: false, turnLeft: false, turnRight: false, shoot: false, turn: 0 };
        }
      },
    };
  },
};