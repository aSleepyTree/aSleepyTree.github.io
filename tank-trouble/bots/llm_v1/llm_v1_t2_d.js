export default {
  id: 'llm_v1_t2_d',
  name: 'LLM Bot (llm_v1_t2_d)',
  author: 'anonymous-llm',
  create() {
    function safeCmd() {
      return {
        forward: false,
        backward: false,
        turnLeft: false,
        turnRight: false,
        shoot: false,
        turn: 0,
      };
    }

    function clamp(v, min, max) {
      return v < min ? min : v > max ? max : v;
    }

    function normAngle(a) {
      if (!isFinite(a)) return 0;
      while (a > Math.PI) a -= Math.PI * 2;
      while (a < -Math.PI) a += Math.PI * 2;
      return a;
    }

    function angleDiff(from, to) {
      return normAngle(to - from);
    }

    function canMoveState(state, h, angle, probe) {
      try {
        if (!h || typeof h.hasLineOfSight !== 'function') return true;
        const s = state.self;
        const nx = s.x + Math.cos(angle) * probe;
        const ny = s.y + Math.sin(angle) * probe;
        const r = Math.max(8, s.radius - 1.5);
        return h.hasLineOfSight(state.maze, s.x, s.y, nx, ny, r) === true;
      } catch (e) {
        return true;
      }
    }

    function chooseSafeHeading(state, h, base, repX, repY) {
      try {
        const self = state.self;
        if (!isFinite(base)) base = self.angle;

        const offsets = [0, -0.35, 0.35, -0.8, 0.8, -1.4, 1.4, Math.PI];
        const candidates = [];
        for (let i = 0; i < offsets.length; i++) {
          candidates.push(normAngle(base + offsets[i]));
        }
        candidates.push(normAngle(self.angle));
        candidates.push(normAngle(self.angle + Math.PI));

        const repMag = Math.sqrt(repX * repX + repY * repY);
        let rx, ry;
        if (repMag > 1e-4) {
          rx = repX / repMag;
          ry = repY / repMag;
        } else {
          rx = Math.cos(base);
          ry = Math.sin(base);
        }

        const probes = [28, 14];
        for (let p = 0; p < probes.length; p++) {
          const probe = probes[p];
          let best = null;

          for (let i = 0; i < candidates.length; i++) {
            const a = candidates[i];
            if (!canMoveState(state, h, a, probe)) continue;

            const dx = Math.cos(a);
            const dy = Math.sin(a);
            let score = dx * rx + dy * ry;
            score -= Math.abs(angleDiff(self.angle, a)) * 0.25;
            score += Math.cos(angleDiff(base, a)) * 0.15;

            if (!best || score > best.score) {
              best = { angle: a, score };
            }
          }

          if (best) return best.angle;
        }

        return normAngle(base);
      } catch (e) {
        return normAngle(base || 0);
      }
    }

    function getMuzzle(state, h, angle) {
      const s = state.self;
      const cfg = state.config || {};
      const turret = (cfg.turretLength || 18) + 2;
      const mx = s.x + Math.cos(angle) * turret;
      const my = s.y + Math.sin(angle) * turret;

      if (h && typeof h.hasLineOfSight === 'function') {
        try {
          if (h.hasLineOfSight(state.maze, s.x, s.y, mx, my, 2.5)) {
            return { x: mx, y: my };
          }
        } catch (e) {
          // fall through to short muzzle
        }
      }

      const short = s.radius * 0.6;
      return {
        x: s.x + Math.cos(angle) * short,
        y: s.y + Math.sin(angle) * short,
      };
    }

    function computeLead(state) {
      const s = state.self;
      const e = state.enemy;
      const cfg = state.config || {};
      const bulletSpeed = cfg.bulletSpeed || 245;

      let px = e.x;
      let py = e.y;
      let t = 0;

      for (let i = 0; i < 3; i++) {
        const dx = px - s.x;
        const dy = py - s.y;
        const d = Math.sqrt(dx * dx + dy * dy);
        t = d / bulletSpeed;
        px = e.x + (e.vx || 0) * t;
        py = e.y + (e.vy || 0) * t;
      }

      return { x: px, y: py, t };
    }

    function evaluateShotAngle(state, h, angle, lead, maxBounces, maxDist, extraRadius) {
      try {
        const s = state.self;
        const e = state.enemy;
        if (!e || !e.alive) return null;

        const muzzle = getMuzzle(state, h, angle);
        const eSpeed = Math.sqrt((e.vx || 0) * (e.vx || 0) + (e.vy || 0) * (e.vy || 0));
        const uncertainty = Math.min(6.5, (extraRadius || 0) + 1.5 + eSpeed * 0.03);

        const targets = [
          {
            id: 'self',
            x: s.x,
            y: s.y,
            radius: s.radius,
            ignoreFirstBounce: true,
          },
          {
            id: 'enemy',
            x: lead.x,
            y: lead.y,
            radius: e.radius + uncertainty,
          },
        ];

        const cfg = state.config || {};
        const res = h.traceRay(state.maze, muzzle.x, muzzle.y, angle, {
          maxDist,
          maxBounces,
          bulletRadius: cfg.bulletRadius || 3.5,
          targets,
        });

        if (res && res.hitTarget && res.hitTarget.id === 'enemy') {
          return {
            angle,
            dist: res.totalDist || 0,
            bounces: res.bounces || 0,
          };
        }
      } catch (e) {
        return null;
      }
      return null;
    }

    function findBestShot(state, h, lead, canSee, late) {
      try {
        const s = state.self;
        if (!s.canShoot) return null;

        const current = s.angle;
        const base = Math.atan2(lead.y - s.y, lead.x - s.x);
        const angles = [];

        function add(a) {
          a = normAngle(a);
          for (let i = 0; i < angles.length; i++) {
            if (Math.abs(angleDiff(angles[i], a)) < 0.012) return;
          }
          angles.push(a);
        }

        add(current);
        add(base);
        add(base - 0.045);
        add(base + 0.045);

        if (canSee || late) {
          add(base - 0.09);
          add(base + 0.09);
        }

        if (late) {
          add(base - 0.15);
          add(base + 0.15);
        }

        const maxBounces = late ? 2 : 1;
        const maxDist = late ? 1100 : 850;
        const maxConsiderDist = late ? 1000 : 760;
        const extra = late ? 1.5 : 0;

        let best = null;
        for (let i = 0; i < angles.length; i++) {
          const ev = evaluateShotAngle(state, h, angles[i], lead, maxBounces, maxDist, extra);
          if (!ev) continue;
          if (ev.dist > maxConsiderDist) continue;

          const turnCost = Math.abs(angleDiff(current, ev.angle));
          const score = ev.dist + turnCost * 240 + ev.bounces * 130;

          if (!best || score < best.score) {
            best = ev;
            best.score = score;
          }
        }

        return best;
      } catch (e) {
        return null;
      }
    }

    function assessThreats(state, h, mem, canSee) {
      let repX = 0;
      let repY = 0;
      let danger = 0;

      try {
        const self = state.self;
        const enemy = state.enemy;
        const bullets = state.bullets || [];
        const horizon = 0.78;
        const maxRange = 245 * horizon + 60;
        const maxRangeSq = maxRange * maxRange;
        let traceBudget = 6;

        for (let i = 0; i < bullets.length; i++) {
          const b = bullets[i];
          if (!b || !b.canHitSelf) continue;

          // Own unbounced bullets cannot realistically hit self.
          if (b.owner === self.id && b.bounces === 0) continue;

          const dx = self.x - b.x;
          const dy = self.y - b.y;
          const d2 = dx * dx + dy * dy;
          if (d2 > maxRangeSq) continue;

          const speed = Math.sqrt(b.vx * b.vx + b.vy * b.vy);
          if (speed < 1) continue;

          const ux = b.vx / speed;
          const uy = b.vy / speed;
          const tAlong = dx * ux + dy * uy;
          const closestT = Math.max(0, tAlong);
          const cx = b.x + ux * closestT;
          const cy = b.y + uy * closestT;
          const px = self.x - cx;
          const py = self.y - cy;
          const perp = Math.sqrt(px * px + py * py);
          const timeLin = closestT / speed;

          const lifeLimit = typeof b.remainingLife === 'number' ? b.remainingLife : horizon;
          if (lifeLimit <= 0.05) continue;
          const localHorizon = Math.min(horizon, lifeLimit);

          const d = Math.sqrt(d2);
          const near = d < 90;
          const linearClose = perp < self.radius + (b.radius || 3.5) + 16 && timeLin < localHorizon;

          let threat = false;
          let hitTime = timeLin;
          let dirX = ux;
          let dirY = uy;
          let hitX = cx;
          let hitY = cy;

          if ((linearClose || near || b.owner === self.id) && traceBudget > 0) {
            traceBudget--;
            try {
              const res = h.traceRay(state.maze, b.x, b.y, Math.atan2(b.vy, b.vx), {
                maxDist: speed * localHorizon,
                maxBounces: 2,
                bulletRadius: b.radius || 3.5,
                targets: [
                  {
                    id: 'self',
                    x: self.x,
                    y: self.y,
                    radius: self.radius,
                  },
                ],
              });

              if (res && res.hitTarget) {
                threat = true;
                hitTime = res.totalDist / speed;

                if (res.points && res.points.length >= 2) {
                  const p1 = res.points[res.points.length - 2];
                  const p2 = res.points[res.points.length - 1];
                  const sx = p2.x - p1.x;
                  const sy = p2.y - p1.y;
                  const sd = Math.sqrt(sx * sx + sy * sy);
                  if (sd > 1e-4) {
                    dirX = sx / sd;
                    dirY = sy / sd;
                  }
                }

                hitX = res.hitTarget.x;
                hitY = res.hitTarget.y;
              }
            } catch (e) {
              // ignore raycast failures
            }
          }

          if (!threat && linearClose) {
            threat = true;
            hitX = cx;
            hitY = cy;
          }

          if (threat && hitTime < localHorizon + 0.05) {
            let nx = -dirY;
            let ny = dirX;

            const sx = self.x - hitX;
            const sy = self.y - hitY;
            if (sx * nx + sy * ny < 0) {
              nx = -nx;
              ny = -ny;
            }

            if (sx === 0 && sy === 0 && mem.strafeDir < 0) {
              nx = -nx;
              ny = -ny;
            }

            const urgency =
              clamp(1.0 - hitTime / 0.9, 0, 1) * (perp < 20 ? 1.6 : 1.0) +
              (d < 50 ? 0.4 : 0);

            repX += nx * urgency;
            repY += ny * urgency;
            danger += urgency;
          }
        }

        if (enemy && enemy.alive && canSee) {
          const ex = Math.cos(enemy.angle);
          const ey = Math.sin(enemy.angle);
          const rx = self.x - enemy.x;
          const ry = self.y - enemy.y;
          const proj = rx * ex + ry * ey;

          if (proj > 0 && proj < 320) {
            const cross = rx * ey - ry * ex;
            const perp = Math.abs(cross);

            if (perp < 26) {
              let nx = -ey;
              let ny = ex;

              const px = enemy.x + ex * proj;
              const py = enemy.y + ey * proj;
              const sx = self.x - px;
              const sy = self.y - py;

              if (sx * nx + sy * ny < 0) {
                nx = -nx;
                ny = -ny;
              }

              const urgency =
                0.35 *
                clamp(1 - proj / 320, 0, 1) *
                clamp(1 - perp / 26, 0, 1);

              repX += nx * urgency;
              repY += ny * urgency;
              danger += urgency * 0.5;
            }
          }
        }
      } catch (e) {
        // keep whatever was accumulated
      }

      const mag = Math.sqrt(repX * repX + repY * repY);
      const escapeAngle = mag > 1e-4 ? Math.atan2(repY, repX) : null;

      return { danger, repX, repY, escapeAngle };
    }

    const mem = {
      phase: 1.37,
      strafeDir: 1,
      stuck: 0,
      reverseHold: 0,
      reverseDir: 1,
      repathTimer: 0,
      path: null,
      prevX: undefined,
      prevY: undefined,
    };

    return {
      decide(state, helpers) {
        const cmd = safeCmd();

        try {
          if (!state || !state.self || !state.maze || !state.self.alive) {
            return cmd;
          }

          const h = helpers || {};
          if (
            typeof h.traceRay !== 'function' ||
            typeof h.hasLineOfSight !== 'function' ||
            typeof h.findMazePath !== 'function'
          ) {
            const s = state.self;
            const e = state.enemy;
            if (e && e.alive) {
              const desired = Math.atan2(e.y - s.y, e.x - s.x);
              const diff = angleDiff(s.angle, desired);
              const ts = (state.config && state.config.turnSpeed) || 3.3;
              const ddt = state.dt || 1 / 60;
              cmd.turn = clamp(diff / (ts * ddt * 1.05), -1, 1);
              cmd.forward = Math.abs(diff) < 1.2;
              cmd.shoot = s.canShoot && Math.abs(diff) < 0.12;
            }
            return cmd;
          }

          const self = state.self;
          const enemy = state.enemy;
          const maze = state.maze;
          const cfg = state.config || {};
          const dt = state.dt || 1 / 60;
          const turnSpeed = cfg.turnSpeed || 3.3;
          const late = (state.time || 0) > 26;

          const enemyAlive = !!(enemy && enemy.alive);
          const dEnemy = enemyAlive
            ? Math.sqrt(
                (enemy.x - self.x) * (enemy.x - self.x) +
                (enemy.y - self.y) * (enemy.y - self.y)
              )
            : 999999;

          let canSee = false;
          if (enemyAlive) {
            try {
              canSee = h.hasLineOfSight(maze, self.x, self.y, enemy.x, enemy.y, 3.5);
            } catch (e) {
              canSee = false;
            }
          }

          const threats = assessThreats(state, h, mem, canSee);

          let faceAngle = self.angle;
          let moveForward = false;
          let moveBackward = false;
          let shot = null;
          let lead = null;

          if (enemyAlive) {
            lead = computeLead(state);
          }

          if (enemyAlive && canSee) {
            if (self.canShoot && threats.danger < 0.95) {
              shot = findBestShot(state, h, lead, true, late);
            }

            const leadAngle = Math.atan2(lead.y - self.y, lead.x - self.x);
            faceAngle = shot ? shot.angle : leadAngle;

            if (
              shot &&
              shot.bounces > 0 &&
              Math.abs(angleDiff(leadAngle, shot.angle)) > 0.8 &&
              !late
            ) {
              shot = null;
              faceAngle = leadAngle;
            }

            const desiredRange = late ? 130 : 190;
            let desiredMove = 0;

            if (dEnemy > desiredRange + 55) {
              desiredMove = 1;
            } else if (dEnemy < desiredRange - 55) {
              desiredMove = -1;
            } else {
              const osc = Math.sin((state.time || 0) * 1.8 + mem.phase);
              desiredMove = osc > 0.3 ? 1 : osc < -0.3 ? -1 : 0;
            }

            if (late && dEnemy > 110) desiredMove = 1;
            if (dEnemy < 70) desiredMove = -1;

            const fClear = canMoveState(state, h, faceAngle, 28);
            const bClear = canMoveState(state, h, faceAngle + Math.PI, 28);

            if (desiredMove > 0) {
              if (fClear) moveForward = true;
              else if (bClear) moveBackward = true;
            } else if (desiredMove < 0) {
              if (bClear) moveBackward = true;
              else if (fClear && dEnemy > 110) moveForward = true;
            } else {
              if (dEnemy < 90 && bClear) moveBackward = true;
            }

            if (!moveForward && !moveBackward) {
              const away = Math.atan2(self.y - enemy.y, self.x - enemy.x);
              const safe = chooseSafeHeading(state, h, away, threats.repX, threats.repY);

              if (canMoveState(state, h, safe, 22)) {
                faceAngle = safe;
                moveForward = true;
              } else if (bClear) {
                faceAngle = leadAngle;
                moveBackward = true;
              } else if (fClear) {
                faceAngle = leadAngle;
                moveForward = true;
              }
            }
          } else if (enemyAlive) {
            mem.repathTimer = (mem.repathTimer || 0) - dt;

            if (!mem.path || mem.path.length === 0 || mem.repathTimer <= 0) {
              try {
                mem.path = h.findMazePath(maze, self.x, self.y, enemy.x, enemy.y);
              } catch (e) {
                mem.path = [];
              }
              mem.repathTimer = late ? 0.35 : 0.55;
            }

            let target = null;

            if (mem.path && mem.path.length) {
              while (mem.path.length) {
                const wp = mem.path[0];
                if (!wp) {
                  mem.path.shift();
                  continue;
                }
                const wd = Math.sqrt(
                  (wp.x - self.x) * (wp.x - self.x) +
                  (wp.y - self.y) * (wp.y - self.y)
                );
                if (wd < 18) mem.path.shift();
                else break;
              }
              if (mem.path.length) target = mem.path[0];
            }

            if (!target) {
              target = { x: enemy.x, y: enemy.y };
            }

            const pathAngle = Math.atan2(target.y - self.y, target.x - self.x);

            if (canMoveState(state, h, pathAngle, 30)) {
              faceAngle = pathAngle;
              moveForward = true;
            } else {
              const safe = chooseSafeHeading(state, h, pathAngle, threats.repX, threats.repY);
              faceAngle = safe;

              if (canMoveState(state, h, safe, 22)) {
                moveForward = true;
              } else {
                const rev = normAngle(safe + Math.PI);
                if (canMoveState(state, h, rev, 18)) {
                  faceAngle = rev;
                  moveForward = true;
                } else if (canMoveState(state, h, pathAngle + Math.PI, 20)) {
                  faceAngle = pathAngle;
                  moveBackward = true;
                }
              }
            }
          } else {
            faceAngle = self.angle;
          }

          if (threats.danger > 0.60 && threats.escapeAngle !== null) {
            const escape = threats.escapeAngle;
            const diffForward = Math.abs(angleDiff(self.angle, escape));
            const diffBackward = Math.abs(angleDiff(self.angle + Math.PI, escape));

            if (diffBackward + 0.25 < diffForward && canMoveState(state, h, self.angle + Math.PI, 24)) {
              faceAngle = self.angle;
              moveForward = false;
              moveBackward = true;
            } else {
              const safe = chooseSafeHeading(state, h, escape, threats.repX, threats.repY);
              faceAngle = safe;
              moveForward = false;
              moveBackward = false;

              if (canMoveState(state, h, safe, 22)) {
                moveForward = true;
              } else {
                const rev = normAngle(safe + Math.PI);
                if (canMoveState(state, h, rev, 18)) {
                  faceAngle = rev;
                  moveForward = true;
                } else if (canMoveState(state, h, safe + Math.PI, 18)) {
                  moveBackward = true;
                }
              }
            }

            if (threats.danger > 1.05) {
              shot = null;
            }
          }

          const diff = angleDiff(self.angle, faceAngle);
          const maxTurn = turnSpeed * dt;
          let turn = 0;

          if (Math.abs(diff) > 0.004) {
            turn = clamp(diff / (maxTurn * 1.04), -1, 1);
          }

          cmd.turn = turn;
          cmd.forward = moveForward;
          cmd.backward = moveBackward;

          if (shot && enemyAlive && self.canShoot) {
            const nextAngle = normAngle(self.angle + turn * turnSpeed * dt);
            const err = Math.abs(angleDiff(nextAngle, shot.angle));

            let tol;
            if (shot.dist < 180) tol = 0.085;
            else if (shot.dist < 420) tol = 0.060;
            else tol = 0.045;

            if (late) tol += 0.015;

            if (err < tol) {
              cmd.shoot = true;
            }
          }

          if (threats.danger > 1.05) {
            cmd.shoot = false;
          }

          if (mem.prevX === undefined) {
            mem.prevX = self.x;
            mem.prevY = self.y;
          } else {
            const mdx = self.x - mem.prevX;
            const mdy = self.y - mem.prevY;
            const movedSq = mdx * mdx + mdy * mdy;

            if (mem.reverseHold <= 0 && (cmd.forward || cmd.backward) && movedSq < 0.05) {
              mem.stuck += dt;
            } else {
              mem.stuck = 0;
            }

            if (mem.stuck > 0.35) {
              mem.reverseHold = 0.45;
              mem.reverseDir = mem.reverseDir === 1 ? -1 : 1;
              mem.stuck = 0;
            }

            mem.prevX = self.x;
            mem.prevY = self.y;
          }

          if (mem.reverseHold > 0) {
            mem.reverseHold -= dt;
            cmd.forward = false;
            cmd.backward = true;
            cmd.turn = mem.reverseDir;
            cmd.shoot = false;
          }

          return cmd;
        } catch (e) {
          return safeCmd();
        }
      },
    };
  },
};