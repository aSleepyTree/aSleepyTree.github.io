export default {
  id: 'llm_v2_t2_e',
  name: 'LLM Bot (llm_v2_t2_e)',
  author: 'anonymous-llm',
  create() {
    const mazeCache = new WeakMap();
    const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
    const get = (o, k, d = 0) => Number.isFinite(o?.[k]) ? o[k] : d;

    function mazeInfo(maze) {
      if (!maze || typeof maze !== 'object') return null;
      let info = mazeCache.get(maze);
      if (info) return info;
      // Cache compact cell buckets once per maze; helpers remain authoritative for collision/path queries.
      const cells = [];
      const grid = Array.isArray(maze) ? maze : (maze.grid || maze.cells);
      if (Array.isArray(grid)) {
        for (let y = 0; y < grid.length; y++) {
          const row = grid[y];
          if (Array.isArray(row)) {
            for (let x = 0; x < row.length; x++) cells.push([x, y, row[x]]);
          }
        }
      }
      info = { cells };
      mazeCache.set(maze, info);
      return info;
    }

    function bulletVelocity(b) {
      if (Number.isFinite(b.vx) && Number.isFinite(b.vy)) return [b.vx, b.vy];
      const a = get(b, 'angle');
      const speed = get(b, 'speed', 380);
      return [Math.cos(a) * speed, Math.sin(a) * speed];
    }

    return {
      decide(state, helpers) {
        const me = state.self, enemy = state.enemy, maze = state.maze;
        if (!me || !enemy || !maze) return { forward: false, backward: false, turnLeft: false, turnRight: false, turn: 0, shoot: false };
        mazeInfo(maze);

        const x = get(me, 'x'), y = get(me, 'y');
        const ex = get(enemy, 'x'), ey = get(enemy, 'y');
        const angle = get(me, 'angle');
        const vx = get(me, 'vx'), vy = get(me, 'vy');
        const speed = get(me, 'speed', Math.hypot(vx, vy));
        const omega = get(me, 'omega');
        const evx = get(enemy, 'vx'), evy = get(enemy, 'vy');
        const now = get(state, 'time', get(state, 'elapsed'));
        const dist = (ax, ay, bx, by) => helpers.dist(ax, ay, bx, by);
        const norm = helpers.normalizeAngle;
        const diff = helpers.angleDiff;

        // Lead prediction includes likely braking/turning by damping enemy velocity over flight.
        const dx = ex - x, dy = ey - y;
        const range = Math.hypot(dx, dy);
        const flight = range / 380;
        const damping = Math.exp(-0.12 * flight);
        const tx = ex + evx * flight * damping;
        const ty = ey + evy * flight * damping;

        let aim = Math.atan2(ty - y, tx - x);
        let bestScore = -1e9;
        let bankAim = aim;
        const tryRay = (a, bank) => {
          const ray = helpers.traceRay(maze, x, y, a, { maxDist: 1500, maxBounces: bank ? 2 : 0, bulletRadius: 3.5 });
          let closest = Infinity, traveled = 0;
          const segs = ray?.segments || [];
          for (const s of segs) {
            const x1 = get(s, 'x1', get(s, 'startX', get(s, 'x')));
            const y1 = get(s, 'y1', get(s, 'startY', get(s, 'y')));
            const x2 = get(s, 'x2', get(s, 'endX'));
            const y2 = get(s, 'y2', get(s, 'endY'));
            const sx = x2 - x1, sy = y2 - y1, l2 = sx * sx + sy * sy;
            if (!(l2 > 0)) continue;
            const u = clamp(((tx - x1) * sx + (ty - y1) * sy) / l2, 0, 1);
            closest = Math.min(closest, dist(x1 + u * sx, y1 + u * sy, tx, ty));
            traveled += Math.sqrt(l2);
          }
          const bounces = get(ray, 'bounces');
          // A returning own round is unsafe after its initial grace period.
          let selfRisk = false;
          for (const s of segs) {
            const x1 = get(s, 'x1', get(s, 'startX', get(s, 'x')));
            const y1 = get(s, 'y1', get(s, 'startY', get(s, 'y')));
            const x2 = get(s, 'x2', get(s, 'endX'));
            const y2 = get(s, 'y2', get(s, 'endY'));
            if (dist(x2, y2, x, y) < 20 && (traveled > 46 || bounces > 0)) selfRisk = true;
          }
          const score = 100 - closest - bounces * 9 - Math.abs(traveled - range) * 0.012 - (selfRisk ? 1000 : 0);
          if (score > bestScore) { bestScore = score; bankAim = a; }
        };
        tryRay(aim, false);
        // Test a small angular fan for useful reflected bank shots.
        for (let i = -5; i <= 5; i++) tryRay(aim + i * 0.055, true);
        if (bestScore > 48) aim = bankAim;

        const bullets = Array.isArray(state.bullets) ? state.bullets :
          (Array.isArray(state.enemyBullets) ? state.enemyBullets : []);
        // Short-horizon candidate rollout: turn/accelerate choices are scored against bullet
        // closest approach, while retaining forward pressure toward the enemy.
        let bestMove = null, bestMoveScore = -Infinity;
        const choices = [-1, 0, 1];
        for (const turnCmd of choices) {
          for (const drive of [-1, 0, 1]) {
            let px = x, py = y, a = angle, sp = speed, om = omega, risk = 0;
            const dt = 1 / 60;
            for (let k = 1; k <= 15; k++) {
              const targetOm = turnCmd * 3.4;
              om += clamp(targetOm - om, -24 * dt, 24 * dt);
              a = norm(a + om * dt);
              const targetSp = drive > 0 ? 145 : drive < 0 ? -100 : 0;
              const rate = (!targetSp || sp * targetSp < 0) ? 540 : 450;
              sp += clamp(targetSp - sp, -rate * dt, rate * dt);
              px += Math.cos(a) * sp * dt;
              py += Math.sin(a) * sp * dt;
              if (k % 3 === 0) {
                const t = k * dt;
                for (let j = 0; j < bullets.length; j++) {
                  const b = bullets[j];
                  if (!b || b.owner === 'self' || b.owner === state.self?.id) continue;
                  const bx = get(b, 'x'), by = get(b, 'y');
                  const [bvx, bvy] = bulletVelocity(b);
                  const separation = dist(px, py, bx + bvx * t, by + bvy * t);
                  if (separation < 38) risk += (38 - separation) * (1 + (k / 15));
                }
              }
            }
            const goal = dist(px, py, tx, ty);
            const facing = Math.abs(diff(a, Math.atan2(ty - py, tx - px)));
            const score = -risk * 3 - goal * 0.035 - facing * 2 + drive * 0.25;
            if (score > bestMoveScore) { bestMoveScore = score; bestMove = { turnCmd, drive }; }
          }
        }

        // Use a maze waypoint when direct pursuit is obstructed.
        let gx = tx, gy = ty;
        if (!helpers.hasLineOfSight(maze, x, y, tx, ty)) {
          const path = helpers.findMazePath(maze, x, y, tx, ty);
          if (Array.isArray(path) && path.length) {
            const p = path[Math.min(1, path.length - 1)];
            gx = get(p, 'x', tx); gy = get(p, 'y', ty);
          }
        }
        const moveAngle = Math.atan2(gy - y, gx - x);
        const headingError = diff(angle, moveAngle);
        const dodgeTurn = bestMove?.turnCmd || 0;
        let turn = Math.abs(headingError) > 0.2 ? clamp(headingError * 1.5, -1, 1) : dodgeTurn;
        if (bestMove && bestMove.turnCmd && bullets.length) turn = dodgeTurn;

        const forward = bestMove ? bestMove.drive > 0 : true;
        const backward = bestMove ? bestMove.drive < 0 : false;
        const aimError = diff(angle, aim);
        const lineClear = helpers.hasLineOfSight(maze, x, y, tx, ty);
        const active = Array.isArray(state.ownBullets) ? state.ownBullets.length :
          bullets.reduce((n, b) => n + (b && (b.owner === 'self' || b.owner === state.self?.id) ? 1 : 0), 0);
        const cooldown = get(me, 'shootCooldown', get(state, 'shootCooldown'));
        const shoot = Math.abs(aimError) < 0.18 && active < 8 && cooldown <= 0 &&
          bestScore > 30 && (lineClear || bestScore > 48);

        return {
          forward,
          backward,
          turnLeft: turn < -0.12,
          turnRight: turn > 0.12,
          turn,
          shoot
        };
      }
    };
  }
};