// Minimal Starter Bot Template (works on V1 Classic, V2 Inertia, and OOD/UniTank)
// Test immediately:
//   node run_arena.mjs --engine v1 --red ./bots/example_my_bot.js --green llm_v1_t3_c --games 10

export default {
  id: 'example_my_bot',
  name: 'Example Starter Bot',
  create() {
    return {
      decide(state, helpers) {
        const { self: s, enemy: e } = state;
        if (!s?.alive || !e?.alive) {
          return { forward: false, backward: false, turn: 0, shoot: false };
        }
        const dx = e.x - s.x;
        const dy = e.y - s.y;
        const dist = Math.hypot(dx, dy);
        const targetAng = Math.atan2(dy, dx);
        let diff = targetAng - s.angle;
        while (diff > Math.PI) diff -= Math.PI * 2;
        while (diff < -Math.PI) diff += Math.PI * 2;

        const turn = Math.max(-1, Math.min(1, diff * 4));
        const hasLos = helpers?.hasLineOfSight
          ? helpers.hasLineOfSight(state.maze, s.x, s.y, e.x, e.y)
          : Math.abs(diff) < 0.25;
        const shoot = hasLos && Math.abs(diff) < 0.14 && s.cooldown <= 0 && s.activeBullets < 3;
        const forward = dist > 110 && Math.abs(diff) < 1.1;
        return { forward, backward: false, turn, shoot };
      },
    };
  },
};
