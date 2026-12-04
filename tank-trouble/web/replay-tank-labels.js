const layouts = new WeakMap();
const offsetChoices = [-31, 31, -55, 55];
const labelHeight = 22;

function replayLayout(ctx, tanks, board, replay) {
  let byCanvas = layouts.get(replay);
  if (!byCanvas) layouts.set(replay, byCanvas = new WeakMap());
  if (byCanvas.has(ctx.canvas)) return byCanvas.get(ctx.canvas);

  const samples = replay.frames.filter((_, i) => i % Math.max(1, Math.floor(replay.fps / 15)) === 0);
  const tracks = tanks.map(({ slot, name }) => {
    const positions = samples.map(([frame]) => {
      const [x, y, , alive] = frame[slot];
      return alive ? { x: board.x + x * board.scale, y: board.y + y * board.scale } : null;
    });
    let margin = 90;
    for (const position of positions) {
      if (position) margin = Math.min(margin, position.x - 5, ctx.canvas.width - position.x - 5);
    }
    return { slot, positions, width: Math.min(ctx.measureText(name).width + 14, Math.max(62, 2 * margin)) };
  });

  const placed = [];
  for (const track of tracks) {
    let bestOffset = offsetChoices[0], bestCost = Infinity;
    for (const offset of offsetChoices) {
      let cost = Math.abs(offset) === 55 ? samples.length / 12 : 0;
      for (let i = 0; i < samples.length; i++) {
        const here = track.positions[i];
        if (!here) continue;
        for (const earlier of placed) {
          const there = earlier.positions[i];
          if (there && Math.abs(here.x - there.x) < (track.width + earlier.width) / 2 + 3 &&
              Math.abs(here.y + offset - there.y - earlier.offset) < labelHeight + 3) cost++;
        }
      }
      if (cost < bestCost) {
        bestCost = cost;
        bestOffset = offset;
      }
    }
    placed.push({ ...track, offset: bestOffset });
  }
  const result = new Map(placed.map(({ slot, width, offset }) => [slot, { width, offset }]));
  byCanvas.set(ctx.canvas, result);
  return result;
}

export function drawTankLabels(ctx, tanks, board, replay) {
  ctx.save();
  ctx.font = '750 16px system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.lineWidth = 1;
  const layout = replayLayout(ctx, tanks, board, replay);

  for (const { x, y, name, color, slot, alive } of tanks) {
    if (!alive) continue;
    const { width, offset } = layout.get(slot);
    const centerY = y + offset;
    const side = Math.sign(offset);
    const top = centerY - labelHeight / 2;
    ctx.strokeStyle = color;
    ctx.beginPath();
    ctx.moveTo(x, y + side * 15);
    ctx.lineTo(x, centerY - side * labelHeight / 2);
    ctx.stroke();
    ctx.fillStyle = '#08131ff2';
    ctx.beginPath();
    ctx.roundRect(x - width / 2, top, width, labelHeight, 4);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = '#f4f8f9';
    ctx.fillText(name, x, centerY, width - 12);
  }
  ctx.restore();
}
