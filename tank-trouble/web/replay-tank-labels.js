const labelHeight = 22;
const tankClearance = 16;
const labelGap = 3;
const labelFrames = new WeakMap();

function fit(x, y, w, h, board) {
  return {
    x: Math.max(board.x + 4, Math.min(x, board.x + board.w - w - 4)),
    y: Math.max(board.y + 4, Math.min(y, board.y + board.h - h - 4)),
    w, h,
  };
}

function overlaps(a, b) {
  return a.x < b.x + b.w + labelGap && a.x + a.w + labelGap > b.x &&
    a.y < b.y + b.h + labelGap && a.y + a.h + labelGap > b.y;
}

function keepLabelsReadable(placement, drawn, board, target) {
  const blockers = drawn.filter(box => overlaps(box, placement));
  if (!blockers.length) return placement;

  const { x, y, w, h } = placement;
  const nearby = blockers.flatMap(box => [box.y - h - labelGap, box.y + box.h + labelGap])
    .map(top => fit(x, top, w, h, board))
    .sort((a, b) => Math.abs(a.y - y) - Math.abs(b.y - y));
  nearby.push(target);
  return nearby.find(candidate => drawn.every(other => !overlaps(candidate, other))) ?? placement;
}

export function drawTankLabels(ctx, tanks, board, replay, index) {
  const previous = labelFrames.get(ctx.canvas);
  const elapsed = (index - (previous?.index ?? index)) / replay.fps;
  const continuous = previous?.replay === replay && elapsed >= 0 && elapsed < 0.2;
  const blend = continuous ? 1 - Math.exp(-elapsed / 0.055) : 1;
  const offsetsBySlot = new Map();
  const occupied = tanks.map(({ x, y }) => ({
    x: x - tankClearance, y: y - tankClearance,
    w: tankClearance * 2, h: tankClearance * 2,
  }));
  const drawn = [];
  ctx.save();
  ctx.font = '750 16px system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.lineWidth = 1;

  for (const { x, y, name, color, slot } of tanks) {
    const w = Math.ceil(ctx.measureText(name).width) + 14;
    const h = labelHeight;
    const sideDistance = w / 2 + 21;
    const offsets = [
      [0, -31], [0, 31], [-sideDistance, 0], [sideDistance, 0],
      [-w / 2, -37], [w / 2, -37], [-w / 2, 37], [w / 2, 37],
      [0, -56], [0, 56], [-sideDistance, -56], [sideDistance, 56],
    ];

    let placement;
    let leastOverlap = Infinity;
    for (const [dx, dy] of offsets) {
      const candidate = fit(x + dx - w / 2, y + dy - h / 2, w, h, board);
      const count = occupied.filter(box => overlaps(box, candidate)).length;
      if (count < leastOverlap) {
        placement = candidate;
        leastOverlap = count;
        if (!count) break;
      }
    }

    occupied.push(placement);
    const prior = continuous ? previous.offsets.get(slot) : null;
    if (prior) {
      const startX = x + prior.x;
      const startY = y + prior.y;
      const eased = fit(startX + (placement.x - startX) * blend, startY + (placement.y - startY) * blend, w, h, board);
      placement = keepLabelsReadable(eased, drawn, board, placement);
    }
    drawn.push(placement);
    offsetsBySlot.set(slot, { x: placement.x - x, y: placement.y - y });
    const anchorX = Math.max(placement.x, Math.min(x, placement.x + w));
    const anchorY = Math.max(placement.y, Math.min(y, placement.y + h));
    if (Math.hypot(anchorX - x, anchorY - y) > tankClearance) {
      const theta = Math.atan2(anchorY - y, anchorX - x);
      ctx.beginPath();
      ctx.moveTo(x + Math.cos(theta) * tankClearance, y + Math.sin(theta) * tankClearance);
      ctx.lineTo(anchorX, anchorY);
      ctx.strokeStyle = color;
      ctx.stroke();
    }
    ctx.fillStyle = '#08131ff2';
    ctx.strokeStyle = color;
    ctx.beginPath();
    ctx.roundRect(placement.x, placement.y, w, h, 4);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = '#f4f8f9';
    ctx.fillText(name, placement.x + w / 2, placement.y + h / 2);
  }
  ctx.restore();
  labelFrames.set(ctx.canvas, { replay, index, offsets: offsetsBySlot });
}
