const labelHeight = 22;
const tankClearance = 16;

function overlaps(a, b) {
  return a.x < b.x + b.w + 3 && a.x + a.w + 3 > b.x &&
    a.y < b.y + b.h + 3 && a.y + a.h + 3 > b.y;
}

export function drawTankLabels(ctx, tanks, board) {
  const occupied = tanks.map(({ x, y }) => ({
    x: x - tankClearance, y: y - tankClearance,
    w: tankClearance * 2, h: tankClearance * 2,
  }));
  ctx.save();
  ctx.font = '750 16px system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.lineWidth = 1;

  for (const { x, y, name, color } of tanks) {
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
      const candidate = {
        x: Math.max(board.x + 4, Math.min(x + dx - w / 2, board.x + board.w - w - 4)),
        y: Math.max(board.y + 4, Math.min(y + dy - h / 2, board.y + board.h - h - 4)),
        w, h,
      };
      const count = occupied.filter(box => overlaps(box, candidate)).length;
      if (count < leastOverlap) {
        placement = candidate;
        leastOverlap = count;
        if (!count) break;
      }
    }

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
    occupied.push(placement);
  }
  ctx.restore();
}
