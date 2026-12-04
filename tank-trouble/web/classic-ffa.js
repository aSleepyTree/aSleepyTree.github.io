import { localText } from './locale.js';
import { drawTankLabels } from './replay-tank-labels.js?v=2';

const colors = ['#d93829', '#18813d', '#2563eb', '#9333ea'];
const outlines = ['#a62216', '#13582a', '#1d4ed8', '#6b21a8'];


export function drawClassicFfa(canvas, replay, index) {
  const ctx = canvas.getContext('2d');
  const { maze, fps } = replay;
  const roster = localText(replay.rosterZh ?? replay.roster, replay.roster);
  const [tanks, bullets] = replay.frames[index];
  const remaining = tanks.filter(tank => tank[3]).length;
  const scale = Math.min(896 / maze.width, 554 / maze.height);
  const w = maze.width * scale;
  const h = maze.height * scale;
  const board = { x: (canvas.width - w) / 2, y: 98 + (554 - h) / 2, w, h };

  ctx.fillStyle = '#ffffff';
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  ctx.fillStyle = '#0f172a';
  ctx.font = '800 34px system-ui';
  ctx.fillText(localText('经典四车混战', 'CLASSIC FREE-FOR-ALL'), 32, 52);
  ctx.font = '650 16px system-ui';
  ctx.fillStyle = '#475569';
  ctx.fillText(localText('V1 经典  /  白底迷宫', 'V1 CLASSIC  /  FOUR TANKS'), 33, 78);
  ctx.textAlign = 'right';
  ctx.font = '750 22px system-ui';
  ctx.fillText(remaining === 1 ? localText(`${roster[replay.winner]} 获胜`, `${roster[replay.winner]} wins`) : localText(`剩余 ${remaining} 辆`, `${remaining} tanks left`), 928, 51);
  ctx.textAlign = 'left';

  ctx.save();
  ctx.translate(board.x, board.y);
  ctx.scale(scale, scale);
  ctx.fillStyle = '#ffffff';
  ctx.fillRect(0, 0, maze.width, maze.height);
  ctx.strokeStyle = '#e9eff5';
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let x = maze.cellSize; x < maze.width; x += maze.cellSize) {
    ctx.moveTo(x, 0);
    ctx.lineTo(x, maze.height);
  }
  for (let y = maze.cellSize; y < maze.height; y += maze.cellSize) {
    ctx.moveTo(0, y);
    ctx.lineTo(maze.width, y);
  }
  ctx.stroke();
  ctx.strokeStyle = '#1e293b';
  ctx.lineWidth = 5;
  ctx.lineCap = 'square';
  ctx.beginPath();
  for (const [x, y, x2, y2] of maze.walls) {
    ctx.moveTo(x, y);
    ctx.lineTo(x2, y2);
  }
  ctx.stroke();

  for (const [x, y, slot] of bullets) {
    ctx.fillStyle = colors[slot] ?? '#1e293b';
    ctx.beginPath();
    ctx.arc(x, y, 4, 0, Math.PI * 2);
    ctx.fill();
  }
  for (const [frame, slot, x, y] of replay.eliminations) {
    const age = index - frame;
    if (age < 0 || age > 18) continue;
    ctx.globalAlpha = 1 - age / 19;
    ctx.strokeStyle = colors[slot];
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.arc(x, y, 18 + age, 0, Math.PI * 2);
    ctx.stroke();
    ctx.globalAlpha = 1;
  }
  for (const [slot, [x, y, angle, alive]] of tanks.entries()) {
    if (!alive) continue;
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(angle);
    ctx.fillStyle = colors[slot];
    ctx.strokeStyle = outlines[slot];
    ctx.lineWidth = 2;
    ctx.fillRect(-13, -11, 26, 22);
    ctx.strokeRect(-13, -11, 26, 22);
    ctx.fillStyle = outlines[slot];
    ctx.fillRect(0, -3.5, 19, 7);
    ctx.beginPath();
    ctx.arc(0, 0, 6, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();
  }
  ctx.restore();

  const labels = tanks.flatMap(([x, y, , alive], slot) => alive ? [{
    slot, x: board.x + x * scale, y: board.y + y * scale, name: roster[slot], color: colors[slot],
  }] : []);
  drawTankLabels(ctx, labels, board, replay, index);

  ctx.font = '700 19px system-ui';
  for (const [slot, name] of roster.entries()) {
    const x = 32 + slot * 206;
    ctx.fillStyle = colors[slot];
    ctx.fillRect(x, 678, 10, 10);
    if (!tanks[slot][3]) ctx.fillStyle = '#64748b';
    ctx.fillText(name, x + 17, 690, 180);
    if (replay.authors?.[slot]) {
      ctx.save();
      ctx.font = '600 16px system-ui';
      ctx.fillStyle = '#475569';
      ctx.fillText(replay.authors[slot], x + 17, 712);
      ctx.restore();
    }
  }
  ctx.fillStyle = '#475569';
  ctx.textAlign = 'right';
  ctx.fillText(`${(index / fps).toFixed(1)}${localText(' 秒', ' s')}`, 928, 705);
  ctx.textAlign = 'left';
}
