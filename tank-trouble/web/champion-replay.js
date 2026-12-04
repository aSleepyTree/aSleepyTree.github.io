import { localText } from './locale.js';
import { drawTankLabels } from './replay-tank-labels.js?v=2';

const colors = { champion: '#7cf8ee', squad: '#ff8268', muted: '#a8bccc', ink: '#07121c' };
const board = { x: 68, y: 97, width: 824 };

function text(ctx, value, x, y, size, color, align = 'left', weight = 600, width = 960) {
  ctx.font = `${weight} ${size}px system-ui, sans-serif`;
  ctx.fillStyle = color;
  ctx.textAlign = align;
  ctx.textBaseline = 'middle';
  ctx.fillText(value, x, y, width);
}

function line(ctx, x, y, endX, endY, color, width) {
  ctx.beginPath();
  ctx.moveTo(x, y);
  ctx.lineTo(endX, endY);
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.stroke();
}

function ring(ctx, x, y, radius, color, width = 2) {
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, Math.PI * 2);
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.stroke();
}

function drawTank(ctx, [x, y, angle, alive], slot) {
  if (!alive) return;
  const color = slot === 0 ? colors.champion : colors.squad;
  if (!slot) ring(ctx, x, y, 21, color);

  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(angle);
  ctx.fillStyle = '#040a10';
  ctx.fillRect(-15, -12, 27, 6);
  ctx.fillRect(-15, 6, 27, 6);
  ctx.fillStyle = color;
  ctx.fillRect(-12, -8, 22, 16);
  ctx.fillRect(0, -2, 22, 4);
  ctx.strokeStyle = color;
  ctx.strokeRect(-14, -12, 25, 24);
  ctx.fillStyle = '#142637';
  ctx.fillRect(-3, -5, 10, 10);
  ctx.restore();

}

export function drawReplay(canvas, replay, frameIndex) {
  const ctx = canvas.getContext('2d');
  const { maze, fps } = replay;
  const [tanks, bullets] = replay.frames[frameIndex];
  const remaining = tanks.slice(1).filter(tank => tank[3]).length;
  const seconds = frameIndex / fps;
  const end = !tanks[0][3] || remaining === 0;
  const impact = replay.kills.findLast(([tick]) => tick <= frameIndex);
  const impactAge = impact ? frameIndex - impact[0] : Infinity;

  ctx.fillStyle = colors.ink;
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  const [champion, ...squad] = replay.roster;
  text(ctx, champion.name, 36, 38, 34, colors.champion, 'left', 850);
  text(ctx, champion.author, 36, 72, 18, colors.muted);
  text(ctx, localText(`1 打 ${replay.opponents}`, `1 v ${replay.opponents}`), 480, 43, 52, '#f4f8f9', 'center', 900);
  text(ctx, localText('围攻车队', 'ALL-STAR SQUAD'), 924, 38, 30, colors.squad, 'right', 850);
  text(ctx, localText(`剩余 ${remaining} / ${replay.opponents} 辆`, `${remaining} / ${replay.opponents} STILL IN PLAY`), 924, 76, 18, colors.muted, 'right');

  ctx.save();
  ctx.translate(board.x, board.y);
  const scale = board.width / maze.width;
  ctx.scale(scale, scale);
  ctx.fillStyle = '#0d1d2b';
  ctx.fillRect(0, 0, maze.width, maze.height);
  for (let x = 72; x < maze.width; x += 72) line(ctx, x, 0, x, maze.height, '#182d3d', 1);
  for (let y = 72; y < maze.height; y += 72) line(ctx, 0, y, maze.width, y, '#182d3d', 1);
  for (const wall of maze.walls) {
    line(ctx, ...wall, '#254052', 9);
    line(ctx, ...wall, '#7293a9', maze.wallThickness - 2);
  }

  ctx.save();
  ctx.beginPath();
  ctx.rect(0, 0, maze.width, maze.height);
  ctx.clip();
  for (const [x, y, vx, vy, championShot] of bullets) {
    const color = championShot ? colors.champion : colors.squad;
    line(ctx, x, y, x - 0.06 * vx, y - 0.06 * vy, color, 2);
    ring(ctx, x, y, 3, color, 3);
  }

  for (const [tick, slot, x, y] of replay.kills) {
    const age = frameIndex - tick;
    if (age < 0 || age >= 42) continue;
    const color = slot ? colors.squad : colors.champion;
    ctx.globalAlpha = 1 - age / 42;
    ring(ctx, x, y, 17 + age * 0.65, color, 3);
    line(ctx, x - 7, y - 7, x + 7, y + 7, color, 3);
    line(ctx, x - 7, y + 7, x + 7, y - 7, color, 3);
    ctx.globalAlpha = 1;
  }

  ctx.restore();
  tanks.forEach((tank, slot) => drawTank(ctx, tank, slot));
  ctx.restore();

  const labels = tanks.flatMap(([x, y, , alive], slot) => alive ? [{
    slot, x: board.x + x * scale, y: board.y + y * scale,
    name: replay.roster[slot].name, color: slot ? colors.squad : colors.champion,
  }] : []);
  drawTankLabels(ctx, labels, { x: board.x, y: board.y, w: board.width, h: maze.height * scale }, replay, frameIndex);

  for (const [index, bot] of squad.entries()) {
    const x = 36 + (index % 4) * 228;
    const y = 640 + Math.floor(index / 4) * 35;
    text(ctx, bot.name, x, y, 19, colors.squad, 'left', 720, 214);
    if (bot.author) text(ctx, bot.author, x, y + 18, 15, colors.muted);
  }

  const status = end
    ? (replay.won ? localText('冠军获胜', 'CHAMPION WINS') : localText('围攻方获胜', 'SQUAD WINS'))
    : impactAge < 42 ? localText(`${replay.roster[impact[1]].name} 被击毁`, `${replay.roster[impact[1]].name} down`) : localText('冠军对阵围攻车队', 'CHAMPION VS. SQUAD');
  const resultColor = end && replay.won ? colors.champion : end || impactAge < 42 ? colors.squad : colors.muted;
  text(ctx, status, 36, 708, 21, resultColor, 'left', 800, 400);
  text(ctx, `${seconds.toFixed(1)}${localText(' 秒', ' s')}`, 480, 708, 21, colors.muted, 'center');
  text(ctx, localText(`击毁 ${replay.opponents - remaining} / ${replay.opponents} 辆`, `${replay.opponents - remaining} / ${replay.opponents} ELIMINATED`), 924, 708, 21, '#f4f8f9', 'right', 800);
}
