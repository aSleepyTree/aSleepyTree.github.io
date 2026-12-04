// Classic Tank Trouble grid maze generator (spanning tree + loop openings).

export function generateMaze(rng, options = {}) {
  const cols = options.cols ?? rng.int(7, 10);
  const rows = options.rows ?? rng.int(5, 7);
  const cellSize = options.cellSize ?? 72;
  const wallThickness = options.wallThickness ?? 5;
  const extraOpenRatio = options.extraOpenRatio ?? 0.18;

  // Each cell stores walls: N, E, S, W (true = wall exists)
  const cells = Array.from({ length: rows }, () =>
    Array.from({ length: cols }, () => ({ N: true, E: true, S: true, W: true }))
  );
  const visited = Array.from({ length: rows }, () => Array(cols).fill(false));

  const dirs = [
    { key: 'N', opp: 'S', dc: 0, dr: -1 },
    { key: 'E', opp: 'W', dc: 1, dr: 0 },
    { key: 'S', opp: 'N', dc: 0, dr: 1 },
    { key: 'W', opp: 'E', dc: -1, dr: 0 },
  ];

  // Iterative randomized DFS backtracker
  const startC = rng.int(0, cols - 1);
  const startR = rng.int(0, rows - 1);
  const stack = [[startC, startR]];
  visited[startR][startC] = true;

  while (stack.length > 0) {
    const [c, r] = stack[stack.length - 1];
    const neighbors = [];
    for (const d of dirs) {
      const nc = c + d.dc;
      const nr = r + d.dr;
      if (nc >= 0 && nc < cols && nr >= 0 && nr < rows && !visited[nr][nc]) {
        neighbors.push({ nc, nr, d });
      }
    }
    if (neighbors.length === 0) {
      stack.pop();
      continue;
    }
    const pick = rng.choice(neighbors);
    cells[r][c][pick.d.key] = false;
    cells[pick.nr][pick.nc][pick.d.opp] = false;
    visited[pick.nr][pick.nc] = true;
    stack.push([pick.nc, pick.nr]);
  }

  // Open a fraction of internal walls to create classic Tank Trouble loops & flank paths
  const internalWalls = [];
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      if (c + 1 < cols && cells[r][c].E) internalWalls.push({ c, r, key: 'E', opp: 'W', nc: c + 1, nr: r });
      if (r + 1 < rows && cells[r][c].S) internalWalls.push({ c, r, key: 'S', opp: 'N', nc: c, nr: r + 1 });
    }
  }
  rng.shuffle(internalWalls);
  const toOpen = Math.floor(internalWalls.length * extraOpenRatio);
  for (let i = 0; i < toOpen; i++) {
    const w = internalWalls[i];
    cells[w.r][w.c][w.key] = false;
    cells[w.nr][w.nc][w.opp] = false;
  }

  // Build deduplicated wall segments (merged contiguous collinear segments for cleaner reflections)
  const walls = [];

  // Horizontal walls (r = 0..rows)
  for (let r = 0; r <= rows; r++) {
    let runStart = null;
    for (let c = 0; c < cols; c++) {
      const hasWall = r === 0 ? cells[0][c].N : r === rows ? cells[rows - 1][c].S : cells[r - 1][c].S;
      if (hasWall && runStart === null) runStart = c;
      if ((!hasWall || c === cols - 1) && runStart !== null) {
        const endC = hasWall ? c + 1 : c;
        walls.push({
          x1: runStart * cellSize,
          y1: r * cellSize,
          x2: endC * cellSize,
          y2: r * cellSize,
          orientation: 'H',
        });
        runStart = null;
      }
    }
  }

  // Vertical walls (c = 0..cols)
  for (let c = 0; c <= cols; c++) {
    let runStart = null;
    for (let r = 0; r < rows; r++) {
      const hasWall = c === 0 ? cells[r][0].W : c === cols ? cells[r][cols - 1].E : cells[r][c - 1].E;
      if (hasWall && runStart === null) runStart = r;
      if ((!hasWall || r === rows - 1) && runStart !== null) {
        const endR = hasWall ? r + 1 : r;
        walls.push({
          x1: c * cellSize,
          y1: runStart * cellSize,
          x2: c * cellSize,
          y2: endR * cellSize,
          orientation: 'V',
        });
        runStart = null;
      }
    }
  }

  return {
    cols,
    rows,
    cellSize,
    wallThickness,
    width: cols * cellSize,
    height: rows * cellSize,
    cells,
    walls,
  };
}

export function cellCenter(maze, c, r) {
  return {
    x: (c + 0.5) * maze.cellSize,
    y: (r + 0.5) * maze.cellSize,
  };
}

export function worldToCell(maze, x, y) {
  return {
    c: Math.max(0, Math.min(maze.cols - 1, Math.floor(x / maze.cellSize))),
    r: Math.max(0, Math.min(maze.rows - 1, Math.floor(y / maze.cellSize))),
  };
}
