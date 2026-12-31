// Drawing and camera clearance use the same piecewise surface as the snow solver.
function piece(c, x) {
  let p = c.pieces[0];
  for (let i = 1; i < c.pieces.length && x >= c.pieces[i][0]; ++i) p = c.pieces[i];
  return p;
}

export function grade(c, x) {
  const p = piece(c, x);
  return p[2] + (x - p[0]) * p[3];
}

export function profile(c, x) {
  const p = piece(c, x);
  const dx = x - p[0];
  return p[1] + dx * (p[2] + 0.5 * dx * p[3]);
}

export function height(c, x, y) {
  const z = profile(c, x);
  if (c.pipe) {
    const p = c.pipe;
    const s = Math.abs(y) - p.half_flat - 0.05 * Math.max(0, x - p.exit) ** 2;
    if (s <= 0) return z;
    if (s >= Math.sqrt(p.height * (2 * p.radius - p.height))) return z + p.height;
    return z + p.radius - Math.sqrt(p.radius ** 2 - s * s);
  }
  const [h, length, width, onset] = c.bumps;
  if (h === 0 || x <= onset) return z;
  const s = Math.sin((Math.PI * (x - onset)) / length);
  return z + h * s * s * (0.58 + 0.42 * Math.cos((2 * Math.PI * y) / width - 0.5 * Math.PI * s));
}

export function margin(c, x) {
  if (c.name === "big-air") return 8 + Math.min(23, Math.max(0, x - 22) * 0.64);
  if (c.pipe) return 10 + Math.min(28, Math.max(0, x - c.pipe.exit) * 0.84);
  return c.width / 2;
}
