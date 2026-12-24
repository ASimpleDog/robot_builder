// The robot between the nodes of the grid that the site build bakes (tools/build_site.py): the scene that the
// homepage draws and the MuJoCo model that it simulates. No part of this file needs a browser.

// a scene stored as its difference from the first one (static_site._delta)
export const open = (base, d) => {
  const sc = { ...base };
  for (const [k, v] of Object.entries(d)) sc[k] = 'all' in v ? v.all : base[k].map((x, i) => (i in v.at ? v.at[i] : x));
  return sc;
};

// a + (b - a) k for every number of two values of the same structure; a quaternion is made unit length again
export function mix(a, b, k, key) {
  if (typeof a === 'number') return a + (b - a) * k;
  if (Array.isArray(a)) {
    const out = a.map((x, i) => mix(x, b[i], k));
    if (key === 'quat') { const n = Math.hypot(...out) || 1; return out.map((x) => x / n); }
    return out;
  }
  if (a && typeof a === 'object') { const out = {}; for (const key2 of Object.keys(a)) out[key2] = mix(a[key2], b[key2], k, key2); return out; }
  return a;
}

// the interval of `values` that holds v, and where v lies in it from 0 to 1
export function node(values, v) {
  let i = 0;
  while (i < values.length - 2 && v > values[i + 1]) i++;
  return [i, Math.min(1, Math.max(0, (v - values[i]) / (values[i + 1] - values[i])))];
}

// the four nodes around (x, y) on the grid xs by ys, stored row by row, each with its share
export function corners(xs, ys, x, y) {
  const [i, u] = node(xs, x), [j, v] = node(ys, y), n = xs.length;
  return [[j * n + i, (1 - u) * (1 - v)], [j * n + i + 1, u * (1 - v)], [(j + 1) * n + i, (1 - u) * v], [(j + 1) * n + i + 1, u * v]];
}

// The MJCF for a slider position. `pack` is one entry of build_site.hero_models: the text of the first model cut
// at the numbers that change over the grid (`parts`), and those numbers for each node (`nodes`).
export function modelXml(pack, shares) {
  const out = [pack.parts[0]];
  for (let t = 0; t < pack.parts.length - 1; t++) {
    let value = 0;
    for (const [at, share] of shares) value += share * pack.nodes[at][t];
    out.push(String(+value.toPrecision(9)), pack.parts[t + 1]);
  }
  return out.join('');
}
