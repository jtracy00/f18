// Headless whole-body audit of the procedural F/A-18 mesh. Finds what eyeballing renders keeps missing:
//   1. floating shells   - connected pieces not touching anything else (gap > 5 mm), per pose
//   2. stowed gear leaks - gear/door vertices outside the skin with the gear up
//   3. seams             - coincident vertices whose normals disagree (hard shading lines on smooth paint)
//   4. ripples           - paint vertices whose normal bends against its neighbours' (contour lines / banding)
//   5. creases           - sharp dihedral edges on smooth paint
// Usage: node tools/audit.ts [--jet public/aircraft/f18.jet] [--gear 1|0|both] [--top N] [--json out.json] [--skip-float]
//   --skip-float drops check 1 (the slow one, ~2 min) for quick leak/seam passes.
// Output positions are model frame: s aft of the nose tip, y right, z up (metres).
import { readFileSync, writeFileSync } from "node:fs";
import { decodeJet } from "../src/aircraft/jetfile.ts";
import { buildF18, MAT, STRIDE, type JetMesh } from "../src/aircraft/geometry.ts";
import { partMatrices, xform } from "../src/aircraft/pose.ts";
import { CG_STATION, CG_Z } from "../src/sim/f18.ts";

const arg = (k: string, d: string) => { const i = process.argv.indexOf(k); return i > 0 ? process.argv[i + 1] : d; };
const TOP = Number(arg("--top", "12"));
const SKIP_FLOAT = process.argv.includes("--skip-float");
// pieces that are meant to sit apart from the airframe skin: the pilot sits in the cockpit tub (a separate
// model), and the refuelling probe stows inside the nose behind its door
const EXPECTED_FLOAT = /^\d+ piece\(s\) \[(airframe\/pit, airframe\/helmet|probe\/paint, probe\/strut)\]/;
const gears = arg("--gear", "both") === "both" ? [1, 0] : [Number(arg("--gear", "1"))];
const MATN = Object.fromEntries(Object.entries(MAT).map(([k, v]) => [v, k]));
const model = (p: number[]) => [CG_STATION - p[0], p[1], CG_Z - p[2]];
const f2 = (p: number[]) => `(${p.map((v) => v.toFixed(2)).join(", ")})`;

function pose(m: JetMesh, gear: number) {
  const id: Record<string, number> = {};
  m.parts.forEach((p, k) => (id[p.name] = k));
  const surf = { stabL: 0, stabR: 0, ailL: 0, ailR: 0, rudL: 0, rudR: 0, lef: 0, tef: 0, speedbrake: 0, gear, hook: 0,
    canopy: 0, fold: 0, probe: 0, launchBar: 0, strut: [0, 0, 0], wheelSpin: [0, 0, 0], steer: 0, nozzle: [0.6, 0.6], ab: [0, 0], rpm: [0.6, 0.6] };
  const W = partMatrices(m, id, surf as any);
  const n = m.vertices.length / STRIDE, P = new Float64Array(n * 3), N = new Float64Array(n * 3);
  for (let k = 0; k < n; k++) {
    const o = k * STRIDE, w = W[m.vertices[o + 8]];
    const p = xform(w, [m.vertices[o], m.vertices[o + 1], m.vertices[o + 2]]);
    const q = xform(w, [m.vertices[o] + m.vertices[o + 3], m.vertices[o + 1] + m.vertices[o + 4], m.vertices[o + 2] + m.vertices[o + 5]]);
    P.set(model(p), k * 3);
    const mp = model(p), mq = model(q), d = [mq[0] - mp[0], mq[1] - mp[1], mq[2] - mp[2]], l = Math.hypot(...d) || 1;
    N.set(d.map((x) => x / l), k * 3);
  }
  return { P, N, id };
}

// ---------------------------------------------------------------- geometry helpers
type V = [number, number, number];
const sub = (a: V, b: V): V => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const dot = (a: V, b: V) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a: V, b: V): V => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
function closestOnTri(p: V, a: V, b: V, c: V): V {   // Ericson, Real-Time Collision Detection 5.1.5
  const ab = sub(b, a), ac = sub(c, a), ap = sub(p, a);
  const d1 = dot(ab, ap), d2 = dot(ac, ap); if (d1 <= 0 && d2 <= 0) return a;
  const bp = sub(p, b), d3 = dot(ab, bp), d4 = dot(ac, bp); if (d3 >= 0 && d4 <= d3) return b;
  const vc = d1 * d4 - d3 * d2; if (vc <= 0 && d1 >= 0 && d3 <= 0) { const v = d1 / (d1 - d3); return [a[0] + ab[0] * v, a[1] + ab[1] * v, a[2] + ab[2] * v]; }
  const cp = sub(p, c), d5 = dot(ab, cp), d6 = dot(ac, cp); if (d6 >= 0 && d5 <= d6) return c;
  const vb = d5 * d2 - d1 * d6; if (vb <= 0 && d2 >= 0 && d6 <= 0) { const w = d2 / (d2 - d6); return [a[0] + ac[0] * w, a[1] + ac[1] * w, a[2] + ac[2] * w]; }
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) { const w = (d4 - d3) / ((d4 - d3) + (d5 - d6)); return [b[0] + (c[0] - b[0]) * w, b[1] + (c[1] - b[1]) * w, b[2] + (c[2] - b[2]) * w]; }
  const den = 1 / (va + vb + vc), v = vb * den, w = vc * den;
  return [a[0] + ab[0] * v + ac[0] * w, a[1] + ab[1] * v + ac[1] * w, a[2] + ab[2] * v + ac[2] * w];
}

function audit(m: JetMesh, gear: number) {
  const { P, N } = pose(m, gear);
  const I = m.indices, nT = I.length / 3, nV = P.length / 3;
  const pt = (k: number): V => [P[k * 3], P[k * 3 + 1], P[k * 3 + 2]];
  const partOf = (k: number) => m.vertices[k * STRIDE + 8], matOf = (k: number) => m.vertices[k * STRIDE + 9];
  const pname = (k: number) => m.parts[partOf(k)].name;

  // weld coincident vertices (0.5 mm) -> union-find shells over triangles
  const key = (k: number) => `${Math.round(P[k * 3] * 2000)},${Math.round(P[k * 3 + 1] * 2000)},${Math.round(P[k * 3 + 2] * 2000)}`;
  const weld = new Map<string, number[]>();
  for (let k = 0; k < nV; k++) { const s = key(k); const l = weld.get(s); if (l) l.push(k); else weld.set(s, [k]); }
  const par = new Int32Array(nV).map((_, k) => k);
  const find = (x: number): number => { while (par[x] !== x) { par[x] = par[par[x]]; x = par[x]; } return x; };
  const uni = (a: number, b: number) => { a = find(a); b = find(b); if (a !== b) par[a] = b; };
  for (const l of weld.values()) for (let j = 1; j < l.length; j++) uni(l[0], l[j]);
  for (let t = 0; t < nT; t++) { uni(I[t * 3], I[t * 3 + 1]); uni(I[t * 3], I[t * 3 + 2]); }
  const shellOfTri = new Int32Array(nT);
  const shells = new Map<number, { tris: number[]; verts: Set<number> }>();
  for (let t = 0; t < nT; t++) {
    const r = find(I[t * 3]); shellOfTri[t] = r;
    let s = shells.get(r); if (!s) shells.set(r, (s = { tris: [], verts: new Set() }));
    s.tris.push(t); for (let c = 0; c < 3; c++) s.verts.add(I[t * 3 + c]);
  }

  // triangle grid for distance queries
  const CELL = 0.15, grid = new Map<string, number[]>();
  const ck = (x: number, y: number, z: number) => `${x},${y},${z}`;
  for (let t = 0; t < nT; t++) {
    const a = pt(I[t * 3]), b = pt(I[t * 3 + 1]), c = pt(I[t * 3 + 2]);
    const lo = [0, 1, 2].map((i) => Math.floor(Math.min(a[i], b[i], c[i]) / CELL)), hi = [0, 1, 2].map((i) => Math.floor(Math.max(a[i], b[i], c[i]) / CELL));
    for (let x = lo[0]; x <= hi[0]; x++) for (let y = lo[1]; y <= hi[1]; y++) for (let z = lo[2]; z <= hi[2]; z++) {
      const g = ck(x, y, z); const l = grid.get(g); if (l) l.push(t); else grid.set(g, [t]);
    }
  }
  /** distance from p to the nearest triangle not in shell `skip` (searches +-1 cell: capped at ~CELL) */
  const nearOther = (p: V, skip: number) => {
    let best = Infinity, who = -1;
    const c = p.map((v) => Math.floor(v / CELL));
    for (let x = -1; x <= 1; x++) for (let y = -1; y <= 1; y++) for (let z = -1; z <= 1; z++) {
      for (const t of grid.get(ck(c[0] + x, c[1] + y, c[2] + z)) ?? []) {
        if (shellOfTri[t] === skip) continue;
        const q = closestOnTri(p, pt(I[t * 3]), pt(I[t * 3 + 1]), pt(I[t * 3 + 2]));
        const d = Math.hypot(...sub(p, q)); if (d < best) { best = d; who = t; }
      }
    }
    return [best, who] as const;
  };

  // 1. floating: every piece must connect to the airframe skin through a chain of touching pieces (< 5 mm).
  // (Checking only "touches something" let a whole gear leg + brace + door cluster hang in the air together.)
  const floating: string[] = [];
  const touch = new Map<number, Set<number>>();
  const link = (a: number, b: number) => { for (const [x, y] of [[a, b], [b, a]]) { let t = touch.get(x); if (!t) touch.set(x, (t = new Set())); t.add(y); } };
  const roots = new Set<number>();
  for (const [r, s] of SKIP_FLOAT ? [] : shells) {
    const v0 = I[s.tris[0] * 3];
    if (s.tris.length > 20000 || (partOf(v0) === 0 && matOf(v0) === MAT.paint && s.tris.length > 2000)) { roots.add(r); continue; }
    const c0 = new Set<string>();
    for (const t of s.tris) {
      const a = pt(I[t * 3]), b = pt(I[t * 3 + 1]), c = pt(I[t * 3 + 2]);
      const e = Math.max(Math.hypot(...sub(b, a)), Math.hypot(...sub(c, a)), Math.hypot(...sub(c, b))), st = Math.min(30, Math.ceil(e / 0.01));
      for (let i = 0; i <= st; i++) for (let j = 0; j <= st - i; j++) {
        const u = i / st, v = j / st, w = 1 - u - v;
        const p: V = [a[0] * w + b[0] * u + c[0] * v, a[1] * w + b[1] * u + c[1] * v, a[2] * w + b[2] * u + c[2] * v];
        const cc = p.map((q) => Math.floor(q / CELL));
        for (let x = -1; x <= 1; x++) for (let y = -1; y <= 1; y++) for (let z = -1; z <= 1; z++) {
          for (const t2 of grid.get(ck(cc[0] + x, cc[1] + y, cc[2] + z)) ?? []) {
            const o = shellOfTri[t2]; if (o === r) continue;
            const key = `${o}`; if (c0.has(key)) continue;
            const q = closestOnTri(p, pt(I[t2 * 3]), pt(I[t2 * 3 + 1]), pt(I[t2 * 3 + 2]));
            if (Math.hypot(...sub(p, q)) < 0.005) { c0.add(key); link(r, o); }
          }
        }
      }
    }
  }
  const reached = new Set<number>(roots), queue = [...roots];
  while (queue.length) { const x = queue.pop()!; for (const y of touch.get(x) ?? []) if (!reached.has(y)) { reached.add(y); queue.push(y); } }
  // group the unreached shells into their own touching clusters and name them
  const seen = new Set<number>();
  for (const [r] of SKIP_FLOAT ? [] : shells) {
    if (reached.has(r) || seen.has(r)) continue;
    const cl: number[] = [], q = [r]; seen.add(r);
    while (q.length) { const x = q.pop()!; cl.push(x); for (const y of touch.get(x) ?? []) if (!seen.has(y)) { seen.add(y); q.push(y); } }
    const names = new Map<string, number>(); let lo: V = [1e9, 1e9, 1e9], hi: V = [-1e9, -1e9, -1e9];
    for (const x of cl) for (const t of shells.get(x)!.tris) {
      const v = I[t * 3], nm = `${pname(v)}/${MATN[matOf(v)]}`; names.set(nm, (names.get(nm) ?? 0) + 1);
      const p = pt(v); lo = lo.map((q, i) => Math.min(q, p[i])) as V; hi = hi.map((q, i) => Math.max(q, p[i])) as V;
    }
    floating.push(`${cl.length} piece(s) [${[...names.keys()].join(", ")}] spanning ${f2(lo)}..${f2(hi)}`);
  }

  // 2. gear-up leaks: gear/door vertices not enclosed by the skin (vertical ray hits skin above and below)
  const leaks = new Map<string, { n: number; worst: number; at: V }>();
  if (gear === 0) {
    const skinTris: number[] = [];
    for (let t = 0; t < nT; t++) { const v = I[t * 3]; if (partOf(v) === 0 && matOf(v) === MAT.paint) skinTris.push(t); }
    const C2 = 0.1;
    // ray columns along z (index by s,y) and along y (index by s,z)
    const mk = (u: number, v: number) => {
      const col = new Map<string, number[]>();
      for (const t of skinTris) {
        const q = [pt(I[t * 3]), pt(I[t * 3 + 1]), pt(I[t * 3 + 2])];
        for (let x = Math.floor(Math.min(...q.map((p) => p[u])) / C2); x <= Math.floor(Math.max(...q.map((p) => p[u])) / C2); x++)
          for (let y = Math.floor(Math.min(...q.map((p) => p[v])) / C2); y <= Math.floor(Math.max(...q.map((p) => p[v])) / C2); y++) {
            const g = `${x},${y}`; const l = col.get(g); if (l) l.push(t); else col.set(g, [t]);
          }
      }
      return (p: V, w: number) => {
        const out: number[] = [];
        for (const t of col.get(`${Math.floor(p[u] / C2)},${Math.floor(p[v] / C2)}`) ?? []) {
          const a = pt(I[t * 3]), b = pt(I[t * 3 + 1]), c = pt(I[t * 3 + 2]);
          const d = (b[v] - c[v]) * (a[u] - c[u]) + (c[u] - b[u]) * (a[v] - c[v]); if (Math.abs(d) < 1e-12) continue;
          const l1 = ((b[v] - c[v]) * (p[u] - c[u]) + (c[u] - b[u]) * (p[v] - c[v])) / d, l2 = ((c[v] - a[v]) * (p[u] - c[u]) + (a[u] - c[u]) * (p[v] - c[v])) / d, l3 = 1 - l1 - l2;
          if (l1 >= 0 && l2 >= 0 && l3 >= 0) out.push(l1 * a[w] + l2 * b[w] + l3 * c[w]);
        }
        return out;
      };
    };
    const zRay = mk(0, 1), yRay = mk(0, 2);
    const gearish = /Leg|Oleo|Wheel|Brace|Jack|launchBar|Door/;
    for (let k = 0; k < nV; k++) {
      const nm = pname(k); let q = partOf(k), g = false;
      while (q >= 0 && !g) { g = gearish.test(m.parts[q].name); q = m.parts[q].parent; }
      if (!g || /Door/.test(nm)) continue;
      const p = pt(k), h = zRay(p, 2), hy = yRay(p, 1);
      const below = h.filter((z) => z < p[2]), above = h.filter((z) => z > p[2]);
      if (below.length && above.length) continue;
      // enclosed sideways (the cockpit opening leaves no skin above the nose bay)
      if (hy.some((y) => y < p[1]) && hy.some((y) => y > p[1]) && below.length) continue;
      const out = below.length ? p[2] - Math.max(...below) : above.length ? Math.min(...above) - p[2] : 1;
      const e = leaks.get(nm) ?? { n: 0, worst: 0, at: p };
      e.n++; if (out > e.worst) { e.worst = out; e.at = p; } if (process.env.LEAKV) console.log("leak", nm, MATN[matOf(k)], f2(model([m.vertices[k * STRIDE], m.vertices[k * STRIDE + 1], m.vertices[k * STRIDE + 2]])), (out * 100).toFixed(1));
      leaks.set(nm, e);
    }
  }

  // 3. seams + 4. ripples + 5. creases on smooth paint (airframe + control surfaces)
  const smooth = (k: number) => matOf(k) === MAT.paint || matOf(k) === MAT.radome;
  const seams: { a: number; at: V; parts: string }[] = [];
  for (const l of weld.values()) {
    const v = l.filter(smooth); if (v.length < 2) continue;
    let worst = 0;
    for (let i = 0; i < v.length; i++) for (let j = i + 1; j < v.length; j++) {
      if (partOf(v[i]) !== partOf(v[j])) continue;
      const c = N[v[i] * 3] * N[v[j] * 3] + N[v[i] * 3 + 1] * N[v[j] * 3 + 1] + N[v[i] * 3 + 2] * N[v[j] * 3 + 2];
      worst = Math.max(worst, Math.acos(Math.min(1, Math.max(-1, c))) * 180 / Math.PI);
    }
    if (worst > 8 && worst < 150) seams.push({ a: worst, at: pt(v[0]), parts: pname(v[0]) });
  }
  // adjacency through welded positions
  const wid = new Int32Array(nV); { let n = 0; for (const l of weld.values()) { for (const k of l) wid[k] = n; n++; } }
  const nbr = new Map<number, Set<number>>(), edgeTris = new Map<string, number[]>();
  const fn: V[] = [];
  for (let t = 0; t < nT; t++) {
    const a = I[t * 3], b = I[t * 3 + 1], c = I[t * 3 + 2];
    fn.push((() => { const n = cross(sub(pt(b), pt(a)), sub(pt(c), pt(a))); const l = Math.hypot(...n) || 1; return [n[0] / l, n[1] / l, n[2] / l] as V; })());
    if (!(smooth(a) && smooth(b) && smooth(c))) continue;
    for (const [x, y] of [[a, b], [b, c], [c, a]]) {
      for (const [p, q] of [[x, y], [y, x]]) { let s = nbr.get(p); if (!s) nbr.set(p, (s = new Set())); s.add(q); }
      const e = wid[x] < wid[y] ? `${wid[x]}_${wid[y]}` : `${wid[y]}_${wid[x]}`;
      const l = edgeTris.get(e); if (l) l.push(t); else edgeTris.set(e, [t]);
    }
  }
  const ripples: { a: number; at: V; part: string }[] = [];
  for (const [k, s] of nbr) {
    if (s.size < 3) continue;
    // neighbours' mean normal vs this normal: a smooth surface bends evenly, a ripple bends against both sides
    let mx = 0, my = 0, mz = 0;
    for (const q of s) { mx += N[q * 3]; my += N[q * 3 + 1]; mz += N[q * 3 + 2]; }
    const l = Math.hypot(mx, my, mz) || 1;
    const c = (N[k * 3] * mx + N[k * 3 + 1] * my + N[k * 3 + 2] * mz) / l;
    const a = Math.acos(Math.min(1, c)) * 180 / Math.PI;
    if (a > 1.5) ripples.push({ a, at: pt(k), part: pname(k) });
  }
  const creases: { a: number; at: V; part: string }[] = [];
  for (const [, ts] of edgeTris) {
    if (ts.length !== 2) continue;
    const a = Math.acos(Math.min(1, Math.max(-1, dot(fn[ts[0]], fn[ts[1]])))) * 180 / Math.PI;
    if (a > 25 && a < 150) { const v = I[ts[0] * 3]; creases.push({ a, at: pt(v), part: pname(v) }); }
  }
  // cluster by 25 cm cells so the report names regions, not thousands of vertices
  const cluster = <T extends { a: number; at: V }>(xs: T[], label: (x: T) => string) => {
    const c = new Map<string, { n: number; worst: T }>();
    for (const x of xs) {
      const g = `${label(x)}|${x.at.map((v) => Math.round(v / 0.25)).join(",")}`;
      const e = c.get(g); if (!e) c.set(g, { n: 1, worst: x }); else { e.n++; if (x.a > e.worst.a) e.worst = x; }
    }
    return [...c.values()].sort((p, q) => q.worst.a * Math.sqrt(q.n) - p.worst.a * Math.sqrt(p.n));
  };
  return { floating, leaks, seams: cluster(seams, (x) => x.parts), ripples: cluster(ripples, (x) => x.part), creases: cluster(creases, (x) => x.part), nT, nV };
}

const JET = arg("--jet", "");   // audit the Blender master's export instead of the procedural build
const m: JetMesh = JET ? (() => { const b = readFileSync(JET); return decodeJet(b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength)); })() : buildF18({ aim9: true });
console.log(`audit: ${JET || "procedural buildF18"}`);
const report: Record<string, unknown> = {};
for (const g of gears) {
  const r = audit(m, g);
  const tag = g ? "GEAR DOWN" : "GEAR UP";
  console.log(`\n==== ${tag}  (${r.nV} verts, ${r.nT} tris)`);
  const fl = r.floating.filter((s) => !EXPECTED_FLOAT.test(s));
  if (SKIP_FLOAT) console.log("-- floating shells: skipped");
  else { console.log(`-- floating shells (${fl.length}; ${r.floating.length - fl.length} expected: pilot, stowed probe)`); fl.slice(0, 40).forEach((s) => console.log("  " + s)); }
  if (!g) { console.log(`-- stowed gear outside the skin (${r.leaks.size} parts)`); for (const [k, e] of r.leaks) console.log(`  ${k}: ${e.n} verts, up to ${(e.worst * 100).toFixed(0)} cm out near ${f2(e.at)}`); }
  if (g) {
    console.log(`-- normal seams on paint (${r.seams.length} regions)`); r.seams.slice(0, TOP).forEach((c) => console.log(`  ${c.worst.parts} ${f2(c.worst.at)}: ${c.worst.a.toFixed(0)} deg x${c.n}`));
    console.log(`-- ripples (normal bends against its neighbours) (${r.ripples.length} regions)`); r.ripples.slice(0, TOP).forEach((c) => console.log(`  ${c.worst.part} ${f2(c.worst.at)}: ${c.worst.a.toFixed(1)} deg x${c.n}`));
    console.log(`-- sharp creases on paint (${r.creases.length} regions)`); r.creases.slice(0, TOP).forEach((c) => console.log(`  ${c.worst.part} ${f2(c.worst.at)}: ${c.worst.a.toFixed(0)} deg x${c.n}`));
  }
  report[tag] = { floating: r.floating, leaks: [...r.leaks], seams: r.seams, ripples: r.ripples, creases: r.creases };
}
const out = arg("--json", ""); if (out) writeFileSync(out, JSON.stringify(report, null, 1));
