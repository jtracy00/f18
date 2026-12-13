// Export the procedural F/A-18 to Wavefront OBJ for inspection/editing in Blender.
// Usage: node tools/blender/export_obj.ts [out.obj] [--clean] [--gear-up]
//   --rest: unposed (as authored). --clean: no AIM-9s/pylons. The gear is posed down at static strut compression (as the sim settles) unless --gear-up.
// Coordinates are the loft/model frame used by every fit tool: X = s metres aft of the radome tip,
// Y = metres right of centreline, Z = metres up from the nose waterline (WL 93). FS = s/0.0254 + 61.3.
// One OBJ object per animated part ("airframe" is the static skin); one material per MAT entry.
import { writeFileSync } from "node:fs";
import { buildF18, GEAR_EXT, MAT, STRIDE } from "../../src/aircraft/geometry.ts";
import { partMatrices, xform } from "../../src/aircraft/pose.ts";
import { CG_STATION, CG_Z } from "../../src/sim/f18.ts";

const out = process.argv.find((a, i) => i >= 2 && !a.startsWith("--")) ?? "blender/f18.obj";
const clean = process.argv.includes("--clean");
const m = buildF18(clean ? { aim9: false, pylons: false } : { aim9: true, pylons: true });
const I = m.indices, n = m.vertices.length / STRIDE;
// pose every part (same surface state as tools/audit.ts), then write the posed positions/normals
const id: Record<string, number> = {}; m.parts.forEach((p, k) => (id[p.name] = k));
const gear = process.argv.includes("--gear-up") ? 0 : 1;
const rest = process.argv.includes("--rest");   // unposed: the frame partMatrices() animates from (master export)
const surf = { stabL: 0, stabR: 0, ailL: 0, ailR: 0, rudL: 0, rudR: 0, lef: 0, tef: 0, speedbrake: 0, gear, hook: 0,
  canopy: 0, fold: 0, probe: 0, launchBar: 0, strut: gear ? [GEAR_EXT.nose, GEAR_EXT.main, GEAR_EXT.main] : [0, 0, 0],
  wheelSpin: [0, 0, 0], steer: 0, nozzle: [0.6, 0.6], ab: [0, 0], rpm: [0.6, 0.6] };
const W = rest ? m.parts.map(() => { const e = new Float64Array(16); e[0] = e[5] = e[10] = e[15] = 1; return e; }) : partMatrices(m, id, surf as any);
const V = Float32Array.from(m.vertices);
for (let k = 0; k < n; k++) {
  const o = k * STRIDE, w = W[Math.round(V[o + 8])];
  const p = xform(w, [V[o], V[o + 1], V[o + 2]]);
  const q = xform(w, [V[o] + V[o + 3], V[o + 1] + V[o + 4], V[o + 2] + V[o + 5]]);
  V.set(p, o); V.set([q[0] - p[0], q[1] - p[1], q[2] - p[2]], o + 3);
}
const matName = Object.fromEntries(Object.entries(MAT).map(([k, v]) => [v, k]));
const f = (x: number) => (Math.round(x * 1e5) / 1e5).toString();

const L: string[] = ["# procedural F/A-18C from src/aircraft/geometry.ts; X=s aft, Y=right, Z=up (m)", "mtllib f18.mtl"];
for (let k = 0; k < n; k++) {
  const o = k * STRIDE;
  L.push(`v ${f(CG_STATION - V[o])} ${f(V[o + 1])} ${f(CG_Z - V[o + 2])}`);
}
for (let k = 0; k < n; k++) {
  const o = k * STRIDE;
  L.push(`vn ${f(-V[o + 3])} ${f(V[o + 4])} ${f(-V[o + 5])}`);
}
for (let k = 0; k < n; k++) { const o = k * STRIDE; L.push(`vt ${f(V[o + 6])} ${f(V[o + 7])}`); }

// bucket triangles by part, then material; flag glass so it can be split out
const byPart = new Map<number, Map<string, number[]>>();
for (let t = 0; t < I.length; t += 3) {
  const a = I[t], o = a * STRIDE;
  const part = Math.round(V[o + 8]);
  let mat = matName[Math.round(V[o + 9])] ?? "paint";
  if (t >= m.glassStart && mat === "glass") mat = "glass";
  if (!byPart.has(part)) byPart.set(part, new Map());
  const pm = byPart.get(part)!;
  if (!pm.has(mat)) pm.set(mat, []);
  pm.get(mat)!.push(t);
}
// body frame (x fwd, y right, z down) -> model triangles keep winding since the map is a proper rotation
for (const [part, mats] of [...byPart].sort((a, b) => a[0] - b[0])) {
  L.push(`o ${m.parts[part]?.name ?? "part" + part}`);
  for (const [mat, tris] of mats) {
    L.push(`usemtl ${mat}`);
    for (const t of tris) {
      const [a, b, c] = [I[t] + 1, I[t + 1] + 1, I[t + 2] + 1];
      L.push(`f ${a}/${a}/${a} ${b}/${b}/${b} ${c}/${c}/${c}`);
    }
  }
}
writeFileSync(out, L.join("\n") + "\n");

const col: Record<string, string> = {
  paint: "0.55 0.58 0.60", glass: "0.3 0.4 0.45", dark: "0.08 0.08 0.08", nozzle: "0.35 0.3 0.28", radome: "0.5 0.53 0.55",
  tyre: "0.05 0.05 0.05", strut: "0.8 0.8 0.8", intake: "0.85 0.85 0.85", missile: "0.85 0.85 0.85", light: "1 0.9 0.3",
};
const mtl = Object.keys(MAT).map((k) => `newmtl ${k}\nKd ${col[k] ?? "0.5 0.5 0.5"}\n${k === "glass" ? "d 0.35\n" : ""}`);
writeFileSync(out.replace(/[^/]+$/, "f18.mtl"), mtl.join("\n"));
// pivots/axes for the movable parts, in the same frame, so a Blender script can set origins
// (posed like the vertices, so each origin lands on its hinge as exported)
const parts = m.parts.map((p, k) => {
  const pv = xform(W[k], p.pivot), ax = xform(W[k], [p.pivot[0] + p.axis[0], p.pivot[1] + p.axis[1], p.pivot[2] + p.axis[2]]);
  return { name: p.name, parent: p.parent < 0 ? null : m.parts[p.parent].name,
    pivot: [CG_STATION - pv[0], pv[1], CG_Z - pv[2]], axis: [-(ax[0] - pv[0]), ax[1] - pv[1], -(ax[2] - pv[2])] };
});
writeFileSync(out.replace(/[^/]+$/, "f18_parts.json"), JSON.stringify(parts, null, 1));
console.log(`wrote ${out}: ${n} verts, ${I.length / 3} tris, ${byPart.size} parts`);
