// Dump the procedural jet (geometry.ts buildF18, the sim's configuration) as a .jet file, losslessly: every
// vertex attribute, the parts (pivots/axes), gear links and the glass range. tools/blender/import_jet.py
// reads it into Blender; that import seeded the Blender master (blender/f18_master.blend).
// Usage: node tools/blender/dump_jet.ts [out.jet]      (default blender/procedural.jet)
import fs from "node:fs";
import { buildF18, BAYS, CAN_SILL, CAN_W, MAT, UVK } from "../../src/aircraft/geometry.ts";
import { encodeJet } from "../../src/aircraft/jetfile.ts";
import { CG_STATION, CG_Z } from "../../src/sim/f18.ts";

const out = process.argv[2] ?? "blender/procedural.jet";
const m = buildF18({ aim9: true });
// the cockpit opening rule (geometry.ts package step), sampled, so the master can re-cut a rebuilt skin
const pit: number[][] = [];
for (let s = 4.0; s <= 5.74 + 1e-9; s += 0.01) pit.push([+s.toFixed(3), +CAN_W(s).toFixed(5), +CAN_SILL(s).toFixed(5)]);
fs.writeFileSync(out, encodeJet(m, { source: "procedural geometry.ts buildF18({aim9:true})", cg: [CG_STATION, CG_Z], pit, bays: BAYS, mat: MAT, uvk: UVK }));
console.log(`${out}: ${m.vertices.length / 14} verts, ${m.indices.length / 3} tris, ${m.parts.length} parts, glass from ${m.glassStart}`);
