# The OML skin pipeline (2026-12-12)

The fused body (fuselage, LEX, canopy hump, intakes, nacelles, aft body) is built as **one outer mold line** and
smoothed **once, as a whole**, then the openings are cut in. Lumps and dimples cannot survive it, because nothing is
fused after the smoothing and no region is treated specially.

```
composite.py  COMP_OML=1   ->  oml.npz      outer mold line: loft + LEX + nacelles, ghost nacelle carried ahead of the
                                            intake face; no duct, lip, splitter, nozzle cavity or wing stub
oml_smooth.py              ->  oml_s.vdb    signed distance field low-passed along s (sigma(s), longer under z 0),
                                            gentle in-section blur behind the LEX; contour edits (oml_edits.json)
composite.py  COMP_OML=1 COMP_NAC_FROM=9.30
              + oml_smooth.py OML_SRANGE=7.6,9.6  ->  oml_fwd_s.vdb   the same OML with NO nacelle ahead of s 9.30,
                                            smoothed over s 7.6-9.6 only (~2 min)
composite.py  COMP_TRIM=… COMP_TRIM_FWD=…  ->  skin.npz   ahead of the intake face: blend to oml_fwd_s (both fields
                                            capped ±3 cm, smoothstep over 5 cm of t = s - face): flat face, 3 cm
                                            rounded lip edge, recess above the lip as a shift of t; splitter plate
                                            blurred along s and in-section, joined with k 0.05; duct cut (smax)
rough.py                                    jaggedness gate: prints live-vs-new counts per region
fair.py                    ->  skin_f.npz   voxel-scale fairing (curvature variation), as before
master.py  WING_STUB=1.0                    wing runs into the body: a clean intersection, no fillet stub
```

`sh tools/blender/skin/build.sh` runs it (default). `SKIN_PIPELINE=composite` brings back the old stub-and-fillet
composite. The pre-change state is in `blender/backup/pre_cage_2026-12-12/` (see RESTORE.md there).

## Why it works

- A section changes over metres on a real aircraft; every defect we chased (wing-root dimple rows, fin-root pits,
  nacelle-underside grooves, the spine-end band) was shorter than ~50 cm along s. A Gaussian along s of the distance
  field removes exactly those and moves the true contours by sigma^2/(2R): about 1 mm on the 5-10 m lengthwise radii
  of the centre body.
- Inside a section nothing is blurred where there are thin plates (LEX blade, splitter): a blur of sigma removes a
  plate thinner than ~2 sigma. Behind the LEX and in the lower body a 2.5 / 5 cm in-section blur calms crosswise
  wobbles.
- The cuts (intake face, duct, splitter, nozzles) are real sharp features, so they come after the smoothing.

## The cut-stage contract (read before touching the intake, lip, plate, recess, nozzles)

The trim pass is never smoothed afterwards, so it may only use smooth operations (skill section 3a):
1. **remove the ghost by blending two smoothed fields** (`COMP_TRIM_FWD`): never `max`/`min` against the raw loft
   `L`. The 2026-12-12 clamp `smax(f, min(L, -C))` made the ragged S rim ahead of the splitter and the jagged LEX
   underside; it is gone. A recess or set-back is a smooth shift of the blend coordinate t;
2. **cut openings with smooth cutters** (duct from the smoothed D outline, `smax` k 2-3.5 cm);
3. **added parts are smooth themselves** (splitter: Gaussian along s with SP_SIG 6 cm, in-section SP_SIG_IN 1.5 cm,
   carried aft to SP_END 9.30 so its end is buried in the body, joined with k 0.05).
Knobs: `FACE_CAP` (0.03, lip edge radius), `FACE_BAND` (0.05), `REC_DEP` (0.10, recess depth). If a defect makes you
reach for a different k or step size, the operator is wrong: stop and replace it.

## The gate (every build; printed by oml_alt.sh and build.sh)

`/usr/bin/python3 tools/blender/skin/rough.py blender/build/skin.npz blender/cage/skin_<tag>.npz` counts jagged
vertices (normal > 12° off its 3-ring mean) per region (inlet, lex_edge, wing_root, fin_root, underside,
nose_canopy) and per 0.5 m of s. Adopt only if **no region rises and the worked region falls**. Region not covered
by a `stage_views.py` camera? Add one and render the live skin there **before** changing anything. Defects in the
region you work on are yours, whatever their origin.

## Knobs (environment variables of oml_smooth.py)

| Variable | Default | Meaning |
|---|---|---|
| `OML_SIGMA` | `0:0.005,1.2:0.01,2.6:0.05,8.4:0.06,9.4:0.16,14.6:0.16,15.2:0.02,16.4:0.02` | sigma (m) along s, upper body (s:sigma pairs, linear between) |
| `OML_SIGMA_LO` | `…9.1:0.06,9.9:0.40,14.1:0.40,14.7:0.16,15.2:0.02…` | sigma along s below z 0 (blended over z ±0.10) |
| `OML_SIGMA_IN` | 0.025 | in-section sigma aft of s 11.4 (whole section) |
| `OML_SIGMA_IN_LOW` | 0.05 | in-section sigma below z 0.2, s 9.25-15.0 |
| `OML_EDITS` | `blender/oml_edits.json` | contour edits, below |

## Contour edits: matching photos without sculpting

When a photo-matched render shows a contour in the wrong place, add an entry to `blender/oml_edits.json`:

```json
[{"name": "nacelle bottom 2 cm fuller", "s": [10.2, 12.4], "ramp": 0.5, "yz": [0.8, -0.5], "r": 0.25, "d": 0.02}]
```

Over s 10.2-12.4 (raised-cosine ramps 0.5 m each side), within 25 cm of (|y| 0.8, z -0.5) in the section, the skin
moves out by 2 cm (negative `d` moves it in). Mirrored automatically. Keep them broad (r ≥ 0.1 m, ramp ≥ 0.3 m); name
each with the photo it answers. Rerun build.sh, compare the same photo-matched view.

## Session runbook (start here in a new session)

State as of 2026-12-13: live jet = OML s6 smoothing + D intake mouth (v16/v17 prep) + the 2026-12-13 trim rework
(two-field blend at the face, smooth splitter; "b6" in blender/cage/pv). `blender/oml_edits.json` is empty. Restore
points: `blender/backup/pre_blend_2026-12-13/` (v17, before the rework), `pre_lip_2026-12-12/`, `pre_inlet_2026-12-12/`,
`pre_cage_2026-12-12/` (each has RESTORE.md).

0. **Read the cut-stage contract and the gate above, and SKILL.md sections 3a and 5.** Both regressions so far broke
   one of them.
1. **Look first.** Open the latest review images:
   - `renders/review_2026-12-12b/`: sim stills v16_*, v15-vs-v16 sheets (main views; inlet/fin/decals);
   - `renders/review_2026-12-12/`: the previous round (v15);
   - `blender/build/views/` (Blender review renders);
   - `blender/build/views/sheet_photos.png` (photo-matched).
2. **Classify what the user points at.**
   - *Fairness defect* (lump, dimple, pit, crease, jagged edge): find the stage that makes it.
     `blender -b --factory-startup -P tools/photomatch/stage_views.py -- <stage.npz> blender/cage/pv <tag>` on
     `blender/cage/oml.npz` (raw OML), `oml_<tag>.npz` (smoothed), `skin_<tag>.npz` (trimmed), `skin_<tag>_f.npz` (faired).
     Slice it with `tools/loft/meshslice.py` (stack sections along s). Fix it **globally**: the sigma tables, the trim
     rule, or the source. Never with a zone hack.
   - *Contour mismatch with a photo* (too full, too thin, wrong height): add a broad entry to `blender/oml_edits.json`.
3. **Build an experiment:** `sh tools/blender/skin/oml_alt.sh <tag>` (about 15-25 min; one at a time).
   Trim-only change (composite.py TRIM code, composite_prep): `REUSE=lip4 sh tools/blender/skin/oml_alt.sh <tag>` reuses
   the smoothed grid and skips 10 min; `REFWD=1` rebuilds the no-nacelle grid (needed after OML or edits changes).
   For a quicker loop, run only the trim + `stage_views.py` + `rough.py` steps of that script by hand. Compare:
   `/usr/bin/python3 tools/cage/pairs.py blender/cage/pv blender/cage/cmp_<tag>.png s6 <tag> --views=v_fin_root,v_gear_bays,v_bottom,v_spine_end,photo_top_3q,photo_under_clean`
   (Blender renders; raw_<tag>_* are the dense skins).
4. **Adopt** if it wins: `sh tools/blender/skin/build.sh` (live; also refreshes overlays, loft RMS and audit).
   Watch:
   - the jaggedness gate table build.sh prints (live 2026-12-13 v19: inlet 510, lex_edge 342, wing_root 8, fin_root 0,
     underside 0, nose_canopy 0; total 3218);
   - loft RMS (`sheetdev`), currently 18.1 mm;
   - the audit (`node tools/audit.ts --jet public/aircraft/f18.jet --gear 1 --skip-float`; v19: seams 404, ripples 1941, creases 919);
   - overlay far%.
5. **Capture in the sim** (the user judges the sim, not Blender). Start the preview server `flightsim` (port 5173,
   .claude/launch.json) and open `http://localhost:5173/?world=knhk&fly=air&trees=0`; never `pit=0`. Then run in
   the page:
   ```js
   await new Promise(r=>setTimeout(r,6000));
   window.dispatchEvent(new KeyboardEvent('keydown',{code:'KeyP',key:'p'}));
   const f=sim.flight, T='v20', out=[];   // next tag; last round's stills are v19_* (v18c_* = v18, same cameras)
   f.jet.surf.gear=0;
   out.push(await sim.still(T+'_air_top34_front',{yaw:-Math.PI+0.55,pitch:0.95,dist:24,fov:40},1500));
   out.push(await sim.still(T+'_fin_root',{yaw:-1.0,pitch:0.45,dist:7,fov:40,fwd:-2.6,up:0.2},1500));
   out.push(await sim.still(T+'_root_top',{yaw:-1.35,pitch:0.75,dist:7,fov:40,fwd:-1.0},1500));
   out.push(await sim.still(T+'_under_root',{yaw:-1.2,pitch:-0.6,dist:8,fov:40,fwd:-1.0},1500));
   f.jet.surf.gear=1;
   out.push(await sim.still(T+'_bay_main',{yaw:-1.9,pitch:-0.35,dist:7,fov:40,fwd:-1.6,up:-1.0},1500));
   out.push(await sim.still(T+'_gear_main_q',{yaw:-2.4,pitch:-0.15,dist:10,fov:30,fwd:-1.6,up:-1.2},1500));
   f.jet.surf.gear=0.35;
   out.push(await sim.still(T+'_gear_retract',{yaw:-1.9,pitch:-0.35,dist:7,fov:40,fwd:-1.6,up:-1.0},1500));
   f.jet.surf.gear=0;
   // inlet close-ups (always, after any intake change)
   const I={i34:{yaw:-2.5,pitch:-0.15,dist:5,fov:40,fwd:0.8,up:-0.4,right:1.0},
     i34c:{yaw:-2.3,pitch:-0.05,dist:2.6,fov:40,fwd:0.8,up:-0.3,right:1.0},
     ifront:{yaw:Math.PI,pitch:-0.02,dist:4,fov:40,fwd:1.0,up:-0.4,right:1.0},
     iside:{yaw:-1.57,pitch:-0.05,dist:3.5,fov:40,fwd:0.6,up:-0.3,right:1.0},
     inlet_low:{yaw:-2.7,pitch:-0.35,dist:9,fov:40,fwd:1.5,up:-0.4,right:0.6},
     lip_close:{yaw:2.3,pitch:-0.05,dist:3.2,fov:40,fwd:1.1,up:-0.15,right:-1.0}};
   for (const k in I) out.push(await sim.still(T+'_'+k, I[k], 1500));
   out.join(' ')
   ```
   For an exact before/after, capture the previous jet with the same script first: copy the restore point's f18.jet
   into public/aircraft/, reload, capture as `<old>b`, copy the new jet back (cmp it), reload, capture.
   Stills land in `renders/`. Make the sheet:
   `/usr/bin/python3 tools/cage/pairs.py renders renders/review_<date>_sim.png v15 v16 --views=air_top34_front,fin_root,root_top,under_root,bay_main,gear_main_q,gear_retract`.
   More orbit views: `JET_VIEWS` in `src/world_main.ts` (`sim.jetSheet(tag)` makes one labelled grid). Reload the page
   after a new jet is copied in.
6. **Send the user the before/after images every round**, and log the round in JET_REFINEMENTS.md.

Open items:
- a mottled band on the LEX top near the wing leading-edge root in the sim lip_close view (in v17 and v18 alike; the
  jaggedness gate does not flag it: check whether it is paint/AO texture or the shoulder above);
- LEX outer crest s 3.5-7 (~100 gate hits, a 1.3 cm bevel at 7 mm voxels) and the splitter-top/LEX joint at s 8.5
  (~90): small, not seen in the sim; next candidates if the gate is to go lower;
- the crisp V groove behind each lower intake lip; the nacelle-top/LEX junction just aft of the lip (re-check: both
  may be gone with the 2026-12-13 rework);
- a dark spot mid-underside in the sim `under_root` view (also in v14: skin or door/bay part?);
- photo contour matching via `oml_edits.json` has not started.

### 2026-12-12 late: intake lip v2 (v17)
Baselines now: loft RMS 17.9 mm; audit seams 429 / ripples 1950 / creases 968. New review views `inlet_34`, `inlet_front`,
`inlet_top`, `inlet_low` (render_views.py, stage_views.py) — check them after any intake change. Open item: the diverter
channel mouth rim ahead of the splitter plate is ragged (pre-existing). Details in JET_REFINEMENTS.md.

### 2026-12-13: trim rework (v18) — what went wrong in v16/v17 and the fix
The v16/v17 round built the new intake lip, the recess above it, plate fillets and "rounding k" tweaks as hard CSG in
the trim pass, and kept the 2026-12-12 clamp of the smoothed skin against the raw loft. Result: a ragged S rim ahead
of the splitter, a jagged LEX underside, knife-edge/speckled lip rim, bumps where the plate met the lip. The trim
now follows the cut-stage contract above (two-field blend, capped fields, smooth plate carried aft to SP_END). Gate:
inlet 2598 -> 510, lex_edge 2022 -> 342, nothing up. Audit 414/1938/955, loft RMS 18.0 mm. Sim before/after:
`renders/review_2026-12-13/`.

### 2026-12-13 (later): over-wing shoulder, rudder height, nozzles and afterburner (v19)
- **Over-wing shoulder** ("the line on the body over the wing"): the LEX's outer edge ran on aft of the LEX-wing
  junction as a tight corner 5 cm above the wing (s 9.2-11.4). Fixed in oml_smooth.py, not with an edit: the in-section
  Gaussian (already used aft of s 11.4 at sigma 2.5 cm) now also runs over s 9.15-12.3 at `OML_SIGMA_SH` 6 cm
  (`OML_SH_S` 9.15:0, 9.45:1, 11.5:1, 12.3:0). Gate unchanged (3218), loft RMS 18.0 -> 18.1 mm, overlays unchanged.
  Sim A/B views `shoulder`, `shoulder_aft` (add them to the capture script):
  `shoulder:{yaw:-1.75,pitch:0.35,dist:5,fov:40,fwd:-0.6,up:0.3}`, `shoulder_aft:{yaw:-0.6,pitch:0.3,dist:6,fov:40,fwd:-0.8,up:0.3}`,
  `fin_side:{yaw:-1.57,pitch:0.08,dist:7,fov:40,fwd:-3.4,up:1.3}`, `fin_aft:{yaw:-0.45,pitch:0.15,dist:6,fov:40,fwd:-4.2,up:1.3}`.
- **Rudder / fin fairings** (geometry.ts, details.ts): rudder to 0.67 of the span (was 0.56), hinge 24% chord (was
  28%); fairings re-measured as fractions of the visible fin height: centres 0.91/0.82/0.76/0.705, all above the rudder.
- **Nozzles / afterburner** (f18.ts, details.ts, aircraft.wgsl): F404 schedule (idle ~0.83 open, MIL 0.05, AB opens
  with the burner to 1.0 at MAX), rate-limited actuators; throat opens x1.27 vs exit x1.40 (flexIn); plume sized from
  the exit radius, translucent cone + shock diamonds, min AB short/blue, MAX long/yellow-orange. Nozzle state sheet:
  `renders/review_2026-12-13b/sim_nozzle_states.png` (cameras in JET_REFINEMENTS.md).
- Restore point: `blender/backup/pre_fin_noz_2026-12-13/` (sources, v18 jet, master, skins; oml_smooth_v18.py is in
  `blender/backup/pre_blend_2026-12-13/`).
