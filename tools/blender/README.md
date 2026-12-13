# Blender workspace for the F/A-18 model

Blender 5.3 (`brew install --cask blender`, CLI at `/opt/homebrew/bin/blender`). Rebuild everything:

    node tools/blender/export_obj.ts blender/f18.obj          # procedural jet, gear down at static compression (--gear-up, --clean)
    /usr/bin/python3 tools/blender/prep_refs.py blender/refs   # loft-sheet side/plan/front views as transparent PNGs
    blender -b -P tools/blender/build_scene.py -- blender      # -> blender/f18_workspace.blend
    blender -b blender/f18_workspace.blend -P tools/blender/render_views.py         # side/top/front/3q -> blender/renders
    blender -b blender/f18_workspace.blend -P tools/blender/mesh_report.py -- --json blender/mesh_report.json

Frame (same as every fit tool): X = s metres aft of the radome tip, Y = right, Z = up from WL 93.
FS = X/0.0254 + 61.3. Blender Front view (numpad 1) = the sheet's side view, Top (7) = plan, Ctrl+3 = looking aft.

Collections: `F18 model` (one object per animated part, origin on its hinge, `hinge_axis` custom property),
`Loft sheet refs` (MDC LS 74-0171 ink in red, unselectable, placed between each ortho camera and the jet),
`Loft sections` (the 45 traced sheet sections as red curves, custom props FS and s).
The front view's WL datum is about 3 cm uncertain (its ground line is 211 px below WL 100, against 207 in the side view).

## The master (source of truth since 2026-12-06)

`blender/f18_master.blend` is the jet; the sim loads its export `public/aircraft/f18.jet` (`Aircraft.load`, falls
back to the procedural `buildF18` if the file is missing; `?procedural` in the URL forces the procedural jet).
Rebuild and validate in one go (about 5 min):

    sh tools/blender/skin/build.sh

Pipeline (`tools/blender/skin/`): procedural dump → `composite_prep.py` (sheet section SDFs: inlet circle from the
front view, centre |y| 0.862 z −0.106 r 0.330, lip 3 cm, closed by the splitter face; splitter plates from the ink)
→ `composite.py` (one closed skin by signed-distance compositing at 7 mm: loft, sheet nacelles, duct, splitter,
inboard wing root stub with a fillet, right half mirrored) → `fair.py` (thin-plate fairing, symmetry gate) →
`master.py` (OpenVDB adaptive re-mesh at 8 mm: manifold by construction, ~125k tris; pit cut; custom normals from
the dense skin; mesh split along the lip line and engine face so paint / intake / dark change along clean curves;
inboard wing mesh trimmed at |y| 1.45 where the skin's stub takes over) → `export_jet.py`.

Gates that stop the build (`--python-exit-code 1`, `pipefail`): skin symmetry (p99.9 < 2 cm), no edge > 25 cm,
no non-manifold edges. Validation it prints:
- `overlay.py` + `overlay_stats.py`: orthographic renders at the loft sheet's exact scale with its ink in red
  (`blender/build/ov_*.png`), and per region the outline-to-ink distance (median / p90 / % more than 2 cm off).
- `sheetdev.py`: RMS distance of the skin to the 45 traced loft sections.
- `node tools/audit.ts --jet public/aircraft/f18.jet`: seams, ripples, creases, stowed-gear leaks on the export.

Known open items: the LEX knife edge is scalloped (voxelization of an edge thinner than 2 voxels; needs feature-line
snapping); the procedural main gear stows ~10 cm below the sheet's nacelle bottom (jack cylinders out of the skin
with the gear up); a hairline where the trimmed wing meets the stub at |y| 1.45.

## Photo validation and review renders (2026-12-06)

`build.sh` now ends with shaded review renders in `blender/build/views/`: each reference photo beside the model
from its fitted camera (`sheet_photos.png`), ortho top/bottom/side/front, and junction close-ups (spine end,
fin root, gear bays, tails). Look at these stepped back for contour defects (ledges, troughs, wrinkles,
z-fighting, parts through the skin) - outline stats and section RMS did not catch any of the ones below.

- `tools/photomatch/photomatch.py <photo>.json` fits a camera to a photo (keypoints, then silhouette IoU) and
  writes `blender/build/photo/<name>_cam.json` + an outline overlay. Configs live beside the photos in
  `blender/refs/photos/` (keypoint names: see `kp_model()`). Ground photos use the sim's settled WOW stance.
- `tools/photomatch/planform.py` back-projects a fitted photo's silhouette onto a plane (used for the stab).
- `tools/photomatch/render_views.py` / `sheet.py`: the review renders and sheets.
- `tools/photomatch/stage_views.py <skin.npz>`: render a skin stage from the close-up cameras, to find which
  stage makes a defect.

Fixed from the first review: FS 544 sheet section dropped (misread, deck 25-30 cm low); the composite's LEX cap
no longer slices the body where the loft has no LEX underside (it dug a V trench beside the spine); sheet ->
tube hand-over moved to s 12.50-12.80 (the tube is only fitted from s 12.60); loft deck keys s 11.8-12.06 raised
to the sheet; doors and speedbrake re-seated onto the new skin, well liners removed (no bay openings); gear
parts collapsed in the pose while the gear is fully up; stab TE from the underside photo.

## Fine detail (2026-12-09)

`src/aircraft/details.ts` holds the small parts from the reference photos: antennas, probes, louvred vents,
heat-exchanger grilles, scoops, drain masts, formation lights, flap/aileron actuator fairings, fold-hinge fairings,
static dischargers, the tail position lights; the segmented F404 nozzles (12 flaps over 12 seals as plates with
real wall thickness and a sawtooth lip, divergent liner, flameholder ring, spray bars, tail cone); and the gear
hardware (tyres with grooved tread and bulged sidewalls, rims with flange, dish, bolt circle and brake housing,
collars, hydraulic lines, torque links that fold with the oleo stroke, I-section side braces, launch bar plate).
Skin-mounted pieces are placed on the procedural sections (`onSkin`); `master.py` then moves every airframe piece
under 1 m whose foot is within 5 cm of the old shells rigidly by the skin's displacement there ("re-seated" in
the build log). Materials added: rim 18, formation 19, metal 20, nozzleIn 21 (shaded in aircraft.wgsl).
Torque links use link kind "fold" with `qPart` (the upper pivot rides on the leg; pose.ts).

## Panel map and weathering (2026-12-10)

Panel divisions are no longer a regular station grid in the shader. `src/aircraft/panels.ts` draws a 4096² atlas
at load (canvas, offline): three orthographic projections of the rest-pose skin (top and bottom in (s, |y|), side
in (s, z)) holding seam grooves (R), fastener heads (G) and panel tone (B). `aircraft.wgsl` samples it tri-planar
by the rest normal (`panelAt`): seams darken, tilt the shading normal into a groove (bevel from a blurred copy, so it
fades with distance through the mips), carry a dirt wash aft, and doors / touch-ups get their own tone and gloss.
Layout is from the photos (radome bulkhead FS 127 = s 1.67, nacelle-top engine-bay doors and the fresh-paint
panel from top_clean, nose avionics doors, underside access doors, wing spar/rib fastener rows).

Authoring loop (registered to the atlas pixel for pixel):

    blender -b --factory-startup -P tools/panels/ortho.py -- public/aircraft/f18.jet blender/build/panels 0.5
    /usr/bin/python3 tools/panels/grid.py blender/build/panels 0.5        # flips into atlas orientation + 0.5 m grid
    # in the browser: (await import('/src/aircraft/panels.ts')).panelLevels()[0] -> POST /__save?name=panel_atlas.png
    /usr/bin/python3 tools/panels/overlay.py blender/build/panels renders/panel_atlas.png 0.5   # ov_top/bottom/side.png

Weathering in `paint()`: sun-faded upper surfaces, the two tan streaks on the nacelle tops from the vent at s 12.48,
|y| 0.60 (top_clean fitted camera), fluid stains under the nacelles, gun-gas grime on the nose top, lighter radome
with an off-white rain-erosion tip cap (s < 0.45). Close-up review views: `sim.jetSheet(tag, ["d_aft_top",
"d_nose_side", "d_radome", "d_fin", "d_wing_top", "d_nacelle_side"])`; display stills: `sim.still(name, view)`.
