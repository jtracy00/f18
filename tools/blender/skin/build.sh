#!/bin/sh
# Full rebuild of the Blender master and the sim's jet, ending in the validation overlays.
#   sh tools/blender/skin/build.sh            (outputs: blender/build/*, blender/f18_master.blend, public/aircraft/f18.jet)
# Steps: procedural dump -> sheet section SDFs -> composite skin -> fair -> master .blend -> .jet -> overlays.
# Look at blender/build/ov_*.png before shipping: red = loft sheet ink, grey = the model.
set -e -o pipefail
cd "$(dirname "$0")/../../.."
B=blender/build; mkdir -p $B
BL="${BLENDER:-blender} --python-exit-code 1"
node tools/blender/dump_jet.ts blender/procedural.jet
node tools/blender/export_obj.ts blender/rest/f18.obj --rest >/dev/null
/usr/bin/python3 tools/blender/skin/composite_prep.py $B/comp.npz | grep -E "splitter|fair s" || true
# Skin (2026-12-12, "OML pipeline"; tools/blender/skin/OML.md): outer mold line -> one smoothing pass over the
# whole body -> intake face / duct / splitter / nozzle cavity cut in -> fair. The wing runs straight into the body
# (no skin stub, WING_STUB=1.0). SKIN_PIPELINE=composite gives the old stub-and-fillet composite back.
if [ "${SKIN_PIPELINE:-oml}" = oml ]; then
  COMP_OML=1 $BL -b -P tools/blender/skin/composite.py -- blender/rest/f18.obj $B/comp.npz $B/oml.npz 2>&1 | grep -E "window surface|Error|assert"
  OML_EDITS=${OML_EDITS:-blender/oml_edits.json} $BL -b -P tools/blender/skin/oml_smooth.py -- $B/oml.npz $B/comp.npz $B/oml_s.npz $B/oml_s.vdb 2>&1 | grep -E "smoothed|contour edits|Error|assert"
  # the same OML with no nacelle ahead of the intake face, smoothed over s 7.6-9.6 only: the trim pass blends to it
  # ahead of the face (never clamp the smoothed skin against the raw loft: that intersection is ragged)
  COMP_OML=1 COMP_NAC_FROM=9.30 $BL -b -P tools/blender/skin/composite.py -- blender/rest/f18.obj $B/comp.npz $B/oml_fwd.npz 2>&1 | grep -E "window surface|Error|assert"
  OML_SRANGE=7.6,9.6 OML_EDITS=${OML_EDITS:-blender/oml_edits.json} $BL -b -P tools/blender/skin/oml_smooth.py -- $B/oml_fwd.npz $B/comp.npz $B/oml_fwd_s.npz $B/oml_fwd_s.vdb 2>&1 | grep -E "smoothed|Error|assert"
  [ -f $B/skin.npz ] && cp $B/skin.npz $B/skin_prev.npz
  COMP_TRIM=$B/oml_s.vdb COMP_TRIM_FWD=$B/oml_fwd_s.vdb $BL -b -P tools/blender/skin/composite.py -- blender/rest/f18.obj $B/comp.npz $B/skin.npz 2>&1 | grep -E "window surface|Error|assert"
  # the jaggedness gate (SKILL.md section 5): no region may score worse than the previous live skin
  [ -f $B/skin_prev.npz ] && /usr/bin/python3 tools/blender/skin/rough.py $B/skin_prev.npz $B/skin.npz | sed -n 1,10p
  export WING_STUB=1.0
else
  $BL -b -P tools/blender/skin/composite.py -- blender/rest/f18.obj $B/comp.npz $B/skin.npz 2>&1 | grep -E "window surface|wing shell|wing stub|LEX crest|Error|assert"
fi
# fairing: curvature-variation energy, features detected at ~4 cm (2026-12-12; tools/cage/README.md). Set
# FAIR_MODE=thinplate FAIR_EDGE_SMOOTH=4 and drop the 0.60 0.06 args to get the old behaviour back.
FAIR_MODE=${FAIR_MODE:-variation} FAIR_EDGE_SMOOTH=${FAIR_EDGE_SMOOTH:-40} FAIR_SIGMA=${FAIR_SIGMA:-0.25} \
  /usr/bin/python3 tools/blender/skin/fair.py $B/skin.npz $B/skin_f.npz 0.60 0.06 | tail -2
$BL -b -P tools/blender/skin/master.py -- blender/procedural.jet $B/skin_f.npz $B/comp.npz blender/f18_master.blend 2>&1 | grep -E "airframe|inboard|stub|pit|winding|adaptive|edges|normals|cuts|crest|crease|attrib|reseated|saved|bay|Error|assert"
$BL -b blender/f18_master.blend -P tools/blender/export_jet.py 2>&1 | grep -E "jet:|WARNING"
# validation against the reference drawings and photos (skipped when they are not present, e.g. a fresh clone:
# see README.md, "References")
if [ -f blender/refs/refs.json ]; then
  $BL -b blender/f18_master.blend -P tools/blender/overlay.py -- "$PWD/$B/ov" 2>&1 | grep overlay
  /usr/bin/python3 tools/blender/overlay_stats.py $B/ov
else echo "overlays skipped: blender/refs/ not present"; fi
if [ -f tools/refs/loft_sections.json ]; then /usr/bin/python3 tools/blender/skin/sheetdev.py $B/skin_f.npz | tail -2
else echo "loft RMS skipped: tools/refs/loft_sections.json not present"; fi
# shaded review renders (look at them stepped back: crevices, ledges, wrinkles, z-fighting, parts through the skin):
# each reference photo beside the model from its fitted camera, ortho top/bottom/side/front, junction close-ups
if [ -d blender/refs/photos ] && [ -d tools/photomatch ]; then
  node tools/photomatch/pose_jet.ts $B/photo/flight_n.bin --state flight --normals >/dev/null
  node tools/photomatch/pose_jet.ts $B/photo/ground_n.bin --state ground --normals >/dev/null
  $BL -b --factory-startup -P tools/photomatch/render_views.py -- $B/views 2>&1 | grep -c wrote | sed 's/^/review renders: /'
  /usr/bin/python3 tools/photomatch/sheet.py $B/views
else echo "photo review renders skipped: blender/refs/photos not present"; fi
