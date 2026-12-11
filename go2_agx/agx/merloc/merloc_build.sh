#!/bin/bash
# Packs MERLoc assets for one map: the folder the Go2 supervisor looks for (~/odin_test/maps/merloc/<map>/manifest.json).
# Run where the references were built (sim / amax, Datamentors experiments/merloc-localization: build_refs.py +
# encode.py), then copy the folder to the AGX.
#   merloc_build.sh <refs folder> <out folder> [splat_to_map.json] [ref tag, default _1024]
# splat_to_map.json: {"splat_to_map": 4x4} from one drive with Odin1 relocalised (go2_align.py align, the camera track
# in the map instead of an SfM track). Without it the map frame IS the splat frame (identity): fine for an offline check,
# wrong on the robot unless the ONS2 map was made in the splat frame.
# References must be rendered at the height of the camera that feeds MERLoc (Odin1 RGB on the Go2: measure it).
# Env: PYTHON (needs numpy, default python3); LINK=1 symlinks instead of copying (an offline check on the same box).
set -euo pipefail
PY=${PYTHON:-python3}
REFS=$1; OUT=$2; S2M=${3:-}; TAG=${4:-_1024}
for f in poses.npz feats$TAG.h5 points3d$TAG.h5; do [ -f "$REFS/$f" ] || { echo "missing $REFS/$f"; exit 1; }; done
mkdir -p "$OUT"
put() { if [ "${LINK:-0}" = 1 ]; then ln -sfn "$(cd "$(dirname "$1")" && pwd)/$(basename "$1")" "$OUT/"; else cp "$1" "$OUT/"; fi; }
for f in poses.npz feats$TAG.h5 points3d$TAG.h5 global.h5; do [ -f "$REFS/$f" ] && put "$REFS/$f"; done
M='[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]'
[ -n "$S2M" ] && M=$($PY -c "import json,sys;print(json.dumps(json.load(open(sys.argv[1]))['splat_to_map']))" "$S2M")
$PY - "$OUT" "$M" "$TAG" "$REFS" <<'EOF'
import json, sys, numpy as np
out, M, tag, refs = sys.argv[1], json.loads(sys.argv[2]), sys.argv[3], sys.argv[4]
P = np.load(f"{out}/poses.npz")
json.dump({"splat_to_map": M, "ref_feats": f"feats{tag}.h5", "ref_points": f"points3d{tag}.h5",
           "references": int(len(P["names"])), "source": refs}, open(f"{out}/manifest.json", "w"), indent=1)
print(f"{out}: {len(P['names'])} references, manifest.json written")
EOF
du -shL "$OUT"
