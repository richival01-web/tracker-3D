#!/usr/bin/env bash
# Official nuScenes tracking evaluation of one configuration on one split.
#
# Runs the pipeline once per scene of the split (headless), merges the
# tracks into results/<split>/<name>/results.json, runs
# nuscenes.eval.tracking.evaluate and prints the main metrics. The scenes
# come from the devkit's split definition, so scenes, export and evaluation
# always refer to the same split. Extra arguments go to the launch file.
#
# Inside the container, from the workspace root, after
# `source install/setup.bash`:
#
#   scripts/evaluate.sh mini_val clean
#   scripts/evaluate.sh mini_train noise seed:=1 sigma_xy:=0.3 p_miss:=0.1
#
# Use mini_train for tuning and mini_val only for the reported numbers.
# Output (git-ignored, contains real sample tokens): results/<split>/<name>/
set -euo pipefail

if [[ $# -lt 2 ]]; then
  echo "usage: $0 <split> <name> [launch arguments...]   (split: mini_train | mini_val)" >&2
  exit 1
fi
split=$1
name=$2
shift 2
: "${NUSC_ROOT:?NUSC_ROOT must point to the nuScenes dataset}"
version=${NUSC_VERSION:-v1.0-mini}

# Scenes of the split, from the devkit. Captured in a variable first: with
# `mapfile < <(...)` a failure (unknown split) would not stop the script,
# because set -e does not see the exit code of a process substitution.
scene_list=$(python3 -c "
import sys
from nuscenes.utils.splits import create_splits_scenes
splits = create_splits_scenes()
if sys.argv[1] not in splits:
    sys.exit(f'unknown split {sys.argv[1]!r}')
print('\n'.join(splits[sys.argv[1]]))
" "${split}")
mapfile -t scenes <<< "${scene_list}"

out=results/${split}/${name}
mkdir -p "${out}"
echo "${*:-defaults}" > "${out}/launch_args.txt"

tracks=()
for i in "${!scenes[@]}"; do
  scene=${scenes[$i]}
  echo "== ${split}/${name}: ${scene} ($((i + 1))/${#scenes[@]})"
  ros2 launch tracker_ros tracking.launch.py scene:="${scene}" version:="${version}" \
    rviz:=false output_path:="${out}/${scene}.jsonl" exit_at_end:=true "$@" \
    > "${out}/launch_${scene}.log" 2>&1
  tracks+=("${out}/${scene}.jsonl")
done

ros2 run nusc_tools export_results --tracks "${tracks[@]}" \
  --eval-set "${split}" --version "${version}" --out "${out}/results.json"

python3 -m nuscenes.eval.tracking.evaluate "${out}/results.json" \
  --output_dir "${out}/eval" --eval_set "${split}" --version "${version}" \
  --dataroot "${NUSC_ROOT}" --render_curves 0 --verbose 0 > "${out}/eval.log" 2>&1

python3 - "${out}/eval/metrics_summary.json" "${split}/${name}" <<'PY'
import json
import sys

m = json.load(open(sys.argv[1]))
print(f"{sys.argv[2]}: AMOTA {m['amota']:.3f}  AMOTP {m['amotp']:.3f} m  "
      f"MOTA {m['mota']:.3f}  recall {m['recall']:.3f}  IDS {m['ids']}  "
      f"FP {m['fp']}  FN {m['fn']}")
PY
