#!/usr/bin/env bash
# Plan on unseen mazes with the released model, then check the saved paths.
# MAPS, PAIRS, REPEATS, MODE and SEED change the run (defaults: a short demo).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
out="${OUT_DIR:-/out}"
python "$here/plan_mazes.py" --weights "${WEIGHTS_DIR:-/weights}/model_logg_epoch_5_batch_71999.pth" \
  --maps "${MAPS:-10}" --pairs "${PAIRS:-10}" --repeats "${REPEATS:-1}" \
  --mode "${MODE:-paper}" --seed "${SEED:-0}" --out "$out/paths_${MODE:-paper}.npz"
python "$here/check_paths.py" "$out/paths_${MODE:-paper}.npz"
