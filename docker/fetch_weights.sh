#!/usr/bin/env bash
# Download the authors' released model (335 MB) and check it.
set -euo pipefail
dir="${1:?usage: fetch_weights.sh <directory>}"
name=model_logg_epoch_5_batch_71999.pth
mkdir -p "$dir"
curl -fL -C - --retry 5 -o "$dir/$name" \
  "https://huggingface.co/jianwei-liu93/DiPPeR-Diffusion_2D_planner_model/resolve/main/$name"
echo "944deefe0135421569ae071db088c108202a526e77afc6717c21ea16981f2109  $dir/$name" | sha256sum -c
