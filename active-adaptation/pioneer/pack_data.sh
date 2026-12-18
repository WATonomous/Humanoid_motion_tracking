#!/usr/bin/env bash
# Pack (or unpack) the files git doesn't hold: pioneer/data/ (training datasets) and pioneer/model/meshes/.
#   bash pioneer/pack_data.sh            -> pioneer/pioneer_data.tar.zst + .sha256   (run from the active-adaptation root)
#   bash pioneer/pack_data.sh unpack     <- extracts pioneer/pioneer_data.tar.zst back into place
# Runs at lowest CPU and disk priority, so the desktop stays usable on a machine with a hard drive.
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=pioneer/pioneer_data.tar.zst
LOW=(nice -n 19 ionice -c 3)
if [[ "${1:-}" == "unpack" ]]; then
  (cd pioneer && sha256sum -c pioneer_data.tar.zst.sha256) || echo "warning: no or failing checksum, extracting anyway"
  "${LOW[@]}" tar -I "zstd -d -T2" -xf "$OUT"
  echo "unpacked into pioneer/data and pioneer/model/meshes"
else
  "${LOW[@]}" tar -I "zstd -3 -T2" -cf "$OUT" pioneer/data pioneer/model/meshes
  (cd pioneer && sha256sum pioneer_data.tar.zst > pioneer_data.tar.zst.sha256)
  ls -lh "$OUT"
fi
