#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
OUT_DIR="${OUT_DIR:-$ROOT_DIR/renders/expect/sts3215_eq_tilt_motion}"
OPENSCAD_BIN="${1:-${OPENSCAD:-}}"

resolve_backend() {
  if [[ -n "$OPENSCAD_BIN" ]]; then
    printf '%s\n' "$OPENSCAD_BIN"
    return 0
  fi

  for candidate in openscad-nightly openscad; do
    if command -v "$candidate" >/dev/null 2>&1; then
      command -v "$candidate"
      return 0
    fi
  done

  "$SCRIPT_DIR/../common/find_openscad_backend.sh" | awk 'NR==1 { print $1 }'
}

OPENSCAD_BIN="$(resolve_backend)"
mkdir -p "$OUT_DIR"

echo "Using OpenSCAD backend: $OPENSCAD_BIN"
"$OPENSCAD_BIN" --version

python3 "$SCRIPT_DIR/test_sts3215_motion_expectations.py" \
  --openscad "$OPENSCAD_BIN" \
  --out-dir "$OUT_DIR"

if [[ ! -s "$OUT_DIR/report.json" || ! -s "$OUT_DIR/report.md" ]]; then
  echo "Expectation run did not produce both report.json and report.md in $OUT_DIR" >&2
  exit 1
fi

printf 'Wrote %s (%s bytes)\n' "$OUT_DIR/report.json" "$(stat -c%s "$OUT_DIR/report.json")"
printf 'Wrote %s (%s bytes)\n' "$OUT_DIR/report.md" "$(stat -c%s "$OUT_DIR/report.md")"