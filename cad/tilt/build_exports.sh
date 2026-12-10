#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
INPUT="${INPUT:-$SCRIPT_DIR/sts3215_eq_tilt_drive.scad}"
OUT_DIR="${OUT_DIR:-$ROOT_DIR/renders/sts3215_eq_tilt}"
OPENSCAD_BIN="${1:-${OPENSCAD:-}}"
OPENSCAD_DEFINES="${OPENSCAD_DEFINES:-}"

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

collect_define_args() {
  local define
  EXTRA_DEFINE_ARGS=()
  if [[ -n "$OPENSCAD_DEFINES" ]]; then
    while IFS= read -r define; do
      [[ -n "$define" ]] || continue
      EXTRA_DEFINE_ARGS+=(-D "$define")
    done <<< "$OPENSCAD_DEFINES"
  fi
}

render_output() {
  local format=$1
  local output=$2
  shift 2

  mkdir -p "$(dirname "$output")"
  "$OPENSCAD_BIN" --export-format "$format" -o "$output" "$@" "$INPUT"

  if [[ ! -s "$output" ]]; then
    echo "OpenSCAD did not produce a non-empty output: $output" >&2
    exit 1
  fi

  printf 'Wrote %s (%s bytes)\n' "$output" "$(stat -c%s "$output")"
}

OPENSCAD_BIN="$(resolve_backend)"
mkdir -p "$OUT_DIR"

echo "Using OpenSCAD backend: $OPENSCAD_BIN"
"$OPENSCAD_BIN" --version

collect_define_args

render_output asciistl "$OUT_DIR/sts3215_eq_tilt_sled_base_print_in_place_xup.stl" \
  -D 'part="sled_base_print_xup"' "${EXTRA_DEFINE_ARGS[@]}"
render_output asciistl "$OUT_DIR/sts3215_eq_tilt_sled_base_print_in_place.stl" \
  -D 'part="sled_base_print"' "${EXTRA_DEFINE_ARGS[@]}"
render_output asciistl "$OUT_DIR/sts3215_eq_tilt_floating_base.stl" \
  -D 'part="base"' "${EXTRA_DEFINE_ARGS[@]}"
render_output asciistl "$OUT_DIR/sts3215_eq_tilt_motor_sled.stl" \
  -D 'part="sled"' "${EXTRA_DEFINE_ARGS[@]}"
render_output asciistl "$OUT_DIR/sts3215_cradle_strap.stl" \
  -D 'part="strap"' "${EXTRA_DEFINE_ARGS[@]}"
render_output asciistl "$OUT_DIR/sts3215_leadscrew_coupler.stl" \
  -D 'part="coupler"' "${EXTRA_DEFINE_ARGS[@]}"
render_output png "$OUT_DIR/sts3215_eq_tilt_sled_base_print_in_place.png" \
  --imgsize 1600,1000 --autocenter --viewall -D 'part="sled_base_print"' "${EXTRA_DEFINE_ARGS[@]}"
render_output png "$OUT_DIR/sts3215_eq_tilt_floating_sled_motion.png" \
  --imgsize 1600,1000 --autocenter --viewall -D 'part="motion"' "${EXTRA_DEFINE_ARGS[@]}"
render_output png "$OUT_DIR/sts3215_eq_tilt_sled_base_clearance_debug.png" \
  --imgsize 1600,1000 --autocenter --viewall -D 'part="clearance_debug"' "${EXTRA_DEFINE_ARGS[@]}"