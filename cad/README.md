# EQ CAD Functions

`cad/` is now organized by EQ mount function so each control can keep its own geometry, scripts, and validation artifacts.

Current function folders:

- `cad/tilt/`: implemented tilt lead-screw drive, export script, and motion checks.
- `cad/right-ascension/`: right-ascension control scaffold with its own SCAD entry point.
- `cad/declination/`: declination control scaffold with its own SCAD entry point.
- `cad/common/`: shared tooling such as OpenSCAD backend discovery.

Compatibility entry points remain at the top level so existing commands still work:

- `cad/build_sts3215_exports.sh` forwards to `cad/tilt/build_exports.sh`.
- `cad/run_sts3215_motion_checks.sh` forwards to `cad/tilt/run_motion_checks.sh`.
- `cad/find_openscad_backend.sh` forwards to `cad/common/find_openscad_backend.sh`.
- `cad/sts3215_eq_tilt_drive.scad` includes `cad/tilt/sts3215_eq_tilt_drive.scad`.
- `cad/sts3215_altaz_tilt_drive.scad` remains as a backward-compatible wrapper to the EQ tilt model.
- `cad/sts3215_eq_right_ascension_drive.scad` includes `cad/right-ascension/sts3215_eq_right_ascension_drive.scad`.
- `cad/sts3215_eq_declination_drive.scad` includes `cad/declination/sts3215_eq_declination_drive.scad`.

Recommended workflow:

```bash
# Existing tilt workflow
cad/tilt/build_exports.sh
cad/tilt/run_motion_checks.sh

# Backward-compatible wrappers still work
cad/build_sts3215_exports.sh
cad/run_sts3215_motion_checks.sh
```

Notes:

- The repo currently contains a full implementation only for tilt.
- `cad/right-ascension/` and `cad/declination/` are intentional scaffolds so future concepts do not share filenames or reports with the tilt control.
- The old `altaz` tilt filename is kept only as a compatibility alias while the CAD surface transitions to EQ naming.
