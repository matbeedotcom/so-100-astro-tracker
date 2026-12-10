# Tilt Function

`sts3215_eq_tilt_drive.scad` is the implemented STS3215 concept for the EQ mount's tilt control.

The current mechanical assumption is that the existing EQ mount hardware already engages the tilt lead screw with threads. Because the screw translates as it rotates, the motor cannot be hard-mounted to the EQ frame. The fixed printed base carries a print-in-place captured slide, and the STS3215 rides on a moving sled so the motor and full lead screw travel together through the fixed threaded receiver.

The fixed base is shaped for the rounded EQ mount housing shown in the reference photos. It has a concave saddle for a `70 mm` diameter curved surface and four strap slots for a hose clamp, metal band, or heavy zip ties. A shallow top deck ties the curved saddle, trapped rail sockets, and travel-stop blocks into one fixed shell while keeping the footprint close to the trapped rails. The opposing strap slots include shallow top recesses so the bands route across the rail support strips instead of floating on their edges. There is no separate flat-base screw slot pattern in the current model. Tune `mount_surface_d`, `mount_surface_clearance`, and `saddle_drop_z` after measuring the actual housing with calipers.

The default slide interface is `printed_capture = true`. In that mode, the base prints two matching teardrop guide sockets and the sled prints separated rounded teardrop runners parked inside them. The fixed sockets are cut around the runner profile with `slide_clearance_xy = 0.45` and `slide_clearance_z = 0.50`, plus a narrow top slot for the runner post, so the trapped mechanism is guided by shape instead of a roomy rectangular channel. Inspect the slicer preview to make sure the shells do not merge; increase those clearances for PETG, rough first layers, or a printer that tends to elephant-foot internal gaps.

The useful printable parts are:

- `part="sled_base_print"`: base and sled as one print-in-place trapped slide, in source/model orientation.
- `part="sled_base_print_xup"`: same trapped slide, pre-rotated to the mesh diagnostic's best orientation for the current curved-saddle base.
- `part="base"` or `part="mount"`: fixed EQ tilt base with curved saddle, strap slots, captured slide rails, and travel stops.
- `part="sled"`: moving STS3215 cradle with captured runners.
- `part="strap"`: removable top strap for the servo cradle.
- `part="coupler"`: stock-servo-horn bolt flange plus split clamp for the measured lead screw.
- `part="assembly"`: preview with base, captured rails, moving sled, screw, and existing threaded receiver.
- `part="motion"`: preview of the sled at minimum and maximum screw travel.
- `part="clearance_debug"`: rail clearances highlighted against the sled shoes.

Key assumptions:

- STS3215 drawing dimensions are treated as `45.23 x 24.73 x 35 mm`, with `36.5 mm` across the shaft-side depth shown in the side view.
- In this mount the servo output shaft follows the lead screw on local X, with the horn low and the rest of the motor body rising upward. The cradle pocket therefore uses `servo_depth_x = 36.5`, `servo_width_y = 24.723`, and `servo_height_z = 45.223`.
- Rear wiring-port relief follows measured rear-face geometry: `rear_wiring_port_bottom_from_motor_bottom = 18.7`, `rear_wiring_port_top_from_motor_top = 21.7`, `rear_wiring_port_height_z = 4.75`, and `rear_wiring_port_len_y = 20.22`.
- The output shaft is not centered on the `45.23 mm` face. The cradle and strap are centered around the narrow face in Y, while the body center is raised by `servo_body_center_z = 12.5`; the lead screw, horn, and coupler remain on the shaft axis at local `Y = 0`.
- Tilt screw defaults to `lead_screw_d = 7.6` and `lead_screw_pitch = 1.0`.
- Curved mounting surface defaults to `mount_surface_d = 70`.
- Travel preview is controlled by `travel`, clamped by `stroke`.
- The print-in-place slide defaults to `print_travel = 16`, which parks the sled near mid-stroke during export.
- The older 8 mm guide-rod concept is still available by setting `printed_capture = false` and `show_guide_rods = true`, but the default model is the FDM captured slide.
- The coupler bolts to a stock servo horn using a 4-hole `horn_pcd = 16` pattern; measure your horn and tune this before printing the final coupler.
- Mesh printability diagnostics on the combined trapped assembly reported `x-up` as the best orientation. Use `part="sled_base_print_xup"` for that pre-rotated STL, then verify supports and shell separation in the slicer. Printing `sled_base_print` flat in source orientation makes the slide easiest to understand, but the curved saddle creates much more underside/support risk.

Example exports:

```bash
OPENSCAD=/tmp/openscad-snapshot/OpenSCAD-2026.06.19-x86_64.AppImage
$OPENSCAD --export-format asciistl -D 'part="sled_base_print_xup"' -o renders/sts3215_eq_tilt/sts3215_eq_tilt_sled_base_print_in_place_xup.stl cad/tilt/sts3215_eq_tilt_drive.scad
$OPENSCAD --export-format asciistl -D 'part="sled_base_print"' -o renders/sts3215_eq_tilt/sts3215_eq_tilt_sled_base_print_in_place.stl cad/tilt/sts3215_eq_tilt_drive.scad
$OPENSCAD --export-format asciistl -D 'part="base"' -o renders/sts3215_eq_tilt/sts3215_eq_tilt_floating_base.stl cad/tilt/sts3215_eq_tilt_drive.scad
$OPENSCAD --export-format asciistl -D 'part="sled"' -o renders/sts3215_eq_tilt/sts3215_eq_tilt_motor_sled.stl cad/tilt/sts3215_eq_tilt_drive.scad
$OPENSCAD --export-format asciistl -D 'part="coupler"' -o renders/sts3215_eq_tilt/sts3215_leadscrew_coupler.stl cad/tilt/sts3215_eq_tilt_drive.scad
$OPENSCAD --export-format asciistl -D 'part="strap"' -o renders/sts3215_eq_tilt/sts3215_cradle_strap.stl cad/tilt/sts3215_eq_tilt_drive.scad
$OPENSCAD --export-format png --imgsize 1600,1000 --autocenter --viewall -D 'part="sled_base_print"' -o renders/sts3215_eq_tilt/sts3215_eq_tilt_sled_base_print_in_place.png cad/tilt/sts3215_eq_tilt_drive.scad
$OPENSCAD --export-format png --imgsize 1600,1000 --autocenter --viewall -D 'part="motion"' -o renders/sts3215_eq_tilt/sts3215_eq_tilt_floating_sled_motion.png cad/tilt/sts3215_eq_tilt_drive.scad
```

Build helpers:

- `cad/tilt/build_exports.sh`: exports the documented STL and PNG artifacts into `renders/sts3215_eq_tilt/`.
- `cad/tilt/run_motion_checks.sh`: runs `cad/tilt/test_sts3215_motion_expectations.py` and writes reports into `renders/expect/sts3215_eq_tilt_motion/`.
- `cad/common/find_openscad_backend.sh`: resolves `OPENSCAD`, `openscad-nightly`, `openscad`, or a snapshot/AppImage extraction.

Example usage:

```bash
cad/tilt/build_exports.sh
cad/tilt/run_motion_checks.sh

# Override or add OpenSCAD parameters as newline-delimited -D values.
OPENSCAD_DEFINES=$'travel=8\nprinted_capture=false' cad/tilt/build_exports.sh /path/to/openscad
```

Validation artifacts from the latest pass:

- `renders/sts3215_eq_tilt/sts3215_eq_tilt_sled_base_print_in_place.stl`
- `renders/sts3215_eq_tilt/sts3215_eq_tilt_sled_base_print_in_place_xup.stl`
- `renders/sts3215_eq_tilt/sts3215_eq_tilt_sled_base_print_in_place.png`
- `renders/sts3215_eq_tilt/sts3215_eq_tilt_sled_base_clearance_debug.png`