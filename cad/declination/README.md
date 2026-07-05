# Declination Function

This folder is the starting point for the EQ mount's declination control CAD.

The repo currently has a validated tilt-drive implementation but no declination geometry yet. This folder holds the declination-specific entry point and notes so future work does not have to share filenames, scripts, or render outputs with the tilt control.

Current contents:

- `sts3215_eq_declination_drive.scad`: a placeholder reference model for envelope and mounting studies.

Expected next steps:

- Replace the placeholder geometry with the actual declination drive concept.
- Add a declination-specific export script once the printable parts are defined.
- Add motion or interference checks if the declination control uses a driven worm, sector, or threaded adjuster.