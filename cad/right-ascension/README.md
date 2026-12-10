# Right Ascension Function

This folder is the starting point for the EQ mount's right-ascension control CAD.

The repo currently has a validated tilt-drive implementation but no right-ascension geometry yet. This folder holds the RA-specific entry point and notes so future work does not have to share filenames, scripts, or render outputs with the tilt control.

Current contents:

- `sts3215_eq_right_ascension_drive.scad`: a placeholder layout study with the same STS3215 envelope conventions used by the tilt model.

Expected next steps:

- Replace the placeholder geometry with the actual right-ascension drive concept.
- Add an RA-specific export script once the printable parts are defined.
- Add motion or interference checks if the RA control uses a driven worm, gear sector, or threaded adjuster.