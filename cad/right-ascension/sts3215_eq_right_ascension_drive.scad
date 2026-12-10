// Placeholder right-ascension control study for the EQ mount.
// This file exists so RA-specific work can land in its own directory
// without reusing the tilt-drive filenames and reports.

$fn = 72;

part = "layout"; // layout, mount_reference, servo_reference

servo_width_y = 24.723;
servo_depth_x = 36.5;
servo_height_z = 45.223;
servo_axis_z = 24;
mount_base_d = 94;
mount_base_thickness = 8;
polar_axis_d = 12;
arm_len_x = 54;
arm_width_y = 18;
arm_height_z = 14;

module rounded_block(size, r = 2) {
  hull() {
    for (x = [-size[0] / 2 + r, size[0] / 2 - r])
      for (y = [-size[1] / 2 + r, size[1] / 2 - r])
        for (z = [-size[2] / 2 + r, size[2] / 2 - r])
          translate([x, y, z]) sphere(r = r);
  }
}

module servo_reference() {
  color([0.2, 0.55, 0.85, 0.85])
    translate([arm_len_x / 2, 0, servo_axis_z + servo_height_z / 2 - 10])
      rounded_block([servo_depth_x, servo_width_y, servo_height_z], 2);
}

module mount_reference() {
  color([0.7, 0.7, 0.72, 1])
    difference() {
      cylinder(d = mount_base_d, h = mount_base_thickness, center = true);
      cylinder(d = polar_axis_d, h = mount_base_thickness + 2, center = true);
    }

  color([0.8, 0.35, 0.2, 1])
    translate([arm_len_x / 2, 0, mount_base_thickness / 2 + arm_height_z / 2])
      rounded_block([arm_len_x, arm_width_y, arm_height_z], 2);
}

if (part == "mount_reference")
  mount_reference();
else if (part == "servo_reference")
  servo_reference();
else {
  mount_reference();
  servo_reference();
}