// Placeholder for the EQ mount's declination control.

$fn = 48;

part = "layout"; // layout, envelope

footprint_x = 78;
footprint_y = 44;
footprint_z = 10;
servo_depth_x = 36.5;
servo_width_y = 24.723;
servo_height_z = 45.223;

module rounded_block(size, r = 2) {
  hull() {
    for (x = [-size[0] / 2 + r, size[0] / 2 - r])
      for (y = [-size[1] / 2 + r, size[1] / 2 - r])
        for (z = [-size[2] / 2 + r, size[2] / 2 - r])
          translate([x, y, z]) sphere(r = r);
  }
}

module envelope() {
  color([0.75, 0.75, 0.78, 1])
    rounded_block([footprint_x, footprint_y, footprint_z], 2);

  color([0.15, 0.5, 0.8, 0.85])
    translate([0, 0, footprint_z / 2 + servo_height_z / 2])
      rounded_block([servo_depth_x, servo_width_y, servo_height_z], 2);
}

envelope();