// Step 27: box and lid with inner rim, slanted opening and a rectangular frame on top of the lid, with a roof and a window for a 1.3 inch OLED. All dimensions in mm.
inner_length = 64;   // X
inner_width  = 65;   // Y
wall         = 2;    // each side
corner_r     = 3;    // outer corners of box and lid; inside corners are corner_r - wall. Keep above wall + fit
edge_r       = 1;    // rounded top edge of the lid; below corner_r and lid_t
bottom_slant = 1;    // 45 degree slant around the bottom edge of the box; below corner_r and floor_t
open_r       = 1;    // rounded corners of the openings
flare        = 0.6;  // rounded outside edge of the openings in the box walls
floor_t      = 2;    // bottom thickness
inner_height = 29.5; // 25 + 4.5, floor to rim (2.5 slot + 2 partition + 25 above)

slot_width   = 65;   // along the 65 mm wall
slot_height  = 2.5;
slot_z       = floor_t; // starts at the inside floor surface

partition_t  = 2;    // horizontal partition, directly above the slots

opening_w      = 12;
opening_h      = 7;
opening_offset = 29; // from inner face of back wall (top right corner, seen from above) to nearest edge
opening_above  = 18; // from top of partition (second floor) to bottom of opening
opening_z      = slot_z + slot_height + partition_t + opening_above; // 18 + 7 = 25, reaches the rim

// opening in the left wall
left_w      = 29;
left_h      = 7;
left_offset = 7;  // from inner face of front wall (bottom left corner, seen from above) to nearest edge
left_above  = 3;  // from top of partition (second floor)

lid_t = 2;   // lid thickness
rim_h = 2.5;   // how far the rim goes into the box
rim_t = 1;   // rim wall thickness
fit   = 0.2; // gap between rim and box wall, each side
lift  = 0;   // raise the lid in the assembly view, e.g. 15

// opening in the lid, measured from the top right inner corner seen from above
lid_open_w     = 7;  // left-right, on the inside of the lid
lid_open_d     = 5;  // front-back, on the inside of the lid
lid_from_right = 34; // to nearest edge
lid_from_back  = 6;  // to nearest edge
lid_slant      = 2;  // how much wider per side on the outside (2 = 45 degrees)

// rectangular frame on top of the lid; these place its back wall, and it covers the front 1.2 mm of the opening
div_from_back = 9.8;  // from back inner wall to the wall's nearest face; the opening stops here too
div_t         = 1.2;  // thickness
div_h         = 11;  // height, measured up from the top of the lid

div_from_right = 11.8;            // from the right inner wall to the wall's nearest end
frame_r        = 2;  // rounding of the outer edges (upright corners and top edge); more than div_t
frame_w        = 39; // inside, left-right
frame_d        = 36; // inside, front-back

// roof on the frame, with a window for a 1.3 inch 128x64 OLED (module 35.4 x 33.5, screen 29.42 x 14.7)
roof_t     = 2;
win_w      = 31;   // left-right, on the inside
win_d      = 16.5; // front-back, on the inside
win_shift  = -2.05; // towards the front: the screen is off-centre, nearer to the pins, which are at the front
win_slant  = 2;    // wider per side on the outside

// slanted hole in the lid, directly in front of the frame; sizes are on the inside,
// the outside is lid_slant wider on the left, right and front
front_hole_w          = 7;  // left-right
front_hole_d          = 10; // front-back, starting at the frame's outer front wall
front_hole_from_right = 32; // from the right inner wall to nearest edge

// hole through the back wall of the frame, in line with the sensor opening, open down to the lid's underside
hole_w          = 7;  // left-right
hole_h          = 3;  // height above the top of the lid
hole_from_right = 34; // from the right inner wall to nearest edge

part = "assembly"; // "box", "lid" or "assembly" (assembly is for viewing only)

// block with rounded upright corners
module rblock(size, r)
  hull()
    for (x = [r, size[0]-r], y = [r, size[1]-r])
      translate([x, y, 0]) cylinder(r=r, h=size[2], $fn=64);

// same block with a rounded bottom edge
module soft_block(size, r)
  hull() {
    translate([0, 0, edge_r]) rblock([size[0], size[1], size[2]-edge_r], r);
    for (x = [r, size[0]-r], y = [r, size[1]-r])
      translate([x, y, edge_r]) rotate_extrude($fn=64) intersection() {
        translate([r-edge_r, 0]) circle(r=edge_r, $fn=64);
        translate([0, -edge_r]) square([r, 2*edge_r]);
      }
  }

// same block with a 45 degree slant around the bottom edge
module slant_block(size, r)
  hull() {
    translate([0, 0, bottom_slant]) rblock([size[0], size[1], size[2]-bottom_slant], r);
    for (x = [r, size[0]-r], y = [r, size[1]-r])
      translate([x, y, 0]) cylinder(r1=r-bottom_slant, r2=r, h=bottom_slant, $fn=64);
  }

// opening through the left wall from y0, z0 with size w x h, corner radius c;
// the outside edge is rounded by flare
module port_slice(d, g, w, h, c, t=0.001)
  translate([d, 0, 0]) rotate([90, 0, 90]) linear_extrude(height=t)
    hull() for (y = [c, w-c], z = [c, h-c]) translate([y, z]) circle(r=max(c+g, 0.0001), $fn=64);
module port(y0, z0, w, h, c) {
  n = 12;
  function dep(i) = flare*(1-cos(90*i/n));
  function grow(d) = flare-sqrt(max(flare*flare-(flare-d)*(flare-d), 0));
  translate([0, y0, z0]) {
    hull() { port_slice(-1, flare, w, h, c); port_slice(-0.001, flare, w, h, c); }
    for (i = [0:n-1]) hull() {
      port_slice(dep(i)-0.001, grow(dep(i)), w, h, c);
      port_slice(dep(i+1), grow(dep(i+1)), w, h, c);
    }
    port_slice(flare-0.001, 0, w, h, c, wall+1-flare);
  }
}
module right_wall() translate([inner_length+2*wall, 0, 0]) mirror([1, 0, 0]) children();

module box() {
  upper_z = slot_z+slot_height+partition_t; // top of the second floor
  difference() {
    slant_block([inner_length+2*wall, inner_width+2*wall, floor_t+inner_height], corner_r);
    // upper space, rounded inside corners
    translate([wall, wall, upper_z])
      rblock([inner_length, inner_width, inner_height+1], corner_r-wall);
    // slot level, square inside corners so the full slot width stays free
    translate([wall, wall, floor_t])
      cube([inner_length, inner_width, slot_height]);
    // identical slots, centred in both 65 mm walls; ends stay square for the board
    port(wall+(inner_width-slot_width)/2, slot_z, slot_width, slot_height, 0);
    right_wall() port(wall+(inner_width-slot_width)/2, slot_z, slot_width, slot_height, 0);
    // side opening in the right slotted wall, open at the top
    right_wall() port(wall+inner_width-opening_offset-opening_w, opening_z, opening_w, opening_h+8, open_r);
    // opening in the left slotted wall
    port(wall+left_offset, slot_z+slot_height+partition_t+left_above, left_w, left_h, open_r);
  }
}

// z = 0 is the underside of the plate; the rim points down
module lid() {
  difference() {
    union() {
      translate([0, inner_width+2*wall, lid_t]) rotate([180, 0, 0])
        soft_block([inner_length+2*wall, inner_width+2*wall, lid_t], corner_r);
      divider();
    }
    frame_inside();  // open right through the lid
    roof_window();
    // hole in front of the frame
    front_hole();
    wall_hole();
    // the opening stops at the back face of the wall
    intersection() {
      lid_opening();
      translate([0, wall+inner_width-div_from_back, -1])
        cube([inner_length+2*wall, inner_width, lid_t+2]);
    }
  }
  difference() {
    translate([wall+fit, wall+fit, -rim_h])
      rblock([inner_length-2*fit, inner_width-2*fit, rim_h+0.01], corner_r-wall-fit);
    translate([wall+fit+rim_t, wall+fit+rim_t, -rim_h-1])
      cube([inner_length-2*(fit+rim_t), inner_width-2*(fit+rim_t), rim_h+2]);
    // gap in the rim so the right-wall opening keeps its full height
    translate([wall+inner_length-fit-rim_t-1, wall+inner_width-opening_offset-opening_w, -rim_h-1])
      cube([rim_t+2, opening_w, rim_h+1]);
  }
}

if (part == "box") box();
// left front outer corner of the frame
frame_x = wall+inner_length-div_from_right-frame_w-2*div_t;
frame_y = wall+inner_width-div_from_back-frame_d-2*div_t;
frame_top = lid_t+div_h+roof_t;

module divider() // outer shape of the frame and roof, rounded
  hull()
    for (x = [frame_r, frame_w+2*div_t-frame_r], y = [frame_r, frame_d+2*div_t-frame_r])
      translate([frame_x+x, frame_y+y, 0]) {
        cylinder(r=frame_r, h=frame_top-frame_r, $fn=64);
        translate([0, 0, frame_top-frame_r]) sphere(r=frame_r, $fn=64);
      }

module frame_inside() { // corners rounded so the walls keep their thickness
  q = frame_r-div_t;
  hull()
    for (x = [q, frame_w-q], y = [q, frame_d-q])
      translate([frame_x+div_t+x, frame_y+div_t+y, -1])
        cylinder(r=q, h=lid_t+div_h+1, $fn=64);
}

// slanted opening with rounded corners; w x d is the size on the inside
module slanted(w, d, t, sl) {
  e = 0.01; k = sl/t*e;
  hull() for (x = [open_r, w-open_r], y = [open_r, d-open_r])
    translate([x, y, -e]) cylinder(r1=open_r-k, r2=open_r+sl+k, h=t+2*e, $fn=64);
}

module roof_window()
  translate([frame_x+div_t+(frame_w-win_w)/2, frame_y+div_t+(frame_d-win_d)/2+win_shift, lid_t+div_h])
    slanted(win_w, win_d, roof_t, win_slant);

module front_hole() // runs on under the frame, cut straight at the frame's front face
  intersection() {
    translate([wall+inner_length-front_hole_from_right-front_hole_w, frame_y-front_hole_d, 0])
      slanted(front_hole_w, front_hole_d+7, lid_t, lid_slant);
    translate([0, 0, -1]) cube([inner_length+2*wall, frame_y, lid_t+2]);
  }

module wall_hole() { // flat against the outer back face of the frame
  y2 = wall+inner_width-div_from_back;
  intersection() {
    translate([0, y2, 0]) rotate([0, 0, -90])
      port(wall+inner_length-hole_from_right-hole_w, -6, hole_w, 6+lid_t+hole_h, open_r);
    translate([0, y2-7, -3]) cube([inner_length+2*wall, 7, 3+lid_t+div_h]);
  }
}

module lid_opening() // runs on under the frame, cut straight in lid()
  translate([wall+inner_length-lid_from_right-lid_open_w, wall+inner_width-lid_from_back-lid_open_d-6, 0])
    slanted(lid_open_w, lid_open_d+6, lid_t, lid_slant);

// lid for printing: frame up, rim on the bed, supports under the plate
if (part == "lid") translate([0, 0, rim_h]) lid();
if (part == "assembly") {
  box();
  translate([0, 0, floor_t+inner_height+lift]) lid();
}
