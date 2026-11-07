// UWB node enclosure (tag or anchor) - parametric, OpenSCAD 2021.01 or newer
// Open in OpenSCAD -> set `part` -> F6 (render) -> Export STL -> slice and print (PLA/PETG, 0.2 mm layers).
// IMPORTANT: the board size below is a PLACEHOLDER. Measure YOUR board + screen with calipers and edit
// board_w / board_l before printing. Print a 1-layer-high "fit test" first.
part = "both";            // "base", "lid" or "both"
variant = "anchor";       // "anchor" (tripod nut boss) or "tag" (rover mount slots)

board_w = 60;             // mm, board width  (PLACEHOLDER - measure!)
board_l = 80;             // mm, board length (PLACEHOLDER - measure!)
inner_h = 28;             // mm, free height inside the base (board + header pins + wires)
wall    = 2.4;            // mm
clear   = 1.0;            // mm gap around the board
oled_w  = 27; oled_h = 15;      // mm, window for the 0.96" SSD1306 (measure the visible area!)
usb_w   = 10; usb_h = 4;        // mm, USB-C cut-out (board edge, short side)
boss_d  = 7;  screw_d = 2.8;    // mm, corner screw bosses (M3 self-tapping into 2.8 mm holes)

iw = board_w + 2*clear; il = board_l + 2*clear;
ow = iw + 2*wall;       ol = il + 2*wall;

module base() {
  difference() {
    union() {
      difference() {                                   // outer tray
        cube([ow, ol, inner_h + wall]);
        translate([wall, wall, wall]) cube([iw, il, inner_h + 1]);
      }
      for (x=[wall+boss_d/2, ow-wall-boss_d/2], y=[wall+boss_d/2, ol-wall-boss_d/2])
        translate([x, y, wall]) cylinder(d=boss_d, h=inner_h, $fn=32);   // corner screw bosses
      // board standoffs (4 posts, 5 mm tall) - adjust to your board's mounting holes
      for (x=[wall+clear+5, ow-wall-clear-5], y=[wall+clear+5, ol-wall-clear-5])
        translate([x, y, wall]) cylinder(d=5, h=5, $fn=24);
    }
    for (x=[wall+boss_d/2, ow-wall-boss_d/2], y=[wall+boss_d/2, ol-wall-boss_d/2])
      translate([x, y, wall+2]) cylinder(d=screw_d, h=inner_h, $fn=24); // screw pilot holes
    // USB-C cut-out in the short wall (y = 0)
    translate([ow/2 - usb_w/2, -1, wall+5+2]) cube([usb_w, wall+2, usb_h+2]);
    // cable slot for motor driver / gyro wires (tag) in the opposite wall
    if (variant == "tag") translate([ow/2 - 8, ol-wall-1, wall+6]) cube([16, wall+2, 8]);
    // tripod 1/4"-20 nut boss under the base (anchor)
    if (variant == "anchor") translate([ow/2, ol/2, -0.01]) cylinder(d=12, h=wall+0.02, $fn=6);
  }
  if (variant == "anchor")
    translate([ow/2, ol/2, 0]) difference() { cylinder(d=18, h=wall+3, $fn=40);
                                              translate([0,0,-0.1]) cylinder(d=12, h=wall+3.2, $fn=6); }
  if (variant == "tag")    // two 4 mm mounting ears for zip-ties / M3 screws to the rover deck
    for (x=[-10, ow]) translate([x, ol/2-8, 0]) difference() { cube([10, 16, wall]);
                                                              translate([5, 8, -0.1]) cylinder(d=3.4, h=wall+0.2, $fn=24); }
}

module lid() {
  difference() {
    cube([ow, ol, wall]);
    // OLED window (centred toward the screen end - move to match your board)
    translate([ow/2 - oled_w/2, ol - wall - clear - oled_h - 8, -1]) cube([oled_w, oled_h, wall+2]);
    // screw clearance holes
    for (x=[wall+boss_d/2, ow-wall-boss_d/2], y=[wall+boss_d/2, ol-wall-boss_d/2])
      translate([x, y, -1]) cylinder(d=3.4, h=wall+2, $fn=24);
    // ventilation slots
    for (i=[0:4]) translate([ow/2 - 12 + i*6, 10, -1]) cube([2, 14, wall+2]);
  }
  // note: leave the area above the UWB antenna free of metal/foil/paint.
}

if (part == "base" || part == "both") base();
if (part == "lid"  || part == "both") translate([0, ol + 15, 0]) lid();
