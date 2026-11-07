# 3D-printed enclosure (optional)

`uwb_enclosure.scad` is a parametric two-piece box (base + lid) written in [OpenSCAD](https://openscad.org/) (free).
Set `part` to `"base"` or `"lid"` and `variant` to `"anchor"` (tripod-nut boss) or `"tag"` (mounting ears), then export STL.

| Preview | |
|---|---|
| ![exploded](enclosure_exploded.png) | ![assembled](enclosure_assembled.png) |

**Before printing:** measure your board and edit `board_w` and `board_l` (the file contains placeholder values), check the OLED window position, and print a one-layer fit test first. The model has not been test-printed.
Keep metal and foil away from the antenna end of the UWB board.
