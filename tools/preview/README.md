# Design preview (PC)

`python run.py` renders every screen to `out/*.png` using numpy + Pillow.

* `g2.py`, `pip.py`, `scenes.py` are hand-kept mirrors of `main/gfx2d.cpp`,
  `main/pip.cpp` and `main/scenes.cpp` (same coordinates, colours and
  animation maths). They are a drawing aid, not the firmware: if you change
  the C++ art, mirror the change here before trusting the pictures.
* The chips and labels are a rough Pillow imitation of the LVGL overlay
  (different font; `@`, `!`, `^` stand in for LVGL symbols).
* GPS position, satellites and the trail in the pictures are **sample values
  for the preview only**. The firmware itself never shows invented data.
* The preview covers the original six screens. The Robot screen and the vision
  overlay on the camera screen were added to the firmware later and are not
  mirrored here.
