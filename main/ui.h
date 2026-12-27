/**
 * ui -- LVGL side of the app: the stage canvas, per-screen overlays (chips,
 * labels, speech bubble), button navigation, transitions and the frame timer.
 */
#pragma once

/* Build all LVGL objects and start the ~30 fps frame timer.
 * Must be called with the LVGL port lock held. */
void ui_start(void);
