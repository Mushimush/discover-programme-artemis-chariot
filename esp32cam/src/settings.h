// ============================================================================
// CAMERA SETTINGS - the numbers you may change
// ============================================================================
// This is the only file you need to open to change how the camera decides.
//
// How to change a setting:
//   1. Change ONE number below. Keep it inside the "Try" range.
//   2. Press Ctrl+S (on a Mac: Cmd+S) to save.
//   3. Upload to the ESP32-CAM (Doc 5, Steps 7.6 to 7.8).
//   4. Test the rover. If it is worse than before, put the old number back.
//
// A line that starts with // is a note for people. The board ignores it.
// If a number is outside its range, the upload stops and tells you which one.
// ============================================================================

#ifndef SETTINGS_H
#define SETTINGS_H

// ----- How sure must the AI model be? (percent) -----
// For every picture, the model says how sure it is that it sees the rocket,
// from 0 to 100. The camera ignores anything below this number.
// Bigger number = fewer mistakes (it is not fooled by other things), but it
// can miss a rocket that is far away or in poor light.
// Smaller number = it spots the rocket more easily, but it can also take
// something else for the rocket.
//                                       Normal: 50      Try: 30 to 90
#define MIN_CONFIDENCE_PERCENT 50

// ----- How wide is the "straight ahead" zone? (pixels) -----
// The picture is 320 dots (pixels) wide. When the rocket is within this many
// pixels of the middle, the camera says "the rocket is straight ahead" and the
// rover drives forward. Otherwise the rover turns towards the rocket first.
// Bigger number = the rover drives forward sooner, but can arrive off-centre.
// Smaller number = it lines up more exactly, but needs more turn steps.
//                                       Normal: 40      Try: 30 to 80
#define CENTER_ZONE_PX 40


// ============================================================================
// Checks. Do not change anything below this line.
// ============================================================================
#if MIN_CONFIDENCE_PERCENT < 30 || MIN_CONFIDENCE_PERCENT > 90
#error "settings.h: MIN_CONFIDENCE_PERCENT must be between 30 and 90."
#endif
#if CENTER_ZONE_PX < 30 || CENTER_ZONE_PX > 80
#error "settings.h: CENTER_ZONE_PX must be between 30 and 80."
#endif

#endif
