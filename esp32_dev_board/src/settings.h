// ============================================================================
// ROVER SETTINGS - the numbers you may change
// ============================================================================
// THE EASY WAY: you do not need this file. Open the rover's control page, click
// "Settings" at the bottom, move a slider and press Apply. No upload is needed.
//
// The numbers below are the "normal" values: the ones the rover starts with,
// and the ones that the "Back to normal" button on the page returns to.
// Change them here only if you want different normal values. Then:
//   1. Change ONE number below. Keep it inside the "Try" range.
//   2. Press Ctrl+S (on a Mac: Cmd+S) to save.
//   3. Upload to the ESP32 Dev Board (Doc 5, Steps 5.1 to 5.3).
//   4. On the control page, click Settings, then "Back to normal".
//
// A line that starts with // is a note for people. The board ignores it.
// If a number is outside its range, the upload stops and tells you which one.
// ============================================================================

#ifndef SETTINGS_H
#define SETTINGS_H

// ----- Is a distance (TOF) sensor fitted? -----
// 1 = yes. The rover keeps away from walls and things in its way.
// 0 = no. The rover finds the rocket with the camera only.
// If you leave this at 1 and no sensor is fitted, the rover still works.
#ifndef USE_TOF_SENSOR
#define USE_TOF_SENSOR 1
#endif

// ----- How near may a wall or obstacle come? (centimetres) -----
// While the rover is searching, it turns away from anything nearer than this.
// Bigger number = the rover keeps further away.
// Needs the distance sensor.            Normal: 20      Try: 10 to 40
#define OBSTACLE_DISTANCE_CM 20

// ----- How near to the rocket does the rover stop? (centimetres) -----
// When the camera sees the rocket and the sensor measures less than this, the
// rover stops. Must be smaller than OBSTACLE_DISTANCE_CM.
// Needs the distance sensor.            Normal: 10      Try: 5 to 20
#define TARGET_DISTANCE_CM 10

// ----- How far does the rover turn in one search step? (milliseconds) -----
// While it looks for the rocket, the rover turns in small steps and takes a
// picture after each one. This is how long the wheels run in each step.
// Bigger number = bigger turns, so it looks around the room faster, but it
// can turn past a rocket that is far away.
//                                       Normal: 180     Try: 120 to 240
#define SEARCH_STEP_MS 180

// ----- How far does the rover turn to face the rocket? (milliseconds) -----
// When the camera sees the rocket to one side, the rover makes one short
// curve towards it. This is how long that curve lasts.
// Bigger number = bigger corrections. Too big and the rover swings from side
// to side; too small and it takes many steps to line up.
//                                       Normal: 150     Try: 100 to 200
#define TURN_STEP_MS 150


// ============================================================================
// Checks. Do not change anything below this line.
// ============================================================================
#if OBSTACLE_DISTANCE_CM < 10 || OBSTACLE_DISTANCE_CM > 40
#error "settings.h: OBSTACLE_DISTANCE_CM must be between 10 and 40."
#endif
#if TARGET_DISTANCE_CM < 5 || TARGET_DISTANCE_CM > 20
#error "settings.h: TARGET_DISTANCE_CM must be between 5 and 20."
#endif
#if TARGET_DISTANCE_CM >= OBSTACLE_DISTANCE_CM
#error "settings.h: TARGET_DISTANCE_CM must be smaller than OBSTACLE_DISTANCE_CM."
#endif
#if SEARCH_STEP_MS < 120 || SEARCH_STEP_MS > 240
#error "settings.h: SEARCH_STEP_MS must be between 120 and 240."
#endif
#if TURN_STEP_MS < 100 || TURN_STEP_MS > 200
#error "settings.h: TURN_STEP_MS must be between 100 and 200."
#endif
#if USE_TOF_SENSOR != 0 && USE_TOF_SENSOR != 1
#error "settings.h: USE_TOF_SENSOR must be 0 or 1."
#endif

#endif
