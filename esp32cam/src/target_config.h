/* What the rover is looking for. esp32cam/auto/deploy.py rewrites this file
 * (and the model #include in main.cpp) when it installs a new model, so a
 * switch of target is just an over-the-air update. */
#ifndef TARGET_CONFIG_H
#define TARGET_CONFIG_H

#define TARGET_LABEL      "rocket"   // label name in the Edge Impulse model
#define TARGET_IS_ROCKET  1          // 1 = rocket_verifier.h, 0 = tin_verifier.h

// Second-stage colour check. 0 = trust the model alone, but only after it has
// pointed at the same spot for LOCK_FRAMES frames in a row (3 instead of 2).
// Switched off for the rocket on 2026-12-17: on 1,655 real camera photos the
// lime-feet check accepted 12, because the feet come out grey-green on this
// camera. Set to 1 for the matcha tin, whose check works.
#define USE_COLOUR_CHECK  0

// Camera mounted upside down on the rover (checked 2026-12-12 with the rocket photo).
#define CAM_ROTATE_180    1

#endif
