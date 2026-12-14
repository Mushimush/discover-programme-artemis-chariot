/* What the rover is looking for. esp32cam/auto/deploy.py rewrites this file
 * (and the model #include in main.cpp) when it installs a new model, so a
 * switch of target is just an over-the-air update. */
#ifndef TARGET_CONFIG_H
#define TARGET_CONFIG_H

#define TARGET_LABEL      "rocket"   // label name in the Edge Impulse model
#define TARGET_IS_ROCKET  1          // 1 = rocket_verifier.h, 0 = tin_verifier.h

// Camera mounted upside down on the rover (checked 2026-12-12 with the rocket photo).
#define CAM_ROTATE_180    1

#endif
