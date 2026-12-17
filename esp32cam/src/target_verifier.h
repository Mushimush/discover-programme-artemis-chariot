/* Picks the full-resolution verifier that matches the current target.
 * Both verifiers expose the same interface (analyse, matchPoint, status,
 * scene_p75, and blobs with x0/y0/cx/cy/width()/height()/mean_excess/is_tin). */
#ifndef TARGET_VERIFIER_H
#define TARGET_VERIFIER_H

#include "target_config.h"

#if TARGET_IS_ROCKET
#include "rocket_verifier.h"
typedef RocketVerifier TargetVerifier;
typedef RocketBlob     TargetBlob;
#define TARGET_SCENE_TOO_DARK ROCKET_SCENE_TOO_DARK
#else
#include "tin_verifier.h"
typedef TinVerifier TargetVerifier;
typedef TinBlob     TargetBlob;
#define TARGET_SCENE_TOO_DARK TIN_SCENE_TOO_DARK
#endif

#endif
