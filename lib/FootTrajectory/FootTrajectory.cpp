#include "FootTrajectory.h"
#include <Config.h>
#include <math.h> 

//   Foot trajectory loop
//   Frame: +x = forward (walking direction), +y = DOWN.
//
//        phase=duty                         phase=1.0
//            \___________________________/        SWING
//           /                             \   (foot in air,
//          /                               \   arcs forward,
//         /                                 \  y lifts: smaller y)
//   ------*---------------------------------*------ ground (y=stanceY)
//      (lift off)                      (touch down)
//      x=-stride/2                      x=+stride/2
//         <-------------------------------          STANCE
//          phase 0..duty: foot planted, slides       (foot on
//          front(+x) -> back(-x), y = stanceY         ground)
//
//   phase 0 .......... duty .......... 1.0  -> wraps to 0
//   |<--- stance --->|<---- swing ---->|

#ifndef PI
#define PI 3.14159265358979323846f
#endif

FootPoint footTrajectory(float phase, const GaitParams& p) {

    FootPoint f;

    const float xFront = +p.strideMm * 0.5f; // forward extent
    const float xBack = -p.strideMm * 0.5f;  // back extent

    if (phase < p.duty) {
        // STANCE: foot on ground, slides back
        float s = phase / p.duty; // normalize to [0,1)

        // x from front to back, y flat on ground
        f.x = xFront + s * (xBack - xFront); // linear front->back
        f.y = p.stanceYMm;                   // flat on ground
    } else {
        // SWING: foot in air, arcs forward
        float s = (phase - p.duty) / (1.0f - p.duty); // normalize to [0,1)
        f.x = xBack + s * (xFront - xBack);                 // linear back->front
        f.y = p.stanceYMm - p.stepHeightMm * sinf(PI * s); // half-sine lift
    }

    return f;
}