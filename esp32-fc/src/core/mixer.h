// mixer.h - Quad-X-Mixer mit Entsaettigung (Airmode)
//
// Motorreihenfolge wie Betaflight (passt zur Beschriftung der meisten 4in1-ESCs):
//   M1 = hinten rechts, M2 = vorne rechts, M3 = hinten links, M4 = vorne links
//
//            vorne
//    M4 (CW)        M2 (CCW)
//            [FC]
//    M3 (CCW)       M1 (CW)
//            hinten
//
// Drehrichtung "props in" (Betaflight-Standard). Bei "props out" propsOut=true.
#pragma once
#include "fcmath.h"

namespace fc {

struct MixerResult {
    float motor[4] = {0, 0, 0, 0};  // 0..1
    bool saturated = false;
};

// throttle 0..1, roll/pitch/yaw = PID-Ausgaenge (Anteil am Motorbereich)
// airmode=true: Gas wird verschoben, damit die Lageregelung immer Autoritaet hat
MixerResult mixQuadX(float throttle, float roll, float pitch, float yaw, bool airmode, bool propsOut);

}  // namespace fc
