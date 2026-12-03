// PrivateNames.h : the names of the objects a document record OWNS.
//
// A private position or detection model is named after its owner, and that
// name IS the ownership record (CLAUDE.md): no schema field, and an orphan can
// always be traced back to what made it. The spellings live here, once, because
// three places must agree on them: the pages that create and sweep the objects
// (PageAlign, PageGrip, PageVisionTeach), the POR translator, which re-points a
// private name at the target's owner of the same name, and the recipe import
// (session/RecipeBundle), which names what it adopts.
//
// SavedPos::name holds 32 chars; the longest here is 24.
#pragma once

#include <string>

namespace firedog {

// An alignment station's pose: "algn_" + 8-hex uid + "_1" = 15 chars.
inline std::string StationPosName(const std::string& procUid, int station)
{
    return "algn_" + procUid + "_" + std::to_string(station);
}

// The pose a nominal owns: where the camera stands, FOCUSED, over the nominal
// itself. "algn_" + 8 + "_" + 8 + "_c" = 24 chars.
inline std::string NominalCamPosName(const std::string& procUid, const std::string& nomUid)
{
    return "algn_" + procUid + "_" + nomUid + "_c";
}

// A grip profile's inspect pose: "grip_" + 8 + "_i" = 15 chars.
inline std::string GripPosName(const std::string& gripUid)
{
    return "grip_" + gripUid + "_i";
}

// A station's detection model. Tier 1 keeps the original
// `vdet_<procUid>_<station>`, so every procedure taught before tiers existed
// still finds its model; tiers 2 and 3 append `_t<tier>`.
inline std::string StationDetectorName(const std::string& procUid, int station, int tier = 1)
{
    std::string n = "vdet_" + procUid + "_" + std::to_string(station);
    if (tier > 1) n += "_t" + std::to_string(tier);
    return n;
}

// A grip profile's detection model: "vdet_grip_" + 8 = 18 chars.
inline std::string GripDetectorName(const std::string& gripUid)
{
    return "vdet_grip_" + gripUid;
}

} // namespace firedog
