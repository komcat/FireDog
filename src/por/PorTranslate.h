// PorTranslate.h : the ONE translator of a recipe's references from one
// machine's objects to another's (docs/por-design.md §7.4).
//
// Every uid is per machine, so a recipe written on a SOURCE (a POR master, or a
// recipe bundle exported from another station) is rewritten onto the TARGET's
// own objects, per ParamType, by NAME:
//   * PositionUid  - the target's position of the same device + name, else an
//                    untaught PLACEHOLDER (SavedPos::untaught) with a fresh uid
//                    and the source's name, hidden flag and axis values;
//   * AlignUid / NominalUid / VisionUid / GripUid / TrayUid - the target's object
//                    of that name; a private name (algn_<uid>_..., vdet_<uid>_...,
//                    grip_<uid>_...) through its OWNER's name;
//   * sub_recipe / on_fail - through `recipeUid`, which the caller fills;
//   * PointXyz and a step's own detection model (StepDetectorParams) are
//                    MEASURED: the target's PAIRED step's value (PorPairSteps),
//                    else {} (the untaught point) and "" - or, for a model, what
//                    `adoptModel` returns;
//   * device, pin, light, map, script and picture names cross as they are.
//
// Two callers, one implementation: PlanDeploy (por/PorDeploy) for a whole
// product and PlanRecipeImport (session/RecipeBundle) for one recipe. Nothing
// here writes a byte - it fills a PorTranslateOut.
#pragma once

#include "command/Program.h"
#include "command/Recipe.h"
#include "core/AlignFrame.h"
#include "core/GripProfile.h"
#include "core/SavedPositions.h"
#include "core/WaffleTray.h"
#include "vision/VisionModel.h"

#include <cstddef>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace firedog {

class CommandRegistry;

// The documents of one side that a reference can resolve against.
struct PorRefs {
    const SavedPosMap&              positions;
    const std::vector<AlignProc>&   aligns;
    const std::vector<VisionModel>& vision;
    const std::vector<GripProfile>& grips;
    const std::vector<WaffleTray>&  trays;
};

struct PorPlaceholder {
    std::string device, name, uid;
    std::vector<std::string> uses;   // "recipe 'Load' > 3 move_to_position"
};

// What a translation produced besides the recipes themselves.
struct PorTranslateOut {
    // What could not be translated: written as the source had it, listed here
    // so nobody is surprised.
    std::vector<std::string>    warnings;
    SavedPosMap                 positions;   // the target's, plus the placeholders
    std::vector<PorPlaceholder> placeholders;
    std::vector<std::string>    untaughtPoints;   // "recipe 'Load' > 2.1 detect_object: view_point"
    std::vector<std::string>    untaughtModels;
    int carriedPoints = 0, carriedModels = 0;
};

template <class T>
int PorCountName(const std::vector<T>& v, const std::string& name)
{
    int n = 0;
    for (const T& x : v) n += x.name == name;
    return n;
}

template <class T>
const T* PorByName(const std::vector<T>& v, const std::string& name)
{
    for (const T& x : v) if (x.name == name) return &x;
    return nullptr;
}

// A PointXyz param that holds a real point: an object with numeric X, Y and Z.
bool IsTaughtPoint(const nlohmann::json& params, const std::string& name);

struct PorTranslator {
    PorRefs                m;     // the source
    PorRefs                t;     // the target (its positions are read from res.positions)
    const CommandRegistry& reg;
    PorTranslateOut&       res;   // res.positions must hold the target's before the first call

    std::map<std::string, std::string> recipeUid;   // source recipe uid -> written uid
    // An UNPAIRED step-owned model: the uid to write into the step. Empty (the
    // POR deploy) writes "" - creating one is a button in the Vision detect
    // helper. The recipe import adopts the source's model, flagged untaught.
    std::function<std::string(const VisionModel& src)> adoptModel;

    std::set<std::string> warned;
    std::string           where;   // "recipe 'Load'"
    int                   recipePointsKept = 0, recipePointsUntaught = 0, recipeModelsUntaught = 0;

    void Warn(const std::string& s);
    bool PosUidTaken(const std::string& uid) const;

    // A private name (algn_<procUid>_..., grip_<uid>_..., vdet_<procUid>_...) re-pointed at the
    // target's owner OF THE SAME NAME. The name IS the ownership record (CLAUDE.md), so a
    // private object is matched by its owner, never by its own name.
    bool TranslatePrivate(const std::string& name, std::string* out) const;
    static bool IsPrivate(const std::string& n);

    std::string Position(const std::string& device, const std::string& v, const std::string& use);
    std::string Nominal(const nlohmann::json& merged, const std::string& v);
    std::string RecipeRef(const std::string& v, const char* what);

    std::vector<RecipeStep> Steps(const std::vector<RecipeStep>& ms, const std::vector<RecipeStep>* ts,
                                  std::vector<std::size_t>& path, std::size_t base);
    RecipeStep Step(const RecipeStep& ms, const RecipeStep* ts, std::vector<std::size_t>& path);
    // `tr` is the target's recipe this one replaces (its steps are the twins), or null.
    Recipe TranslateRecipe(const Recipe& mr, const Recipe* tr);
    void   Nodes(std::vector<ProgramNode>& items, const std::string& prog);
};

} // namespace firedog
