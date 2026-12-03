// RecipeBundle.h : ONE recipe as a file that can be carried to another machine
// and imported there (docs/recipe-transfer-design.md).
//
// A bundle holds the recipe, every recipe it calls (sub_recipe, on_fail), and
// what those steps REFER to: the saved positions, the alignment procedures,
// grip profiles and waffle trays, the detection models with their taught
// patches, the product scripts and the prompt pictures.
//
// Every uid is per machine and everything taught describes ONE machine, so an
// import never trusts another machine's numbers. It goes through the POR
// translator (por/PorTranslate), the one implementation of "this reference, on
// that machine":
//   * a reference resolves to THIS product's object of the same NAME;
//   * a position this product lacks becomes an untaught PLACEHOLDER;
//   * a taught point (PointXyz) arrives as {} - the untaught point;
//   * an alignment, grip profile or tray this product lacks is ADOPTED: its
//     settings and local-frame nominals come in, its poses as untaught
//     placeholders, its tray corners untaught, its grip reference cleared;
//   * a detection model comes in with its settings and patch, flagged
//     VisionModel::untaught - a starting point a run refuses until an Admin
//     re-teaches or accepts it;
//   * a recipe REPLACED here keeps this machine's points and models on the
//     steps PorPairSteps pairs.
// Machine state never travels: device registration, needle calibration,
// transforms, maps, and anything that lives only at run time (beacons, datums,
// object results, registered objects).
//
// No ImGui, no ProductSession, and nothing here writes the product: Build and
// Plan are pure, ProductSession::ApplyRecipeImport is the one writer.
#pragma once

#include "por/PorTranslate.h"

#include <map>
#include <string>
#include <vector>

namespace firedog {

class CommandRegistry;

inline constexpr const char* kRecipeBundleExt    = ".fdrecipe";
inline constexpr const char* kRecipeBundleFormat = "firedog.recipe";
inline constexpr int         kRecipeBundleVersion = 1;

struct RecipeBundle {
    std::string product, exportedAt, exportedBy;
    std::string rootUid;
    std::vector<Recipe>      recipes;    // the root and every recipe it reaches
    SavedPosMap              positions;  // only the rows something here names
    std::vector<AlignProc>   aligns;     // frame and run history stripped
    std::vector<GripProfile> grips;
    std::vector<WaffleTray>  trays;
    std::vector<VisionModel> vision;
    // "vision/<file>", "scripts/<file>", "prompt_images/<file>" -> the bytes.
    std::map<std::string, std::string> files;
    // A step stores a script as a PATH on the exporting machine: path -> the
    // file name carried under "scripts/", so the import can re-point it.
    std::map<std::string, std::string> scriptPaths;

    const Recipe* Root() const;
};

// What an export reads. All by reference: build and drop in one call.
struct RecipeBundleSource {
    const std::vector<Recipe>& recipes;
    PorRefs                    refs;
    std::string visionDir, scriptsDir, imagesDir;
    std::string product, exportedBy;
};

// The bundle for `root`. `notes` (may be null) gets what was referenced but
// could not be carried (a missing patch file, a script that cannot be read).
RecipeBundle BuildRecipeBundle(const Recipe& root, const RecipeBundleSource& src,
                               const CommandRegistry& reg, std::vector<std::string>* notes);

// Never over an existing file. False + `err` on any failure.
bool SaveRecipeBundleFile(const std::string& path, const RecipeBundle& b, std::string* err);
bool LoadRecipeBundleFile(const std::string& path, RecipeBundle* out, std::string* err);

// A file name for a recipe's export: its name with everything but
// alphanumerics, '-' and '_' replaced, plus a time stamp and the extension.
std::string RecipeBundleFileName(const std::string& recipeName);

// ---- import -----------------------------------------------------------------

enum class RecipeImportAction {
    AddCopy,       // a new recipe; "<name> (imported)" when the name is taken
    UseExisting,   // this product's recipe of that name is linked, nothing written
    Replace,       // this product's recipe is replaced; paired steps keep what was taught here
};
const char* RecipeImportActionName(RecipeImportAction a);

struct RecipeImportTarget {
    const std::vector<Recipe>&      recipes;
    PorRefs                         refs;
    const std::vector<std::string>& variants;   // declared position variants
    std::string scriptsDir, imagesDir;
};

// Source recipe uid -> action. The root is added as a copy; a recipe it calls
// that this product already has by name is reused.
std::map<std::string, RecipeImportAction>
DefaultRecipeImportActions(const RecipeBundle& b, const std::vector<Recipe>& targetRecipes);

struct RecipeImportModel {
    VisionModel model;          // fresh uid, untaught
    std::string patch, thumb;   // file bytes; "" = none
};

struct RecipeImportFile {
    std::string dir;    // "scripts" | "prompt_images"
    std::string name;
    std::string bytes;
};

struct RecipeImportRow {
    std::string        sourceUid, sourceName;
    RecipeImportAction action = RecipeImportAction::AddCopy;   // what will happen
    bool               existsHere = false;   // a recipe of that name is in this product
    bool               needed = true;        // false: nothing written reaches it
    std::string        writtenName;          // the name it will have here
    std::string        detail;               // "12 steps, 2 point(s) untaught"
};

// warnings / positions / placeholders / untaughtPoints / untaughtModels are the
// translator's own output.
struct RecipeImportPlan : PorTranslateOut {
    std::vector<RecipeImportRow> rows;      // one per recipe in the bundle
    std::vector<Recipe>          add;       // new recipes
    std::vector<Recipe>          replace;   // by uid, in place
    std::string                  rootUid;   // the root's uid in this product

    std::vector<AlignProc>         aligns;   // ADOPTED: appended to the product's
    std::vector<GripProfile>       grips;
    std::vector<WaffleTray>        trays;
    std::vector<RecipeImportModel> models;
    std::vector<RecipeImportFile>  files;    // missing here: written
    std::vector<std::string>       adopted;  // one line per adopted / reused object
    int matchedPositions = 0;
};

RecipeImportPlan PlanRecipeImport(const RecipeBundle& b,
                                  const std::map<std::string, RecipeImportAction>& actions,
                                  const RecipeImportTarget& target, const CommandRegistry& reg);

} // namespace firedog
