// ProductSession.h : the application document — everything the operator's
// *product* consists of (saved positions, motion maps, recipes, programs,
// scripts, alignment procedures, vision detection models) plus the manifest
// they belong to, and the ONE place that knows the product-file /
// config-fallback persistence convention.
//
// UI-THREAD ONLY. No locks, no ImGui, no Workflow/HardwareManager. The engines
// never read this live: they receive a COPY through Env at Start — copy-at-
// Start IS the concurrency contract — which is why mutable collection
// accessors are safe here and dirty tracking can stay snapshot-compare instead
// of observers.
//
// UI selection state (recipeSel_, progSel_, deckSlot_ …) deliberately does NOT
// live here; App resets it in thin wrappers around the load calls, so the
// session never needs a callback back into the UI.
#pragma once

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "command/LuaEngine.h"   // ScriptInfo / ListScripts (no Lua headers leak)
#include "command/Program.h"
#include "command/Recipe.h"
#include "command/RecipeEngine.h"
#include "core/AlignFrame.h"
#include "core/GripProfile.h"
#include "core/MotionMap.h"
#include "core/PositionHistory.h"   // PosChange (the positions change journal)
#include "core/Product.h"
#include "core/SavedPositions.h"
#include "core/WaffleTray.h"
#include "session/RecipeBundle.h"   // RecipeImportPlan
#include "session/RecipeHistory.h"  // RecipeRevision
#include "vision/VisionModel.h"

namespace firedog {

class ProductSession {
public:
    // ---- collections (the UI edits these in place) ----
    SavedPosMap&        Positions()       { return positions_; }
    const SavedPosMap&  Positions() const { return positions_; }
    MotionMapSet&       Maps()            { return maps_; }
    const MotionMapSet& Maps()      const { return maps_; }

    std::vector<Recipe>&       Recipes()       { return recipes_; }
    const std::vector<Recipe>& Recipes() const { return recipes_; }

    std::vector<Program>&       Programs()       { return programs_; }
    const std::vector<Program>& Programs() const { return programs_; }

    std::vector<AlignProc>&       Aligns()       { return aligns_; }
    const std::vector<AlignProc>& Aligns() const { return aligns_; }

    std::vector<VisionModel>&       VisionModels()       { return vision_; }
    const std::vector<VisionModel>& VisionModels() const { return vision_; }

    std::vector<GripProfile>&       Grips()       { return grips_; }
    const std::vector<GripProfile>& Grips() const { return grips_; }

    std::vector<WaffleTray>&       Trays()       { return trays_; }
    const std::vector<WaffleTray>& Trays() const { return trays_; }

    // Scripts are scanned from disk, never edited here (authoring is external).
    const std::vector<ScriptInfo>& Scripts()        const { return scripts_; }
    const std::string&             ScriptsDirUsed() const { return scriptsDirUsed_; }

    // ---- product manifest ----
    const ProductManifest& Product() const { return product_; }
    bool ProductLoaded() const { return product_.Loaded(); }

    // Startup: config-fallback collections first, then the last product if one
    // was remembered. Returns false only when `lastProduct` was named and
    // could not be reloaded (already logged) — the session is usable either way.
    bool LoadInitial(const std::string& lastProduct);

    // File menu. Load/New re-point every collection at the product; Save runs
    // through the manifest entries, dispatching by role. All three also wire
    // DutSession to the product (which auto-closes any open DUT).
    bool LoadProduct(const std::string& name);
    void NewProduct(const char* name);
    void SaveProduct();

    // ---- load / save ----
    void LoadPositions();   // config fallback (startup, before any product)
    void LoadMaps();        // node-edge maps (Mapped Path tab)
    // Product positions file when loaded, else config — AND the change
    // journal: the map is diffed against what was last written or loaded and
    // every visible add / update / rename / delete is appended to
    // PositionHistoryPath() with the signed-in operator and `source` ("hand"
    // for a page button; the teach drain and Restore name theirs). This is the
    // ONE place a position change is recorded: no caller logs its own.
    void SavePositions(const std::string& source = "hand");
    void SaveMaps();        // machine-global: maps reference stable position uids

    // ---- position variants (docs/position-variants-design.md) ----
    // The product's DECLARED variant names, saved in the positions file. Base
    // is implicit ("") and never listed. The header's active-variant combo
    // and a teach can only name one of these, so a typo never makes a variant.
    const std::vector<std::string>& PositionVariants() const { return posVariants_; }
    bool HasPositionVariant(const std::string& v) const;   // "" (base) always true
    // Declare a variant (trimmed, <= 31 chars, unique, not "base"). Saves.
    bool AddPositionVariant(const std::string& name, std::string* err);
    // Drop a declared variant AND every position's entry for it (journalled).
    // Its recipe-step overrides go too (the recipes are left dirty).
    bool DeletePositionVariant(const std::string& name, std::string* err);
    // One row's entry for `variant`: set its values (creating the entry,
    // clearing its untaught) or remove it (the row falls back to base). Both
    // save like any edit. False when the row or the variant is unknown.
    bool SetPositionVariantVals(const std::string& device, const std::string& uid,
                                const std::string& variant,
                                const std::map<std::string, double>& vals);
    bool RevertPositionVariant(const std::string& device, const std::string& uid,
                               const std::string& variant);

    // ---- position change journal (core/PositionHistory.h) ----
    void        SetPositionAuthor(std::string operatorId) { positionAuthor_ = std::move(operatorId); }
    std::string PositionHistoryPath() const;   // beside the positions file in use
    unsigned    PositionHistoryVersion() const { return positionHistoryVer_; }   // bumps per append
    // Write a journal entry's old state back: values (update / delete — a
    // deleted row is re-created under its uid) or the name (rename). Returns
    // false when the row is gone and the entry has nothing to put back.
    bool RestorePosition(const PosChange& entry);

    // Recipes: the product's recipes file when it has one with content, else
    // config/recipes.local.json -> recipes.json. Load/Save keep the dirty
    // baseline in step; RecipesDirty is a snapshot compare (no observers, so
    // the mutable Recipes() ref above stays safe).
    void LoadRecipesFromDisk();
    // `source` is WHY, for the revision history ("save", "import <file>"):
    // which recipes changed is found by diff, never said by the caller.
    void SaveRecipes(const std::string& source = "save");
    // Product "Save through the manifest" pass: write to the manifest's own
    // path/uid, then adopt that uid and re-baseline.
    void SaveRecipesTo(const std::string& path, const std::string& uid);

    // ---- Recipe revisions (session/RecipeHistory.h, docs/recipe-revision-design.md)
    // Every save appends one revision per recipe that changed, to
    // <product>/recipe_history/<uid>.jsonl. Written ONLY by the two saves above.
    std::string RecipeHistoryDir() const;
    unsigned    RecipeHistoryVersion() const { return recipeHistoryVer_; }   // bumps per append
    int         RecipeRevisionCount(const std::string& uid) const;           // cached
    // A note for the NEXT revision of one recipe; consumed by the save that
    // records it, dropped by a reload.
    void        SetRecipeRevisionNote(const std::string& uid, const std::string& note);
    std::string RecipeRevisionNote(const std::string& uid) const;
    // Load a revision's content as UNSAVED edits (in place under its uid; a
    // deleted recipe is added back). History is not touched: the next Save
    // appends a revision noted "restore of rev N". False when the entry holds
    // no usable recipe.
    bool RestoreRecipeRevision(const RecipeRevision& rev);
    std::string RecipesDump() const;    // canonical serialization
    bool RecipesDirty() const { return RecipesDump() != recipesBaseline_; }
    // ONE recipe's unsaved state, against the same load/save moment: true when
    // it differs from its saved form or did not exist then (new / duplicated /
    // pasted). The Recipe Editor's list colours these rows.
    bool RecipeDirty(const Recipe& r) const;

    // Programs (Run page) — same persistence conventions as recipes.
    void LoadProgramsFromDisk();
    void SavePrograms();
    void SaveProgramsTo(const std::string& path, const std::string& uid);
    std::string ProgramsDump() const;
    bool ProgramsDirty() const { return ProgramsDump() != programsBaseline_; }

    // Alignment procedures (the taught O1 local frames) — same persistence
    // conventions as recipes: a document, so explicit Save + dirty baseline,
    // not the autosave-on-edit model positions and maps use.
    void LoadAlignsFromDisk();
    void SaveAligns();
    void SaveAlignsTo(const std::string& path, const std::string& uid);
    std::string AlignsDump() const;
    bool AlignsDirty() const { return AlignsDump() != alignsBaseline_; }

    // Hand-back from an align_solve step (queued on Workflow by the engine
    // worker, drained on the UI thread): store the freshly taught frame against
    // the procedure `uid` and persist. False when the uid is unknown.
    bool ApplyAlignResult(const std::string& uid, const AlignResult& result);

    // Gripped-object profiles — the same document conventions again: how to
    // measure where the object in a gripper's jaws actually sits. Product state
    // rather than machine state, because a lens is part of a product and its
    // detection model is cut from a picture of that product's part.
    void LoadGripsFromDisk();
    void SaveGrips();
    void SaveGripsTo(const std::string& path, const std::string& uid);
    std::string GripsDump() const;
    bool GripsDirty() const { return GripsDump() != gripsBaseline_; }

    // Hand-back from a grip_apply step, by the route align results take: the
    // worker queues, the UI thread drains. It records what the last run
    // MEASURED (evidence, never a reference) and persists. False when the uid
    // is unknown.
    bool ApplyGripResult(const std::string& uid, double dx, double dy);

    // Waffle trays — the same document conventions once more: a grid of
    // positions taught from three corners. Product state like grips: the tray
    // is part of how this product is loaded. Nothing hands back from a run —
    // the cursor a run advances is runtime state on Workflow, never persisted.
    void LoadTraysFromDisk();
    void SaveTrays();
    void SaveTraysTo(const std::string& path, const std::string& uid);
    std::string TraysDump() const;
    bool TraysDirty() const { return TraysDump() != traysBaseline_; }
    // The used-cell set of one tray: `cells` to `used`, or EVERY cell when
    // `cells` is empty. Persists on the spot, like a grip's measurement — the
    // callers are a run's drain and the page's marks, both facts about the
    // fixture that must survive the next click. False when the uid is
    // unknown. The Workflow cursor is NOT touched here (App does both).
    bool SetTrayCellsUsed(const std::string& uid, const std::vector<TrayCell>& cells,
                          bool used);

    // Vision detection models — same persistence conventions as recipes and
    // alignment procedures: a tuned detector is a document, so explicit Save
    // plus a dirty baseline. Half-tuned parameters must not reach the next run.
    void LoadVisionFromDisk();
    void SaveVision();
    void SaveVisionTo(const std::string& path, const std::string& uid);
    std::string VisionDump() const;
    bool VisionDirty() const { return VisionDump() != visionBaseline_; }

    // Where taught template patches live: products/<name>/vision when a product
    // is loaded, else config/vision. Created on demand by the save path — the
    // model JSON stores only the RELATIVE filename, so a product folder can be
    // copied to another machine and still find its templates.
    std::string VisionDir() const;

    // Where a prompt's pictures (ParamType::ImageFile) live: the loaded
    // product's prompt_images/, else <machine root>/config/prompt_images. A
    // picture of how to do a step on THIS product is product state, and a step
    // stores only the file NAME, so a product folder copied to another machine
    // still finds its pictures. Not created here - the editor's Open folder
    // button creates it (OpenFolderInExplorer).
    std::string PromptImagesDir() const;

    // Delete a model AND its taught template file. The .pgm is owned by the
    // model (it is named after its uid), and an orphan would sit in a directory
    // nobody ever looks at — the same reasoning that makes deleting an
    // alignment procedure drop its private station positions.
    bool DeleteVisionModel(const std::string& uid);

    // Copy one model under a new name, its taught patch copied too (never
    // shared - the .pgm is owned by the model it is named after). Returns the
    // new uid, or "" when nothing was copied. App::CopyVisionModelAs is this.
    std::string CopyVisionModelAs(const VisionModel& src, const std::string& newName);

    // detect_object steps each OWN a model (kStepDetectorPrefix). A step copied
    // by Copy/Paste/Duplicate carries its original's uid, so the second step
    // found referencing a model gets its own copy (named after the copy's uid),
    // and a step-owned model no step references is deleted with its patch.
    // Run by SaveRecipes and SaveProduct before anything is written; true when
    // the recipes or the models changed (SaveRecipes then saves the models).
    bool SyncStepDetectors();

    // The ONE writer of a recipe import (session/RecipeBundle.h,
    // docs/recipe-transfer-design.md): the plan's detection models (flagged
    // untaught) and their patches, its scripts and pictures (only where this
    // product has none of that name), its placeholder positions, the adopted
    // alignments / grip profiles / trays, and the recipes - added, or replaced
    // by uid. Everything is APPENDED; nothing of this product's is overwritten
    // but a recipe the plan replaces. Every document it touched is saved, so no
    // half-imported state exists: the caller refuses an import while the
    // recipes are dirty. `source` names the file for the positions journal.
    // Returns the root recipe's uid here.
    std::string ApplyRecipeImport(const RecipeImportPlan& plan, const std::string& source);

    // Copy every current model's taught patch from `fromDir` into `toDir`.
    // Used when a new product inherits the in-memory models: a reference across
    // product folders would break the moment either one is moved.
    void CopyVisionTemplates(const std::string& fromDir, const std::string& toDir) const;

    // Scripts: the product's scripts/ dir when it has one with content, else
    // the machine's (MachineScriptsDir), listed together with the shipped
    // config/scripts. ScriptsDirUsed() reports the dir ACTUALLY scanned.
    std::string ScriptsDir() const;
    void LoadScriptsList();

    // ---- engine hand-off ----
    // The ONE place a run's Env is built. Copy-at-Start is the concurrency
    // contract: the engines get a snapshot of the document and never read the
    // session again, so a run is immune to edits made while it executes.
    // Every launch site goes through these — hand-copying the three fields is
    // how a caller ends up forgetting the library and breaking sub_recipe.
    // `variant` is the POSITION VARIANT the run moves by ("" = base): the
    // positions are overlaid HERE, once (ApplyPositionVariant), so no mover
    // learns what a variant is. An undeclared variant is the caller's refusal
    // to make (HasPositionVariant) - this only builds.
    RecipeEngine::Env MakeRecipeEnv(const std::string& variant = std::string()) const;
    LuaEngine::Env    MakeLuaEnv(const std::string& variant = std::string()) const;

    // Teach hand-backs from save_position steps (queued on Workflow by engine
    // worker threads, drained on the UI thread): merge by name — the app-side
    // uid wins for existing names so recipe references stay stable — then
    // persist once per batch. No-op for an empty batch. A row handed back with
    // ONE `variants` entry was taught under that variant
    // (ExecutionContext::QueueTaught): its values land in the variant, never
    // the base; a row it would CREATE gets them as its base values.
    // `source` names the run for the journal ("recipe <name>" / "script <name>").
    void MergeTaughtPositions(const std::vector<std::pair<std::string, SavedPos>>& taught,
                              const std::string& source);

    // Give a device its first row — a zeroed "Home" over `axes` — if it has
    // none yet, and persist it. No-op (returns false) once the device has any
    // position, so it is cheap to call every frame.
    //
    // The row carries a freshly minted uid, which is exactly why it must be
    // SAVED at birth: an unsaved uid would differ on the next launch, and
    // anything that referenced it (a map node, a recipe's move_to) would break.
    bool SeedHomePosition(const std::string& device,
                          const std::vector<std::string>& axes);

private:
    ProductManifest product_;
    SavedPosMap     positions_;
    // The journal's reference: what the positions file held when it was last
    // loaded or written. SavePositions diffs against it, then adopts the new
    // map. Not a dirty baseline — positions autosave — but the same idea.
    SavedPosMap     positionsBaseline_;
    std::vector<std::string> posVariants_;  // declared variant names (positions file)
    std::string     positionAuthor_;        // signed-in operator id (App::LogIn)
    unsigned        positionHistoryVer_ = 0;
    MotionMapSet    maps_;

    std::vector<Recipe> recipes_;
    std::string         recipesUid_;        // file uid (product integrity check)
    std::string         recipesBaseline_;   // serialized state at load/save
    std::map<std::string, std::string> recipeBaselineByUid_;   // ...per recipe, by uid
    void RebaselineRecipes();   // sets BOTH baselines - the only writer of either
    // The revision history's one writer: diffs recipes_ against
    // recipeBaselineByUid_, so it runs after a successful write and BEFORE
    // RebaselineRecipes.
    void RecordRecipeRevisions(const std::string& source);
    unsigned recipeHistoryVer_ = 0;
    std::map<std::string, std::string> recipeNotes_;        // uid -> note for its next revision
    mutable std::string                recipeRevCountDir_;  // what recipeRevCount_ was counted in
    mutable std::map<std::string, int> recipeRevCount_;

    std::vector<Program> programs_;
    std::string          programsUid_;
    std::string          programsBaseline_;

    std::vector<AlignProc> aligns_;
    std::string            alignsUid_;
    std::string            alignsBaseline_;

    std::vector<VisionModel> vision_;
    std::string              visionUid_;
    std::string              visionBaseline_;

    std::vector<GripProfile> grips_;
    std::string              gripsUid_;
    std::string              gripsBaseline_;

    std::vector<WaffleTray> trays_;
    std::string             traysUid_;
    std::string             traysBaseline_;

    std::vector<ScriptInfo> scripts_;
    std::string             scriptsDirUsed_;   // the dir the list came from
};

} // namespace firedog
