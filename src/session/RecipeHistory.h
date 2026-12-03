// RecipeHistory.h : a recipe's REVISIONS - what it looked like after every Save
// that changed it, who saved it and why (docs/recipe-revision-design.md).
//
// The position journal's idea (core/PositionHistory.h) for recipes:
//   * recorded by DIFF in ProductSession::SaveRecipes and nowhere else - a caller
//     says WHY (`source`), never what;
//   * append-only and kept for ever: `<product>/recipe_history/<uid>.jsonl`, one
//     JSON line per revision carrying the WHOLE recipe, so any one line is enough
//     to put it back;
//   * a Restore never rewrites the file: it loads the old content as unsaved
//     edits and the next Save appends a revision like any other.
// A deleted recipe's file is kept: its last entry is a `delete` holding what it
// was, which is how a deleted recipe comes back.
//
// There is no release step: a revision is a record, never a licence to run.
//
// No ImGui, no ProductSession: plain functions over a file and two recipes.
#pragma once

#include "command/Recipe.h"

#include <cstdint>

#include <string>
#include <vector>

namespace firedog {

struct RecipeRevision {
    int         rev = 0;     // 1..n within this recipe's file
    std::string at;          // UTC ISO-8601 with ms
    std::string by;          // operator id ("" when nobody is signed in)
    std::string action;      // "baseline" | "add" | "save" | "delete"
    std::string source;      // "save" | "save product" | "import <file>" | ...
    std::string note;        // typed by the author, or "restore of rev N"
    std::string name;        // the recipe's name at that revision
    std::string hash;        // RecipeStepsHash of its own steps, 16 hex
    std::string runHash;     // RecipeRunHash (sub-recipes inlined) - what a cycle-time record carries
    int         steps = 0;   // leaf steps
    nlohmann::json recipe;   // RecipeToJson
};

// "<dir>/<uid>.jsonl", or "" for a uid that is not a plain token: a uid is
// never trusted as a path.
std::string RecipeHistoryFile(const std::string& dir, const std::string& uid);

// "2026-12-02T03:11:03.120Z".
std::string RecipeHistoryStamp();
// FNV hash as the 16 hex digits the cycle-time records use.
std::string RecipeHashHex(std::uint64_t h);

// Creates the folder. False (logged) when the line could not be written.
bool AppendRecipeRevision(const std::string& path, const RecipeRevision& r);
// Oldest first, as on disk. A missing file is empty; a bad line is skipped.
std::vector<RecipeRevision> LoadRecipeHistory(const std::string& path);
// How many revisions a file holds, without parsing them. 0 for a missing file.
int CountRecipeRevisions(const std::string& path);
// The recipe uids that have a history file in `dir`, sorted.
std::vector<std::string> ListRecipeHistoryUids(const std::string& dir);

// ---- what changed between two versions of a recipe --------------------------

struct RecipeDiffChange {
    std::string field;           // "position", "variants.65C.volts", "enabled", "name" ...
    std::string before, after;   // "" = not set on that side
};

enum class RecipeDiffKind { Changed, Added, Removed };

struct RecipeDiffRow {
    RecipeDiffKind kind = RecipeDiffKind::Changed;
    std::string    where;   // "3.2" (the step's path), or "recipe" for the recipe's own fields
    std::string    label;   // "move_to_position  'lift'"
    std::vector<RecipeDiffChange> changes;   // Changed only
};

// From `a` to `b`. Steps are paired by PorPairSteps (type + nickname, then
// type), through children and else branches; a step that moved reads as one
// removed and one added. Empty when nothing differs.
std::vector<RecipeDiffRow> DiffRecipes(const Recipe& a, const Recipe& b);

} // namespace firedog
