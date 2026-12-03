// PorDeploy.cpp : see PorDeploy.h.
#include "por/PorDeploy.h"

#include "por/PorTranslate.h"

#include "command/CommandRegistry.h"
#include "command/CommandSpec.h"
#include "command/StepDetectors.h"   // IsStepDetectorParam
#include "core/Product.h"     // GenerateUid

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <set>
#include <system_error>

namespace firedog {

const char* PorPlanActionName(PorPlanAction a)
{
    switch (a) {
    case PorPlanAction::Add:     return "add";
    case PorPlanAction::Replace: return "replace";
    case PorPlanAction::Same:    return "unchanged";
    case PorPlanAction::Keep:    return "keep (target only)";
    case PorPlanAction::Remove:  return "remove (target only)";
    }
    return "?";
}

namespace {

namespace fs = std::filesystem;


std::string ProductDir(const PorSide& s) { return s.root + "/products/" + s.product; }

// Byte-for-byte; a file that cannot be read is "different".
bool SameFile(const std::string& a, const std::string& b)
{
    std::ifstream fa(a, std::ios::binary), fb(b, std::ios::binary);
    if (!fa || !fb) return false;
    const std::string sa((std::istreambuf_iterator<char>(fa)), std::istreambuf_iterator<char>());
    const std::string sb((std::istreambuf_iterator<char>(fb)), std::istreambuf_iterator<char>());
    return sa == sb;
}


std::string Detail(int steps, int kept, int untaught, int models)
{
    std::string d = std::to_string(steps) + " step" + (steps == 1 ? "" : "s");
    if (kept)     d += ", " + std::to_string(kept) + " point(s) kept from this machine";
    if (untaught) d += ", " + std::to_string(untaught) + " point(s) untaught";
    if (models)   d += ", " + std::to_string(models) + " model(s) untaught";
    return d;
}

PorFixItem Blocker(PorFixKind kind, const std::string& what, const std::string& fix)
{
    PorFixItem i;
    i.kind = kind;
    i.what = what;
    i.fix  = fix;
    return i;
}

} // namespace

PorDeployPlan PlanDeploy(const PorSide& master, const PorSide& target, const CommandRegistry& reg,
                         const PorFixList& fixes, const PorDeployOptions& opt)
{
    PorDeployPlan plan;
    const PorSide& m = master;
    const PorSide& t = target;

    // ---- Blockers (§7.2) ----
    if (!m.Loaded())
        plan.blockers.push_back(Blocker(PorFixKind::MasterBroken, "product '" + m.product + "' on the master",
                                        "the master root has no such product"));
    if (!t.Loaded())
        plan.blockers.push_back(Blocker(PorFixKind::Configure, "product '" + t.product + "' on this machine",
                                        "this machine has no such product yet - a first deploy comes "
                                        "in a later version (phase 4d); create the product here first"));
    for (const PorFixItem& f : fixes.items)
        if (!(f.kind == PorFixKind::Teach && f.teachAfterDeploy)) plan.blockers.push_back(f);
    const auto twice = [&](const auto& list, const char* what, bool onMaster) {
        std::map<std::string, int> n;
        for (const auto& x : list) ++n[x.name];
        for (const auto& [name, c] : n)
            if (c > 1)
                plan.blockers.push_back(Blocker(
                    onMaster ? PorFixKind::MasterBroken : PorFixKind::Names,
                    std::string(what) + " '" + name + "' (named " + std::to_string(c) + " times" +
                        (onMaster ? " on the master)" : " here)"),
                    onMaster ? "rename on the master so each name is one " + std::string(what)
                             : "rename on this machine so the name points at one " + std::string(what)));
    };
    twice(m.recipes, "recipe", true);
    twice(t.recipes, "recipe", false);
    twice(m.programs, "program", true);
    twice(t.programs, "program", false);

    // ---- Translate (even when blocked: the preview still says what it would be) ----
    plan.positions = t.positions;
    const auto refs = [](const PorSide& s) { return PorRefs{s.positions, s.aligns, s.vision, s.grips, s.trays}; };
    PorTranslator tr{refs(m), refs(t), reg, plan};

    // Recipe uids first: a sub_recipe or on_fail may name a recipe later in the file.
    std::set<std::string> takenRecipe;
    for (const Recipe& r : t.recipes) takenRecipe.insert(r.uid);
    for (const Recipe& r : m.recipes) {
        if (PorCountName(t.recipes, r.name) == 1) { tr.recipeUid[r.uid] = PorByName(t.recipes, r.name)->uid; continue; }
        std::string uid = r.uid;   // a recipe new here keeps the master's uid when it is free
        while (uid.empty() || takenRecipe.count(uid)) uid = GenerateUid();
        takenRecipe.insert(uid);
        tr.recipeUid[r.uid] = uid;
    }

    std::map<std::string, Recipe> written;   // by name
    std::map<std::string, std::string> detail;
    for (const Recipe& r : m.recipes) {
        if (written.count(r.name)) continue;   // named twice on the master: blocked above
        const Recipe* old = PorCountName(t.recipes, r.name) == 1 ? PorByName(t.recipes, r.name) : nullptr;
        written[r.name] = tr.TranslateRecipe(r, old);
        detail[r.name]  = Detail(static_cast<int>(CountLeafSteps(r.steps)), tr.recipePointsKept,
                                 tr.recipePointsUntaught, tr.recipeModelsUntaught);
    }
    // The target's order is kept: a replaced recipe stays where it was, new ones are appended.
    std::set<std::string> placed;
    for (const Recipe& r : t.recipes) {
        const auto w = written.find(r.name);
        if (w != written.end() && !placed.count(r.name)) {
            const bool same = RecipeToJson(w->second) == RecipeToJson(r);
            plan.recipes.push_back(w->second);
            plan.recipeItems.push_back({same ? PorPlanAction::Same : PorPlanAction::Replace, r.name,
                                        detail[r.name]});
            placed.insert(r.name);
        } else if (w == written.end()) {
            if (!opt.removeTargetOnly) plan.recipes.push_back(r);
            plan.recipeItems.push_back({opt.removeTargetOnly ? PorPlanAction::Remove : PorPlanAction::Keep,
                                        r.name, ""});
        }
    }
    for (const Recipe& r : m.recipes) {
        if (placed.count(r.name)) continue;
        placed.insert(r.name);
        plan.recipes.push_back(written[r.name]);
        plan.recipeItems.push_back({PorPlanAction::Add, r.name, detail[r.name]});
    }

    // Programs: a program the target has keeps ITS uid (a DUT's $run names it).
    std::set<std::string> takenProg;
    for (const Program& p : t.programs) takenProg.insert(p.uid);
    std::map<std::string, Program> writtenProg;
    for (const Program& p : m.programs) {
        if (writtenProg.count(p.name)) continue;
        Program out = p;
        if (PorCountName(t.programs, p.name) == 1) {
            out.uid = PorByName(t.programs, p.name)->uid;
        } else {
            while (out.uid.empty() || takenProg.count(out.uid)) out.uid = GenerateUid();
            takenProg.insert(out.uid);
        }
        for (ProgramSlot& s : out.slots) tr.Nodes(s.items, p.name);
        writtenProg[p.name] = std::move(out);
    }
    std::set<std::string> placedProg;
    for (const Program& p : t.programs) {
        const auto w = writtenProg.find(p.name);
        if (w != writtenProg.end() && !placedProg.count(p.name)) {
            const bool same = ProgramToJson(w->second) == ProgramToJson(p);
            plan.programs.push_back(w->second);
            plan.programItems.push_back({same ? PorPlanAction::Same : PorPlanAction::Replace, p.name,
                                         std::to_string(w->second.slots.size()) + " slot(s)"});
            placedProg.insert(p.name);
        } else if (w == writtenProg.end()) {
            if (!opt.removeTargetOnly) plan.programs.push_back(p);
            plan.programItems.push_back({opt.removeTargetOnly ? PorPlanAction::Remove : PorPlanAction::Keep,
                                         p.name, ""});
        }
    }
    for (const Program& p : m.programs) {
        if (placedProg.count(p.name)) continue;
        placedProg.insert(p.name);
        plan.programs.push_back(writtenProg[p.name]);
        plan.programItems.push_back({PorPlanAction::Add, p.name,
                                     std::to_string(writtenProg[p.name].slots.size()) + " slot(s)"});
    }

    // Product files: the master's are copied over; the target's own are kept (§7.3).
    const auto files = [&](const std::set<std::string>& mine, const std::set<std::string>& theirs,
                           const char* sub, std::vector<std::string>* copy) {
        for (const std::string& f : mine) {
            const std::string a = ProductDir(m) + "/" + sub + "/" + f;
            const std::string b = ProductDir(t) + "/" + sub + "/" + f;
            const bool has = theirs.count(f) > 0;
            const bool same = has && SameFile(a, b);
            if (!same) copy->push_back(f);
            plan.fileItems.push_back({!has ? PorPlanAction::Add : same ? PorPlanAction::Same
                                                                       : PorPlanAction::Replace,
                                      std::string(sub) + "/" + f, ""});
        }
        for (const std::string& f : theirs)
            if (!mine.count(f)) plan.fileItems.push_back({PorPlanAction::Keep, std::string(sub) + "/" + f, ""});
    };
    files(m.productScripts, t.productScripts, "scripts", &plan.scripts);
    files(m.productImages, t.productImages, "prompt_images", &plan.images);

    return plan;
}

} // namespace firedog
