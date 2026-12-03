// PorTranslate.cpp : see PorTranslate.h.
#include "por/PorTranslate.h"

#include "por/PorCompare.h"   // PorPairSteps, PorFindPos*

#include "command/CommandRegistry.h"
#include "command/CommandSpec.h"
#include "command/StepDetectors.h"   // IsStepDetectorParam
#include "core/Product.h"     // GenerateUid

#include <algorithm>
#include <cstdio>

namespace firedog {

bool IsTaughtPoint(const nlohmann::json& params, const std::string& name)
{
    const auto it = params.find(name);
    if (it == params.end() || !it->is_object()) return false;
    for (const char* ax : {"X", "Y", "Z"})
        if (!it->contains(ax) || !(*it)[ax].is_number()) return false;
    return true;
}

namespace {

// An object referenced by uid OR name (AlignUid, GripUid, TrayUid, VisionUid): the
// target's object of the source's object's name, written the way the source wrote it.
template <class T, class Find>
std::string Named(PorTranslator& x, const std::vector<T>& mv, const std::vector<T>& tv, Find find,
                  const std::string& v, const char* what)
{
    const T* mo = find(mv, v);
    if (!mo) {
        x.Warn(x.where + ": " + what + " '" + v + "' is not on the master - left as it is");
        return v;
    }
    std::string name = mo->name;
    if (PorTranslator::IsPrivate(name) && !x.TranslatePrivate(name, &name)) {
        x.Warn(x.where + ": private " + what + " '" + mo->name +
               "' - its owner is not on this machine; left as it is");
        return v;
    }
    const int n = PorCountName(tv, name);
    if (n == 0) {
        x.Warn(x.where + ": " + what + " '" + name + "' is not on this machine - left unresolved");
        return v;
    }
    if (n > 1) x.Warn(x.where + ": " + what + " '" + name + "' is named twice here - the first was used");
    const T* to = PorByName(tv, name);
    return v == mo->uid ? to->uid : to->name;
}

} // namespace

void PorTranslator::Warn(const std::string& s)
{
    if (warned.insert(s).second) res.warnings.push_back(s);
}

bool PorTranslator::PosUidTaken(const std::string& uid) const
{
    for (const auto& [dev, list] : res.positions)
        for (const SavedPos& sp : list)
            if (sp.uid == uid) return true;
    return false;
}

bool PorTranslator::TranslatePrivate(const std::string& name, std::string* out) const
{
    const auto split = [&](std::size_t plen, std::string* owner, std::string* tail) {
        const std::string rest = name.substr(plen);
        const std::size_t us   = rest.find('_');
        *owner = rest.substr(0, us);
        *tail  = us == std::string::npos ? "" : rest.substr(us);
    };
    std::string owner, tail;
    if (name.rfind("vdet_step_", 0) == 0) return false;   // a step's own: not a reference
    if (name.rfind("algn_", 0) == 0 || name.rfind("vdet_", 0) == 0) {
        const std::size_t plen = 5;
        split(plen, &owner, &tail);
        const AlignProc* ma = FindAlignProc(m.aligns, owner);
        if (!ma || PorCountName(t.aligns, ma->name) != 1) return false;
        *out = name.substr(0, plen) + PorByName(t.aligns, ma->name)->uid + tail;
        return true;
    }
    if (name.rfind("grip_", 0) == 0) {
        split(5, &owner, &tail);
        const GripProfile* mg = FindGripProfile(m.grips, owner);
        if (!mg || PorCountName(t.grips, mg->name) != 1) return false;
        *out = "grip_" + PorByName(t.grips, mg->name)->uid + tail;
        return true;
    }
    return false;
}

bool PorTranslator::IsPrivate(const std::string& n)
{
    return n.rfind("algn_", 0) == 0 || n.rfind("grip_", 0) == 0 || n.rfind("vdet_", 0) == 0;
}

std::string PorTranslator::Position(const std::string& device, const std::string& v, const std::string& use)
{
    const SavedPos* mp = PorFindPosByUid(m.positions, device, v);
    if (!mp) {
        Warn(where + ": position uid " + v + " on " + device + " is not on the master - left as it is");
        return v;
    }
    std::string name = mp->name;
    if (mp->hidden && IsPrivate(name) && !TranslatePrivate(name, &name)) {
        Warn(where + ": private position '" + std::string(mp->name) +
             "' - its owner is not on this machine; left as it is");
        return v;
    }
    int n = 0;
    if (const SavedPos* tp = PorFindPosByName(res.positions, device, name, &n)) {
        if (n > 1) Warn(where + ": position '" + name + "' on " + device +
                        " is named twice here - the first was used");
        for (PorPlaceholder& ph : res.placeholders)   // a placeholder made earlier
            if (ph.uid == tp->uid && std::find(ph.uses.begin(), ph.uses.end(), use) == ph.uses.end())
                ph.uses.push_back(use);
        return tp->uid;
    }
    // A placeholder: the master's name, hidden flag and axes (a teach writes the axes
    // the row HAS), a fresh uid, and untaught - so nothing ever drives to it.
    SavedPos ph;
    std::snprintf(ph.name, sizeof(ph.name), "%s", name.c_str());
    do ph.uid = GenerateUid(); while (PosUidTaken(ph.uid));
    ph.vals     = mp->vals;
    ph.hidden   = mp->hidden;
    ph.untaught = true;
    // Its variants travel the same way: the master's numbers, untaught, so
    // a run of that model refuses it until it is taught here too.
    for (const auto& [vn, mv] : mp->variants) ph.variants[vn] = SavedPosVariant{mv.vals, true};
    res.positions[device].push_back(ph);
    res.placeholders.push_back({device, name, ph.uid, {use}});
    return ph.uid;
}

std::string PorTranslator::Nominal(const nlohmann::json& merged, const std::string& v)
{
    const AlignProc* ma = FindAlignProc(m.aligns, merged.value("alignment", std::string()));
    const AlignNominal* mn = ma ? FindAlignNominal(*ma, v) : nullptr;
    if (!mn) {
        Warn(where + ": nominal '" + v + "' is not on the master - left as it is");
        return v;
    }
    const AlignProc* ta = PorCountName(t.aligns, ma->name) == 1 ? PorByName(t.aligns, ma->name) : nullptr;
    const AlignNominal* tn = ta ? FindAlignNominal(*ta, mn->name) : nullptr;
    if (!tn) {
        Warn(where + ": nominal '" + mn->name + "' of alignment '" + ma->name +
             "' is not on this machine - left unresolved");
        return v;
    }
    return v == mn->uid ? tn->uid : tn->name;
}

std::string PorTranslator::RecipeRef(const std::string& v, const char* what)
{
    const auto it = recipeUid.find(v);
    if (it != recipeUid.end()) return it->second;
    Warn(where + ": " + what + " names recipe uid " + v + ", not on the master - left as it is");
    return v;
}

std::vector<RecipeStep> PorTranslator::Steps(const std::vector<RecipeStep>& ms,
                                             const std::vector<RecipeStep>* ts,
                                             std::vector<std::size_t>& path, std::size_t base)
{
    static const std::vector<RecipeStep> kNone;
    const std::vector<RecipeStep>& B = ts ? *ts : kNone;
    std::vector<const RecipeStep*> twin(ms.size(), nullptr);
    for (const auto& [i, j] : PorPairSteps(ms, B))
        if (i >= 0 && j >= 0) twin[static_cast<std::size_t>(i)] = &B[static_cast<std::size_t>(j)];
    std::vector<RecipeStep> out;
    out.reserve(ms.size());
    for (std::size_t i = 0; i < ms.size(); ++i) {
        path.push_back(base + i);
        out.push_back(Step(ms[i], twin[i], path));
        path.pop_back();
    }
    return out;
}

RecipeStep PorTranslator::Step(const RecipeStep& ms, const RecipeStep* ts, std::vector<std::size_t>& path)
{
    const std::string label = where + " > " + StepPathLabel(path) + " " + ms.type;
    RecipeStep out = ms;
    out.children.clear();
    out.elseChildren.clear();

    if (ms.type == "sub_recipe" && ms.params.contains("uid") && ms.params["uid"].is_string())
        out.params["uid"] = RecipeRef(ms.params["uid"].get<std::string>(), "sub_recipe");

    if (const CommandSpec* spec = reg.Find(ms.type)) {
        const nlohmann::json merged = EffectiveParams(*spec, ms.params);
        const std::string device = merged.value("device", std::string());
        for (const ParamSpec& p : spec->params) {
            if (!ms.params.contains(p.name)) continue;   // only what the step stores
            const nlohmann::json& v = ms.params[p.name];

            // Measured: the TARGET's paired step's value, else untaught.
            if (p.type == ParamType::PointXyz) {
                if (ts && IsTaughtPoint(ts->params, p.name)) {
                    out.params[p.name] = ts->params[p.name];
                    ++res.carriedPoints;
                    ++recipePointsKept;
                } else {
                    out.params[p.name] = nlohmann::json::object();   // {} = untaught
                    res.untaughtPoints.push_back(label + ": " + p.name);
                    ++recipePointsUntaught;
                }
                continue;
            }
            if (IsStepDetectorParam(ms.type, p.name)) {
                const std::string tm = ts ? ts->params.value(p.name, std::string()) : std::string();
                if (!tm.empty() && FindVisionModel(t.vision, tm)) {
                    out.params[p.name] = tm;
                    ++res.carriedModels;
                } else {
                    std::string adopted;
                    if (adoptModel && v.is_string() && !v.get<std::string>().empty())
                        if (const VisionModel* mm = FindVisionModel(m.vision, v.get<std::string>()))
                            adopted = adoptModel(*mm);
                    out.params[p.name] = adopted;
                    res.untaughtModels.push_back(label);
                    ++recipeModelsUntaught;
                }
                continue;
            }

            if (!v.is_string() || v.get<std::string>().empty()) continue;
            const std::string s = v.get<std::string>();
            switch (p.type) {
            case ParamType::PositionUid: out.params[p.name] = Position(device, s, label); break;
            case ParamType::AlignUid:
                out.params[p.name] = Named(*this, m.aligns, t.aligns,
                    [](const auto& l, const std::string& k) { return FindAlignProc(l, k); }, s, "alignment");
                break;
            case ParamType::NominalUid: out.params[p.name] = Nominal(merged, s); break;
            case ParamType::VisionUid:
                out.params[p.name] = Named(*this, m.vision, t.vision,
                    [](const auto& l, const std::string& k) { return FindVisionModel(l, k); }, s,
                    "detection model");
                break;
            case ParamType::GripUid:
                out.params[p.name] = Named(*this, m.grips, t.grips,
                    [](const auto& l, const std::string& k) { return FindGripProfile(l, k); }, s,
                    "grip profile");
                break;
            case ParamType::TrayUid:
                out.params[p.name] = Named(*this, m.trays, t.trays,
                    [](const auto& l, const std::string& k) { return FindWaffleTray(l, k); }, s, "tray");
                break;
            default:
                break;   // device / pin / light / map / script / picture names cross as they are
            }
        }
    }
    out.children     = Steps(ms.children, ts ? &ts->children : nullptr, path, 0);
    out.elseChildren = Steps(ms.elseChildren, ts ? &ts->elseChildren : nullptr, path, kElseBranchBase);
    return out;
}

Recipe PorTranslator::TranslateRecipe(const Recipe& mr, const Recipe* tr)
{
    where = "recipe '" + mr.name + "'";
    recipePointsKept = recipePointsUntaught = recipeModelsUntaught = 0;
    Recipe out = mr;
    out.uid = recipeUid.at(mr.uid);
    if (!mr.onFailUid.empty()) out.onFailUid = RecipeRef(mr.onFailUid, "on_fail");
    std::vector<std::size_t> path;
    out.steps = Steps(mr.steps, tr ? &tr->steps : nullptr, path, 0);
    return out;
}

void PorTranslator::Nodes(std::vector<ProgramNode>& items, const std::string& prog)
{
    for (ProgramNode& n : items) {
        where = "program '" + prog + "'";
        if (n.IsFolder()) {
            if (!n.alignProcUid.empty())
                n.alignProcUid = Named(*this, m.aligns, t.aligns,
                    [](const auto& l, const std::string& k) { return FindAlignProc(l, k); },
                    n.alignProcUid, "alignment");
            Nodes(n.children, prog);
        } else {
            n.recipeUid = RecipeRef(n.recipeUid, "a node");
        }
    }
}

} // namespace firedog
