// RecipeBundle.cpp : see RecipeBundle.h.
#include "session/RecipeBundle.h"

#include "por/PorCompare.h"   // PorFindPosByUid / PorFindPosByName

#include "command/CommandRegistry.h"
#include "command/CommandSpec.h"
#include "command/ExecutionContext.h"   // IsSystemScript / IsShippedScript
#include "command/StepDetectors.h"      // IsStepDetectorParam
#include "core/PrivateNames.h"
#include "core/Product.h"               // GenerateUid / NowStamp

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <set>
#include <system_error>

namespace firedog {

namespace {

namespace fs = std::filesystem;

// ---- bytes ------------------------------------------------------------------

bool ReadFileBytes(const std::string& path, std::string* out)
{
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    out->assign((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    return true;
}

const char kB64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

std::string Base64Encode(const std::string& in)
{
    std::string out;
    out.reserve((in.size() + 2) / 3 * 4);
    std::size_t i = 0;
    for (; i + 2 < in.size(); i += 3) {
        const unsigned v = (static_cast<unsigned char>(in[i]) << 16) |
                           (static_cast<unsigned char>(in[i + 1]) << 8) |
                           static_cast<unsigned char>(in[i + 2]);
        out += kB64[(v >> 18) & 63];
        out += kB64[(v >> 12) & 63];
        out += kB64[(v >> 6) & 63];
        out += kB64[v & 63];
    }
    if (i + 1 == in.size()) {
        const unsigned v = static_cast<unsigned char>(in[i]) << 16;
        out += kB64[(v >> 18) & 63];
        out += kB64[(v >> 12) & 63];
        out += "==";
    } else if (i + 2 == in.size()) {
        const unsigned v = (static_cast<unsigned char>(in[i]) << 16) |
                           (static_cast<unsigned char>(in[i + 1]) << 8);
        out += kB64[(v >> 18) & 63];
        out += kB64[(v >> 12) & 63];
        out += kB64[(v >> 6) & 63];
        out += '=';
    }
    return out;
}

// Tolerant: anything outside the alphabet (padding, a stray newline) is skipped.
std::string Base64Decode(const std::string& in)
{
    int table[256];
    std::fill(std::begin(table), std::end(table), -1);
    for (int i = 0; i < 64; ++i) table[static_cast<unsigned char>(kB64[i])] = i;
    std::string out;
    out.reserve(in.size() / 4 * 3);
    unsigned acc = 0;
    int bits = 0;
    for (const char c : in) {
        const int d = table[static_cast<unsigned char>(c)];
        if (d < 0) continue;
        acc = (acc << 6) | static_cast<unsigned>(d);
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            out += static_cast<char>((acc >> bits) & 0xFF);
        }
    }
    return out;
}

// ---- positions as JSON (the positions file's own row shape) -----------------

nlohmann::json PosToJson(const SavedPos& p)
{
    nlohmann::json row;
    row["uid"]  = p.uid;
    row["name"] = std::string(p.name);
    if (p.hidden) row["hidden"] = true;
    row["axes"] = p.vals;
    if (!p.variants.empty()) {
        nlohmann::json vs = nlohmann::json::object();
        for (const auto& [vn, var] : p.variants) vs[vn] = {{"axes", var.vals}};
        row["variants"] = std::move(vs);
    }
    return row;
}

void AxesFromJson(const nlohmann::json& obj, std::map<std::string, double>* out)
{
    if (!obj.contains("axes") || !obj["axes"].is_object()) return;
    for (const auto& [axis, v] : obj["axes"].items())
        if (v.is_number()) (*out)[axis] = v.get<double>();
}

SavedPos PosFromJson(const nlohmann::json& row)
{
    SavedPos p;
    std::snprintf(p.name, sizeof(p.name), "%s", row.value("name", std::string("Pos")).c_str());
    p.uid    = row.value("uid", std::string());
    p.hidden = row.value("hidden", false);
    AxesFromJson(row, &p.vals);
    if (row.contains("variants") && row["variants"].is_object())
        for (const auto& [vn, vrow] : row["variants"].items()) {
            if (vn.empty() || !vrow.is_object()) continue;
            SavedPosVariant var;
            AxesFromJson(vrow, &var.vals);
            p.variants[vn] = std::move(var);
        }
    return p;
}

// The owner uid inside a private name: "algn_<uid>_1" -> "<uid>".
std::string OwnerOf(const std::string& name, std::size_t prefixLen)
{
    const std::string rest = name.substr(prefixLen);
    return rest.substr(0, rest.find('_'));
}

// Every recipe uid a recipe names: its sub_recipe steps (disabled ones too -
// they can be switched back on) and its on_fail.
void RecipeRefs(const Recipe& r, std::vector<std::string>* out)
{
    if (!r.onFailUid.empty()) out->push_back(r.onFailUid);
    std::function<void(const std::vector<RecipeStep>&)> walk = [&](const std::vector<RecipeStep>& steps) {
        for (const RecipeStep& s : steps) {
            if (s.type == "sub_recipe" && s.params.is_object() && s.params.contains("uid") &&
                s.params["uid"].is_string())
                out->push_back(s.params["uid"].get<std::string>());
            walk(s.children);
            walk(s.elseChildren);
        }
    };
    walk(r.steps);
}

// ---- export -----------------------------------------------------------------

struct Collector {
    const RecipeBundleSource& src;
    const CommandRegistry&    reg;
    RecipeBundle&             b;
    std::vector<std::string>* notes;

    std::set<std::string> seenRecipe, seenPos, seenAlign, seenGrip, seenTray, seenModel;

    void Note(const std::string& s)
    {
        if (notes && std::find(notes->begin(), notes->end(), s) == notes->end()) notes->push_back(s);
    }

    void AddFile(const std::string& key, const std::string& path, const std::string& what)
    {
        if (b.files.count(key)) return;
        std::string bytes;
        if (ReadFileBytes(path, &bytes)) b.files[key] = std::move(bytes);
        else Note(what + ": " + path + " could not be read - not carried");
    }

    void AddRecipe(const Recipe& r)
    {
        if (!seenRecipe.insert(r.uid).second) return;
        b.recipes.push_back(r);
        if (!r.onFailUid.empty()) {
            if (const Recipe* f = RecipeByUid(src.recipes, r.onFailUid)) AddRecipe(*f);
            else Note("recipe '" + r.name + "': its on-fail recipe is not in this product");
        }
        Steps(r.steps, "recipe '" + r.name + "'");
    }

    void Steps(const std::vector<RecipeStep>& steps, const std::string& where)
    {
        for (const RecipeStep& s : steps) {
            Step(s, where);
            Steps(s.children, where);
            Steps(s.elseChildren, where);
        }
    }

    void Step(const RecipeStep& s, const std::string& where)
    {
        if (!s.params.is_object()) return;
        if (s.type == "sub_recipe" && s.params.contains("uid") && s.params["uid"].is_string()) {
            const std::string uid = s.params["uid"].get<std::string>();
            if (const Recipe* r = RecipeByUid(src.recipes, uid)) AddRecipe(*r);
            else Note(where + ": a sub_recipe names a recipe that is not in this product");
        }
        const CommandSpec* spec = reg.Find(s.type);
        if (!spec) return;
        const nlohmann::json merged = EffectiveParams(*spec, s.params);
        const std::string device = merged.value("device", std::string());
        for (const ParamSpec& p : spec->params) {
            if (!s.params.contains(p.name)) continue;
            const nlohmann::json& v = s.params[p.name];
            if (!v.is_string() || v.get<std::string>().empty()) continue;
            const std::string val = v.get<std::string>();
            if (IsStepDetectorParam(s.type, p.name)) { AddModel(val); continue; }
            switch (p.type) {
            case ParamType::PositionUid: AddPosition(device, val); break;
            case ParamType::AlignUid:    AddAlign(val); break;
            case ParamType::GripUid:     AddGrip(val); break;
            case ParamType::TrayUid:     AddTray(val); break;
            case ParamType::VisionUid:   AddModel(val); break;
            case ParamType::ScriptFile:  AddScript(val); break;
            case ParamType::ImageFile:
                AddFile("prompt_images/" + val, src.imagesDir + "/" + val, "prompt picture");
                break;
            default: break;
            }
        }
    }

    void AddPosition(const std::string& device, const std::string& uid)
    {
        if (uid.empty()) return;
        const SavedPos* sp = PorFindPosByUid(src.refs.positions, device, uid);
        if (!sp) return;   // the editor already flags it; nothing to carry
        if (!seenPos.insert(device + '\x1f' + uid).second) return;
        b.positions[device].push_back(*sp);
        // A private pose named directly: its owner comes too, or the import
        // could not say whose pose it is.
        const std::string name = sp->name;
        if (sp->hidden && name.rfind("algn_", 0) == 0) AddAlign(OwnerOf(name, 5));
        if (sp->hidden && name.rfind("grip_", 0) == 0) AddGrip(OwnerOf(name, 5));
    }

    void AddModel(const std::string& uidOrName)
    {
        const VisionModel* m = FindVisionModel(src.refs.vision, uidOrName);
        if (!m || !seenModel.insert(m->uid).second) return;
        b.vision.push_back(*m);
        const VisionModel model = *m;   // the lists below never grow, but stay clear of it
        if (!model.templateFile.empty())
            AddFile("vision/" + model.templateFile, src.visionDir + "/" + model.templateFile,
                    "patch of detection model '" + model.name + "'");
        {
            std::error_code ec;
            const std::string thumb = src.visionDir + "/" + ViewThumbFile(model.uid);
            if (fs::is_regular_file(thumb, ec))
                AddFile("vision/" + ViewThumbFile(model.uid), thumb, "view thumbnail");
        }
        // A private model named directly (vision_detect on a station's model).
        if (model.name.rfind(kStepDetectorPrefix, 0) == 0) return;
        if (model.name.rfind("vdet_grip_", 0) == 0) AddGrip(model.name.substr(10));
        else if (model.name.rfind("vdet_", 0) == 0) AddAlign(OwnerOf(model.name, 5));
    }

    void AddAlign(const std::string& uidOrName)
    {
        const AlignProc* a = FindAlignProc(src.refs.aligns, uidOrName);
        if (!a || !seenAlign.insert(a->uid).second) return;
        AlignProc copy = *a;
        copy.result = AlignResult{};   // a frame describes one part on one machine
        copy.runs.clear();
        b.aligns.push_back(copy);
        for (const AlignStation* st : {&copy.s1, &copy.s2}) {
            AddPosition(copy.device, st->posUid);
            for (int t = 1; t <= kAlignDetectTiers; ++t) AddModel(AlignTierDetector(*st, t));
        }
        for (const AlignNominal& n : copy.nominals) AddPosition(copy.device, n.camUid);
    }

    void AddGrip(const std::string& uidOrName)
    {
        const GripProfile* g = FindGripProfile(src.refs.grips, uidOrName);
        if (!g || !seenGrip.insert(g->uid).second) return;
        const GripProfile copy = *g;
        b.grips.push_back(copy);
        AddPosition(copy.device, copy.inspectUid);
        AddModel(copy.detector);
    }

    void AddTray(const std::string& uidOrName)
    {
        const WaffleTray* t = FindWaffleTray(src.refs.trays, uidOrName);
        if (!t || !seenTray.insert(t->uid).second) return;
        b.trays.push_back(*t);
    }

    void AddScript(const std::string& path)
    {
        // A standard script and a shipped one arrive with the exe.
        if (IsSystemScript(path) || IsShippedScript(path)) return;
        const std::string file = fs::path(path).filename().string();
        if (file.empty()) return;
        AddFile("scripts/" + file, path, "script");
        if (b.files.count("scripts/" + file)) b.scriptPaths[path] = file;
    }
};

} // namespace

const Recipe* RecipeBundle::Root() const { return RecipeByUid(recipes, rootUid); }

RecipeBundle BuildRecipeBundle(const Recipe& root, const RecipeBundleSource& src,
                               const CommandRegistry& reg, std::vector<std::string>* notes)
{
    RecipeBundle b;
    b.product    = src.product;
    b.exportedBy = src.exportedBy;
    b.exportedAt = NowStamp();
    b.rootUid    = root.uid;
    Collector c{src, reg, b, notes, {}, {}, {}, {}, {}, {}};
    c.AddRecipe(root);
    return b;
}

std::string RecipeBundleFileName(const std::string& recipeName)
{
    std::string n;
    for (const char ch : recipeName) {
        const unsigned char u = static_cast<unsigned char>(ch);
        n += (std::isalnum(u) || ch == '-' || ch == '_') ? ch : '_';
    }
    if (n.empty()) n = "recipe";
    const std::time_t now = std::time(nullptr);
    std::tm tmv{};
    localtime_s(&tmv, &now);
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "_%Y%m%d_%H%M%S", &tmv);
    return n + stamp + kRecipeBundleExt;
}

bool SaveRecipeBundleFile(const std::string& path, const RecipeBundle& b, std::string* err)
{
    const auto fail = [&](const std::string& why) {
        if (err) *err = why;
        return false;
    };
    std::error_code ec;
    if (fs::exists(path, ec)) return fail(path + " already exists");

    nlohmann::json j;
    j["format"]      = kRecipeBundleFormat;
    j["version"]     = kRecipeBundleVersion;
    j["product"]     = b.product;
    j["exported_at"] = b.exportedAt;
    j["exported_by"] = b.exportedBy;
    j["root"]        = b.rootUid;
    nlohmann::json recipes = nlohmann::json::array();
    for (const Recipe& r : b.recipes) recipes.push_back(RecipeToJson(r));
    j["recipes"] = std::move(recipes);
    nlohmann::json positions = nlohmann::json::object();
    for (const auto& [dev, list] : b.positions) {
        nlohmann::json rows = nlohmann::json::array();
        for (const SavedPos& p : list) rows.push_back(PosToJson(p));
        positions[dev] = std::move(rows);
    }
    j["positions"] = std::move(positions);
    nlohmann::json aligns = nlohmann::json::array();
    for (const AlignProc& a : b.aligns) aligns.push_back(AlignProcToJson(a));
    j["alignments"] = std::move(aligns);
    nlohmann::json grips = nlohmann::json::array();
    for (const GripProfile& g : b.grips) grips.push_back(GripProfileToJson(g));
    j["grips"] = std::move(grips);
    nlohmann::json trays = nlohmann::json::array();
    for (const WaffleTray& t : b.trays) trays.push_back(WaffleTrayToJson(t));
    j["trays"] = std::move(trays);
    nlohmann::json vision = nlohmann::json::array();
    for (const VisionModel& m : b.vision) vision.push_back(VisionModelToJson(m));
    j["vision"] = std::move(vision);
    nlohmann::json files = nlohmann::json::object();
    for (const auto& [key, bytes] : b.files) files[key] = Base64Encode(bytes);
    j["files"]        = std::move(files);
    j["script_paths"] = b.scriptPaths;

    fs::create_directories(fs::path(path).parent_path(), ec);
    std::ofstream f(path, std::ios::binary);
    if (!f) return fail("cannot write " + path);
    // Not pretty-printed past the top: the patches are megabytes of base64.
    f << j.dump(1, ' ', false, nlohmann::json::error_handler_t::replace);
    f.close();
    if (!f) return fail("writing " + path + " failed");
    return true;
}

bool LoadRecipeBundleFile(const std::string& path, RecipeBundle* out, std::string* err)
{
    const auto fail = [&](const std::string& why) {
        if (err) *err = why;
        return false;
    };
    std::ifstream f(path, std::ios::binary);
    if (!f) return fail("cannot open " + path);
    const nlohmann::json j = nlohmann::json::parse(f, nullptr, false);
    if (!j.is_object() || j.value("format", std::string()) != kRecipeBundleFormat)
        return fail("not a FireDog recipe file");
    if (j.value("version", 0) > kRecipeBundleVersion)
        return fail("written by a newer FireDog (file version " +
                    std::to_string(j.value("version", 0)) + ") - update this station first");
    try {
        RecipeBundle b;
        b.product    = j.value("product", std::string());
        b.exportedAt = j.value("exported_at", std::string());
        b.exportedBy = j.value("exported_by", std::string());
        b.rootUid    = j.value("root", std::string());
        const auto each = [&](const char* key, const std::function<void(const nlohmann::json&)>& fn) {
            if (!j.contains(key) || !j[key].is_array()) return;
            for (const auto& x : j[key]) if (x.is_object()) fn(x);
        };
        each("recipes",    [&](const nlohmann::json& x) { b.recipes.push_back(RecipeFromJson(x)); });
        each("alignments", [&](const nlohmann::json& x) { b.aligns.push_back(AlignProcFromJson(x)); });
        each("grips",      [&](const nlohmann::json& x) { b.grips.push_back(GripProfileFromJson(x)); });
        each("trays",      [&](const nlohmann::json& x) { b.trays.push_back(WaffleTrayFromJson(x)); });
        each("vision",     [&](const nlohmann::json& x) { b.vision.push_back(VisionModelFromJson(x)); });
        if (j.contains("positions") && j["positions"].is_object())
            for (const auto& [dev, rows] : j["positions"].items()) {
                if (!rows.is_array()) continue;
                for (const auto& row : rows)
                    if (row.is_object()) b.positions[dev].push_back(PosFromJson(row));
            }
        if (j.contains("files") && j["files"].is_object())
            for (const auto& [key, v] : j["files"].items())
                if (v.is_string()) b.files[key] = Base64Decode(v.get<std::string>());
        if (j.contains("script_paths") && j["script_paths"].is_object())
            for (const auto& [key, v] : j["script_paths"].items())
                if (v.is_string()) b.scriptPaths[key] = v.get<std::string>();
        if (!b.Root()) return fail("the file names no recipe to import");
        *out = std::move(b);
    } catch (const std::exception& e) {
        return fail(std::string("the file could not be read: ") + e.what());
    }
    return true;
}

// ---- import -----------------------------------------------------------------

const char* RecipeImportActionName(RecipeImportAction a)
{
    switch (a) {
    case RecipeImportAction::AddCopy:     return "Add";
    case RecipeImportAction::UseExisting: return "Use this machine's";
    case RecipeImportAction::Replace:     return "Replace this machine's";
    }
    return "?";
}

std::map<std::string, RecipeImportAction>
DefaultRecipeImportActions(const RecipeBundle& b, const std::vector<Recipe>& targetRecipes)
{
    std::map<std::string, RecipeImportAction> out;
    for (const Recipe& r : b.recipes)
        out[r.uid] = (r.uid != b.rootUid && PorByName(targetRecipes, r.name))
                         ? RecipeImportAction::UseExisting
                         : RecipeImportAction::AddCopy;
    return out;
}

RecipeImportPlan PlanRecipeImport(const RecipeBundle& b,
                                  const std::map<std::string, RecipeImportAction>& actions,
                                  const RecipeImportTarget& target, const CommandRegistry& reg)
{
    RecipeImportPlan plan;
    plan.positions = target.refs.positions;

    // This product's documents as they will be AFTER the import: the translator
    // resolves against these, so a reference to an adopted object lands on it.
    std::vector<AlignProc>   tAligns = target.refs.aligns;
    std::vector<VisionModel> tVision = target.refs.vision;
    std::vector<GripProfile> tGrips  = target.refs.grips;
    std::vector<WaffleTray>  tTrays  = target.refs.trays;

    std::set<std::string> taken;   // every uid in use, whatever it names
    for (const AlignProc& a : tAligns)   taken.insert(a.uid);
    for (const VisionModel& m : tVision) taken.insert(m.uid);
    for (const GripProfile& g : tGrips)  taken.insert(g.uid);
    for (const WaffleTray& t : tTrays)   taken.insert(t.uid);
    for (const Recipe& r : target.recipes) taken.insert(r.uid);
    for (const auto& [dev, list] : plan.positions)
        for (const SavedPos& sp : list) taken.insert(sp.uid);
    const auto freshUid = [&] {
        std::string uid;
        do uid = GenerateUid(); while (taken.count(uid));
        taken.insert(uid);
        return uid;
    };

    // A private pose of an adopted owner: the source's values under the new
    // owner's name, hidden and untaught. "" when the source had none.
    const auto placeholder = [&](const std::string& device, const std::string& srcUid,
                                 const std::string& name, const std::string& use) -> std::string {
        if (srcUid.empty()) return std::string();
        const SavedPos* sp = PorFindPosByUid(b.positions, device, srcUid);
        if (!sp) return std::string();
        SavedPos ph;
        std::snprintf(ph.name, sizeof(ph.name), "%s", name.c_str());
        ph.uid      = freshUid();
        ph.vals     = sp->vals;
        ph.hidden   = true;
        ph.untaught = true;
        for (const auto& [vn, mv] : sp->variants) ph.variants[vn] = SavedPosVariant{mv.vals, true};
        plan.positions[device].push_back(ph);
        plan.placeholders.push_back({device, name, ph.uid, {use}});
        return ph.uid;
    };

    // A model of the source's, under a fresh uid, flagged untaught. `name` ""
    // is a step's own (named after its uid).
    const auto adoptModel = [&](const VisionModel& src, const std::string& name) -> std::string {
        RecipeImportModel im;
        im.model          = src;
        im.model.uid      = freshUid();
        im.model.name     = name.empty() ? StepDetectorName(im.model.uid) : name;
        im.model.untaught = true;
        im.model.rel      = VisionReliability{};
        im.model.templateFile.clear();
        if (!src.templateFile.empty()) {
            const auto it = b.files.find("vision/" + src.templateFile);
            if (it != b.files.end()) {
                im.patch              = it->second;
                im.model.templateFile = im.model.uid + ".pgm";
            } else {
                plan.warnings.push_back("detection model '" + src.name +
                                        "': its patch is not in the file - teach a template here");
            }
        }
        if (const auto it = b.files.find("vision/" + ViewThumbFile(src.uid)); it != b.files.end())
            im.thumb = it->second;
        const std::string uid = im.model.uid;
        tVision.push_back(im.model);
        plan.models.push_back(std::move(im));
        return uid;
    };
    const auto adoptModelRef = [&](const std::string& srcUid, const std::string& name) -> std::string {
        const VisionModel* m = srcUid.empty() ? nullptr : FindVisionModel(b.vision, srcUid);
        return m ? adoptModel(*m, name) : std::string();
    };

    // ---- adopt what this product lacks, by name ----
    for (const AlignProc& a : b.aligns) {
        if (PorByName(tAligns, a.name)) {
            plan.adopted.push_back("alignment '" + a.name + "': this machine's is used");
            continue;
        }
        AlignProc n = a;
        n.uid    = freshUid();
        n.result = AlignResult{};
        n.runs.clear();
        int poses = 0, models = 0;
        for (int s = 1; s <= 2; ++s) {
            AlignStation& st = s == 1 ? n.s1 : n.s2;
            st.posUid = placeholder(n.device, st.posUid, StationPosName(n.uid, s),
                                    "alignment '" + n.name + "' station " + std::to_string(s));
            poses += !st.posUid.empty();
            for (int t = 1; t <= kAlignDetectTiers; ++t) {
                std::string& det = AlignTierDetector(st, t);
                det = adoptModelRef(det, StationDetectorName(n.uid, s, t));
                models += !det.empty();
            }
        }
        for (AlignNominal& nom : n.nominals) {
            nom.camUid = placeholder(n.device, nom.camUid, NominalCamPosName(n.uid, nom.uid),
                                     "alignment '" + n.name + "' nominal '" + nom.name + "'");
            poses += !nom.camUid.empty();
        }
        plan.adopted.push_back("alignment '" + n.name + "' added: " + std::to_string(poses) +
                               " pose(s) and " + std::to_string(models) + " detection model(s) to teach, " +
                               std::to_string(n.nominals.size()) + " nominal(s) carried");
        tAligns.push_back(n);
        plan.aligns.push_back(std::move(n));
    }
    for (const GripProfile& g : b.grips) {
        if (PorByName(tGrips, g.name)) {
            plan.adopted.push_back("grip profile '" + g.name + "': this machine's is used");
            continue;
        }
        GripProfile n = g;
        n.uid        = freshUid();
        n.inspectUid = placeholder(n.device, n.inspectUid, GripPosName(n.uid),
                                   "grip profile '" + n.name + "' inspect pose");
        n.detector   = adoptModelRef(n.detector, GripDetectorName(n.uid));
        // The reference offset is this object in THOSE jaws: adopted again here.
        n.haveRef = false;
        n.refDx = n.refDy = n.lastDx = n.lastDy = 0.0;
        n.measuredAt.clear();
        n.taughtAt.clear();
        plan.adopted.push_back("grip profile '" + n.name + "' added: its inspect pose" +
                               (n.detector.empty() ? "" : ", its detection model") +
                               " and its reference offset are to be taught here");
        tGrips.push_back(n);
        plan.grips.push_back(std::move(n));
    }
    for (const WaffleTray& t : b.trays) {
        if (PorByName(tTrays, t.name)) {
            plan.adopted.push_back("waffle tray '" + t.name + "': this machine's is used");
            continue;
        }
        WaffleTray n = t;
        n.uid    = freshUid();
        n.origin = n.rowEnd = n.far = TrayCorner{};   // raw axis readings of another machine
        n.usedCells.clear();
        plan.adopted.push_back("waffle tray '" + n.name + "' added (" + std::to_string(n.rows) + " x " +
                               std::to_string(n.cols) + "): its corners are to be taught here");
        tTrays.push_back(n);
        plan.trays.push_back(std::move(n));
    }
    for (const VisionModel& m : b.vision) {
        if (m.name.rfind("vdet_", 0) == 0) continue;   // private: came (or not) with its owner
        if (PorByName(tVision, m.name)) {
            plan.adopted.push_back("detection model '" + m.name + "': this machine's is used");
            continue;
        }
        adoptModel(m, m.name);
        plan.adopted.push_back("detection model '" + m.name + "' added, not taught here");
    }

    // ---- which recipes are written, and under which uid ----
    const auto actionOf = [&](const Recipe& r) {
        const auto it = actions.find(r.uid);
        RecipeImportAction a = it != actions.end() ? it->second : RecipeImportAction::AddCopy;
        if (a != RecipeImportAction::AddCopy && !PorByName(target.recipes, r.name))
            a = RecipeImportAction::AddCopy;   // nothing here to use or replace
        return a;
    };
    // Only what a written recipe reaches: a recipe behind a "use this machine's"
    // is this machine's business, not the file's.
    std::set<std::string> needed;
    std::function<void(const std::string&)> reach = [&](const std::string& uid) {
        const Recipe* r = RecipeByUid(b.recipes, uid);
        if (!r || !needed.insert(uid).second) return;
        if (actionOf(*r) == RecipeImportAction::UseExisting) return;
        std::vector<std::string> refs;
        RecipeRefs(*r, &refs);
        for (const std::string& u : refs) reach(u);
    };
    reach(b.rootUid);

    const PorRefs mrefs{b.positions, b.aligns, b.vision, b.grips, b.trays};
    const PorRefs trefs{plan.positions, tAligns, tVision, tGrips, tTrays};
    PorTranslator tr{mrefs, trefs, reg, plan};
    tr.adoptModel = [&](const VisionModel& src) { return adoptModel(src, std::string()); };

    std::set<std::string> names;
    for (const Recipe& r : target.recipes) names.insert(r.name);
    std::map<std::string, std::string> writtenName;
    for (const Recipe& r : b.recipes) {
        if (!needed.count(r.uid)) continue;
        const RecipeImportAction a = actionOf(r);
        if (a == RecipeImportAction::AddCopy) {
            std::string name = r.name;
            for (int i = 1; names.count(name); ++i)
                name = r.name + (i == 1 ? " (imported)" : " (imported " + std::to_string(i) + ")");
            names.insert(name);
            writtenName[r.uid]  = name;
            tr.recipeUid[r.uid] = freshUid();
        } else {
            writtenName[r.uid]  = r.name;
            tr.recipeUid[r.uid] = PorByName(target.recipes, r.name)->uid;
        }
    }

    // A carried script is re-pointed at this product's copy of the file.
    const std::function<void(std::vector<RecipeStep>&)> scripts = [&](std::vector<RecipeStep>& steps) {
        for (RecipeStep& s : steps) {
            if (const CommandSpec* spec = reg.Find(s.type); spec && s.params.is_object())
                for (const ParamSpec& p : spec->params) {
                    if (p.type != ParamType::ScriptFile || !s.params.contains(p.name) ||
                        !s.params[p.name].is_string())
                        continue;
                    const auto it = b.scriptPaths.find(s.params[p.name].get<std::string>());
                    if (it != b.scriptPaths.end())
                        s.params[p.name] = (fs::path(target.scriptsDir) / it->second).string();
                }
            scripts(s.children);
            scripts(s.elseChildren);
        }
    };

    for (const Recipe& r : b.recipes) {
        RecipeImportRow row;
        row.sourceUid  = r.uid;
        row.sourceName = r.name;
        row.existsHere = PorByName(target.recipes, r.name) != nullptr;
        row.needed     = needed.count(r.uid) > 0;
        row.action     = actionOf(r);
        if (row.needed) {
            row.writtenName = writtenName[r.uid];
            if (row.action != RecipeImportAction::UseExisting) {
                const Recipe* old = row.action == RecipeImportAction::Replace
                                        ? PorByName(target.recipes, r.name) : nullptr;
                Recipe out = tr.TranslateRecipe(r, old);
                out.name = row.writtenName;
                scripts(out.steps);
                row.detail = std::to_string(CountLeafSteps(r.steps)) + " step(s)";
                if (tr.recipePointsKept)
                    row.detail += ", " + std::to_string(tr.recipePointsKept) + " point(s) kept from this machine";
                if (tr.recipePointsUntaught)
                    row.detail += ", " + std::to_string(tr.recipePointsUntaught) + " point(s) to teach";
                if (tr.recipeModelsUntaught)
                    row.detail += ", " + std::to_string(tr.recipeModelsUntaught) + " detection model(s) to teach";
                (old ? plan.replace : plan.add).push_back(std::move(out));
            }
        }
        plan.rows.push_back(std::move(row));
    }
    plan.rootUid = tr.recipeUid.count(b.rootUid) ? tr.recipeUid[b.rootUid] : std::string();

    // Positions the steps name that this product already has, for the summary.
    {
        std::set<std::string> matched;
        for (const auto& [dev, list] : b.positions)
            for (const SavedPos& sp : list) {
                if (sp.hidden) continue;
                if (const SavedPos* tp = PorFindPosByName(target.refs.positions, dev, sp.name))
                    matched.insert(tp->uid);
            }
        plan.matchedPositions = static_cast<int>(matched.size());
    }

    // ---- product files: written only when this product has none of that name ----
    for (const auto& [key, bytes] : b.files) {
        const std::size_t slash = key.find('/');
        if (slash == std::string::npos) continue;
        const std::string dir = key.substr(0, slash), name = key.substr(slash + 1);
        if (dir != "scripts" && dir != "prompt_images") continue;   // vision goes with its model
        const std::string here = (dir == "scripts" ? target.scriptsDir : target.imagesDir) + "/" + name;
        std::string have;
        if (!ReadFileBytes(here, &have)) plan.files.push_back({dir, name, bytes});
        else if (have != bytes)
            plan.warnings.push_back(dir + "/" + name + " differs from this machine's - this machine's is kept");
    }

    // ---- variants this product does not declare ----
    {
        std::set<std::string> used;
        const std::function<void(const std::vector<RecipeStep>&)> walk = [&](const std::vector<RecipeStep>& steps) {
            for (const RecipeStep& s : steps) {
                if (s.variants.is_object())
                    for (const auto& [vn, v] : s.variants.items()) used.insert(vn);
                walk(s.children);
                walk(s.elseChildren);
            }
        };
        for (const Recipe& r : plan.add) walk(r.steps);
        for (const Recipe& r : plan.replace) walk(r.steps);
        for (const PorPlaceholder& ph : plan.placeholders)
            if (const SavedPos* sp = PorFindPosByUid(plan.positions, ph.device, ph.uid))
                for (const auto& [vn, var] : sp->variants) used.insert(vn);
        for (const std::string& vn : used)
            if (std::find(target.variants.begin(), target.variants.end(), vn) == target.variants.end())
                plan.warnings.push_back("variant '" + vn + "' is not declared in this product - declare "
                                        "it (Motion page) or its values are never used");
    }
    return plan;
}

} // namespace firedog
