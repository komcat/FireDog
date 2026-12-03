// RecipeHistory.cpp : see RecipeHistory.h.
#include "session/RecipeHistory.h"

#include "core/Log.h"
#include "por/PorCompare.h"   // PorPairSteps

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <set>
#include <system_error>

namespace firedog {

namespace {

namespace fs = std::filesystem;

// A JSON value as one short line. A string as it is; "" for an absent value.
std::string ValueText(const nlohmann::json* v)
{
    if (!v) return std::string();
    if (v->is_string()) return v->get<std::string>();
    return v->dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

// Every key of `a` or `b` whose value differs, as "prefix<key>".
void DiffObject(const nlohmann::json& a, const nlohmann::json& b, const std::string& prefix,
                std::vector<RecipeDiffChange>* out)
{
    std::set<std::string> keys;
    if (a.is_object()) for (const auto& [k, v] : a.items()) keys.insert(k);
    if (b.is_object()) for (const auto& [k, v] : b.items()) keys.insert(k);
    for (const std::string& k : keys) {
        const nlohmann::json* va = a.is_object() && a.contains(k) ? &a[k] : nullptr;
        const nlohmann::json* vb = b.is_object() && b.contains(k) ? &b[k] : nullptr;
        if (va && vb && *va == *vb) continue;
        out->push_back({prefix + k, ValueText(va), ValueText(vb)});
    }
}

std::string StepLabel(const RecipeStep& s)
{
    return s.nickname.empty() ? s.type : s.type + "  '" + s.nickname + "'";
}

// One step's own fields (never its children): params and variants key by key,
// the rest as whole values.
void DiffStepFields(const RecipeStep& a, const RecipeStep& b, std::vector<RecipeDiffChange>* out)
{
    nlohmann::json ja = StepToJson(a), jb = StepToJson(b);
    for (nlohmann::json* j : {&ja, &jb}) {
        j->erase("children");
        j->erase("else");
    }
    const auto take = [](nlohmann::json& j, const char* key) {
        nlohmann::json v = j.contains(key) ? j[key] : nlohmann::json::object();
        j.erase(key);
        return v;
    };
    const nlohmann::json pa = take(ja, "params"), pb = take(jb, "params");
    const nlohmann::json va = take(ja, "variants"), vb = take(jb, "variants");
    DiffObject(ja, jb, "", out);   // type, nickname, enabled, on_error
    DiffObject(pa, pb, "", out);
    // Variants one level down: "variants.<name>.<param>".
    std::set<std::string> names;
    if (va.is_object()) for (const auto& [k, v] : va.items()) names.insert(k);
    if (vb.is_object()) for (const auto& [k, v] : vb.items()) names.insert(k);
    for (const std::string& n : names)
        DiffObject(va.is_object() && va.contains(n) ? va[n] : nlohmann::json::object(),
                   vb.is_object() && vb.contains(n) ? vb[n] : nlohmann::json::object(),
                   "variants." + n + ".", out);
}

void DiffSteps(const std::vector<RecipeStep>& a, const std::vector<RecipeStep>& b,
               std::vector<std::size_t>& pathA, std::vector<std::size_t>& pathB, std::size_t base,
               std::vector<RecipeDiffRow>* out)
{
    for (const auto& [i, j] : PorPairSteps(a, b)) {
        if (i >= 0 && j < 0) {
            const RecipeStep& s = a[static_cast<std::size_t>(i)];
            pathA.push_back(base + static_cast<std::size_t>(i));
            out->push_back({RecipeDiffKind::Removed, StepPathLabel(pathA), StepLabel(s), {}});
            pathA.pop_back();
        } else if (i < 0 && j >= 0) {
            const RecipeStep& s = b[static_cast<std::size_t>(j)];
            pathB.push_back(base + static_cast<std::size_t>(j));
            out->push_back({RecipeDiffKind::Added, StepPathLabel(pathB), StepLabel(s), {}});
            pathB.pop_back();
        } else if (i >= 0 && j >= 0) {
            const RecipeStep& sa = a[static_cast<std::size_t>(i)];
            const RecipeStep& sb = b[static_cast<std::size_t>(j)];
            pathA.push_back(base + static_cast<std::size_t>(i));
            pathB.push_back(base + static_cast<std::size_t>(j));
            RecipeDiffRow row{RecipeDiffKind::Changed, StepPathLabel(pathB), StepLabel(sb), {}};
            DiffStepFields(sa, sb, &row.changes);
            if (!row.changes.empty()) out->push_back(std::move(row));
            DiffSteps(sa.children, sb.children, pathA, pathB, 0, out);
            DiffSteps(sa.elseChildren, sb.elseChildren, pathA, pathB, kElseBranchBase, out);
            pathA.pop_back();
            pathB.pop_back();
        }
    }
}

} // namespace

std::string RecipeHistoryFile(const std::string& dir, const std::string& uid)
{
    if (dir.empty() || uid.empty() || uid.size() > 64) return std::string();
    for (const char c : uid) {
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                        c == '_' || c == '-';
        if (!ok) return std::string();
    }
    return dir + "/" + uid + ".jsonl";
}

std::string RecipeHistoryStamp()
{
    using namespace std::chrono;
    const auto now = system_clock::now();
    const std::time_t t = system_clock::to_time_t(now);
    const int ms = static_cast<int>(duration_cast<milliseconds>(now.time_since_epoch()).count() % 1000);
    std::tm tmv{};
    gmtime_s(&tmv, &t);
    char buf[40];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02d.%03dZ", tmv.tm_year + 1900,
                  tmv.tm_mon + 1, tmv.tm_mday, tmv.tm_hour, tmv.tm_min, tmv.tm_sec, ms);
    return buf;
}

std::string RecipeHashHex(std::uint64_t h)
{
    char buf[24];
    std::snprintf(buf, sizeof(buf), "%016llx", static_cast<unsigned long long>(h));
    return buf;
}

bool AppendRecipeRevision(const std::string& path, const RecipeRevision& r)
{
    if (path.empty()) return false;
    std::error_code ec;
    fs::create_directories(fs::path(path).parent_path(), ec);
    nlohmann::json j;
    j["rev"]    = r.rev;
    j["at"]     = r.at;
    j["by"]     = r.by;
    j["action"] = r.action;
    j["source"] = r.source;
    if (!r.note.empty()) j["note"] = r.note;
    j["name"]     = r.name;
    j["hash"]     = r.hash;
    j["run_hash"] = r.runHash;
    j["steps"]    = r.steps;
    j["recipe"]   = r.recipe;
    std::ofstream f(path, std::ios::app | std::ios::binary);
    if (f) f << j.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace) << '\n';
    f.flush();
    if (!f) {
        FD_WARN("recipe", "history: could not write %s", path.c_str());
        return false;
    }
    FD_INFO("recipe", "history: '%s' rev %d (%s, %s)%s%s", r.name.c_str(), r.rev, r.action.c_str(),
            r.source.c_str(), r.note.empty() ? "" : " - ", r.note.c_str());
    return true;
}

std::vector<RecipeRevision> LoadRecipeHistory(const std::string& path)
{
    std::vector<RecipeRevision> out;
    if (path.empty()) return out;
    std::ifstream f(path, std::ios::binary);
    std::string line;
    int n = 0;
    while (std::getline(f, line)) {
        ++n;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        const nlohmann::json j = nlohmann::json::parse(line, nullptr, false);
        // An entry without a recipe body is no revision: every reader hands
        // `recipe` to RecipeFromJson, which needs an object.
        if (!j.is_object() || !j.contains("recipe") || !j["recipe"].is_object()) {
            FD_WARN("recipe", "%s:%d: bad history line skipped", path.c_str(), n);
            continue;
        }
        try {
            RecipeRevision r;
            r.rev     = j.value("rev", static_cast<int>(out.size()) + 1);
            r.at      = j.value("at", std::string());
            r.by      = j.value("by", std::string());
            r.action  = j.value("action", std::string("save"));
            r.source  = j.value("source", std::string());
            r.note    = j.value("note", std::string());
            r.name    = j.value("name", std::string());
            r.hash    = j.value("hash", std::string());
            r.runHash = j.value("run_hash", std::string());
            r.steps   = j.value("steps", 0);
            r.recipe  = j["recipe"];
            out.push_back(std::move(r));
        } catch (const std::exception&) {
            FD_WARN("recipe", "%s:%d: bad history line skipped", path.c_str(), n);
        }
    }
    return out;
}

int CountRecipeRevisions(const std::string& path)
{
    if (path.empty()) return 0;
    std::ifstream f(path, std::ios::binary);
    std::string line;
    int n = 0;
    while (std::getline(f, line))
        if (line.size() > 1) ++n;   // more than a bare "\r"
    return n;
}

std::vector<std::string> ListRecipeHistoryUids(const std::string& dir)
{
    std::vector<std::string> out;
    std::error_code ec;
    for (const fs::directory_entry& e : fs::directory_iterator(dir, ec))
        if (e.is_regular_file(ec) && e.path().extension() == ".jsonl")
            out.push_back(e.path().stem().string());
    std::sort(out.begin(), out.end());
    return out;
}

std::vector<RecipeDiffRow> DiffRecipes(const Recipe& a, const Recipe& b)
{
    std::vector<RecipeDiffRow> out;
    // The recipe's own fields: everything RecipeToJson writes but its identity
    // and its steps.
    nlohmann::json ja = RecipeToJson(a), jb = RecipeToJson(b);
    for (nlohmann::json* j : {&ja, &jb}) {
        j->erase("uid");
        j->erase("steps");
    }
    RecipeDiffRow own{RecipeDiffKind::Changed, "recipe", "the recipe itself", {}};
    DiffObject(ja, jb, "", &own.changes);
    if (!own.changes.empty()) out.push_back(std::move(own));

    std::vector<std::size_t> pa, pb;
    DiffSteps(a.steps, b.steps, pa, pb, 0, &out);
    return out;
}

} // namespace firedog
