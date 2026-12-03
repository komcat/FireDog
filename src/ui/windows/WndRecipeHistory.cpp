// WndRecipeHistory.cpp : the Recipe History window (the Recipe Editor's History
// button, or the View menu) - one recipe's revisions (session/RecipeHistory.h),
// newest first, what each one changed, and Restore.
//
// Restore is not an undo: it loads the revision's content into the editor as
// UNSAVED edits through ProductSession::RestoreRecipeRevision, and the next Save
// appends a revision noted "restore of rev N". The file is never rewritten, so
// what was restored FROM is still there.
//
// The window only reads, apart from that one button. It stays open during a
// run (Restore disabled) and raises no modal. docs/recipe-revision-design.md.
// Definitions of App members - see App.h.
#include "App.h"

#include "imgui.h"

#include "command/StepDetectors.h"   // StepDetectorParams (a restored step's own model)
#include "session/RecipeHistory.h"
#include "ui/Widgets.h"   // LocalStampOfUtc

#include <cstdio>
#include <map>
#include <string>
#include <vector>

namespace firedog {

namespace {

ImVec4 ActionColor(const std::string& action)
{
    if (action == "add")      return ImVec4(0.45f, 0.85f, 0.50f, 1.0f);
    if (action == "delete")   return ImVec4(1.00f, 0.45f, 0.40f, 1.0f);
    if (action == "baseline") return ImVec4(0.60f, 0.60f, 0.65f, 1.0f);
    return ImVec4(1.00f, 0.82f, 0.30f, 1.0f);   // save
}

// The step-owned detection models a revision names that this product no longer
// has: the model went when its step did, and a revision does not carry models.
int CountMissingModels(const std::vector<RecipeStep>& steps, const std::vector<VisionModel>& models)
{
    int n = 0;
    for (const RecipeStep& s : steps) {
        for (const std::string& p : StepDetectorParams(s.type)) {
            if (!s.params.is_object() || !s.params.contains(p) || !s.params[p].is_string()) continue;
            const std::string uid = s.params[p].get<std::string>();
            if (uid.empty()) continue;
            bool have = false;
            for (const VisionModel& m : models)
                if (m.uid == uid) { have = true; break; }
            if (!have) ++n;
        }
        n += CountMissingModels(s.children, models);
        n += CountMissingModels(s.elseChildren, models);
    }
    return n;
}

} // namespace

void App::OpenRecipeHistory(const std::string& recipeUid)
{
    recipeHistUid_ = recipeUid;
    recipeHistRev_ = 0;   // the newest
    showRecipeHist_ = true;
}

void App::DrawRecipeHistoryWindow()
{
    if (!CanAccess(Page::RecipeEdit)) { showRecipeHist_ = false; return; }

    ImGui::SetNextWindowSize(ImVec2(1100.0f, 560.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Recipe History", &showRecipeHist_)) {
        ImGui::End();
        return;
    }

    const std::vector<Recipe>& lib = session_.Recipes();
    const std::string dir = session_.RecipeHistoryDir();

    // The folder's deleted recipes (a file, no recipe) are re-read with the
    // rows: when the folder or the session's append counter moves.
    const bool stale = dir != recipeHistDir_ || recipeHistVer_ != session_.RecipeHistoryVersion();
    if (stale) {
        recipeHistDeleted_.clear();
        for (const std::string& uid : ListRecipeHistoryUids(dir)) {
            if (RecipeByUid(lib, uid)) continue;
            const std::vector<RecipeRevision> h = LoadRecipeHistory(RecipeHistoryFile(dir, uid));
            if (!h.empty()) recipeHistDeleted_.push_back({uid, h.back().name});
        }
    }
    if (recipeHistUid_.empty() && !lib.empty())
        recipeHistUid_ = (recipeSel_ >= 0 && recipeSel_ < static_cast<int>(lib.size()))
                             ? lib[static_cast<std::size_t>(recipeSel_)].uid : lib.front().uid;
    if (stale || recipeHistUid_ != recipeHistLoadedUid_) {
        recipeHistEntries_   = LoadRecipeHistory(RecipeHistoryFile(dir, recipeHistUid_));
        recipeHistDir_       = dir;
        recipeHistVer_       = session_.RecipeHistoryVersion();
        recipeHistLoadedUid_ = recipeHistUid_;
        recipeHistDiffKey_.clear();
    }

    const Recipe* current = RecipeByUid(lib, recipeHistUid_);

    // ---- which recipe ------------------------------------------------------
    std::string preview = "(none)";
    if (current) preview = current->name;
    else
        for (const auto& [uid, name] : recipeHistDeleted_)
            if (uid == recipeHistUid_) preview = name + "  (deleted)";
    ImGui::SetNextItemWidth(320.0f);
    if (ImGui::BeginCombo("recipe", preview.c_str())) {
        for (const Recipe& r : lib) {
            ImGui::PushID(r.uid.c_str());
            if (ImGui::Selectable(r.name.c_str(), r.uid == recipeHistUid_)) {
                recipeHistUid_ = r.uid;
                recipeHistRev_ = 0;
            }
            ImGui::PopID();
        }
        if (!recipeHistDeleted_.empty()) {
            ImGui::Separator();
            ImGui::TextDisabled("deleted");
            for (const auto& [uid, name] : recipeHistDeleted_) {
                ImGui::PushID(uid.c_str());
                if (ImGui::Selectable((name + "  (deleted)").c_str(), uid == recipeHistUid_)) {
                    recipeHistUid_ = uid;
                    recipeHistRev_ = 0;
                }
                ImGui::PopID();
            }
        }
        ImGui::EndCombo();
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("Reload")) recipeHistDir_.clear();
    ImGui::SameLine();
    ImGui::TextDisabled("%zu revision(s)", recipeHistEntries_.size());
    if (current && session_.RecipeDirty(*current)) {
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(1.00f, 0.82f, 0.30f, 1.0f), "unsaved edits - Save makes the next revision");
    }

    if (recipeHistEntries_.empty()) {
        ImGui::Separator();
        ImGui::TextDisabled(current ? "No revisions yet. The next Save that changes this recipe starts its history."
                                    : "No history.");
        ImGui::End();
        return;
    }

    // The selected revision: by NUMBER, 0 = the newest.
    int selIdx = static_cast<int>(recipeHistEntries_.size()) - 1;
    for (int i = 0; i < static_cast<int>(recipeHistEntries_.size()); ++i)
        if (recipeHistEntries_[static_cast<std::size_t>(i)].rev == recipeHistRev_) selIdx = i;
    const RecipeRevision& sel = recipeHistEntries_[static_cast<std::size_t>(selIdx)];

    const float leftW = ImGui::GetContentRegionAvail().x * 0.48f;

    // ---- left: the revisions -----------------------------------------------
    ImGui::BeginChild("rhList", ImVec2(leftW, 0.0f), ImGuiChildFlags_Borders);
    if (ImGui::BeginTable("##rhrows", 6, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                                             ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable)) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("Rev", ImGuiTableColumnFlags_WidthFixed, 44.0f);
        ImGui::TableSetupColumn("When", ImGuiTableColumnFlags_WidthFixed, 140.0f);
        ImGui::TableSetupColumn("By", ImGuiTableColumnFlags_WidthFixed, 64.0f);
        ImGui::TableSetupColumn("Action", ImGuiTableColumnFlags_WidthFixed, 64.0f);
        ImGui::TableSetupColumn("Steps", ImGuiTableColumnFlags_WidthFixed, 44.0f);
        ImGui::TableSetupColumn("Note", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableHeadersRow();
        for (int i = static_cast<int>(recipeHistEntries_.size()) - 1; i >= 0; --i) {
            const RecipeRevision& r = recipeHistEntries_[static_cast<std::size_t>(i)];
            ImGui::TableNextRow();
            ImGui::PushID(i);
            ImGui::TableSetColumnIndex(0);
            char lbl[24];
            std::snprintf(lbl, sizeof(lbl), "%d", r.rev);
            if (ImGui::Selectable(lbl, i == selIdx, ImGuiSelectableFlags_SpanAllColumns))
                recipeHistRev_ = r.rev;
            ImGui::TableSetColumnIndex(1);
            ImGui::TextUnformatted(LocalStampOfUtc(r.at).c_str());
            ImGui::TableSetColumnIndex(2);
            ImGui::TextUnformatted(r.by.empty() ? "-" : r.by.c_str());
            ImGui::TableSetColumnIndex(3);
            ImGui::TextColored(ActionColor(r.action), "%s", r.action.c_str());
            ImGui::TableSetColumnIndex(4);
            ImGui::Text("%d", r.steps);
            ImGui::TableSetColumnIndex(5);
            // The note when there is one; else why it was saved, when that is
            // more than a plain save.
            const std::string& text = !r.note.empty() ? r.note : (r.source == "save" ? r.note : r.source);
            ImGui::TextUnformatted(text.c_str());
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%s (UTC)\nsource: %s\nname: %s\nversion: %s", r.at.c_str(),
                                  r.source.c_str(), r.name.c_str(), r.runHash.c_str());
            ImGui::PopID();
        }
        ImGui::EndTable();
    }
    ImGui::EndChild();

    // ---- right: what the selected revision changed -------------------------
    ImGui::SameLine();
    ImGui::BeginChild("rhDiff", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders);

    ImGui::Text("rev %d", sel.rev);
    ImGui::SameLine();
    ImGui::TextColored(ActionColor(sel.action), "%s", sel.action.c_str());
    ImGui::SameLine();
    ImGui::TextDisabled("'%s'  %s  %s", sel.name.c_str(), LocalStampOfUtc(sel.at).c_str(),
                        sel.by.empty() ? "" : sel.by.c_str());

    const bool busy = orch_.Busy();
    const Recipe selRecipe = RecipeFromJson(sel.recipe);
    const bool sameAsEditor = current && RecipeToJson(*current) == RecipeToJson(selRecipe);
    ImGui::BeginDisabled(busy || sameAsEditor || selRecipe.uid.empty());
    if (ImGui::Button(current ? "Restore to editor" : "Restore recipe")) {
        if (session_.RestoreRecipeRevision(sel)) {
            for (std::size_t i = 0; i < session_.Recipes().size(); ++i)
                if (session_.Recipes()[i].uid == selRecipe.uid) recipeSel_ = static_cast<int>(i);
            ClearStepSel();   // the old step paths may not exist in this version
        }
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", busy ? "Not while a run is active"
                              : sameAsEditor ? "The editor already holds this content"
                              : "Loads this revision into the Recipe Editor as UNSAVED edits.\n"
                                "Nothing is written until Save, which records a new revision;\n"
                                "the history itself is never changed.");
    ImGui::SameLine();
    if (ImGui::Button("Copy JSON")) ImGui::SetClipboardText(sel.recipe.dump(2).c_str());
    ImGui::SameLine();
    ImGui::TextDisabled("compare with");
    ImGui::SameLine();
    if (ImGui::RadioButton("the revision before", !recipeHistVsCurrent_)) recipeHistVsCurrent_ = false;
    ImGui::SameLine();
    ImGui::BeginDisabled(!current);
    if (ImGui::RadioButton("the editor now", recipeHistVsCurrent_ && current)) recipeHistVsCurrent_ = true;
    ImGui::EndDisabled();
    const bool vsCurrent = recipeHistVsCurrent_ && current;

    // The diff is rebuilt only when what it compares changes. Against the
    // editor that includes the editor's content, which RecipeDirty already
    // serialises every frame for the list's colours.
    std::string key = recipeHistUid_ + "|" + std::to_string(sel.rev) + (vsCurrent ? "|cur|" : "|prev");
    if (vsCurrent) key += RecipeToJson(*current).dump();
    if (key != recipeHistDiffKey_) {
        recipeHistDiffKey_ = key;
        recipeHistDiff_.clear();
        recipeHistFirst_ = false;
        if (vsCurrent)
            recipeHistDiff_ = DiffRecipes(selRecipe, *current);
        else if (selIdx > 0)
            recipeHistDiff_ = DiffRecipes(
                RecipeFromJson(recipeHistEntries_[static_cast<std::size_t>(selIdx) - 1].recipe), selRecipe);
        else
            recipeHistFirst_ = true;

        // A value that is a uid reads as the thing it names.
        std::map<std::string, std::string> names;
        for (const auto& [dev, rows] : session_.Positions())
            for (const SavedPos& p : rows) names[p.uid] = std::string(p.name) + " @" + dev;
        for (const Recipe& r : lib)                       names[r.uid] = r.name;
        for (const AlignProc& a : session_.Aligns())      names[a.uid] = a.name;
        for (const GripProfile& g : session_.Grips())     names[g.uid] = g.name;
        for (const WaffleTray& t : session_.Trays())      names[t.uid] = t.name;
        for (const VisionModel& m : session_.VisionModels()) names[m.uid] = m.name;
        names.erase(std::string());
        for (RecipeDiffRow& row : recipeHistDiff_)
            for (RecipeDiffChange& c : row.changes)
                for (std::string* v : {&c.before, &c.after}) {
                    const auto it = names.find(*v);
                    if (it != names.end()) *v = it->second + "  [" + *v + "]";
                }
        recipeHistMissingModels_ = CountMissingModels(selRecipe.steps, session_.VisionModels());
    }

    if (recipeHistMissingModels_ > 0)
        ImGui::TextColored(ImVec4(1.00f, 0.62f, 0.25f, 1.0f),
                           "%d detection model(s) this revision's steps own no longer exist here:\n"
                           "after a restore those steps need a new model (their helper window).",
                           recipeHistMissingModels_);
    ImGui::Separator();

    if (vsCurrent) ImGui::TextDisabled("From rev %d to the editor's content:", sel.rev);
    else if (!recipeHistFirst_) ImGui::TextDisabled("What rev %d changed:", sel.rev);

    ImGui::BeginChild("rhDiffRows");
    if (recipeHistFirst_) {
        ImGui::TextDisabled("The first revision on record: nothing earlier to compare with.");
    } else if (recipeHistDiff_.empty()) {
        ImGui::TextDisabled(sel.action == "delete" ? "The recipe was deleted with this content."
                                                   : "No difference.");
    }
    int id = 0;
    for (const RecipeDiffRow& row : recipeHistDiff_) {
        ImGui::PushID(id++);
        const ImVec4 col = row.kind == RecipeDiffKind::Added     ? ImVec4(0.45f, 0.85f, 0.50f, 1.0f)
                           : row.kind == RecipeDiffKind::Removed ? ImVec4(1.00f, 0.45f, 0.40f, 1.0f)
                                                                 : ImVec4(1.00f, 0.82f, 0.30f, 1.0f);
        const char* mark = row.kind == RecipeDiffKind::Added ? "+" : row.kind == RecipeDiffKind::Removed ? "-" : "~";
        ImGui::TextColored(col, "%s %s", mark, row.where.c_str());
        ImGui::SameLine();
        ImGui::TextUnformatted(row.label.c_str());
        ImGui::Indent();
        for (const RecipeDiffChange& c : row.changes) {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextDisabled("%s:", c.field.c_str());
            ImGui::SameLine();
            ImGui::TextUnformatted((c.before.empty() ? std::string("(not set)") : c.before).c_str());
            ImGui::SameLine();
            ImGui::TextDisabled("->");
            ImGui::SameLine();
            ImGui::TextUnformatted((c.after.empty() ? std::string("(not set)") : c.after).c_str());
            ImGui::PopTextWrapPos();
        }
        ImGui::Unindent();
        ImGui::PopID();
    }
    ImGui::EndChild();

    ImGui::EndChild();
    ImGui::End();
}

} // namespace firedog
