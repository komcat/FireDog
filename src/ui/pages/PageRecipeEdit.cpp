// PageRecipeEdit.cpp : the Recipe Editor page (View menu, full-page) — recipe
// list, step tree, palette, toolbar and the run strip. The schema-driven forms
// live in RecipeForms.cpp. Definitions of App members — see App.h.
// Design: docs/recipe-editor-design.md.
//
// The step-path helpers below are the editor's addressing scheme into the
// nested step tree and belong with it. kElsePathBase MUST stay an alias of
// Recipe.h's kElseBranchBase: re-typing the literal would desync editor
// selection from the paths the validation layer emits.
#include "App.h"

#include "imgui.h"

#include "ui/Widgets.h"
#include "ui/Theme.h"   // kTeachOrange
#include "command/Commands.h"   // kDispenseHelper, kRoiFilterViewHelper
#include "command/StepSummary.h"   // the step tree label (AutoNickname)
#include "core/Log.h"
#include "core/DutSession.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace firedog {

namespace {
// Step-path components >= kElsePathBase address an if-step's ELSE branch
// (component - kElsePathBase = index into elseChildren). Shared with the
// validation layer (Recipe.h kElseBranchBase) so issue paths select tree rows
// directly. The engine never emits else-marked paths (it addresses whichever
// branch ran by plain index), so run highlighting lands on the then-branch
// row — a documented quirk.
constexpr std::size_t kElsePathBase = kElseBranchBase;

// The Run loop's ceiling: a mistyped count must not commit the machine to a
// day of runs (the same reason a program folder's loop has kMaxQueueItems).
constexpr int kEdLoopMax = 999;

const RecipeStep* FindStepByPath(const std::vector<RecipeStep>* list,
                                 const std::vector<std::size_t>& path)
{
    const RecipeStep* cur = nullptr;
    for (const std::size_t c : path) {
        const bool        inElse = c >= kElsePathBase;
        const std::size_t idx    = inElse ? c - kElsePathBase : c;
        if (inElse) {
            if (!cur) return nullptr;
            list = &cur->elseChildren;
        }
        if (!list || idx >= list->size()) return nullptr;
        cur  = &(*list)[idx];
        list = &cur->children;
    }
    return cur;
}

// Safe: the caller passes non-const storage; only the view was const.
RecipeStep* FindStepByPathMut(std::vector<RecipeStep>* list,
                              const std::vector<std::size_t>& path)
{
    return const_cast<RecipeStep*>(FindStepByPath(list, path));
}

// The list CONTAINING the addressed step, plus its index there — the handle
// needed for insert / move / delete.
std::vector<RecipeStep>* FindStepParent(std::vector<RecipeStep>* list,
                                        const std::vector<std::size_t>& path,
                                        std::size_t* idxOut)
{
    RecipeStep* cur = nullptr;
    for (std::size_t k = 0; k < path.size(); ++k) {
        const std::size_t c      = path[k];
        const bool        inElse = c >= kElsePathBase;
        const std::size_t idx    = inElse ? c - kElsePathBase : c;
        if (inElse) {
            if (!cur) return nullptr;
            list = &cur->elseChildren;
        }
        if (!list || idx >= list->size()) return nullptr;
        if (k + 1 == path.size()) {
            *idxOut = idx;
            return list;
        }
        cur  = &(*list)[idx];
        list = &cur->children;
    }
    return nullptr;
}

// A fresh step of `type`: structural types get a minimal valid shape,
// commands get their non-required params prefilled with the schema defaults
// (required ones are left for the form + validation to demand).
RecipeStep MakeStep(const std::string& type, const CommandRegistry& reg)
{
    RecipeStep s;
    s.type = type;
    if (type == "loop") {
        s.params["count"] = 1;
    } else if (type == "if") {
        s.params["key"] = "";
        s.params["op"]  = "is_true";
    } else if (type == "stop_recipe") {
        s.params["ok"] = true;
    } else if (const CommandSpec* spec = reg.Find(type)) {
        for (const ParamSpec& p : spec->params) {
            if (!p.required) s.params[p.name] = p.defaultValue;
        }
    }
    return s;
}

// Case-insensitive substring match for the palette search box ("" = all).
bool PaletteMatch(const std::string& hay, const char* needle)
{
    if (!needle[0]) return true;
    const auto lower = [](std::string s) {
        for (char& c : s)
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        return s;
    };
    return lower(hay).find(lower(needle)) != std::string::npos;
}
} // namespace

void App::DrawRecipeEditPanel()
{
    const RecipeEngine::Status st = orch_.recipe.GetStatus();
    const bool running = orch_.recipe.Running();
    // What DISABLES the editor is the machine being busy, not this one engine.
    // A program run goes momentarily idle between queue items (the same reason
    // every Run surface gates on Busy), and an editor that comes back to life
    // in that gap lets an operator who only came here to read start editing,
    // reloading or deleting the recipe the next queue item is about to run.
    // `running` stays the engine's own state - it is what the gold executing
    // row means.
    const bool busy = orch_.Busy();
    const bool haveSel = recipeSel_ >= 0 && recipeSel_ < static_cast<int>(session_.Recipes().size());
    // Recipes a program deck can reach (command/Program.h WorkingRecipes):
    // grouped on top, and Delete refuses them.
    const std::map<std::string, std::string> working =
        WorkingRecipes(session_.Programs(), session_.Recipes());
    const auto workingWhy = [&](const Recipe& r) -> const std::string* {
        const auto it = working.find(r.uid);
        return it == working.end() ? nullptr : &it->second;
    };
    const bool selWorking = haveSel && workingWhy(session_.Recipes()[recipeSel_]) != nullptr;

    // Live author-time validation of the selected recipe (WITHOUT the
    // devices-Connected requirement — that stays a run-start check, so
    // authoring offline doesn't drown in noise).
    // Judged against the positions Run would get: the working variant applied
    // (an untaught placeholder is per variant). Copied only when one is set.
    SavedPosMap varPositions;
    if (haveSel && !posVariant_.empty())
        varPositions = ApplyPositionVariant(session_.Positions(), posVariant_);
    const SavedPosMap& valPositions = posVariant_.empty() ? session_.Positions() : varPositions;
    std::vector<RecipeIssue> issues;
    if (haveSel)
        issues = ValidateRecipe(session_.Recipes()[recipeSel_], orch_.registry, hardware_,
                                valPositions, session_.Maps(), session_.Aligns(),
                                session_.VisionModels(), session_.Grips(),
                                session_.Trays(), session_.Recipes(), false);
    // The issues list lives in its own band at the BOTTOM of the page (the
    // run strip on top keeps only state/progress/errors).
    const std::size_t shownIssues = issues.size() < 3 ? issues.size() : 3;
    const float issuesH =
        issues.empty() ? 0.0f
                       : ImGui::GetTextLineHeightWithSpacing() *
                                 static_cast<float>(shownIssues + 1) + 10.0f;

    const float  stripH  = ImGui::GetFrameHeightWithSpacing() * 3.2f;
    const float  spacing = ImGui::GetStyle().ItemSpacing.y;
    const ImVec2 avail   = ImGui::GetContentRegionAvail();
    const float  paneH   = avail.y - stripH - issuesH -
                           spacing * (issues.empty() ? 1.0f : 2.0f);
    // The inspector is the one column whose natural width is not a constant: a
    // move_relative form is eight labelled fields, an XCAN step's is thirty, and
    // the operator's font size moves both. Dragged by the splitter below and
    // persisted, like the main window's panes. The recipe LIST is dragged the
    // same way (its own splitter, edListW_): long recipe names want it wide.
    constexpr float kSplitW    = 6.0f;
    constexpr float kMinMidW   = 260.0f;
    constexpr float kMinRightW = 220.0f;
    constexpr float kMinLeftW  = 180.0f;
    if (edInspectW_ < kMinRightW) edInspectW_ = kMinRightW;
    if (edListW_ < kMinLeftW) edListW_ = kMinLeftW;
    const float maxLeftW = avail.x - kMinRightW - 2.0f * kSplitW - kMinMidW;
    if (edListW_ > maxLeftW) edListW_ = maxLeftW > kMinLeftW ? maxLeftW : kMinLeftW;
    const float  leftW  = edListW_;
    const float maxRightW = avail.x - leftW - 2.0f * kSplitW - kMinMidW;
    if (edInspectW_ > maxRightW) edInspectW_ = maxRightW > kMinRightW ? maxRightW : kMinRightW;
    const float  rightW = edInspectW_;

    // ---- Top: run controls + state + progress (panes fill the rest) ----
    DrawRecipeRunStrip(stripH);

    // ---- Left: recipe list + CRUD ----
    ImGui::BeginChild("edRecipes", ImVec2(leftW, paneH), ImGuiChildFlags_Borders);
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted("Recipes");
    ImGui::SameLine();
    ImGui::BeginDisabled(busy);
    if (IconToolButton(UiIcon("tb_reload"), "recReload", "Reload",
                       "Reload the recipes from disk")) {
        if (session_.RecipesDirty()) {
            edConfirmAction_ = 2;   // guard: reload discards unsaved edits
        } else {
            LoadRecipesFromDisk();
            FD_INFO("recipe", "%zu recipe(s) loaded", session_.Recipes().size());
        }
    }
    ImGui::EndDisabled();
    ImGui::BeginDisabled(busy);
    if (IconToolButton(UiIcon("tb_new"), "recNew", "New", "New recipe")) {
        Recipe r;
        r.uid  = GenerateUid();
        r.name = "new recipe";
        session_.Recipes().push_back(std::move(r));
        recipeSel_ = static_cast<int>(session_.Recipes().size()) - 1;
        ClearStepSel();
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(!haveSel);
    if (IconToolButton(UiIcon("tb_duplicate"), "recDup", "Dup",
                       "Duplicate the selected recipe")) {
        Recipe r = session_.Recipes()[recipeSel_];
        r.uid  = GenerateUid();
        r.name += " copy";
        session_.Recipes().push_back(std::move(r));
        recipeSel_ = static_cast<int>(session_.Recipes().size()) - 1;
        ClearStepSel();
    }
    ImGui::SameLine();
    if (IconToolButton(UiIcon("tb_rename"), "recRen", "Ren", "Rename the selected recipe")) {
        std::snprintf(edNameBuf_, sizeof(edNameBuf_), "%s", session_.Recipes()[recipeSel_].name.c_str());
        edOpenRenameRecipe_ = true;
    }
    ToolGroupGap();
    // A working recipe cannot be deleted: a program node, a sub_recipe or an
    // on_fail still names it. Take it out of the program first.
    ImGui::BeginDisabled(selWorking);
    if (IconToolButton(UiIcon("tb_delete"), "recDel", "Del", "Delete the selected recipe",
                       true))
        edOpenDeleteRecipe_ = true;
    ImGui::EndDisabled();
    if (selWorking && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("Used by a program - cannot be deleted\n%s",
                          workingWhy(session_.Recipes()[recipeSel_])->c_str());
    ImGui::EndDisabled();
    // Clipboard round-trip: Copy puts the selected recipe's JSON on the OS
    // clipboard; Paste accepts a recipe object, a whole recipes file, or a
    // bare array, and mints a FRESH uid per pasted recipe so an in-place
    // copy never collides with the original's identity.
    ImGui::BeginDisabled(!haveSel);
    if (IconToolButton(UiIcon("tb_copy"), "recCopy", "Copy",
                       "Copy the selected recipe as JSON to the clipboard"))
        ImGui::SetClipboardText(RecipeToJson(session_.Recipes()[recipeSel_]).dump(2).c_str());
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (IconToolButton(UiIcon("tb_paste"), "recPaste", "Paste",
                       "Paste recipe JSON from the clipboard (new uid)")) {
        const char* clip = ImGui::GetClipboardText();
        nlohmann::json j = clip ? nlohmann::json::parse(clip, nullptr, false)
                                : nlohmann::json();
        nlohmann::json arr = nlohmann::json::array();
        if (j.is_array()) arr = j;
        else if (j.is_object() && j.contains("recipes") && j["recipes"].is_array())
            arr = j["recipes"];
        else if (j.is_object()) arr.push_back(j);
        int added = 0;
        for (const auto& rj : arr) {
            if (!rj.is_object() || !(rj.contains("steps") || rj.contains("name")))
                continue;   // not recipe-shaped — don't import junk
            Recipe r = RecipeFromJson(rj);
            r.uid = GenerateUid();   // pasted copy gets its OWN identity
            for (const Recipe& ex : session_.Recipes()) {
                if (ex.name == r.name) { r.name += " copy"; break; }
            }
            session_.Recipes().push_back(std::move(r));
            ++added;
        }
        if (added > 0) {
            recipeSel_ = static_cast<int>(session_.Recipes().size()) - 1;
            ClearStepSel();
            FD_INFO("recipe", "pasted %d recipe(s) from clipboard", added);
        } else {
            FD_WARN("recipe", "paste: clipboard has no recipe JSON");
        }
    }
    ImGui::EndDisabled();
    // Import sits here too: the step toolbar (where Export is) only exists once
    // a recipe is selected, and an empty library must still be able to import.
    ImGui::SameLine();
    DrawRecipeTransferButtons("list", false);
    // Filing: Hide/Show flips the selected recipe's `hidden` flag, Tag opens
    // the tag modal. Both edit the recipe (dirty like a rename) and neither
    // touches the filter below — hiding a recipe and choosing not to look at
    // hidden recipes are two different decisions.
    ImGui::BeginDisabled(!haveSel);
    {
        const bool selHidden = haveSel && session_.Recipes()[recipeSel_].hidden;
        ToolGroupGap();
        if (IconToolButton(UiIcon(selHidden ? "tb_show" : "tb_hide"), "recHide",
                           selHidden ? "Show" : "Hide",
                           selHidden ? "Unhide the selected recipe"
                                     : "Hide the selected recipe from the lists "
                                       "(programs that reference it still run it)"))
            session_.Recipes()[recipeSel_].hidden = !selHidden;
        ImGui::SameLine();
        if (IconToolButton(UiIcon("tb_tag"), "recTag", "Tag",
                           "Edit the selected recipe's tags")) {
            std::string joined;
            for (const std::string& t : session_.Recipes()[recipeSel_].tags)
                joined += (joined.empty() ? "" : ", ") + t;
            std::snprintf(edTagBuf_, sizeof(edTagBuf_), "%s", joined.c_str());
            edOpenTagRecipe_ = true;
        }
    }
    ImGui::EndDisabled();
    DrawRecipeTransferMessage();   // the last export / import, until dismissed
    // The filter. Every tag in the library is offered, so a tag typed once is
    // picked from a list ever after, and "show"/"hide" says which way the
    // chosen tag cuts. Persisted in UiSettings: it is how THIS operator looks
    // at the library, not a fact about it.
    // The quick search first: it narrows every group (Recent too) and opens the
    // collapsed ones while it holds text. Enter opens the first match. It edits
    // nothing, so it stays live during a run.
    {
        const float clearW = ImGui::GetFrameHeight();
        const float sp     = ImGui::GetStyle().ItemInnerSpacing.x;
        ImGui::SetNextItemWidth(-(clearW + sp));
        if (ImGui::InputTextWithHint("##edListFilter", "search recipes...", edListFilter_,
                                     sizeof(edListFilter_),
                                     ImGuiInputTextFlags_EnterReturnsTrue) &&
            edListFilter_[0]) {
            // First match in display order: Working, then Loose.
            int first = -1;
            for (int pass = 0; pass < 2 && first < 0; ++pass) {
                const bool working = pass == 0;
                if (working && edLooseOnly_) continue;
                for (int i = 0; i < static_cast<int>(session_.Recipes().size()); ++i) {
                    const Recipe& r = session_.Recipes()[i];
                    if ((workingWhy(r) != nullptr) != working || !RecipeListed(r)) continue;
                    first = i;
                    break;
                }
            }
            if (first >= 0 && first != recipeSel_) {
                recipeSel_ = first;
                ClearStepSel();
            }
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("List only the recipes whose name or a tag contains this text.\n"
                              "Enter opens the first match.");
        ImGui::SameLine(0.0f, sp);
        ImGui::BeginDisabled(!edListFilter_[0]);
        if (ImGui::Button("X##edListFilterClear", ImVec2(clearW, 0.0f)))
            edListFilter_[0] = '\0';
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("Clear the search");
    }
    {
        bool filterChanged = false;
        if (ImGui::Checkbox("show hidden", &edShowHidden_)) filterChanged = true;
        ImGui::SameLine();
        if (ImGui::Checkbox("loose only", &edLooseOnly_)) filterChanged = true;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("List only the recipes no program uses (the ones a clean-up "
                              "would look at)");
        std::vector<std::string> allTags;
        for (const Recipe& r : session_.Recipes())
            for (const std::string& t : r.tags)
                if (std::find(allTags.begin(), allTags.end(), t) == allTags.end())
                    allTags.push_back(t);
        std::sort(allTags.begin(), allTags.end());
        // A filter tag that no recipe carries any more (the last one was
        // untagged, or the product changed) is still listed, so it can be
        // cleared from the same combo it was set from.
        if (!edTagFilter_.empty() &&
            std::find(allTags.begin(), allTags.end(), edTagFilter_) == allTags.end())
            allTags.push_back(edTagFilter_);
        const float modeW = ImGui::CalcTextSize("show").x + ImGui::GetStyle().FramePadding.x * 2.0f;
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - modeW -
                                ImGui::GetStyle().ItemSpacing.x);
        if (ImGui::BeginCombo("##tagfilt", edTagFilter_.empty() ? "any tag" : edTagFilter_.c_str())) {
            if (ImGui::Selectable("any tag", edTagFilter_.empty())) {
                edTagFilter_.clear();
                filterChanged = true;
            }
            for (const std::string& t : allTags) {
                if (ImGui::Selectable(t.c_str(), edTagFilter_ == t)) {
                    edTagFilter_  = t;
                    filterChanged = true;
                }
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        ImGui::BeginDisabled(edTagFilter_.empty());
        if (ImGui::SmallButton(edTagHide_ ? "hide" : "show")) {
            edTagHide_    = !edTagHide_;
            filterChanged = true;
        }
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(edTagHide_ ? "Hiding recipes with this tag - click to show only them"
                                         : "Showing only recipes with this tag - click to hide them instead");
        if (filterChanged) SaveUiSettings();
    }
    ImGui::Separator();
    // Only the rows scroll: the toolbar and the filter above stay put, so a long
    // library never scrolls New / Delete / the tag filter out of reach.
    ImGui::BeginChild("##edRecipeRows");
    if (session_.Recipes().empty())
        ImGui::TextWrapped("No recipes yet - New creates one, or Reload from disk.");
    // Note the OPENED recipe: whatever put it in recipeSel_ (a click here,
    // New, Paste, another page) moves it to the front of the Recent group.
    // View state, not the document - a list of uids in UiSettings.
    if (haveSel) {
        const std::string& uid = session_.Recipes()[recipeSel_].uid;
        if (!uid.empty() && uid != edRecentSeen_) {
            edRecentSeen_ = uid;
            if (edRecent_.empty() || edRecent_.front() != uid) {
                std::erase(edRecent_, uid);
                edRecent_.insert(edRecent_.begin(), uid);
                if (edRecent_.size() > static_cast<std::size_t>(kEdRecentKeep))
                    edRecent_.resize(kEdRecentKeep);
                SaveUiSettings();
            }
        }
    }
    // Three groups: RECENT (the last kEdRecentShow opened, newest first - a
    // recipe there is ALSO in its own group below), WORKING (a program deck
    // reaches it), then LOOSE. Each header collapses (persisted). The display
    // order only: recipeSel_ stays an index into the library, which keeps its
    // own order on disk.
    int listed = 0;
    const MarkIcon* workIcon = UiIcon("run_execute");
    const ImVec4 workText = Theme::IsLight() ? kWorkingTextLt : kWorkingText;
    // A collapsible group header holding its count; the open state is the
    // App member, persisted when the header is clicked. While the quick search
    // holds text every group is drawn open and a click is not persisted - a
    // match hidden in a collapsed group is a search that found nothing.
    const bool searching = edListFilter_[0] != '\0';
    const auto groupHeader = [&](const char* name, const char* id, int count, bool& open) {
        char label[64];
        std::snprintf(label, sizeof(label), "%s (%d)###%s", name, count, id);
        ImGui::SetNextItemOpen(open || searching, ImGuiCond_Always);
        const bool now = ImGui::CollapsingHeader(label);
        if (searching) return true;
        if (now != open) {
            open = now;
            SaveUiSettings();
        }
        return now;
    };
    // Recent: resolved by uid; another product's uids simply do not resolve.
    // The list filter does not apply - it is a history, not a view of the
    // library - but a hidden recipe still reads dimmed. The quick search DOES
    // apply: a search is asking for names, wherever they are listed.
    std::vector<int> recent;
    for (const std::string& uid : edRecent_) {
        if (static_cast<int>(recent.size()) >= kEdRecentShow) break;
        for (int i = 0; i < static_cast<int>(session_.Recipes().size()); ++i) {
            if (session_.Recipes()[i].uid == uid) {
                if (RecipeSearchHit(session_.Recipes()[i])) recent.push_back(i);
                break;
            }
        }
    }
    for (int group = 0; group < 3; ++group) {
        const bool groupRecent  = group == 0;
        const bool groupWorking = group == 1;
        // "loose only" drops the working group like any other filter: a
        // selected working recipe still shows, dimmed.
        const bool groupPasses = !(groupWorking && edLooseOnly_);
        // The group's rows, in display order: (library index, passes filter).
        std::vector<std::pair<int, bool>> rows;
        if (groupRecent) {
            for (const int i : recent) rows.push_back({i, true});
        } else {
            for (int i = 0; i < static_cast<int>(session_.Recipes().size()); ++i) {
                const Recipe& r = session_.Recipes()[i];
                if ((workingWhy(r) != nullptr) != groupWorking) continue;
                const bool passes = groupPasses && RecipeListed(r);
                if (passes || recipeSel_ == i) rows.push_back({i, passes});
            }
        }
        // An empty group draws no header.
        if (rows.empty()) continue;
        const bool open = groupRecent    ? groupHeader("Recent", "edgRecent",
                                                       static_cast<int>(rows.size()), edRecentOpen_)
                        : groupWorking   ? groupHeader("Working", "edgWorking",
                                                       static_cast<int>(rows.size()), edWorkingOpen_)
                                         : groupHeader("Loose", "edgLoose",
                                                       static_cast<int>(rows.size()), edLooseOpen_);
        if (!groupRecent) listed += static_cast<int>(rows.size());
        if (!open) continue;
        ImGui::PushID(group);   // a recipe can be in Recent AND its own group
        for (const auto& [i, passes] : rows) {
            const Recipe& r = session_.Recipes()[i];
            const std::string* why = workingWhy(r);
            // A recent recipe wears its own group's colours and icon.
            const bool rowWorking = why != nullptr;
            ImGui::PushID(i);
            // Hidden recipes read as hidden even when the filter lets them through;
            // a selected recipe the filter would drop reads the same way.
            const bool dim = r.hidden || !passes;
            // Unsaved edits read YELLOW, so the Save* on the toolbar can be traced
            // to the recipes it is about. Yellow wins over dim: an unsaved change
            // to a hidden recipe is exactly the one nobody would otherwise notice.
            // A working recipe's own colour is the weakest of the three.
            const bool dirty = session_.RecipeDirty(r);
            // The working band, under the Selectable so its hover/selection
            // highlight still draws on top.
            const ImVec2 rowP = ImGui::GetCursorScreenPos();
            if (rowWorking)
                ImGui::GetWindowDrawList()->AddRectFilled(
                    rowP,
                    ImVec2(rowP.x + ImGui::GetContentRegionAvail().x,
                           rowP.y + ImGui::GetTextLineHeight()),
                    ImGui::GetColorU32(kWorkingBand));
            const float x0 = ImGui::GetCursorPosX();
            if (ImGui::Selectable("##rec", recipeSel_ == i, ImGuiSelectableFlags_AllowOverlap)) {
                recipeSel_ = i;
                ClearStepSel();
            }
            const bool hovered = ImGui::IsItemHovered();
            ImGui::SameLine(0.0f, 0.0f);
            ImGui::SetCursorPosX(x0);
            // The icon column is reserved on every row, so working and loose
            // names start at the same x.
            DrawStepIconInline(rowWorking ? workIcon : nullptr);
            if (dirty)
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.85f, 0.3f, 1.0f));
            else if (dim)
                ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyle().Colors[ImGuiCol_TextDisabled]);
            else if (rowWorking)
                ImGui::PushStyleColor(ImGuiCol_Text, workText);
            ImGui::TextUnformatted(r.name.c_str());
            if (dirty || dim || rowWorking) ImGui::PopStyleColor();
            if (hovered && (why || dirty || r.hidden || !r.tags.empty())) {
                std::string tip = why ? "working - " + *why : "";
                if (dirty) tip += (tip.empty() ? "" : "\n") + std::string("unsaved changes");
                std::string marks = r.hidden ? "hidden" : "";
                for (const std::string& t : r.tags) marks += (marks.empty() ? "" : "  ") + ("#" + t);
                if (!marks.empty()) tip += (tip.empty() ? "" : "\n") + marks;
                ImGui::SetTooltip("%s", tip.c_str());
            }
            ImGui::PopID();
        }
        ImGui::PopID();   // group
    }
    if (listed == 0 && !session_.Recipes().empty())
        ImGui::TextDisabled("(all %zu filtered out)", session_.Recipes().size());
    ImGui::EndChild();   // ##edRecipeRows
    ImGui::EndChild();
    // The list's own splitter, flush on both sides so the drag bar IS the
    // border; persisted on drag END like the others.
    ImGui::SameLine(0.0f, 0.0f);
    if (Splitter("##edlistsplit", true, kSplitW, paneH)) {
        edListW_ += ImGui::GetIO().MouseDelta.x;
        edListSplitting_ = true;
    } else if (edListSplitting_) {
        edListSplitting_ = false;
        SaveUiSettings();
    }
    ImGui::SameLine(0.0f, 0.0f);

    // ---- Middle: searchable palette column + step tree ----
    // Between two splitters, each flush on both sides. Floored: on a window
    // too narrow for all three minimums ImGui would read a negative width as
    // "available minus this" and scramble the layout.
    const float midW = fmaxf(80.0f, avail.x - leftW - rightW - 2.0f * kSplitW);
    // The palette's width is dragged (splitter between it and the tree) and
    // persisted: the long command names (grip_camera_to_object) want it wide,
    // a deep step tree wants it narrow, and no constant serves both.
    constexpr float kMinPalW  = 120.0f;
    constexpr float kMinTreeW = 120.0f;
    if (edPaletteW_ < kMinPalW) edPaletteW_ = kMinPalW;
    const float maxPalW = midW - kSplitW - kMinTreeW;
    if (edPaletteW_ > maxPalW) edPaletteW_ = maxPalW > kMinPalW ? maxPalW : kMinPalW;
    const float palW = edPaletteW_;
    ImGui::BeginChild("edMiddle", ImVec2(midW, paneH));
    if (haveSel) {
        Recipe& r = session_.Recipes()[recipeSel_];
        ImGui::BeginChild("edPalette", ImVec2(palW, 0.0f), ImGuiChildFlags_Borders);
        DrawRecipePalette(r, !busy);
        ImGui::EndChild();
        ImGui::SameLine(0.0f, 0.0f);
        if (Splitter("##edpalsplit", true, kSplitW, paneH)) {
            edPaletteW_ += ImGui::GetIO().MouseDelta.x;
            edPaletteSplitting_ = true;
        } else if (edPaletteSplitting_) {
            edPaletteSplitting_ = false;
            SaveUiSettings();   // persist on drag END, like the inspector's
        }
        ImGui::SameLine(0.0f, 0.0f);
        ImGui::BeginChild("edTree", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders);
        // The EDITING keys (Space, Ctrl+arrows) need the tree itself focused
        // (a row or the toolbar clicked last) — a Space meant for the
        // inspector must not switch a step off behind the operator's back.
        const bool treeFocused = ImGui::IsWindowFocused(ImGuiFocusedFlags_ChildWindows);
        DrawRecipeTreeToolbar(r, !busy);
        // The filter, pinned under the toolbar (outside the rows' scroll). It
        // edits nothing, so it stays live during a run: matching rows are
        // tinted, every other row dimmed - none hidden, so the numbers and the
        // nesting read the same as without it. Matches the row's shown name
        // and its command type, case-insensitive.
        {
            const float clearW = ImGui::GetFrameHeight();
            const float sp     = ImGui::GetStyle().ItemInnerSpacing.x;
            const bool  filt   = edTreeFilter_[0] != '\0';
            char hits[32] = "";
            if (filt)
                std::snprintf(hits, sizeof(hits), "%d match%s", edTreeHits_,
                              edTreeHits_ == 1 ? "" : "es");
            const float hitsW = filt ? ImGui::CalcTextSize("000 matches").x + sp : 0.0f;
            ImGui::SetNextItemWidth(-(clearW + sp + hitsW));
            if (ImGui::InputTextWithHint("##edTreeFilter", "filter steps...", edTreeFilter_,
                                         sizeof(edTreeFilter_)))
                edTreeFilterScroll_ = true;
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Highlight the steps whose name or command contains this\n"
                                  "text; the others are dimmed. Rows inside a collapsed\n"
                                  "group are not counted.");
            ImGui::SameLine(0.0f, sp);
            ImGui::BeginDisabled(!filt);
            if (ImGui::Button("X##edTreeFilterClear", ImVec2(clearW, 0.0f)))
                edTreeFilter_[0] = '\0';
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("Clear the filter");
            if (filt) {
                ImGui::SameLine(0.0f, sp);
                ImGui::AlignTextToFramePadding();
                if (edTreeHits_ > 0) ImGui::TextUnformatted(hits);
                else ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.35f, 1.0f), "no match");
            }
        }
        ImGui::Separator();
        // Rows scroll in their own child so the ^/v/Delete toolbar above
        // stays pinned (same pattern as the palette's ##palList).
        ImGui::BeginChild("##edTreeRows");
        edTreeRows_.clear();
        edTreeHits_ = 0;
        std::vector<std::size_t> path;
        // While step-paused the gold row is the step ABOUT to run (Next).
        DrawRecipeTreeNodes(r.steps, path, false,
                            st.stepPaused ? st.nextPath : st.stepPath, running);
        edTreeFilterScroll_ = false;   // no visible hit: do not jump at a later expand
        // Arrow keys walk the visible rows (Up/Down; Left jumps to the
        // parent). Skipped while a text field or popup owns the keyboard.
        // With Ctrl they EDIT instead: Up/Down move the selection, Right/Left
        // indent/outdent it; Space switches it on/off. The edits go through
        // the toolbar's own functions, so a key does exactly what its button
        // does, and nothing while the button would be disabled.
        const bool keysFree =
            !ImGui::GetIO().WantTextInput &&
            !ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId |
                                        ImGuiPopupFlags_AnyPopupLevel);
        const bool ctrl = ImGui::GetIO().KeyCtrl;
        if (keysFree && treeFocused && !busy && !edStepSel_.empty()) {
            if (ctrl) {
                if (ImGui::IsKeyPressed(ImGuiKey_UpArrow))
                    MoveSelectedSteps(r, StepMove::Up, true);
                else if (ImGui::IsKeyPressed(ImGuiKey_DownArrow))
                    MoveSelectedSteps(r, StepMove::Down, true);
                else if (ImGui::IsKeyPressed(ImGuiKey_RightArrow))
                    MoveSelectedSteps(r, StepMove::In, true);
                else if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow))
                    MoveSelectedSteps(r, StepMove::Out, true);
            }
            if (ImGui::IsKeyPressed(ImGuiKey_Space, false))
                ToggleSelectedStepsEnabled(r);
        }
        if (keysFree && !ctrl && !edTreeRows_.empty()) {
            const int d = (ImGui::IsKeyPressed(ImGuiKey_DownArrow) ? 1 : 0) -
                          (ImGui::IsKeyPressed(ImGuiKey_UpArrow) ? 1 : 0);
            if (d != 0) {
                int cur = -1;
                for (int k = 0; k < static_cast<int>(edTreeRows_.size()); ++k) {
                    if (edTreeRows_[k] == edStepSel_) { cur = k; break; }
                }
                const int next =
                    cur < 0 ? (d > 0 ? 0 : static_cast<int>(edTreeRows_.size()) - 1)
                            : cur + d;
                if (next >= 0 && next < static_cast<int>(edTreeRows_.size())) {
                    edStepSel_     = edTreeRows_[next];
                    edStepMulti_.clear();
                    edScrollToSel_ = true;
                }
            }
            if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow) && edStepSel_.size() > 1) {
                edStepSel_.pop_back();   // parent (also from an else-branch child)
                edStepMulti_.clear();
                edScrollToSel_ = true;
            }
        }
        // A Shift-click from this frame's draw: the range is every VISIBLE row
        // between the anchor and the clicked one, the anchor staying put. An
        // anchor inside a collapsed node is not in the list; the click then
        // just selects the row, like a plain one.
        if (edShiftPending_) {
            edShiftPending_ = false;
            int a = -1, b = -1;
            for (int k = 0; k < static_cast<int>(edTreeRows_.size()); ++k) {
                if (edTreeRows_[k] == edStepSel_) a = k;
                if (edTreeRows_[k] == edShiftTo_) b = k;
            }
            edStepMulti_.clear();
            if (a < 0 || b < 0) {
                edStepSel_ = edShiftTo_;
            } else {
                const int lo = a < b ? a : b, hi = a < b ? b : a;
                for (int k = lo; k <= hi; ++k)
                    if (k != a) edStepMulti_.push_back(edTreeRows_[k]);
            }
        }
        ImGui::EndChild();   // ##edTreeRows
        ImGui::EndChild();   // edTree
    } else {
        ImGui::TextDisabled("Select a recipe on the left.");
    }
    ImGui::EndChild();

    ImGui::SameLine(0.0f, 0.0f);
    if (Splitter("##edsplit", true, kSplitW, paneH)) {
        edInspectW_ -= ImGui::GetIO().MouseDelta.x;
        edInspectSplitting_ = true;
    } else if (edInspectSplitting_) {
        edInspectSplitting_ = false;
        SaveUiSettings();   // persist on drag END, like every other splitter here
    }
    ImGui::SameLine(0.0f, 0.0f);

    // ---- Right: inspector (step form, or recipe fields when no step) ----
    ImGui::BeginChild("edInspect", ImVec2(rightW, paneH), ImGuiChildFlags_Borders);
    RecipeStep* sel = nullptr;
    if (haveSel && !edStepSel_.empty())
        sel = FindStepByPathMut(&session_.Recipes()[recipeSel_].steps, edStepSel_);
    if (sel) {
        DrawRecipeInspector(*sel, !busy);
    } else if (haveSel) {
        Recipe& r = session_.Recipes()[recipeSel_];
        ImGui::BeginDisabled(busy);
        char nbuf[64];
        std::snprintf(nbuf, sizeof(nbuf), "%s", r.name.c_str());
        if (ImGui::InputText("name", nbuf, sizeof(nbuf))) r.name = nbuf;
        char dbuf[512];
        std::snprintf(dbuf, sizeof(dbuf), "%s", r.description.c_str());
        if (ImGui::InputTextMultiline("description", dbuf, sizeof(dbuf),
                                      ImVec2(-1.0f, 60.0f)))
            r.description = dbuf;
        // On-fail recipe: what the engine runs when this recipe, launched as a
        // run, ends Failed (Recipe::onFailUid). "(none)" is the default.
        {
            const Recipe* target = nullptr;
            for (const Recipe& rr : session_.Recipes())
                if (!r.onFailUid.empty() && rr.uid == r.onFailUid) { target = &rr; break; }
            const std::string preview =
                r.onFailUid.empty() ? std::string("(none)")
                : target            ? target->name
                                    : "(missing: " + r.onFailUid + ")";
            if (ImGui::BeginCombo("on fail", preview.c_str())) {
                if (ImGui::Selectable("(none)", r.onFailUid.empty())) r.onFailUid.clear();
                for (const Recipe& rr : session_.Recipes()) {
                    if (rr.uid == r.uid) continue;   // never its own cleanup
                    ImGui::PushID(rr.uid.c_str());
                    if (ImGui::Selectable(rr.name.c_str(), rr.uid == r.onFailUid))
                        r.onFailUid = rr.uid;
                    ImGui::PopID();
                }
                ImGui::EndCombo();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Recipe to run when this one FAILS (a failed step or a\n"
                                  "failing stop_recipe), e.g. a home that takes the\n"
                                  "gripper out of the part. The run still ends Failed.\n"
                                  "Not run on Stop, a safety abort, or a teach run.\n"
                                  "Checked (devices connected) before the run starts.");
        }
        // The note travels with the NEXT revision of this recipe (the Save
        // that records it consumes it); empty is fine.
        {
            char note[160];
            std::snprintf(note, sizeof(note), "%s", session_.RecipeRevisionNote(r.uid).c_str());
            if (ImGui::InputTextWithHint("revision note", "why - kept with the next Save", note, sizeof(note)))
                session_.SetRecipeRevisionNote(r.uid, note);
        }
        ImGui::EndDisabled();
        ImGui::TextDisabled("uid: %s", r.uid.c_str());
        // Revisions (docs/recipe-revision-design.md): every Save that changes
        // this recipe appends one. The button only VIEWS, so it stays live in a run.
        {
            const int revs = session_.RecipeRevisionCount(r.uid);
            ImGui::SameLine();
            if (revs > 0) ImGui::TextDisabled("  rev %d%s", revs, session_.RecipeDirty(r) ? " + unsaved edits" : "");
            else          ImGui::TextDisabled("  no revision yet");
            ImGui::SameLine();
            if (ImGui::SmallButton("History")) OpenRecipeHistory(r.uid);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Every Save that changes this recipe keeps a revision:\n"
                                  "who, when, what changed - and a way back.");
        }
        ImGui::Separator();
        ImGui::TextDisabled("Select a step to edit it.");
    } else {
        ImGui::TextDisabled("Select a recipe first.");
    }
    ImGui::EndChild();

    // ---- Bottom: clickable validation-issues band (full width) ----
    if (!issues.empty()) {
        ImGui::BeginChild("edIssues", ImVec2(0.0f, issuesH), ImGuiChildFlags_Borders);
        ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.3f, 1.0f),
                           "%zu issue(s) - click to select:", issues.size());
        ImGui::BeginChild("##valList");   // scrolls when more than the band shows
        for (std::size_t k = 0; k < issues.size(); ++k) {
            const RecipeIssue& is = issues[k];
            ImGui::PushID(static_cast<int>(k));
            if (ImGui::Selectable((is.where + ": " + is.message).c_str()) &&
                !is.path.empty()) {
                edStepSel_ = is.path;
                edStepMulti_.clear();
            }
            ImGui::PopID();
        }
        ImGui::EndChild();
        ImGui::EndChild();
    }

    // ---- Unsaved-changes guard (Close button / Reload raise the flag) ----
    if (edConfirmAction_ != 0 && !ImGui::IsPopupOpen("Unsaved Changes"))
        ImGui::OpenPopup("Unsaved Changes");
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(),
                            ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    if (ImGui::BeginPopupModal("Unsaved Changes", nullptr,
                               ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextUnformatted("There are unsaved recipe changes.");
        ImGui::Separator();
        if (ImGui::Button("Save", ImVec2(90.0f, 0.0f))) {
            session_.SaveRecipes();
            const int action = edConfirmAction_;
            edConfirmAction_ = 0;
            if (action == 1) SwitchPage(edLeaveTarget_);   // no longer dirty
            else             LoadRecipesFromDisk();
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Discard", ImVec2(90.0f, 0.0f))) {
            LoadRecipesFromDisk();   // throw away the in-memory edits
            const int action = edConfirmAction_;
            edConfirmAction_ = 0;
            if (action == 1) SwitchPage(edLeaveTarget_);
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel", ImVec2(90.0f, 0.0f))) {
            edConfirmAction_ = 0;
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    // ---- Editor modals (opened via the flags raised above) ----
    if (edOpenRenameRecipe_) { ImGui::OpenPopup("Rename Recipe"); edOpenRenameRecipe_ = false; }
    if (edOpenDeleteRecipe_) { ImGui::OpenPopup("Delete Recipe"); edOpenDeleteRecipe_ = false; }
    if (edOpenDeleteStep_)   { ImGui::OpenPopup("Delete Step");   edOpenDeleteStep_   = false; }
    if (edOpenTagRecipe_)    { ImGui::OpenPopup("Tag Recipe");    edOpenTagRecipe_    = false; }
    DrawRecipeImportModal();
    const ImGuiViewport* vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    if (ImGui::BeginPopupModal("Rename Recipe", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::InputText("##recname", edNameBuf_, sizeof(edNameBuf_));
        if (ImGui::Button("OK", ImVec2(100.0f, 0.0f)) && haveSel) {
            session_.Recipes()[recipeSel_].name = edNameBuf_;   // label only; uid unchanged
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel", ImVec2(100.0f, 0.0f))) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    ImGui::SetNextWindowPos(vp->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    if (ImGui::BeginPopupModal("Tag Recipe", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        if (haveSel) ImGui::Text("Tags for '%s'", session_.Recipes()[recipeSel_].name.c_str());
        ImGui::SetNextItemWidth(360.0f);
        ImGui::InputTextWithHint("##rectags", "comma-separated, e.g. left, demo",
                                 edTagBuf_, sizeof(edTagBuf_));
        // Every tag already in the library, one click to append: the point of
        // a tag is that two recipes share it, and a re-typed one is a typo
        // away from a second tag nobody meant.
        std::vector<std::string> allTags;
        for (const Recipe& r : session_.Recipes())
            for (const std::string& t : r.tags)
                if (std::find(allTags.begin(), allTags.end(), t) == allTags.end())
                    allTags.push_back(t);
        std::sort(allTags.begin(), allTags.end());
        if (!allTags.empty()) {
            ImGui::TextDisabled("existing:");
            const std::vector<std::string> cur = ParseTagList(edTagBuf_);
            float rowX = 0.0f;
            for (const std::string& t : allTags) {
                const bool have = std::find(cur.begin(), cur.end(), t) != cur.end();
                const float w = ImGui::CalcTextSize(t.c_str()).x +
                                ImGui::GetStyle().FramePadding.x * 2.0f;
                if (rowX > 0.0f && rowX + w > 360.0f) rowX = 0.0f;
                else if (rowX > 0.0f) ImGui::SameLine();
                rowX += w + ImGui::GetStyle().ItemSpacing.x;
                ImGui::BeginDisabled(have);
                if (ImGui::SmallButton(t.c_str())) {
                    std::string joined = edTagBuf_;
                    if (!ParseTagList(joined).empty()) joined += ", ";
                    joined += t;
                    std::snprintf(edTagBuf_, sizeof(edTagBuf_), "%s", joined.c_str());
                }
                ImGui::EndDisabled();
            }
        }
        if (ImGui::Button("OK", ImVec2(100.0f, 0.0f)) && haveSel) {
            session_.Recipes()[recipeSel_].tags = ParseTagList(edTagBuf_);
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel", ImVec2(100.0f, 0.0f))) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    ImGui::SetNextWindowPos(vp->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    if (ImGui::BeginPopupModal("Delete Recipe", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        if (haveSel)
            ImGui::Text("Delete recipe '%s'?", session_.Recipes()[recipeSel_].name.c_str());
        // The toolbar already refuses a working recipe; this is the backstop
        // for one that became working while the modal was up.
        if (selWorking)
            ImGui::TextColored(kDangerHov, "Used by a program - cannot be deleted.");
        ImGui::BeginDisabled(selWorking);
        const bool doDelete = ImGui::Button("Delete", ImVec2(100.0f, 0.0f));
        ImGui::EndDisabled();
        if (doDelete && haveSel && !selWorking) {
            session_.Recipes().erase(session_.Recipes().begin() + recipeSel_);
            recipeSel_ = -1;
            ClearStepSel();
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel", ImVec2(100.0f, 0.0f))) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    ImGui::SetNextWindowPos(vp->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    if (ImGui::BeginPopupModal("Delete Step", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        // The whole selection, not just the anchor: rows highlighted as
        // selected and left behind by Delete would be a lie.
        const std::vector<std::vector<std::size_t>> paths = SelectedStepPaths();
        const RecipeStep* ds = (haveSel && paths.size() == 1)
                                   ? FindStepByPath(&session_.Recipes()[recipeSel_].steps, paths[0])
                                   : nullptr;
        if (paths.size() > 1)
            ImGui::Text("Delete %zu steps (children included)?", paths.size());
        else
            ImGui::Text("Delete step '%s'%s?", ds ? ds->type.c_str() : "?",
                        ds && !ds->children.empty() ? " and its children" : "");
        if (ImGui::Button("Delete", ImVec2(100.0f, 0.0f)) && haveSel && !paths.empty()) {
            DeleteSelectedSteps(session_.Recipes()[recipeSel_]);
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel", ImVec2(100.0f, 0.0f))) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    DrawTeachPositionModal();
}

// The recipe list's quick search: the name or any tag contains the text,
// case-insensitive ("" = everything).
bool App::RecipeSearchHit(const Recipe& r) const
{
    if (!edListFilter_[0]) return true;
    if (PaletteMatch(r.name, edListFilter_)) return true;
    for (const std::string& t : r.tags)
        if (PaletteMatch(t, edListFilter_)) return true;
    return false;
}

// The recipe list's filter: the quick search, hidden recipes only on request,
// then the tag filter either way it cuts. The organizer's library applies the
// hidden half only — its text filter already does the narrowing there.
bool App::RecipeListed(const Recipe& r) const
{
    if (!RecipeSearchHit(r)) return false;
    if (r.hidden && !edShowHidden_) return false;
    if (edTagFilter_.empty()) return true;
    return RecipeHasTag(r, edTagFilter_) != edTagHide_;
}

// Re-teach the position a step REFERENCES, in place. Raised by the "Teach here"
// button on a PositionUid form row (RecipeForms.cpp) through openTeachPos_,
// which is a flag rather than a direct OpenPopup because the row draws inside
// the inspector's child window and the popup has to live at panel level.
//
// This is the one surface in the editor that moves the document outside a
// recipe, so it asks. What it has to say is not "are you sure" but WHO ELSE is
// affected: the uid is preserved, so every other step pointing at this position
// keeps resolving and quietly follows it to the new pose.
void App::DrawTeachPositionModal()
{
    if (openTeachPos_) { ImGui::OpenPopup("Teach Position"); openTeachPos_ = false; }
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing,
                            ImVec2(0.5f, 0.5f));
    if (!ImGui::BeginPopupModal("Teach Position", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
        return;

    IMotionController* m = nullptr;
    for (std::size_t i = 0; i < hardware_.MotionCount(); ++i)
        if (hardware_.MotionName(i) == teachPosDev_) { m = hardware_.MotionDevice(i); break; }
    SavedPos*  tgt = nullptr;
    const auto it  = session_.Positions().find(teachPosDev_);
    if (it != session_.Positions().end())
        for (SavedPos& sp : it->second)
            if (sp.uid == teachPosUid_) { tgt = &sp; break; }

    if (!tgt || !m || !m->IsConnected()) {
        ImGui::TextUnformatted(!tgt ? "That saved position no longer exists."
                                    : "The device is not connected.");
        if (ImGui::Button("Close", ImVec2(100.0f, 0.0f))) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
        return;
    }

    // The driver idles at 1 Hz and nothing on this page asks otherwise, so a
    // pose read on the button click would be up to a second stale - at a taught
    // position that difference IS the measurement. Demand fast polls for as long
    // as the dialog is up and show what arrives: by the time anyone has read
    // this and pressed Teach the numbers are current, and they are the numbers
    // about to be stored.
    m->RequestFastPoll();
    const std::map<std::string, double> live = m->Positions();

    ImGui::Text("Re-teach '%s' from the live %s pose?", tgt->name, teachPosDev_.c_str());
    // Under the working variant (the run strip's combo) only that variant's
    // values are written; the base and every other variant stay as they are.
    if (!posVariant_.empty())
        ImGui::TextColored(kVariantViolet, "Variant %s%s - base untouched.", posVariant_.c_str(),
                           HasVariant(*tgt, posVariant_) ? "" : " (first teach of it here)");
    const std::map<std::string, double>& tgtVals = EffectiveVals(*tgt, posVariant_);
    ImGui::Separator();
    if (ImGui::BeginTable("teachpos", 3, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
        ImGui::TableSetupColumn("Axis");
        ImGui::TableSetupColumn("Saved");
        ImGui::TableSetupColumn("Live");
        ImGui::TableHeadersRow();
        for (const std::string& ax : m->Axes()) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::TextUnformatted(ax.c_str());
            ImGui::TableSetColumnIndex(1);
            const auto sv = tgtVals.find(ax);
            if (sv != tgtVals.end()) ImGui::Text("%.4f", sv->second);
            else                       ImGui::TextDisabled("--");
            ImGui::TableSetColumnIndex(2);
            const auto lv = live.find(ax);
            if (lv != live.end()) ImGui::Text("%.4f", lv->second);
            else                  ImGui::TextDisabled("--");
        }
        ImGui::EndTable();
    }
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.25f, 1.0f),
                       "'%s' is a shared saved position.", tgt->name);
    ImGui::TextDisabled("uid %s is kept, so nothing breaks.", tgt->uid.c_str());
    ImGui::TextDisabled("Every other step, program and procedure that references it "
                        "moves here too.");
    ImGui::Spacing();
    if (ImGui::Button("Teach", ImVec2(100.0f, 0.0f))) {
        TeachPositionByUid(teachPosDev_, teachPosUid_);
        ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if (ImGui::Button("Cancel", ImVec2(100.0f, 0.0f))) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
}

// Overwrite an EXISTING saved position with the device's live pose, found by
// uid and updated in place. It never creates one: the uid came from a step that
// is already referencing it, so a missing row means a STALE reference, and
// inventing a position for it would bury exactly the error the picker draws in
// red. Same update-in-place rule as CapturePrivatePose (PageAlign.cpp), for the
// shared, named half of the table rather than the private half.
bool App::TeachPositionByUid(const std::string& device, const std::string& uid)
{
    IMotionController* m = nullptr;
    for (std::size_t i = 0; i < hardware_.MotionCount(); ++i)
        if (hardware_.MotionName(i) == device) { m = hardware_.MotionDevice(i); break; }
    if (!m || !m->IsConnected()) return false;

    const auto it = session_.Positions().find(device);
    if (it == session_.Positions().end()) return false;
    for (SavedPos& sp : it->second) {
        if (sp.uid != uid) continue;
        const std::map<std::string, double> live = m->Positions();
        // The working variant: write ITS values (starting from what it shows,
        // so an axis the row never had stays out the same way), never the base.
        if (!posVariant_.empty()) {
            std::map<std::string, double> nv = EffectiveVals(sp, posVariant_);
            for (const std::string& ax : m->Axes()) {
                const auto lv = live.find(ax);
                nv[ax] = (lv != live.end()) ? lv->second : 0.0;
            }
            FD_INFO("saved", "re-taught '%s' (uid %s, %s) variant %s from the live pose",
                    sp.name, uid.c_str(), device.c_str(), posVariant_.c_str());
            return session_.SetPositionVariantVals(device, uid, posVariant_, nv);
        }
        for (const std::string& ax : m->Axes()) {
            const auto lv = live.find(ax);
            sp.vals[ax] = (lv != live.end()) ? lv->second : 0.0;
        }
        sp.untaught = false;
        session_.SavePositions();
        FD_INFO("saved", "re-taught '%s' (uid %s, %s) from the live pose",
                sp.name, uid.c_str(), device.c_str());
        return true;
    }
    FD_WARN("saved", "teach: '%s' has no position uid %s", device.c_str(), uid.c_str());
    return false;
}

// Live-generated step label from the params: shown in the tree whenever the
// nickname is empty (so it always tracks edits), and materialized into the
// nickname field by the inspector's "gen" button. The text itself is
// StepSummary (command/StepSummary.h), shared with the POR compare tool so the
// two describe a step identically; this only hands it the session's documents.
std::string App::AutoNickname(const RecipeStep& s) const
{
    StepSummaryDocs docs;
    docs.registry  = &orch_.registry;
    docs.recipes   = &session_.Recipes();
    docs.positions = &session_.Positions();
    docs.aligns    = &session_.Aligns();
    docs.grips     = &session_.Grips();
    docs.trays     = &session_.Trays();
    return StepSummary(s, docs);
}

// One row per step; structural steps (except stop_recipe) are tree nodes.
// The executing step (engine stepPath) renders gold while a run is active.
void App::DrawRecipeTreeNodes(const std::vector<RecipeStep>& steps,
                              std::vector<std::size_t>& path, bool elseBranch,
                              const std::vector<std::size_t>& runPath, bool running)
{
    for (std::size_t i = 0; i < steps.size(); ++i) {
        const RecipeStep& s = steps[i];
        path.push_back(elseBranch ? kElsePathBase + i : i);

        const bool structural = IsStructuralStep(s.type) && s.type != "stop_recipe";
        const bool anchor     = (path == edStepSel_);
        const bool selected   = anchor ||
            std::find(edStepMulti_.begin(), edStepMulti_.end(), path) != edStepMulti_.end();
        const bool executing  = running && path == runPath;

        // Every row is three pieces — number, icon, text — so the icon can sit
        // between the first two. The number gets a fixed column so the icons
        // line up vertically; a column the eye cannot run down is decoration.
        const std::string shown = s.nickname.empty() ? AutoNickname(s) : s.nickname;
        char text[160];
        std::snprintf(text, sizeof(text), "%s%s", shown.c_str(),
                      s.enabled ? "" : "  [off]");
        const float numW = ImGui::CalcTextSize("00").x +
                           ImGui::GetStyle().ItemInnerSpacing.x;

        // A leaf whose params do not validate is drawn RED, so a broken step is
        // visible in the list and not only in its form - the same check the
        // form's error line and Start's validation run (ValidateParams), never
        // a second opinion. Disabled steps are skipped: Start skips them too.
        std::string badWhy;
        if (!structural && s.type != "stop_recipe" && s.enabled) {
            if (const CommandSpec* spec = orch_.registry.Find(s.type))
                badWhy = ValidateParams(*spec, s.params, nullptr);
            else
                badWhy = "unknown command '" + s.type + "'";
        }
        const bool bad = !badWhy.empty() && !executing;

        const bool dim = !s.enabled && !executing;
        // The tree filter: a match is tinted after the row is drawn, a miss is
        // drawn at reduced alpha. The alpha is popped BEFORE a group's
        // children, which judge themselves.
        const bool filtering = edTreeFilter_[0] != '\0';
        const bool hit = filtering && (PaletteMatch(shown, edTreeFilter_) ||
                                       PaletteMatch(s.type, edTreeFilter_));
        const bool fade = filtering && !hit && !executing;   // the running row stays lit
        if (hit) ++edTreeHits_;
        if (fade)
            ImGui::PushStyleVar(ImGuiStyleVar_Alpha, ImGui::GetStyle().Alpha * 0.35f);
        // Tint + left bar over a matching row (rect = the row's item).
        const auto tintRow = [hit, this](ImVec2 a, ImVec2 b) {
            if (!hit) return;
            ImDrawList* dl = ImGui::GetWindowDrawList();
            dl->AddRectFilled(a, b, IM_COL32(255, 196, 40, 48));
            dl->AddRectFilled(a, ImVec2(a.x + 3.0f, b.y), IM_COL32(255, 196, 40, 220));
            if (edTreeFilterScroll_) {   // the first hit after an edit
                ImGui::SetScrollHereY(0.35f);
                edTreeFilterScroll_ = false;
            }
        };
        if (executing)
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.85f, 0.3f, 1.0f));
        else if (bad)
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.4f, 0.3f, 1.0f));
        else if (dim)
            ImGui::PushStyleColor(ImGuiCol_Text,
                                  ImGui::GetStyle().Colors[ImGuiCol_TextDisabled]);

        ImGui::PushID(static_cast<int>(path.back()));
        if (structural) {
            ImGuiTreeNodeFlags flags = ImGuiTreeNodeFlags_OpenOnArrow |
                                       ImGuiTreeNodeFlags_SpanAvailWidth |
                                       ImGuiTreeNodeFlags_DefaultOpen;
            if (selected) flags |= ImGuiTreeNodeFlags_Selected;
            // The NUMBER is the node's own label — it has to sit after the
            // arrow, and only ImGui knows how wide that is. The icon and the
            // text are laid back over the row afterwards, same rewind as the
            // leaf branch, so `group` carries the glyph the palette gave it.
            const float lblX = ImGui::GetCursorPosX() +
                               ImGui::GetTreeNodeToLabelSpacing();
            const bool open = ImGui::TreeNodeEx("##node", flags, "%zu", i + 1);
            const ImVec2 rowA = ImGui::GetItemRectMin(), rowB = ImGui::GetItemRectMax();
            edTreeRows_.push_back(path);
            if (anchor && edScrollToSel_) {
                ImGui::SetScrollHereY(0.35f);
                edScrollToSel_ = false;
            }
            if (ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen())
                ClickStepRow(path);
            ImGui::SameLine(0.0f, 0.0f);
            ImGui::SetCursorPosX(lblX + numW);
            DrawStepIconInline(StepIcon(s.type.c_str()));
            ImGui::TextUnformatted(text);
            tintRow(rowA, rowB);
            if (fade) ImGui::PopStyleVar();
            if (open) {
                DrawRecipeTreeNodes(s.children, path, false, runPath, running);
                if (!s.elseChildren.empty()) {
                    ImGui::TextDisabled("else:");
                    DrawRecipeTreeNodes(s.elseChildren, path, true, runPath, running);
                }
                ImGui::TreePop();
            }
        } else {
            // One full-width Selectable carrying the whole row's click target,
            // with the number, the icon and the text laid back over it.
            const float x0 = ImGui::GetCursorPosX();
            if (ImGui::Selectable("##row", selected, ImGuiSelectableFlags_AllowOverlap))
                ClickStepRow(path);
            const ImVec2 rowA = ImGui::GetItemRectMin(), rowB = ImGui::GetItemRectMax();
            edTreeRows_.push_back(path);
            if (anchor && edScrollToSel_) {
                ImGui::SetScrollHereY(0.35f);
                edScrollToSel_ = false;
            }
            // Back onto the row via SameLine, NOT SetCursorScreenPos: the line
            // has to stay open so the last piece closes it. A hand-restored
            // cursor at the end of the last row trips ImGui's
            // "SetCursorPos used to extend parent boundaries" assert.
            ImGui::SameLine(0.0f, 0.0f);
            ImGui::SetCursorPosX(x0);
            ImGui::Text("%zu", i + 1);
            ImGui::SameLine(0.0f, 0.0f);
            ImGui::SetCursorPosX(x0 + numW);
            DrawStepIconInline(StepIcon(s.type.c_str()));
            ImGui::TextUnformatted(text);
            if (bad && ImGui::IsItemHovered())
                ImGui::SetTooltip("%s", badWhy.c_str());
            tintRow(rowA, rowB);
            if (fade) ImGui::PopStyleVar();
        }
        ImGui::PopID();

        if (executing || bad || dim) ImGui::PopStyleColor();
        path.pop_back();
    }
}

// Tree toolbar: move within siblings, indent/outdent across container
// boundaries, delete. Adding steps lives in the palette column. Mutations
// address steps through the tree's path encoding, so selection follows the
// edited step.
void App::DrawRecipeTreeToolbar(Recipe& r, bool canEdit)
{
    std::size_t idx = 0;
    std::vector<RecipeStep>* parent =
        edStepSel_.empty() ? nullptr : FindStepParent(&r.steps, edStepSel_, &idx);
    const bool multi = !edStepMulti_.empty();

    ImGui::BeginDisabled(!canEdit);
    // Square icon tool buttons (ui/Widgets IconToolButton), in four groups:
    // move | delete | clipboard | on-off. A missing PNG falls back to the old
    // glyph. The moves act on the whole selection (MoveSelectedSteps).
    const auto moveButton = [&](StepMove m, const char* icon, const char* id,
                                const char* glyph, const char* tip) {
        ImGui::BeginDisabled(!MoveSelectedSteps(r, m, false));
        if (IconToolButton(UiIcon(icon), id, glyph, tip)) MoveSelectedSteps(r, m, true);
        ImGui::EndDisabled();
    };
    moveButton(StepMove::Up, "tb_move_up", "stepUp", "^", "Move up  (Ctrl+Up)");
    ImGui::SameLine();
    moveButton(StepMove::Down, "tb_move_down", "stepDown", "v", "Move down  (Ctrl+Down)");
    ImGui::SameLine();
    moveButton(StepMove::In, "tb_indent", "stepIn", ">",
               "Move into the loop/group/if directly above.  (Ctrl+Right)\n"
               "(An if's else branch: palette 'else' mode.)");
    ImGui::SameLine();
    moveButton(StepMove::Out, "tb_outdent", "stepOut", "<",
               "Move out of the container, to just after it.  (Ctrl+Left)");
    ToolGroupGap();
    ImGui::BeginDisabled(!parent && !multi);
    if (IconToolButton(UiIcon("tb_delete"), "stepDel", "Delete",
                       "Delete the selected step(s) (asks first).", true))
        edOpenDeleteStep_ = true;
    ImGui::EndDisabled();
    ImGui::EndDisabled();   // canEdit (reopened below Copy)
    ToolGroupGap();
    // Copy is a read: it stays live while a run blocks editing, so steps can be
    // lifted out of a running recipe into another one.
    ImGui::BeginDisabled(!parent && !multi);
    if (IconToolButton(UiIcon("tb_copy"), "stepCopy", "Copy",
                       "Copy the selected step(s) as JSON to the clipboard.\n"
                       "Ctrl-click adds a row, Shift-click takes a range."))
        CopySelectedSteps(r);
    ImGui::EndDisabled();
    ImGui::BeginDisabled(!canEdit);
    ImGui::SameLine();
    // No confirm on Cut, unlike Delete: the rows are on the clipboard and
    // Paste puts them back.
    ImGui::BeginDisabled(!parent && !multi);
    if (IconToolButton(UiIcon("tb_cut"), "stepCut", "Cut",
                       "Copy the selected step(s) to the clipboard and remove them.")) {
        CopySelectedSteps(r);
        DeleteSelectedSteps(r);
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (IconToolButton(UiIcon("tb_paste"), "stepPaste", "Paste",
                       "Paste steps from the clipboard at the palette's target\n"
                       "(after the selection / into it / its else branch)."))
        PasteSteps(r);
    ToolGroupGap();
    // Enable/disable: the icon says what a click WILL do — hide (switch off)
    // while any selected row is on, show (switch on) once all are off.
    bool anyOn = false;
    if (const RecipeStep* a = edStepSel_.empty() ? nullptr : FindStepByPath(&r.steps, edStepSel_))
        anyOn = a->enabled;
    for (const auto& p : edStepMulti_) {
        if (const RecipeStep* s = FindStepByPath(&r.steps, p); s && s->enabled) anyOn = true;
    }
    ImGui::BeginDisabled(!parent && !multi);
    if (IconToolButton(UiIcon(anyOn ? "tb_hide" : "tb_show"), "stepOnOff",
                       anyOn ? "Off" : "On",
                       anyOn ? "Disable the selected step(s)  (Space)\n"
                               "A disabled step is skipped at run time."
                             : "Enable the selected step(s)  (Space)"))
        ToggleSelectedStepsEnabled(r);
    ImGui::EndDisabled();
    ImGui::EndDisabled();   // canEdit
    // Export this recipe to a file / import one (RecipeTransfer.cpp).
    ToolGroupGap();
    DrawRecipeTransferButtons("step", true);
}

// Siblings only: every selected row (descendants of another dropped) in ONE
// list — same parent path, same branch of an if. Up/Down move each row one
// place and need room at the end they move toward; In/Out move a contiguous
// block, In into the structural step just above it (appended to its
// children), Out to just after the container. Rows keep their order, and the
// selection is re-addressed to where they went (anchor stays the anchor).
bool App::MoveSelectedSteps(Recipe& r, StepMove m, bool apply)
{
    const std::vector<std::vector<std::size_t>> paths = SelectedStepPaths();
    if (paths.empty()) return false;
    const std::size_t depth = paths.front().size();
    const bool elseBr = paths.front().back() >= kElsePathBase;
    for (const auto& p : paths) {
        if (p.size() != depth || (p.back() >= kElsePathBase) != elseBr ||
            !std::equal(p.begin(), p.end() - 1, paths.front().begin()))
            return false;
    }
    std::size_t first = 0;
    std::vector<RecipeStep>* parent = FindStepParent(&r.steps, paths.front(), &first);
    if (!parent) return false;
    const std::size_t n    = paths.size();
    const std::size_t last = first + (paths.back().back() - paths.front().back());
    const bool contiguous  = last - first + 1 == n;

    bool ok = false;
    switch (m) {
    case StepMove::Up:   ok = first > 0; break;
    case StepMove::Down: ok = last + 1 < parent->size(); break;
    case StepMove::In: {
        const RecipeStep* prev = first > 0 ? &(*parent)[first - 1] : nullptr;
        ok = contiguous && prev && IsStructuralStep(prev->type) &&
             prev->type != "stop_recipe";
        break;
    }
    case StepMove::Out:  ok = contiguous && depth >= 2; break;
    }
    if (!ok || !apply) return ok;

    // Which of the rows is the anchor, so it stays the anchor afterwards.
    std::size_t anchorK = 0;
    for (std::size_t k = 0; k < n; ++k)
        if (paths[k] == edStepSel_) anchorK = k;

    std::vector<std::vector<std::size_t>> moved = paths;
    if (m == StepMove::Up) {
        for (std::size_t k = 0; k < n; ++k) {   // top first: each swaps past its
            const std::size_t i = first + (paths[k].back() - paths.front().back());
            std::swap((*parent)[i - 1], (*parent)[i]);   // unselected neighbour
            moved[k].back() -= 1;   // else-marker offset survives the -1
        }
    } else if (m == StepMove::Down) {
        for (std::size_t k = n; k-- > 0;) {
            const std::size_t i = first + (paths[k].back() - paths.front().back());
            std::swap((*parent)[i], (*parent)[i + 1]);
            moved[k].back() += 1;
        }
    } else if (m == StepMove::In) {
        // The target reference stays valid across the erase: it sits before
        // the erased range.
        RecipeStep& tgt = (*parent)[first - 1];
        const std::size_t base = tgt.children.size();
        for (std::size_t k = 0; k < n; ++k)
            tgt.children.push_back(std::move((*parent)[first + k]));
        parent->erase(parent->begin() + static_cast<std::ptrdiff_t>(first),
                      parent->begin() + static_cast<std::ptrdiff_t>(first + n));
        std::vector<std::size_t> cont = paths.front();
        cont.back() -= 1;   // the container's own path
        for (std::size_t k = 0; k < n; ++k) {
            moved[k] = cont;
            moved[k].push_back(base + k);
        }
    } else {   // Out
        std::vector<RecipeStep> block;
        for (std::size_t k = 0; k < n; ++k) block.push_back(std::move((*parent)[first + k]));
        parent->erase(parent->begin() + static_cast<std::ptrdiff_t>(first),
                      parent->begin() + static_cast<std::ptrdiff_t>(first + n));
        // The container's path; erasing inside it never moves the container.
        const std::vector<std::size_t> cont(paths.front().begin(), paths.front().end() - 1);
        std::size_t pIdx = 0;
        std::vector<RecipeStep>* gp = FindStepParent(&r.steps, cont, &pIdx);
        if (!gp) return false;   // unreachable: depth >= 2 has a container
        gp->insert(gp->begin() + static_cast<std::ptrdiff_t>(pIdx) + 1,
                   std::make_move_iterator(block.begin()),
                   std::make_move_iterator(block.end()));
        for (std::size_t k = 0; k < n; ++k) {
            moved[k] = cont;
            moved[k].back() += 1 + k;   // siblings AFTER the container
        }
    }

    edStepSel_ = moved[anchorK];
    edStepMulti_.clear();
    for (std::size_t k = 0; k < n; ++k)
        if (k != anchorK) edStepMulti_.push_back(moved[k]);
    edScrollToSel_ = true;
    return true;
}

void App::ToggleSelectedStepsEnabled(Recipe& r)
{
    std::vector<RecipeStep*> rows;
    if (!edStepSel_.empty())
        if (RecipeStep* s = FindStepByPathMut(&r.steps, edStepSel_)) rows.push_back(s);
    for (const auto& p : edStepMulti_)
        if (RecipeStep* s = FindStepByPathMut(&r.steps, p)) rows.push_back(s);
    if (rows.empty()) return;
    const bool anyOn = std::any_of(rows.begin(), rows.end(),
                                   [](const RecipeStep* s) { return s->enabled; });
    for (RecipeStep* s : rows) s->enabled = !anyOn;
}

RecipeStep* App::EditorSelectedStep()
{
    if (recipeSel_ < 0 || recipeSel_ >= static_cast<int>(session_.Recipes().size()) ||
        edStepSel_.empty())
        return nullptr;
    return FindStepByPathMut(&session_.Recipes()[static_cast<std::size_t>(recipeSel_)].steps,
                             edStepSel_);
}

void App::OpenCommandHelper(const std::string& helper)
{
    if (helper == kDispenseHelper) showDispHelper_ = true;
    else if (helper == kRoiFilterViewHelper) showRoiViewHelper_ = true;
    else if (helper == kVisionDetectHelper) showVisionDetHelper_ = true;
    else FD_WARN("ui", "no helper window named '%s'", helper.c_str());
}

// Plain click: this row alone. Ctrl: toggle it in the multi set (the anchor
// hands over to the first extra row if it is the one toggled off). Shift:
// deferred to the end of the draw, where the visible rows are all known.
void App::ClickStepRow(const std::vector<std::size_t>& path)
{
    const ImGuiIO& io = ImGui::GetIO();
    if (io.KeyShift && !edStepSel_.empty()) {
        edShiftTo_      = path;
        edShiftPending_ = true;
    } else if (io.KeyCtrl && !edStepSel_.empty()) {
        if (path == edStepSel_) {
            if (!edStepMulti_.empty()) {
                edStepSel_ = edStepMulti_.front();
                edStepMulti_.erase(edStepMulti_.begin());
            }
            return;   // sole selected row: a Ctrl-click leaves it selected
        }
        const auto it = std::find(edStepMulti_.begin(), edStepMulti_.end(), path);
        if (it == edStepMulti_.end()) edStepMulti_.push_back(path);
        else                          edStepMulti_.erase(it);
    } else {
        edStepSel_ = path;
        edStepMulti_.clear();
    }
}

// Lexicographic order on the numeric path IS tree order: a container sorts
// before its children, and the else-branch offset puts an else row after
// every then row. A descendant of a kept row is dropped — the container's
// subtree already carries it.
std::vector<std::vector<std::size_t>> App::SelectedStepPaths() const
{
    std::vector<std::vector<std::size_t>> all;
    if (!edStepSel_.empty()) all.push_back(edStepSel_);
    all.insert(all.end(), edStepMulti_.begin(), edStepMulti_.end());
    std::sort(all.begin(), all.end());
    all.erase(std::unique(all.begin(), all.end()), all.end());
    std::vector<std::vector<std::size_t>> kept;
    for (const auto& p : all) {
        bool covered = false;
        for (const auto& k : kept) {
            if (k.size() < p.size() && std::equal(k.begin(), k.end(), p.begin())) {
                covered = true;
                break;
            }
        }
        if (!covered) kept.push_back(p);
    }
    return kept;
}

// The palette's one insert rule, for a batch: after the anchor as siblings,
// or appended to its children / else branch. What went in becomes the
// selection — first row the anchor, the rest in the multi set — so a paste
// reads back as exactly the rows it added.
void App::InsertStepsAtSelection(Recipe& r, std::vector<RecipeStep> steps)
{
    if (steps.empty()) return;
    const std::size_t n = steps.size();
    std::vector<std::vector<std::size_t>> added;
    if (edAddMode_ == 1) {          // children of the selected structural step
        RecipeStep* p = FindStepByPathMut(&r.steps, edStepSel_);
        if (!p) return;
        const std::size_t base = p->children.size();
        for (RecipeStep& s : steps) p->children.push_back(std::move(s));
        for (std::size_t k = 0; k < n; ++k) {
            added.push_back(edStepSel_);
            added.back().push_back(base + k);
        }
    } else if (edAddMode_ == 2) {   // else-branch of the selected if
        RecipeStep* p = FindStepByPathMut(&r.steps, edStepSel_);
        if (!p) return;
        const std::size_t base = p->elseChildren.size();
        for (RecipeStep& s : steps) p->elseChildren.push_back(std::move(s));
        for (std::size_t k = 0; k < n; ++k) {
            added.push_back(edStepSel_);
            added.back().push_back(kElsePathBase + base + k);
        }
    } else if (!edStepSel_.empty()) {   // siblings after the anchor
        std::size_t i = 0;
        std::vector<RecipeStep>* pl = FindStepParent(&r.steps, edStepSel_, &i);
        if (!pl) return;
        pl->insert(pl->begin() + static_cast<std::ptrdiff_t>(i) + 1,
                   std::make_move_iterator(steps.begin()),
                   std::make_move_iterator(steps.end()));
        for (std::size_t k = 0; k < n; ++k) {
            added.push_back(edStepSel_);
            added.back().back() += 1 + k;
        }
    } else {                        // nothing selected: append at root
        const std::size_t base = r.steps.size();
        for (RecipeStep& s : steps) r.steps.push_back(std::move(s));
        for (std::size_t k = 0; k < n; ++k) added.push_back({base + k});
    }
    edStepSel_ = added.front();
    edStepMulti_.assign(added.begin() + 1, added.end());
    edScrollToSel_ = true;
}

void App::CopySelectedSteps(const Recipe& r)
{
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& p : SelectedStepPaths()) {
        if (const RecipeStep* s = FindStepByPath(&r.steps, p)) arr.push_back(StepToJson(*s));
    }
    if (arr.empty()) return;
    const std::size_t n = arr.size();
    nlohmann::json j;
    j["steps"] = std::move(arr);
    ImGui::SetClipboardText(j.dump(2).c_str());
    FD_INFO("recipe", "copied %zu step(s) to clipboard", n);
}

// Accepts the shape Copy writes ({"steps":[...]}), which is also a whole
// recipe's shape (so a recipe copied from the list pastes as its steps), a bare
// array of steps, or a single step object. Anything without a `type` is not a
// step and is skipped rather than pasted as an empty row.
void App::PasteSteps(Recipe& r)
{
    const char* clip = ImGui::GetClipboardText();
    nlohmann::json j = clip ? nlohmann::json::parse(clip, nullptr, false) : nlohmann::json();
    nlohmann::json arr = nlohmann::json::array();
    if (j.is_array()) arr = j;
    else if (j.is_object() && j.contains("steps") && j["steps"].is_array()) arr = j["steps"];
    else if (j.is_object() && j.contains("type")) arr.push_back(j);
    std::vector<RecipeStep> steps;
    for (const auto& sj : arr) {
        if (!sj.is_object() || !sj.contains("type")) continue;
        RecipeStep s = StepFromJson(sj);
        if (!s.type.empty()) steps.push_back(std::move(s));
    }
    if (steps.empty()) {
        FD_WARN("recipe", "paste: clipboard has no step JSON");
        return;
    }
    const std::size_t n = steps.size();
    InsertStepsAtSelection(r, std::move(steps));
    FD_INFO("recipe", "pasted %zu step(s) from clipboard", n);
}

// Last in tree order first: erasing a later row never shifts an earlier one,
// and SelectedStepPaths holds no ancestor of another.
std::size_t App::DeleteSelectedSteps(Recipe& r)
{
    const std::vector<std::vector<std::size_t>> paths = SelectedStepPaths();
    std::size_t gone = 0;
    for (auto it = paths.rbegin(); it != paths.rend(); ++it) {
        std::size_t idx = 0;
        if (std::vector<RecipeStep>* parent = FindStepParent(&r.steps, *it, &idx)) {
            parent->erase(parent->begin() + static_cast<std::ptrdiff_t>(idx));
            ++gone;
        }
    }
    ClearStepSel();
    return gone;
}

// Searchable add-step palette — its own scrolling column (the command list
// outgrew a popup). Insert target: after the selection, into a selected
// structural step, or a selected if-step's else branch.
void App::DrawRecipePalette(Recipe& r, bool canEdit)
{
    ImGui::BeginDisabled(!canEdit);
    // The clear button sits on the field's line; clicking it takes focus off
    // the InputText, so emptying the buffer is not overwritten by its edit state.
    const float clearW = ImGui::GetFrameHeight();
    ImGui::SetNextItemWidth(-(clearW + ImGui::GetStyle().ItemInnerSpacing.x));
    ImGui::InputTextWithHint("##palSearch", "search...", edSearchBuf_,
                             sizeof(edSearchBuf_));
    ImGui::SameLine(0.0f, ImGui::GetStyle().ItemInnerSpacing.x);
    ImGui::BeginDisabled(edSearchBuf_[0] == '\0');
    if (ImGui::Button("X##palSearchClear", ImVec2(clearW, 0.0f))) edSearchBuf_[0] = '\0';
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("Clear search");

    const RecipeStep* sel =
        edStepSel_.empty() ? nullptr : FindStepByPath(&r.steps, edStepSel_);
    const bool canChild = sel && IsStructuralStep(sel->type) && sel->type != "stop_recipe";
    const bool canElse  = sel && sel->type == "if";
    if (!canChild && edAddMode_ == 1) edAddMode_ = 0;
    if (!canElse && edAddMode_ == 2) edAddMode_ = 0;
    // Into a parallel block the palette offers only what can run there: the
    // movers that declared parallelBy, and no structure. Validation would
    // refuse anything else anyway; this just stops it being picked.
    const bool intoParallel = edAddMode_ == 1 && sel && sel->type == "parallel";
    const auto offered = [&](const CommandSpec* c) {
        return !intoParallel || !c->parallelBy.empty();
    };
    if (ImGui::RadioButton("after", edAddMode_ == 0)) edAddMode_ = 0;
    ImGui::SameLine();
    ImGui::BeginDisabled(!canChild);
    if (ImGui::RadioButton("into", edAddMode_ == 1)) edAddMode_ = 1;
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(!canElse);
    if (ImGui::RadioButton("else", edAddMode_ == 2)) edAddMode_ = 2;
    ImGui::EndDisabled();
    ImGui::Separator();

    // Same target rule as Paste (InsertStepsAtSelection), one step at a time.
    const auto insert = [this, &r](const char* type) {
        std::vector<RecipeStep> one;
        one.push_back(MakeStep(type, orch_.registry));
        InsertStepsAtSelection(r, std::move(one));
    };

    // The command list over the Context keys panel, traded by a draggable bar.
    // Clamped every frame: a height saved on a tall monitor must not push the
    // list off a short one.
    constexpr float kKeysSplitH = 6.0f;
    constexpr float kMinListH   = 80.0f;
    constexpr float kMinKeysH   = 60.0f;
    const float palColH = ImGui::GetContentRegionAvail().y;
    if (edKeysH_ < kMinKeysH) edKeysH_ = kMinKeysH;
    if (edKeysH_ > palColH - kMinListH - kKeysSplitH)
        edKeysH_ = std::max(kMinKeysH, palColH - kMinListH - kKeysSplitH);
    const float listH = std::max(40.0f, palColH - edKeysH_ - kKeysSplitH);

    ImGui::BeginChild("##palList", ImVec2(0.0f, listH));   // scrolls independently of the tree
    const bool searching = edSearchBuf_[0] != '\0';

    // Insert on DOUBLE-click only — a stray single click must not add steps
    // (same convention as the product list's double-click-to-load).
    //
    // The row is an EMPTY-labelled Selectable with the icon and the name laid
    // over it: an icon cannot go inside a Selectable's label, and the whole row
    // has to stay the double-click target. AllowOverlap so the overlaid text
    // does not steal the row's hover (the tooltip hangs off it).
    const auto drawEntry = [&](const char* name, const char* desc) {
        char id[96];
        std::snprintf(id, sizeof(id), "##%s", name);
        const float x0 = ImGui::GetCursorPosX();
        if (ImGui::Selectable(id, false, ImGuiSelectableFlags_AllowDoubleClick |
                                             ImGuiSelectableFlags_AllowOverlap) &&
            ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
            insert(name);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s\n(double-click to insert)", desc);
        // Back onto the row just drawn, via SameLine so the LINE STAYS OPEN and
        // the last piece closes it normally. Rewinding with SetCursorScreenPos
        // instead leaves ImGui holding a hand-set cursor past the content
        // extents, and the final row of the child trips its
        // "SetCursorPos used to extend parent boundaries" assert.
        ImGui::SameLine(0.0f, 0.0f);
        ImGui::SetCursorPosX(x0);
        DrawStepIconInline(StepIcon(name));
        ImGui::TextUnformatted(name);
    };
    // One collapsible node per category (open by default; collapse state
    // persists for the session). While searching, matching categories are
    // forced open so results are always visible.
    const auto beginCat = [&](const char* cat) {
        if (searching) ImGui::SetNextItemOpen(true);
        return ImGui::TreeNodeEx(cat, ImGuiTreeNodeFlags_DefaultOpen |
                                          ImGuiTreeNodeFlags_SpanAvailWidth);
    };

    if (!intoParallel) {   // Structure (engine-native step types)
        const bool catMatch = PaletteMatch("Structure", edSearchBuf_);
        bool any = catMatch;
        for (const StructuralStepInfo& t : kStructuralSteps) {
            if (any) break;
            any = PaletteMatch(t.type, edSearchBuf_);
        }
        if (any && beginCat("Structure")) {
            for (const StructuralStepInfo& t : kStructuralSteps) {
                if (catMatch || PaletteMatch(t.type, edSearchBuf_))
                    drawEntry(t.type, t.description);
            }
            ImGui::TreePop();
        }
    }

    // Registry commands, grouped by category (List() is category-ordered).
    const std::vector<const CommandSpec*> cmds = orch_.registry.List();
    for (std::size_t i = 0; i < cmds.size();) {
        const std::string& cat = cmds[i]->category;
        std::size_t end = i;
        while (end < cmds.size() && cmds[end]->category == cat) ++end;
        const bool catMatch = PaletteMatch(cat.c_str(), edSearchBuf_);
        bool any = false;
        for (std::size_t k = i; k < end && !any; ++k)
            any = offered(cmds[k]) && (catMatch || PaletteMatch(cmds[k]->name, edSearchBuf_));
        if (any && beginCat(cat.c_str())) {
            for (std::size_t k = i; k < end; ++k) {
                if (offered(cmds[k]) &&
                    (catMatch || PaletteMatch(cmds[k]->name, edSearchBuf_)))
                    drawEntry(cmds[k]->name.c_str(), cmds[k]->description.c_str());
            }
            ImGui::TreePop();
        }
        i = end;
    }
    ImGui::EndChild();
    ImGui::EndDisabled();

    // The keys are a read-out, live while a run is too - not under canEdit.
    if (Splitter("##palkeysplit", false, kKeysSplitH, ImGui::GetContentRegionAvail().x)) {
        edKeysH_ -= ImGui::GetIO().MouseDelta.y;
        edKeysSplitting_ = true;
    } else if (edKeysSplitting_) {
        edKeysSplitting_ = false;
        SaveUiSettings();
    }
    ImGui::BeginChild("##palKeys", ImVec2(0.0f, 0.0f));
    DrawRecipeCtxKeys(r);
    ImGui::EndChild();
}

// The Context keys panel, three parts:
//   * OBJECT RESULTS this recipe's steps declare - the live store's names,
//     with their device and axes. A name more than one step in the library
//     produces is flagged: the last one to run wins, which may be intended (a
//     re-detect) or a collision.
//   * CTX KEYS they declare - values for this recipe run only. Keys from steps
//     at or after the selected one are dimmed: in run order they do not exist
//     yet when it runs. A click copies {key} for a text field.
//   * LIVE - what the store holds right now (Workflow::ObjectResults).
// Only DECLARED outputs are listed: a command that writes ctx without
// declaring it is simply not offered.
void App::DrawRecipeCtxKeys(const Recipe& r)
{
    const std::vector<StepOutputs> all = CollectStepOutputs(r.steps, orch_.registry);
    std::set<std::vector<std::size_t>> readable;
    if (!edStepSel_.empty())
        for (const StepOutputs& so : CollectStepOutputs(r.steps, orch_.registry, &edStepSel_))
            readable.insert(so.path);
    const auto dimmed = [&](const StepOutputs& so) {
        return !so.enabled || (!edStepSel_.empty() && !readable.count(so.path));
    };

    // How many steps in the whole library produce each result name.
    std::map<std::string, int> producers;
    for (const Recipe& rr : session_.Recipes())
        for (const StepOutputs& so : CollectStepOutputs(rr.steps, orch_.registry))
            for (const ResultOutput& ro : so.outs.results) ++producers[ro.name];

    const ImVec4 kLoc(0.45f, 0.85f, 0.95f, 1.0f);
    const ImVec4 kWarnC(0.98f, 0.72f, 0.32f, 1.0f);

    // ---- Object results ------------------------------------------------------
    ImGui::SeparatorText("Object results");
    bool anyRes = false;
    for (const StepOutputs& so : all) {
        if (so.outs.results.empty()) continue;
        anyRes = true;
        const bool dim = dimmed(so);
        if (dim) ImGui::PushStyleVar(ImGuiStyleVar_Alpha, ImGui::GetStyle().Alpha * 0.45f);
        const std::string where = StepPathLabel(so.path);
        ImGui::PushID(("r" + where).c_str());
        for (const ResultOutput& ro : so.outs.results) {
            ImGui::TextColored(kLoc, "%s", ro.name.c_str());
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%s\nlive in the program's result store - any later recipe\n"
                                  "can move to it (move_to_result)", ro.help.c_str());
            ImGui::SameLine();
            ImGui::TextDisabled("%s  %s  - step %s%s", ro.axes.c_str(), ro.device.c_str(),
                                where.c_str(), so.enabled ? "" : " (disabled)");
            const int n = producers[ro.name];
            if (n > 1)
                ImGui::TextColored(kWarnC, "  also produced by %d other step(s) - the last "
                                           "to run wins", n - 1);
        }
        ImGui::PopID();
        if (dim) ImGui::PopStyleVar();
    }
    if (!anyRes) ImGui::TextDisabled("No step here produces an object result.");

    // ---- Context keys ----------------------------------------------------------
    ImGui::SeparatorText("Context keys (this run)");
    bool anyKey = false;
    for (const StepOutputs& so : all) {
        if (so.outs.keys.empty()) continue;
        anyKey = true;
        const bool dim = dimmed(so);
        if (dim) ImGui::PushStyleVar(ImGuiStyleVar_Alpha, ImGui::GetStyle().Alpha * 0.45f);
        const std::string label = StepPathLabel(so.path);
        ImGui::PushID(("k" + label).c_str());
        ImGui::TextDisabled("%s  %s%s%s%s", label.c_str(), so.type.c_str(),
                            so.nickname.empty() ? "" : "  ", so.nickname.c_str(),
                            so.enabled ? "" : "  (disabled)");
        for (const CtxOutput& o : so.outs.keys) {
            ImGui::Indent(10.0f);
            if (ImGui::Selectable(o.key.c_str())) {
                const std::string ref = "{" + o.key + "}";
                ImGui::SetClipboardText(ref.c_str());
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%s\n%s\n\nclick: copy {%s} (for a text field)",
                                  o.help.c_str(), o.kind.c_str(), o.key.c_str());
            ImGui::SameLine();
            ImGui::TextDisabled("%s", o.kind.c_str());
            ImGui::Unindent(10.0f);
        }
        ImGui::PopID();
        if (dim) ImGui::PopStyleVar();
    }
    if (!anyKey) ImGui::TextDisabled("No step here declares a ctx key.");

    // ---- Live --------------------------------------------------------------------
    ImGui::SeparatorText("Live results (now)");
    const std::vector<ObjectResult> live = workflow_.ObjectResults();
    if (live.empty())
        ImGui::TextDisabled("None - cleared at program start, DUT open and product load.");
    for (const ObjectResult& lr : live) {
        char buf[160] = "";
        int  n = 0;
        const auto room = [&] { return sizeof(buf) - static_cast<std::size_t>(n); };
        if (lr.hasX) n += std::snprintf(buf + n, room(), " X %.4f", lr.x);
        if (lr.hasY) n += std::snprintf(buf + n, room(), " Y %.4f", lr.y);
        if (lr.hasP) n += std::snprintf(buf + n, room(), " P %+.3f", lr.p);
        if (lr.manual) std::snprintf(buf + n, room(), "  (manual)");
        ImGui::TextColored(kLoc, "%s", lr.name.c_str());
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s  -  model %s, score %.3f\nmeasured %s",
                              lr.device.c_str(), lr.model.c_str(), lr.score, lr.at.c_str());
        ImGui::SameLine();
        ImGui::TextDisabled("%s", buf);
    }
}

// Top strip: Run/Stop/Save + state + executing step + progress (the
// validation-issues list is a separate band at the bottom of the page).
// Runs the recipe selected in the left panel through the engine
// (positions/maps copied at Start, so mid-run edits elsewhere in the UI
// can't disturb the run).
void App::DrawRecipeRunStrip(float height)
{
    const RecipeEngine::Status st = orch_.recipe.GetStatus();
    const bool running = orch_.recipe.Running();
    // The strip shares ONE engine with the Run page's program runner, so while
    // a program is running these controls are pointed at somebody else's run.
    // Step and Next would pause a program mid-recipe with no owner on screen to
    // release it - exactly how "I only changed page" ends as a failed
    // execution. Stop stays live (the operator must be able to stop the machine
    // from wherever they are) but it stops the PROGRAM, not one recipe out of
    // its queue.
    const bool progRun = orch_.programs.Active();
    ImGui::BeginChild("edRunStrip", ImVec2(0.0f, height), ImGuiChildFlags_Borders);

    // One row: state on the left, the run controls right-aligned. Errors get
    // their own line below so a long message never collides with the buttons.
    // Wider than the old 90 px: Run / Stop / Save carry an icon beside the
    // label now, and a fixed width that fitted the text alone would clip it.
    const ImGuiStyle& style = ImGui::GetStyle();
    const float btnW  = 110.0f;
    const float chkW  = ImGui::GetFrameHeight() + style.ItemInnerSpacing.x +
                        ImGui::CalcTextSize("Step").x;
    // The loop count before Run: a number with its -/+ buttons.
    const float loopW = ImGui::CalcTextSize("000").x + style.FramePadding.x * 2.0f +
                        (ImGui::GetFrameHeight() + style.ItemInnerSpacing.x) * 2.0f;
    // Step / loop / Run / Run Step / Run From / Next / Pause / Stop / Save.
    const float ctrlW = btnW * 7.0f + chkW + loopW + style.ItemSpacing.x * 8.0f;
    const float rightEdge =
        ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x;

    ImGui::AlignTextToFramePadding();
    ImGui::Text("State: %s", RecipeEngine::StateName(st.state));
    {
        const DutSession::Info di = DutSession::Instance().GetInfo();
        ImGui::SameLine();
        ImGui::TextDisabled("| DUT: %s", di.open ? di.serial.c_str() : "none");
    }
    if (!st.currentStep.empty()) {
        ImGui::SameLine();
        ImGui::TextDisabled("| %s", st.currentStep.c_str());
    }
    if (st.stepPaused) {
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.16f, 1.0f),
                           st.paused && !st.stepMode ? "| PAUSED - next: %s"
                                                     : "| paused - next: %s",
                           st.nextStep.c_str());
    } else if (st.paused && running) {
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.16f, 1.0f),
                           "| pausing - after this step");
    }
    if (progRun) {
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.16f, 1.0f),
                           "| program run - drive it from the Run page (F1)");
    }
    if (edLoopTotal_ > 0) {
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(0.55f, 0.80f, 1.0f, 1.0f), "| loop %d/%d",
                           (std::min)(edLoopDone_ + 1, edLoopTotal_), edLoopTotal_);
    }
    // Teach mode is a Run-page toggle, but it applies to Run here too: say so
    // where the button is, or "Run" quietly does something else.
    if (teachMode_ || st.teach) {
        ImGui::SameLine();
        ImGui::TextColored(kTeachOrange, running && st.teach ? "| TEACH RUN" : "| TEACH");
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Teach mode is on (Run page): Run executes only the moves to\n"
                              "saved positions and prompts to Save each one.");
    }

    // Which model Run / Run Step / Run From move by: the header's ACTIVE
    // variant, shown here and changed only there.
    if (!posVariant_.empty()) {
        ImGui::SameLine();
        ImGui::TextColored(kVariantViolet, "| VARIANT %s", posVariant_.c_str());
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Run uses the active variant's values (set in the header): a\n"
                              "position or PSU value taught for it, else the base.");
    }

    ImGui::SameLine(rightEdge - ctrlW);
    // Step mode: Run starts paused at the selected step; Next executes one
    // leaf at a time. Toggling while a run is active pauses/resumes it live.
    ImGui::BeginDisabled(progRun);
    if (ImGui::Checkbox("Step", &edStepMode_) && running)
        orch_.recipe.SetStepMode(edStepMode_);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip(progRun
                              ? "A program run owns the engine (Run page, F1)"
                              : "Step mode: Run pauses at the selected step (or the\n"
                                "first step); Next executes one step at a time.\n"
                                "Uncheck to free-run from here; Stop exits.");
    ImGui::SameLine();
    const bool canRun = !orch_.Busy() && recipeSel_ >= 0 &&
                        recipeSel_ < static_cast<int>(session_.Recipes().size());
    // Loop count for Run (only): 1 = a single run. Locked while anything
    // runs; a teach run never loops (it saves positions, once).
    ImGui::BeginDisabled(orch_.Busy() || teachMode_);
    ImGui::SetNextItemWidth(loopW);
    if (ImGui::InputInt("##edLoop", &edLoopCount_, 1, 10))
        edLoopCount_ = std::clamp(edLoopCount_, 1, kEdLoopMax);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip(teachMode_ ? "Loop: a teach run is never repeated"
                                     : "Loop: Run runs the whole recipe this many times, one\n"
                                       "after another (1 = once). A failure or Stop ends the\n"
                                       "loop. Run Step and Run From always run once.");
    ImGui::SameLine();
    ImGui::BeginDisabled(!canRun);
    const std::string runLbl = edLoopCount_ > 1 && !teachMode_
                                   ? "Run x" + std::to_string(edLoopCount_)
                                   : std::string("Run");
    if (IconButton(UiIcon("run_execute"), runLbl.c_str(), ImVec2(btnW, 0.0f))) {
        const Recipe& r = session_.Recipes()[recipeSel_];
        recipeStartErr_.clear();
        if (StartEditorRun(r, &recipeStartErr_)) {
            edLoopTotal_ = teachMode_ ? 0 : (edLoopCount_ > 1 ? edLoopCount_ : 0);
            edLoopDone_  = 0;
            edLoopUid_   = r.uid;
            if (edLoopTotal_ > 0)
                FD_INFO("recipe", "'%s': loop of %d runs - run 1", r.name.c_str(), edLoopTotal_);
        } else {
            edLoopTotal_ = 0;
            FD_WARN("recipe", "start rejected: %s", recipeStartErr_.c_str());
        }
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    // Run ONLY the selected rows (children included), as a throwaway recipe
    // through the same engine — same validation, stop, and progress. Rows run
    // in tree order (a path's lexicographic order IS tree order, then before
    // else); a row under another selected row is already inside it and runs
    // once. One row runs even when disabled - that is how it gets tested - but
    // in a multi-row selection a disabled row is skipped: a range dragged
    // across an [off] step must not fire what was turned off.
    std::vector<std::vector<std::size_t>> runPaths;
    if (canRun && !edStepSel_.empty()) {
        runPaths.push_back(edStepSel_);
        runPaths.insert(runPaths.end(), edStepMulti_.begin(), edStepMulti_.end());
        std::sort(runPaths.begin(), runPaths.end());
        runPaths.erase(std::unique(runPaths.begin(), runPaths.end()), runPaths.end());
        std::vector<std::vector<std::size_t>> top;
        for (const auto& p : runPaths) {
            if (!top.empty() && p.size() > top.back().size() &&
                std::equal(top.back().begin(), top.back().end(), p.begin()))
                continue;   // inside the previous selected row
            top.push_back(p);
        }
        runPaths = std::move(top);
    }
    const auto& lib = session_.Recipes();
    std::vector<const RecipeStep*> runSteps;
    for (const auto& p : runPaths) {
        const RecipeStep* s = FindStepByPath(&lib[recipeSel_].steps, p);
        if (!s) continue;
        if (runPaths.size() > 1 && !s->enabled) continue;
        runSteps.push_back(s);
    }
    const std::size_t skipped = runPaths.size() - runSteps.size();
    ImGui::BeginDisabled(runSteps.empty());
    if (ImGui::Button("Run Step", ImVec2(btnW, 0.0f)) && !runSteps.empty()) {
        Recipe one;
        one.uid = "step-run";
        if (runSteps.size() == 1)
            one.name = "step: " + (runSteps.front()->nickname.empty()
                                       ? AutoNickname(*runSteps.front())
                                       : runSteps.front()->nickname);
        else
            one.name = "steps: " + std::to_string(runSteps.size()) + " rows";
        for (const RecipeStep* s : runSteps) one.steps.push_back(*s);
        if (runPaths.size() == 1)
            one.steps.front().enabled = true;   // a disabled row can still be tested
        // Full Env, not just these steps: sub_recipe references still resolve.
        RecipeEngine::Env env = session_.MakeRecipeEnv(posVariant_);
        recipeStartErr_.clear();
        if (!orch_.recipe.Start(one, std::move(env), &recipeStartErr_, RecipeStartOpts()))
            FD_WARN("recipe", "step run rejected: %s", recipeStartErr_.c_str());
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
        std::string tip = runPaths.size() > 1
            ? "Run the " + std::to_string(runSteps.size()) +
                  " selected steps, top to bottom (children included)"
            : std::string("Run only the selected step (its children included)");
        if (skipped > 0)
            tip += "\n" + std::to_string(skipped) + " disabled step(s) in the selection "
                   "are skipped";
        if (teachMode_)
            tip += "\nTeach mode: a step that is not a move to a saved\n"
                   "position does nothing.";
        ImGui::SetTooltip("%s", tip.c_str());
    }
    ImGui::SameLine();
    // Run the WHOLE recipe from the selected step down: the engine's own
    // skip-until (StartOpts::startPath, the one Step mode already uses), so
    // validation, the on-fail recipe, progress and Stop are a normal run's.
    // Every step before the selection is skipped (counted, not executed); a
    // group / loop holding it is entered at that step and its later steps
    // follow, then everything below; a parallel block holding it runs whole.
    // With Step ticked it pauses before each step, as Run does.
    ImGui::BeginDisabled(!canRun || edStepSel_.empty());
    if (ImGui::Button("Run From", ImVec2(btnW, 0.0f))) {
        RecipeEngine::Env env = session_.MakeRecipeEnv(posVariant_);
        RecipeEngine::StartOpts opts = RecipeStartOpts();   // carries teach
        opts.stepMode  = edStepMode_;
        opts.startPath = edStepSel_;
        recipeStartErr_.clear();
        const Recipe& r = session_.Recipes()[recipeSel_];
        FD_INFO("recipe", "'%s': run from step %s", r.name.c_str(),
                StepPathLabel(edStepSel_).c_str());
        if (!orch_.recipe.Start(r, std::move(env), &recipeStartErr_, std::move(opts)))
            FD_WARN("recipe", "run-from rejected: %s", recipeStartErr_.c_str());
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", edStepSel_.empty()
            ? "Select a step to run the recipe from it"
            : "Run the recipe from the selected step to the end: everything above is\n"
              "skipped, the rest of its group and every step below it run.\n"
              "Disabled steps stay skipped. Values earlier steps would have\n"
              "written into ctx are missing - a step that needs one fails.");
    ImGui::SameLine();
    ImGui::BeginDisabled(!st.stepPaused || progRun);
    if (ImGui::Button("Next", ImVec2(btnW, 0.0f))) orch_.recipe.StepAdvance();
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Execute the paused step, then pause again");
    ImGui::SameLine();
    DrawPauseButton(ImVec2(btnW, 0.0f));
    ImGui::SameLine();
    ImGui::BeginDisabled(!running && !progRun);
    if (IconButton(UiIcon("Stop"), "Stop", ImVec2(btnW, 0.0f))) {
        // Stopping ONE recipe out of a program's queue leaves the runner free
        // to start the next one against a machine the operator meant to halt.
        if (progRun) orch_.programs.Stop();
        else         orch_.recipe.RequestStop();
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(orch_.Busy());
    if (IconButton(UiIcon("Save"), session_.RecipesDirty() ? "Save*" : "Save",
                   ImVec2(btnW, 0.0f)))
        session_.SaveRecipes();
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered() && session_.RecipesDirty())
        ImGui::SetTooltip("Unsaved changes");
    if (!recipeStartErr_.empty()) {
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.3f, 1.0f), "start rejected: %s",
                           recipeStartErr_.c_str());
    } else if (!st.error.empty() && st.state != RecipeEngine::State::Running) {
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.3f, 1.0f), "%s", st.error.c_str());
    }
    if (st.leafTotal > 0) {
        // Time-based once this recipe version has history, else steps
        // (docs/cycle-time-design.md); the overlay always counts steps.
        // Kept to the LEFT column, under the state line: it ends where the
        // controls start (the Step checkbox), never under the buttons.
        const std::string overlay = RecipeRunBarText(st.leafDone, st.leafTotal);
        const float barW = fmaxf(120.0f, rightEdge - ctrlW - style.ItemSpacing.x -
                                             ImGui::GetCursorPosX());
        ImGui::ProgressBar(RecipeRunBarFrac(st.leafDone, st.leafTotal), ImVec2(barW, 0.0f),
                           overlay.c_str());
        DrawRecipeTimeLine();
    }
    ImGui::EndChild();
}

// Run's one start - the button and every later run of its loop: the active
// variant's Env (MakeRecipeEnv, never hand-copied), teach carried, Step mode
// from the selection exactly as the button always did.
bool App::StartEditorRun(const Recipe& r, std::string* err)
{
    RecipeEngine::Env env = session_.MakeRecipeEnv(posVariant_);
    RecipeEngine::StartOpts opts = RecipeStartOpts();   // carries teach
    opts.stepMode = edStepMode_;
    if (edStepMode_) opts.startPath = edStepSel_;   // from the selection
    return orch_.recipe.Start(r, std::move(env), err, std::move(opts));
}

// The Run loop, from App::Update (after programs.Tick): when the engine is idle
// and the last run COMPLETED, start the next - the same recipe by uid, through
// StartEditorRun. A failure, a Stop, a program or script taking the machine,
// or the recipe gone ends the loop; nothing is retried.
void App::UpdateEditorLoop()
{
    if (edLoopTotal_ <= 0 || orch_.recipe.Running()) return;
    const RecipeEngine::Status st = orch_.recipe.GetStatus();
    const auto end = [&](const char* why) {
        FD_INFO("recipe", "loop ended after %d of %d run(s): %s", edLoopDone_, edLoopTotal_, why);
        edLoopTotal_ = 0;
    };
    if (st.state != RecipeEngine::State::Completed) {
        end(st.state == RecipeEngine::State::Stopped ? "stopped" : "the run failed");
        return;
    }
    ++edLoopDone_;
    if (edLoopDone_ >= edLoopTotal_) {
        FD_INFO("recipe", "loop of %d run(s) completed", edLoopTotal_);
        edLoopTotal_ = 0;
        return;
    }
    if (orch_.Busy()) { end("another run took the machine"); return; }
    const auto& lib = session_.Recipes();
    const auto it = std::find_if(lib.begin(), lib.end(),
                                 [&](const Recipe& r) { return r.uid == edLoopUid_; });
    if (it == lib.end()) { end("the recipe is gone"); return; }
    std::string err;
    if (!StartEditorRun(*it, &err)) {
        recipeStartErr_ = err;
        end(("next run rejected: " + err).c_str());
        return;
    }
    FD_INFO("recipe", "'%s': loop run %d of %d", it->name.c_str(), edLoopDone_ + 1, edLoopTotal_);
}

} // namespace firedog
