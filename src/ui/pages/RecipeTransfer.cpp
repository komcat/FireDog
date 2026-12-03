// RecipeTransfer.cpp : the Recipe Editor's Export / Import buttons and the
// import dialog (session/RecipeBundle.h, docs/recipe-transfer-design.md).
//
// Export writes the selected recipe - with every recipe it calls and what its
// steps refer to - as ONE .fdrecipe file in <data root>/recipe_transfer. Import
// lists that same folder: the file is carried there by hand (USB stick, share),
// because an OS file dialog would block the UI thread.
//
// The dialog only PLANS (PlanRecipeImport is pure); ProductSession::
// ApplyRecipeImport is the one writer, and it saves what it writes - which is
// why both buttons need a clean, idle document.
#include "App.h"

#include "imgui.h"

#include "core/Log.h"
#include "core/Paths.h"
#include "ui/Theme.h"   // kTeachOrange
#include "ui/Widgets.h"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <string>
#include <system_error>
#include <vector>

namespace firedog {

namespace {

const ImVec4 kMsgGood(0.45f, 0.90f, 0.45f, 1.0f);
const ImVec4 kMsgBad(1.00f, 0.40f, 0.30f, 1.0f);
const ImVec4 kMsgWarn(0.95f, 0.80f, 0.25f, 1.0f);

std::string TransferDir() { return DataPath("recipe_transfer"); }

PorRefs RefsOf(const ProductSession& s)
{
    return PorRefs{s.Positions(), s.Aligns(), s.VisionModels(), s.Grips(), s.Trays()};
}

} // namespace

void App::DrawRecipeTransferButtons(const char* id, bool withExport)
{
    const bool busy    = orch_.Busy();
    const bool dirty   = session_.RecipesDirty();
    const bool haveSel = recipeSel_ >= 0 && recipeSel_ < static_cast<int>(session_.Recipes().size());
    const char* blocked = busy ? "\n(not while a run is active)"
                               : dirty ? "\n(save or reload the recipes first)" : "";
    ImGui::PushID(id);
    if (withExport) {
        ImGui::BeginDisabled(busy || dirty || !haveSel);
        const std::string tip =
            std::string("Export this recipe to a file, to carry it to another machine.\n"
                        "Goes with it: the recipes it calls, its positions, alignments,\n"
                        "grip profiles, trays, detection models, scripts and pictures.") + blocked;
        if (IconToolButton(UiIcon("tb_export"), "recExport", "Exp", tip.c_str()))
            ExportSelectedRecipe();
        ImGui::EndDisabled();
        ImGui::SameLine();
    }
    ImGui::BeginDisabled(busy || dirty);
    const std::string tip =
        std::string("Import a recipe file exported on another machine.\n"
                    "Positions, camera views and detection models arrive NOT TAUGHT:\n"
                    "nothing drives to another machine's numbers.") + blocked;
    if (IconToolButton(UiIcon("tb_import"), "recImport", "Imp", tip.c_str())) edOpenImport_ = true;
    ImGui::EndDisabled();
    // The transfer folder itself, always at hand beside Export: where the files
    // go and where a file from another machine is dropped. It writes nothing,
    // so it stays live during a run and with unsaved edits; it leaves the
    // application, hence kRoleData like every other Explorer shortcut.
    if (withExport) {
        ImGui::SameLine();
        const bool may = CanUse(kRoleData);
        ImGui::BeginDisabled(!may);
        const std::string dirTip = "Open the recipe transfer folder in Explorer:\n" + TransferDir() +
                                   (may ? "" : "\n(Technician or above)");
        if (IconToolButton(UiIcon("tb_folder"), "recFolder", "Dir", dirTip.c_str()))
            OpenFolderInExplorer(TransferDir());
        ImGui::EndDisabled();
    }
    ImGui::PopID();
}

void App::DrawRecipeTransferMessage()
{
    if (edTransferMsg_.empty()) return;
    ImGui::PushStyleColor(ImGuiCol_Text, edTransferBad_ ? kMsgBad : kMsgGood);
    ImGui::TextWrapped("%s", edTransferMsg_.c_str());
    ImGui::PopStyleColor();
    if (CanUse(kRoleData)) {
        if (ImGui::SmallButton("Open folder##transfer")) OpenFolderInExplorer(TransferDir());
        ImGui::SameLine();
    }
    if (ImGui::SmallButton("Dismiss##transfer")) edTransferMsg_.clear();
}

void App::ExportSelectedRecipe()
{
    if (recipeSel_ < 0 || recipeSel_ >= static_cast<int>(session_.Recipes().size())) return;
    const Recipe& r = session_.Recipes()[static_cast<std::size_t>(recipeSel_)];
    const ProductSession& doc = session_;
    const RecipeBundleSource src{doc.Recipes(), RefsOf(doc), doc.VisionDir(), doc.ScriptsDirUsed(),
                                 doc.PromptImagesDir(), doc.Product().name, user_.id};
    std::vector<std::string> notes;
    const RecipeBundle b = BuildRecipeBundle(r, src, orch_.registry, &notes);
    const std::string path = TransferDir() + "/" + RecipeBundleFileName(r.name);
    std::string err;
    if (!SaveRecipeBundleFile(path, b, &err)) {
        edTransferMsg_ = "Export failed: " + err;
        edTransferBad_ = true;
        FD_WARN("recipe", "export of '%s' failed: %s", r.name.c_str(), err.c_str());
        return;
    }
    for (const std::string& n : notes) FD_WARN("recipe", "export '%s': %s", r.name.c_str(), n.c_str());
    std::size_t rows = 0;
    for (const auto& [dev, list] : b.positions) rows += list.size();
    char sum[256];
    std::snprintf(sum, sizeof(sum),
                  " (%zu recipe(s), %zu position(s), %zu alignment(s), %zu grip profile(s), "
                  "%zu tray(s), %zu detection model(s)%s)",
                  b.recipes.size(), rows, b.aligns.size(), b.grips.size(), b.trays.size(),
                  b.vision.size(), notes.empty() ? "" : " - see the log: not everything could be carried");
    edTransferMsg_ = "Exported '" + r.name + "' to " + path + sum;
    edTransferBad_ = false;
    FD_INFO("recipe", "%s", edTransferMsg_.c_str());
}

void App::RefreshRecipeImportFiles()
{
    namespace fs = std::filesystem;
    edImportFiles_.clear();
    std::error_code ec;
    for (const fs::directory_entry& e : fs::directory_iterator(TransferDir(), ec))
        if (e.is_regular_file(ec) && e.path().extension() == kRecipeBundleExt)
            edImportFiles_.push_back(e.path().filename().string());
    std::sort(edImportFiles_.begin(), edImportFiles_.end());
}

void App::LoadRecipeImportFile()
{
    edImportLoaded_ = false;
    edImportErr_.clear();
    edImportBundle_  = RecipeBundle{};
    edImportPlan_    = RecipeImportPlan{};
    edImportActions_.clear();
    if (edImportSel_ < 0 || edImportSel_ >= static_cast<int>(edImportFiles_.size())) return;
    const std::string path = TransferDir() + "/" + edImportFiles_[static_cast<std::size_t>(edImportSel_)];
    if (!LoadRecipeBundleFile(path, &edImportBundle_, &edImportErr_)) return;
    edImportActions_ = DefaultRecipeImportActions(edImportBundle_, session_.Recipes());
    edImportLoaded_  = true;
    ReplanRecipeImport();
}

void App::ReplanRecipeImport()
{
    if (!edImportLoaded_) return;
    const ProductSession& doc = session_;
    const RecipeImportTarget target{doc.Recipes(), RefsOf(doc), doc.PositionVariants(),
                                    doc.ScriptsDirUsed(), doc.PromptImagesDir()};
    edImportPlan_ = PlanRecipeImport(edImportBundle_, edImportActions_, target, orch_.registry);
}

void App::ApplyRecipeImportNow()
{
    if (!edImportLoaded_ || orch_.Busy() || session_.RecipesDirty()) return;
    ReplanRecipeImport();   // against the document as it is NOW, not as it was when picked
    const RecipeImportPlan& plan = edImportPlan_;
    if (plan.add.empty() && plan.replace.empty()) return;
    const std::string file = edImportFiles_[static_cast<std::size_t>(edImportSel_)];
    const std::string root = session_.ApplyRecipeImport(plan, "import " + file);
    // A new tray's cursor mirror, as at product load (the document and the
    // Workflow cursor are written together).
    for (const WaffleTray& t : plan.trays) workflow_.TraySeed(t.uid, t.usedCells);
    for (std::size_t i = 0; i < session_.Recipes().size(); ++i)
        if (session_.Recipes()[i].uid == root) recipeSel_ = static_cast<int>(i);
    ClearStepSel();

    const int toTeach = static_cast<int>(plan.placeholders.size() + plan.untaughtPoints.size() +
                                         plan.models.size());
    char sum[256];
    std::snprintf(sum, sizeof(sum),
                  "Imported %s: %zu recipe(s) added, %zu replaced. %d thing(s) to teach on this "
                  "machine (positions, camera views, detection models)%s",
                  file.c_str(), plan.add.size(), plan.replace.size(), toTeach,
                  plan.warnings.empty() ? "." : " - warnings are in the log.");
    edTransferMsg_ = sum;
    edTransferBad_ = false;
    for (const std::string& w : plan.warnings) FD_WARN("import", "%s", w.c_str());
    for (const PorPlaceholder& ph : plan.placeholders)
        FD_INFO("import", "to teach: position '%s' on %s", ph.name.c_str(), ph.device.c_str());
    for (const std::string& p : plan.untaughtPoints) FD_INFO("import", "to teach: %s", p.c_str());

    // The bundle holds every patch as bytes: let it go.
    edImportLoaded_ = false;
    edImportBundle_ = RecipeBundle{};
    edImportPlan_   = RecipeImportPlan{};
    edImportActions_.clear();
}

void App::DrawRecipeImportModal()
{
    if (edOpenImport_) {
        edOpenImport_ = false;
        RefreshRecipeImportFiles();
        edImportSel_ = -1;
        LoadRecipeImportFile();   // clears the last pick
        ImGui::OpenPopup("Import Recipe");
    }
    const ImGuiViewport* vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSize(ImVec2(1040.0f, 660.0f), ImGuiCond_Appearing);
    if (!ImGui::BeginPopupModal("Import Recipe", nullptr, ImGuiWindowFlags_NoSavedSettings)) return;
    // A run outranks this dialog: a modal would block the prompt windows.
    if (orch_.Busy()) {
        ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
        return;
    }

    const float footerH = ImGui::GetFrameHeightWithSpacing() + ImGui::GetStyle().ItemSpacing.y;
    const std::string dir = TransferDir();

    // ---- left: the files ----
    ImGui::BeginChild("impFiles", ImVec2(300.0f, -footerH), ImGuiChildFlags_Borders);
    ImGui::TextDisabled("Recipe files in");
    ImGui::TextWrapped("%s", dir.c_str());
    if (ImGui::SmallButton("Refresh")) {
        RefreshRecipeImportFiles();
        edImportSel_ = -1;
        LoadRecipeImportFile();
    }
    if (CanUse(kRoleData)) {
        ImGui::SameLine();
        if (ImGui::SmallButton("Open folder")) OpenFolderInExplorer(dir);
    }
    ImGui::Separator();
    if (edImportFiles_.empty())
        ImGui::TextWrapped("No %s file here. Copy the file exported on the other machine into "
                           "this folder, then Refresh.", kRecipeBundleExt);
    for (int i = 0; i < static_cast<int>(edImportFiles_.size()); ++i) {
        if (ImGui::Selectable(edImportFiles_[static_cast<std::size_t>(i)].c_str(), edImportSel_ == i) &&
            edImportSel_ != i) {
            edImportSel_ = i;
            LoadRecipeImportFile();
        }
    }
    ImGui::EndChild();
    ImGui::SameLine();

    // ---- right: what the import would do ----
    bool replan = false;
    ImGui::BeginChild("impPlan", ImVec2(0.0f, -footerH), ImGuiChildFlags_Borders);
    if (!edImportErr_.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, kMsgBad);
        ImGui::TextWrapped("%s", edImportErr_.c_str());
        ImGui::PopStyleColor();
    } else if (!edImportLoaded_) {
        ImGui::TextDisabled("Pick a file on the left.");
    } else {
        const RecipeBundle&     b    = edImportBundle_;
        const RecipeImportPlan& plan = edImportPlan_;
        ImGui::Text("From product '%s'", b.product.c_str());
        ImGui::SameLine();
        ImGui::TextDisabled("exported %s%s%s", b.exportedAt.c_str(),
                            b.exportedBy.empty() ? "" : " by ", b.exportedBy.c_str());

        ImGui::SeparatorText("Recipes");
        static const RecipeImportAction kActions[] = {RecipeImportAction::AddCopy,
                                                      RecipeImportAction::UseExisting,
                                                      RecipeImportAction::Replace};
        for (std::size_t i = 0; i < plan.rows.size(); ++i) {
            const RecipeImportRow& row = plan.rows[i];
            const bool isRoot = row.sourceUid == b.rootUid;
            ImGui::PushID(static_cast<int>(i));
            ImGui::AlignTextToFramePadding();
            ImGui::Text("%s%s", row.sourceName.c_str(), isRoot ? "" : "  (called)");
            ImGui::SameLine(320.0f);
            if (!row.needed) {
                ImGui::TextDisabled("not needed - only a recipe this machine already has calls it");
            } else if (!row.existsHere) {
                ImGui::TextDisabled("Add");
            } else {
                ImGui::SetNextItemWidth(220.0f);
                if (ImGui::BeginCombo("##act", RecipeImportActionName(row.action))) {
                    for (const RecipeImportAction a : kActions) {
                        // The file's own recipe is what is being imported: linking
                        // it to this machine's would import nothing.
                        const bool off = isRoot && a == RecipeImportAction::UseExisting;
                        const char* label = a == RecipeImportAction::AddCopy ? "Add as a copy"
                                                                             : RecipeImportActionName(a);
                        if (ImGui::Selectable(label, a == row.action,
                                              off ? ImGuiSelectableFlags_Disabled : 0) &&
                            a != row.action) {
                            edImportActions_[row.sourceUid] = a;
                            replan = true;
                        }
                    }
                    ImGui::EndCombo();
                }
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("This product already has a recipe named '%s'.\n"
                                      "Add as a copy: both are kept.\n"
                                      "Use this machine's: the file's version is not written.\n"
                                      "Replace: the file's version is written over it; steps that\n"
                                      "match the old ones keep the points and detection models\n"
                                      "taught on this machine.",
                                      row.sourceName.c_str());
            }
            if (row.needed && row.action != RecipeImportAction::UseExisting) {
                ImGui::SameLine();
                if (row.writtenName != row.sourceName)
                    ImGui::TextDisabled("as '%s' - %s", row.writtenName.c_str(), row.detail.c_str());
                else
                    ImGui::TextDisabled("%s", row.detail.c_str());
            }
            ImGui::PopID();
        }

        ImGui::SeparatorText("To teach on this machine");
        int hiddenPoses = 0;
        for (const PorPlaceholder& ph : plan.placeholders) {
            if (ph.name.rfind("algn_", 0) == 0 || ph.name.rfind("grip_", 0) == 0) { ++hiddenPoses; continue; }
            ImGui::PushStyleColor(ImGuiCol_Text, kTeachOrange);
            ImGui::BulletText("position '%s' on %s", ph.name.c_str(), ph.device.c_str());
            ImGui::PopStyleColor();
            if (ImGui::IsItemHovered() && !ph.uses.empty()) {
                std::string uses;
                for (const std::string& u : ph.uses) uses += (uses.empty() ? "" : "\n") + u;
                ImGui::SetTooltip("%s", uses.c_str());
            }
        }
        if (hiddenPoses)
            ImGui::BulletText("%d pose(s) of an added alignment / grip profile (taught on its page)",
                              hiddenPoses);
        for (const std::string& p : plan.untaughtPoints) ImGui::BulletText("%s", p.c_str());
        if (!plan.models.empty())
            ImGui::BulletText("%zu detection model(s): settings and patch carried, flagged "
                              "not taught - re-teach or Accept each (Admin)",
                              plan.models.size());
        if (plan.placeholders.empty() && plan.untaughtPoints.empty() && plan.models.empty())
            ImGui::TextDisabled("nothing");
        ImGui::TextDisabled("%d position(s) are this machine's own, by name; %d taught point(s) and "
                            "%d detection model(s) kept from replaced steps.",
                            plan.matchedPositions, plan.carriedPoints, plan.carriedModels);

        if (!plan.adopted.empty()) {
            ImGui::SeparatorText("Alignments, grip profiles, trays, named models");
            for (const std::string& a : plan.adopted) ImGui::BulletText("%s", a.c_str());
        }
        if (!plan.files.empty()) {
            ImGui::SeparatorText("Files written");
            for (const RecipeImportFile& f : plan.files)
                ImGui::BulletText("%s/%s", f.dir.c_str(), f.name.c_str());
        }
        if (!plan.warnings.empty()) {
            ImGui::SeparatorText("Warnings");
            ImGui::PushStyleColor(ImGuiCol_Text, kMsgWarn);
            for (const std::string& w : plan.warnings) {
                ImGui::Bullet();
                ImGui::TextWrapped("%s", w.c_str());
            }
            ImGui::PopStyleColor();
        }
        ImGui::Spacing();
        ImGui::TextDisabled("Never carried: device registration, needle calibration, transforms and "
                            "maps (machine state);\nbeacons, datums and registered objects (run time "
                            "only). Device, pin and light names cross as written.");
    }
    ImGui::EndChild();
    if (replan) ReplanRecipeImport();

    // ---- footer ----
    const bool canImport = edImportLoaded_ && !session_.RecipesDirty() &&
                           (!edImportPlan_.add.empty() || !edImportPlan_.replace.empty());
    ImGui::BeginDisabled(!canImport);
    if (ImGui::Button("Import", ImVec2(120.0f, 0.0f))) {
        ApplyRecipeImportNow();
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Cancel", ImVec2(120.0f, 0.0f))) {
        edImportLoaded_ = false;
        edImportBundle_ = RecipeBundle{};
        edImportPlan_   = RecipeImportPlan{};
        ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    ImGui::TextDisabled("The import saves the recipes, positions and models it writes.");
    ImGui::EndPopup();
}

} // namespace firedog
