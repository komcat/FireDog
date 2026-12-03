// WndVisionDetect.cpp : the Vision detect helper (the Recipe Editor's "Open
// Vision detect helper..." button on a detect_object step). Definitions of App
// members - see App.h.
//
// A detect_object step finds an object with its OWN detection model and
// reports X / Y (machine mm) and/or P (deg). Both halves only mean something
// against a picture, so they are edited here: the three ticks at the top, and
// under them the alignment module's teach panels (App::DrawVisionTeachBody,
// the same body the Vision teach page draws), pointed at this step's model.
//
// It is a VIEW of the step, like the other helpers: it edits the step the
// Recipe Editor has selected (App::EditorSelectedStep) in place. Its Save
// writes the recipes (which syncs step-owned models - a copied step gets its
// own) and the models.
//
// A datum_reference step (docs/datum-reference-design.md §6) uses this same
// window: the datum's band on top (mode, reference, guards), then one TAB per
// point (E1 / E2 / E3, App::datumPointSel_), and everything under the tabs
// works on THAT point's model<i> / view_point<i> through the same functions a
// detect_object uses.
//
// Ownership: the model is named vdet_step_<uid> (kStepDetectorPrefix) and the
// step holds the uid (command/StepDetectors.h says which params). Creating one is a button, never a side effect of opening
// the window - a Draw function must not mutate the document. A model another
// step also references (a pasted copy, not yet saved) is shown but not tuned
// until it is made this step's own: tuning it would re-tune the other step.
#include "App.h"

#include "imgui.h"

#include "command/CommandRegistry.h"
#include "command/Commands.h"   // kVisionDetectHelper
#include "command/Recipe.h"     // kElseBranchBase
#include "command/StepDetectors.h" // StepDetectorParams - which params own a model
#include "core/AlignFrame.h"    // AlignMachineToLocal - inspect_object's local x / y
#include "core/AlignLighting.h" // AlignLightingSummary
#include "core/Log.h"
#include "core/Product.h"       // GenerateUid
#include "hardware/HardwareManager.h"
#include "hardware/motion/IMotionController.h"
#include "vision/FocusMetric.h" // RgbToGray8 - the thumbnail crop
#include "vision/VisionModel.h"
#include "ui/RoiFilter.h"       // RoiFilterFrame (MainCameraFrame)
#include "ui/Widgets.h"
#include "workflow/Workflow.h"  // the live datum + its last measurement

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <functional>
#include <map>
#include <string>
#include <system_error>
#include <vector>

namespace firedog {

namespace {

const ImVec4 kWarn(0.98f, 0.72f, 0.32f, 1.0f);
const ImVec4 kBad (0.95f, 0.45f, 0.35f, 1.0f);
const ImVec4 kGood(0.55f, 0.85f, 0.55f, 1.0f);

// How many step-owned model params in the library reference `uid` (every
// owner StepDetectorParams names - a datum's three as well).
int CountStepOwners(const std::vector<Recipe>& recipes, const std::string& uid)
{
    int n = 0;
    std::function<void(const std::vector<RecipeStep>&)> walk =
        [&](const std::vector<RecipeStep>& steps) {
            for (const RecipeStep& s : steps) {
                if (s.params.is_object()) {
                    for (const std::string& key : StepDetectorParams(s.type)) {
                        const auto it = s.params.find(key);
                        if (it != s.params.end() && it->is_string() &&
                            it->get<std::string>() == uid)
                            ++n;
                    }
                }
                walk(s.children);
                walk(s.elseChildren);
            }
        };
    for (const Recipe& r : recipes) walk(r.steps);
    return n;
}

// Fleet index for a configured motion device name, -1 when there is none.
int MotionIndexOf(const HardwareManager& hw, const std::string& name)
{
    for (std::size_t i = 0; i < hw.MotionCount(); ++i)
        if (hw.MotionName(i) == name) return static_cast<int>(i);
    return -1;
}

// The step's taught view (`key`: "view_point", or a datum's "view_point<i>"),
// from its effective params.
bool ViewPointOf(const nlohmann::json& merged, const std::string& key, double* xyz)
{
    if (!merged.contains(key)) return false;
    const nlohmann::json& v = merged[key];
    if (!v.is_object()) return false;
    static const char* kAx[3] = {"X", "Y", "Z"};
    for (int a = 0; a < 3; ++a) {
        if (!v.contains(kAx[a]) || !v[kAx[a]].is_number()) return false;
        xyz[a] = v[kAx[a]].get<double>();
    }
    return true;
}

} // namespace

void App::DrawVisionDetectHelperWindow()
{
    // The button is gated, but the open bit outlives a page switch and a role
    // never should.
    if (!CanAccess(Page::RecipeEdit)) { showVisionDetHelper_ = false; return; }

    ImGui::SetNextWindowSize(ImVec2(1400.0f, 860.0f), ImGuiCond_FirstUseEver);
    // The step form's per-point buttons raise it, or a click on E2 would
    // switch a tab nobody can see behind the main window.
    if (focusVisionDetHelper_) {
        ImGui::SetNextWindowFocus();
        focusVisionDetHelper_ = false;
    }
    if (!ImGui::Begin(kVisionDetectHelper, &showVisionDetHelper_)) {
        ImGui::End();
        return;
    }

    RecipeStep* s = EditorSelectedStep();
    const bool datum   = s && s->type == "datum_reference";
    // inspect_object is detect_object plus a datum and criteria: the same one
    // model and view under the same param names, so everything below treats it
    // as a detect_object except the Report section and the centring.
    const bool inspect = s && s->type == "inspect_object";
    const CommandSpec* spec =
        s && (datum || inspect || s->type == "detect_object") ? orch_.registry.Find(s->type)
                                                               : nullptr;
    if (!spec) {
        ImGui::TextDisabled("Select a detect_object, inspect_object or datum_reference step in "
                            "the Recipe Editor - this window edits the step that is selected "
                            "there.");
        ImGui::End();
        return;
    }
    const bool busy = orch_.Busy();

    // ---- Which step; Save; Close ----------------------------------------------
    std::string path;
    for (const std::size_t c : edStepSel_) {
        if (!path.empty()) path += ".";
        if (c >= kElseBranchBase) path += "else." + std::to_string(c - kElseBranchBase + 1);
        else                      path += std::to_string(c + 1);
    }
    const Recipe& rec = session_.Recipes()[static_cast<std::size_t>(recipeSel_)];
    char owner[208];
    std::snprintf(owner, sizeof(owner), "recipe '%s'  -  step %s%s%s", rec.name.c_str(),
                  path.c_str(), s->nickname.empty() ? "" : "  ", s->nickname.c_str());
    ImGui::TextUnformatted(owner);
    ImGui::SameLine();
    ImGui::TextDisabled("|");
    ImGui::SameLine();
    // One Save for both documents: the recipes (the ticks, the model uid - and
    // the sync that gives a copied step its own model) and the models.
    const bool dirty = session_.RecipesDirty() || session_.VisionDirty();
    ImGui::BeginDisabled(busy || !dirty);
    if (IconButton(UiIcon("Save"), dirty ? "Save*" : "Save")) {
        session_.SaveRecipes();
        session_.SaveVision();
        // The next detect rebuilds from the saved model - every model the step
        // owns (a datum's three), read AFTER the save: a copied step may just
        // have been given its own.
        const nlohmann::json now = EffectiveParams(*spec, s->params);
        for (const std::string& key : StepDetectorParams(s->type))
            if (const std::string u = now.value(key, std::string()); !u.empty())
                workflow_.InvalidateDetector(u);
        visionStatus_ = "saved";
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip(dirty ? "Save the recipe file (every recipe) and the detection "
                                  "models"
                                : "Nothing unsaved");
    ImGui::SameLine();
    if (ImGui::Button("Close")) showVisionDetHelper_ = false;
    if (busy) ImGui::TextColored(kWarn, "A run is active - read-only until it ends.");

    // ---- A datum: which point (and the datum's own settings) -----------------
    // Drawn BEFORE `merged` is taken, so a mode or point change this frame is
    // what the rest of the window works on.
    if (datum) {
        DrawDatumHelperBand(*s, EffectiveParams(*spec, s->params), busy);
        DrawDatumPointTabs(EffectiveParams(*spec, s->params));
    }
    const nlohmann::json merged = EffectiveParams(*spec, s->params);
    const int point = datum ? datumPointSel_ + 1 : 0;   // 1..3, 0 = detect_object
    const std::string modelKey = datum ? "model" + std::to_string(point) : "model";
    const std::string viewKey  = datum ? "view_point" + std::to_string(point) : "view_point";
    if (datum) {
        // The owner label the teach panels show says WHICH point too.
        const std::size_t len = std::strlen(owner);
        std::snprintf(owner + len, sizeof(owner) - len, "  E%d", point);
    }

    // ---- What the step reports ------------------------------------------------
    const std::string uid = merged.value(modelKey, std::string());
    VisionModel* m = uid.empty() ? nullptr : FindVisionModel(session_.VisionModels(), uid);
    const std::string camDev = merged.value("camera_device", std::string("gantry-main"));
    const std::string prefix =
        datum ? merged.value("name", std::string("datum1")) + "_E" + std::to_string(point)
              : merged.value("ctx_prefix", std::string("det"));

    // ---- The top band: camera position | report + run | detect + statistics ----
    // Side by side, because stacked they pushed the teach panels half way down
    // the window. Left to right in the order a run uses them: where the camera
    // goes, what the step reports and how it runs, then the trial detections.
    // The camera column exists once the step owns a model (Teach here writes
    // into it); the trial column once that model may be tuned here.
    const bool canTeach = CanAccess(Page::VisionTeach);
    const int  owners   = m ? CountStepOwners(session_.Recipes(), m->uid) : 0;
    const bool modelOk  = m && owners <= 1;
    const bool tunable  = modelOk && canTeach && currentPage_ != Page::VisionTeach;

    // Point the shared teach state at this model BEFORE the band: its Detect
    // once writes visionDet_, and a reset after it would wipe the result. UI
    // state, not the document: the teach panels keep their selection, zoom and
    // last detection on App.
    if (tunable && visionSelUid_ != m->uid) {
        ResetVisionTeachState();
        visionSelUid_ = m->uid;
        visionFocusX_ = static_cast<float>(cameraW_) * 0.5f;
        visionFocusY_ = static_cast<float>(cameraH_) * 0.5f;
        visionTmpl_.key.clear();
    }
    if (tunable) visionOwnerLabel_ = owner;

    const int topCols = modelOk ? (tunable ? 3 : 2) : 1;
    if (ImGui::BeginTable("dvTop", topCols, ImGuiTableFlags_BordersInnerV)) {
        if (modelOk) ImGui::TableSetupColumn("view", ImGuiTableColumnFlags_WidthFixed, 290.0f);
        ImGui::TableSetupColumn("run", ImGuiTableColumnFlags_WidthStretch);
        if (tunable) ImGui::TableSetupColumn("test", ImGuiTableColumnFlags_WidthFixed, 340.0f);
        ImGui::TableNextRow();
        int col = 0;
        if (modelOk) {
            ImGui::TableSetColumnIndex(col++);
            // Where the camera goes before it looks. Go is the editor's; Teach
            // here writes the model, so it carries the Admin gate itself.
            DrawDetectViewSection(*s, merged, *m, busy, canTeach, viewKey, !datum);
        }
        ImGui::TableSetColumnIndex(col++);
        if (datum) {
            // A datum point always reports X / Y - the frame is built from them.
            ImGui::SeparatorText("Report");
            ImGui::TextDisabled("E%d -> object result '%s' (XY on %s), then the datum",
                                point, prefix.c_str(), camDev.c_str());
            ImGui::TextDisabled("X / Y = '%s' axis position at the crosshair + the point's "
                                "offset in the picture, mm", camDev.c_str());
        } else if (inspect) {
            // Always X / Y - the local coordinates are made from them. P is
            // optional and reported as detect_object reports it.
            ImGui::SeparatorText("Report");
            const std::string dn = merged.value("datum", std::string());
            if (dn.empty())
                ImGui::TextColored(kBad, "no datum - pick one on the step form");
            else
                ImGui::TextDisabled("X / Y -> local x / y in datum '%s' (%s_lx / _ly), judged "
                                    "on the step form's Criteria", dn.c_str(), prefix.c_str());
            bool tp = merged.value("take_p", false);
            ImGui::BeginDisabled(busy);
            if (ImGui::Checkbox("also P (theta)", &tp)) s->params["take_p"] = tp;
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("The rotation from the taught orientation, as the picture\n"
                                  "shows it (deg, clockwise positive) - NOT corrected by the\n"
                                  "datum's rotation. Needs an ncc or corner model with an\n"
                                  "angle tolerance above 0.");
            if (tp && m) {
                std::string why;
                if (!DetectionImageRotation(*m, VisionDetection{}, nullptr, &why))
                    ImGui::TextColored(kWarn, "P is ticked but %s", why.c_str());
            }
        } else {
        ImGui::SeparatorText("Report");
        {
            bool tx = merged.value("take_x", true), ty = merged.value("take_y", true),
                 tp = merged.value("take_p", false);
            ImGui::BeginDisabled(busy);
            if (ImGui::Checkbox("X", &tx)) s->params["take_x"] = tx;
            ImGui::SameLine();
            if (ImGui::Checkbox("Y", &ty)) s->params["take_y"] = ty;
            ImGui::SameLine();
            if (ImGui::Checkbox("P (theta)", &tp)) s->params["take_p"] = tp;
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("The object's rotation from the orientation the model was\n"
                                  "taught at, as the camera picture shows it: degrees,\n"
                                  "CLOCKWISE POSITIVE (+90 = a quarter turn clockwise,\n"
                                  "-90 = anticlockwise). Needs an ncc or corner model with\n"
                                  "an angle tolerance above 0.");
            ImGui::SameLine();
            std::string axes;
            if (tx) axes += "X";
            if (ty) axes += "Y";
            if (tp) axes += "P";
            if (axes.empty())
                ImGui::TextColored(kBad, "nothing ticked - the step would report nothing");
            else
                ImGui::TextDisabled("-> object result '%s' (%s on %s)", prefix.c_str(),
                                    axes.c_str(), camDev.c_str());
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Named after ctx_prefix. Any later recipe of the program\n"
                                  "can move to it with move_to_result; it is cleared at\n"
                                  "program start, DUT open and product load. The same values\n"
                                  "are also in ctx (%s_x / _y / _p, %s_ok) for this recipe.",
                                  prefix.c_str(), prefix.c_str());
            ImGui::TextDisabled("X / Y = '%s' axis position at the crosshair + the object's "
                                "offset in the picture, mm", camDev.c_str());
            if (tp && m) {
                std::string why;
                if (!DetectionImageRotation(*m, VisionDetection{}, nullptr, &why))
                    ImGui::TextColored(kWarn, "P is ticked but %s", why.c_str());
            }
        }
        }   // detect_object's Report
        // The run options: anybody who may edit the recipe may set them. A
        // datum's are shared by its points and it never centres.
        if (modelOk) DrawDetectRunOptions(*s, merged, busy, !datum && !inspect);
        if (tunable) {
            // The trial detections, beside the options they are judged with -
            // the same two functions the teach page's column draws.
            ImGui::TableSetColumnIndex(col++);
            ImGui::SeparatorText("Detect");
            DrawVisionDetectControls(*m, true);
            ImGui::SeparatorText("Statistics run");
            DrawVisionReliability(*m);
        }
        ImGui::EndTable();
    }

    // ---- The step's model ------------------------------------------------------
    if (!m) {
        ImGui::SeparatorText("Detection model");
        if (uid.empty()) {
            if (datum) ImGui::Text("E%d has no detection model yet.", point);
            else       ImGui::TextUnformatted("This step has no detection model yet.");
        }
        else ImGui::TextColored(kWarn, "Its model (%s) is not in this product - create a new "
                                       "one and teach it.", uid.c_str());
        ImGui::BeginDisabled(busy || !canTeach);
        if (ImGui::Button("Create detection model")) {
            VisionModel fresh;
            fresh.uid  = GenerateUid();
            fresh.name = StepDetectorName(fresh.uid);
            s->params[modelKey] = fresh.uid;
            session_.VisionModels().push_back(std::move(fresh));
            // The model is saved now, the step's reference to it with the
            // recipes. A SaveRecipes in between keeps it: this step, in
            // memory, already owns it.
            session_.SaveVision();
        }
        ImGui::EndDisabled();
        if (!canTeach) ImGui::TextDisabled("Teaching a detection model needs Admin.");
        ImGui::End();
        return;
    }

    if (owners > 1) {
        ImGui::SeparatorText("Detection model");
        ImGui::TextColored(kWarn, "This model is also used by %d other step(s) - this step is "
                                  "a copy.", owners - 1);
        ImGui::TextWrapped("Give this step its own copy before tuning it, or the other step "
                           "is re-tuned with it. (Saving the recipes does the same for every "
                           "copied step.)");
        ImGui::BeginDisabled(busy || !canTeach);
        if (ImGui::Button("Make it this step's own")) {
            const VisionModel snapshot = *m;   // the push_back below moves the vector
            const std::string nu = session_.CopyVisionModelAs(snapshot, std::string());
            if (VisionModel* fresh = FindVisionModel(session_.VisionModels(), nu))
                fresh->name = StepDetectorName(nu);
            s->params[modelKey] = nu;
            session_.SaveVision();
        }
        ImGui::EndDisabled();
        ImGui::End();
        return;
    }
    if (!canTeach) {
        ImGui::SeparatorText("Detection model");
        ImGui::Text("%s  (%s)", m->name.c_str(), m->method.c_str());
        ImGui::TextDisabled("Teaching a detection model needs Admin.");
        ImGui::End();
        return;
    }
    if (currentPage_ == Page::VisionTeach) {
        ImGui::TextColored(kWarn, "The Vision teach page is open - close it to tune this "
                                  "step's model here.");
        ImGui::End();
        return;
    }
    if (busy) {
        ImGui::TextDisabled("%s  (%s)", m->name.c_str(), m->method.c_str());
        ImGui::End();
        return;
    }

    // What the step would report from the last detection, through the same two
    // functions the command uses - so the numbers here are the numbers a run
    // writes, give or take where the gantry stands when it does.
    if (visionHaveDet_ && visionDet_.ok) {
        std::map<std::string, double> pose;
        const bool havePose = workflow_.DevicePose(camDev, pose) && pose.count("X") &&
                              pose.count("Y");
        char line[192] = "";
        int  n = 0;
        const auto room = [&] { return sizeof(line) - static_cast<std::size_t>(n); };
        if (havePose) {
            if (merged.value("take_x", true))
                n += std::snprintf(line + n, room(), "  X %.4f",
                                   pose["X"] + visionDet_.dxMM);
            if (merged.value("take_y", true))
                n += std::snprintf(line + n, room(), "  Y %.4f",
                                   pose["Y"] + visionDet_.dyMM);
        }
        if (merged.value("take_p", false)) {
            double pDeg = 0.0;
            if (DetectionImageRotation(*m, visionDet_, &pDeg, nullptr))
                std::snprintf(line + n, room(), "  P %+.3f deg", pDeg);
        }
        if (line[0]) ImGui::TextColored(kGood, "last detection would report:%s", line);
        else if (!havePose)
            ImGui::TextColored(kWarn, "'%s' not connected - no X / Y to report",
                               camDev.c_str());

        // inspect_object: the same detection in the datum's local frame, the
        // verdict against the step's criteria, and Use as nominal - teach the
        // nominal by detecting a good part. Needs the datum live (run its
        // datum_reference step first).
        if (inspect && havePose) {
            const std::string dn = merged.value("datum", std::string());
            Datum dt;
            std::string why;
            if (dn.empty()) {
                ImGui::TextDisabled("no datum on the step - no local coordinates");
            } else if (!workflow_.DatumFor(dn, &dt, &why)) {
                ImGui::TextDisabled("%s", why.c_str());
            } else if (dt.device != camDev) {
                ImGui::TextColored(kWarn, "datum '%s' is on '%s', the camera on '%s'", dn.c_str(),
                                   dt.device.c_str(), camDev.c_str());
            } else {
                double lx = 0.0, ly = 0.0;
                AlignMachineToLocal(dt.frame, pose["X"] + visionDet_.dxMM,
                                    pose["Y"] + visionDet_.dyMM, &lx, &ly);
                const double dlx = lx - merged.value("nominal_lx", 0.0);
                const double dly = ly - merged.value("nominal_ly", 0.0);
                const double dr  = std::sqrt(dlx * dlx + dly * dly);
                const double tx = merged.value("tol_x_mm", 0.0), ty = merged.value("tol_y_mm", 0.0),
                             tr = merged.value("tol_r_mm", 0.0);
                const bool judged = tx > 0.0 || ty > 0.0 || tr > 0.0;
                const bool pass   = judged && (tx <= 0.0 || std::fabs(dlx) <= tx) &&
                                  (ty <= 0.0 || std::fabs(dly) <= ty) && (tr <= 0.0 || dr <= tr);
                ImGui::TextColored(!judged ? kWarn : pass ? kGood : kBad,
                                   "in datum '%s': x %+.4f  y %+.4f   d (%+.4f, %+.4f) r %.4f  "
                                   "-> %s", dn.c_str(), lx, ly, dlx, dly, dr,
                                   !judged ? "no tolerance set" : pass ? "PASS" : "REJECT");
                ImGui::SameLine();
                ImGui::BeginDisabled(busy);
                if (ImGui::SmallButton("Use as nominal")) {
                    s->params["nominal_lx"] = lx;
                    s->params["nominal_ly"] = ly;
                    visionStatus_ = "nominal set from the last detection";
                }
                ImGui::EndDisabled();
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Copy this detection's local x / y into the step's\n"
                                      "nominal_lx / nominal_ly (x %.4f, y %.4f). Detect a GOOD\n"
                                      "part. The tolerances are set on the step form.",
                                      lx, ly);
            }
        }
    }

    // The two lines the teach page's strip carries: the last failure, and what a
    // drag on the image is about to set.
    if (!visionErr_.empty()) ImGui::TextColored(kBad, "%s", visionErr_.c_str());
    if (visionDragMode_ != 0)
        ImGui::TextColored(kWarn, "%s",
                           visionDragMode_ == 1
                               ? "drag a rectangle on the image to set the search ROI"
                               : "drag a rectangle around the feature to cut the template");
    ImGui::Separator();

    // Detect + Reliability are in the top band, so the column leaves them out.
    DrawVisionTeachBody(*m, false);
    ImGui::End();
}

// ---- Camera position + run options --------------------------------------------

void App::DrawDetectViewSection(RecipeStep& s, const nlohmann::json& merged, VisionModel& m,
                                bool busy, bool canTeach, const std::string& viewKey,
                                bool offerCurrent)
{
    const std::string camDev = merged.value("camera_device", std::string("gantry-main"));
    double vp[3] = {0.0, 0.0, 0.0};
    const bool taught = ViewPointOf(merged, viewKey, vp);
    const bool useCurrent = offerCurrent && merged.value("use_current_position", false);
    const bool missing = !taught && !useCurrent;   // the one state a run refuses

    if (missing) ImGui::PushStyleColor(ImGuiCol_Text, kBad);
    ImGui::SeparatorText("Camera position");
    if (missing) ImGui::PopStyleColor();

    // Where the step looks from: the taught view (driven to first), or where
    // the camera stands when the step runs (no move). Editing the recipe, so
    // the editor's gate, not the teach gate.
    if (offerCurrent) {
        bool cur = useCurrent;
        ImGui::BeginDisabled(busy);
        if (ImGui::Checkbox("Use current position (no move)", &cur))
            s.params["use_current_position"] = cur;
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("On: the step detects wherever %s stands when it runs -\n"
                              "nothing moves, so the steps before it must put the camera\n"
                              "over the object. A taught view is kept but not driven to.\n"
                              "Off: drive to the taught view first (Z safe lift, settle).",
                              camDev.c_str());
    }
    if (useCurrent) {
        ImGui::TextColored(kGood, "CURRENT POSITION");
        ImGui::TextWrapped("Detects wherever the camera stands when the step runs - no move.");
        if (taught)
            ImGui::TextDisabled("taught view kept, not used: X %.4f  Y %.4f  Z %.4f", vp[0], vp[1],
                                vp[2]);
    } else if (taught) {
        ImGui::Text("X %.4f  Y %.4f", vp[0], vp[1]);
        ImGui::Text("Z %.4f", vp[2]);
        ImGui::SameLine();
        ImGui::TextDisabled("(%s axis)", camDev.c_str());
    } else {
        // Required: a run refuses the step before anything moves. Red, because
        // this is the one thing standing between the step and a run.
        ImGui::PushStyleColor(ImGuiCol_Text, kBad);
        ImGui::TextUnformatted("NOT TAUGHT");
        ImGui::TextWrapped("A run refuses this step until the camera view is taught - "
                           "put the camera over the object, focus, then Teach here%s.",
                           offerCurrent ? " (or tick Use current position)" : "");
        ImGui::PopStyleColor();
    }

    // The guide: what the camera saw when the view was taught. The centre half
    // of the frame - where the object should sit for the next person teaching.
    if (EnsureViewThumbTex(visionViewTex_, m)) {
        // Fitted into 200 x 200, aspect kept: a guide, not a second viewer.
        constexpr float kThumbBox = 200.0f;
        const float sc = std::min(kThumbBox / static_cast<float>(visionViewTex_.w),
                                  kThumbBox / static_cast<float>(visionViewTex_.h));
        const float w = static_cast<float>(visionViewTex_.w) * sc;
        const float h = static_cast<float>(visionViewTex_.h) * sc;
        ImGui::Image((ImTextureID)(intptr_t)visionViewTex_.tex, ImVec2(w, h));
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("The taught view: the centre half of the frame, snapped by\n"
                              "Teach here. Put the camera where this picture was taken.");
    } else {
        ImGui::TextDisabled("(no thumbnail - Teach here takes one)");
    }

    // The live pose, for Teach here (and a fast poll while the window is up, so
    // it is fresh when the button is pressed - the PointXyz form's habit).
    double live[3] = {0.0, 0.0, 0.0};
    bool   hasLive = false;
    const int devIdx = MotionIndexOf(hardware_, camDev);
    IMotionController* mc =
        devIdx >= 0 ? hardware_.MotionDevice(static_cast<std::size_t>(devIdx)) : nullptr;
    if (mc && mc->IsConnected()) {
        mc->RequestFastPoll();
        const std::map<std::string, double> pos = mc->Positions();
        static const char* kAx[3] = {"X", "Y", "Z"};
        hasLive = true;
        for (int a = 0; a < 3 && hasLive; ++a) {
            const auto it = pos.find(kAx[a]);
            hasLive = it != pos.end();
            if (hasLive) live[a] = it->second;
        }
    }

    // Go drives a device: the jog arm and the whole orchestration gate it.
    ImGui::BeginDisabled(busy || !taught || !jogArmed_);
    if (ImGui::Button("Go")) StartDetectViewGo(merged, viewKey);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
        if (!jogArmed_)
            ImGui::SetTooltip("Arm jog first (Jog window) - this drives %s.", camDev.c_str());
        else
            ImGui::SetTooltip("Drive %s to the taught view, the way a run does\n"
                              "(via the safe Z when Z safe lift is on).", camDev.c_str());
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(busy || !hasLive || !canTeach);
    if (ImGui::Button("Teach here")) {
        s.params[viewKey] = {{"X", live[0]}, {"Y", live[1]}, {"Z", live[2]}};
        // The exposure the camera is at now goes into the step's model - the
        // one place a run reads it from. The light is the model's already: it
        // is set (and lit) in the camera strip under the image.
        if (hardware_.CameraState() == ConnState::Connected) {
            const double expo = hardware_.Camera().ExposureUs();
            if (expo > 0.0) m.exposureUs = expo;
        }
        // The thumbnail: the centre half of the frame, grey, beside the model.
        const RoiFilterFrame f = MainCameraFrame();
        bool snapped = false;
        if (f.Valid()) {
            std::vector<unsigned char> gray;
            const FocusRoi want{f.w / 4, f.h / 4, f.w / 2, f.h / 2};
            const FocusRoi got = RgbToGray8(f.rgb, f.w, f.h, want, gray);
            if (got.w > 0 && got.h > 0) {
                std::error_code ec;
                std::filesystem::create_directories(session_.VisionDir(), ec);
                snapped = SaveGrayPgm(session_.VisionDir() + "/" + ViewThumbFile(m.uid),
                                      gray.data(), got.w, got.h);
                visionViewTex_.key.clear();   // reload the new picture
            }
        }
        char buf[200];
        std::snprintf(buf, sizeof(buf), "view taught at X %.4f Y %.4f Z %.4f, exposure %.0f us%s",
                      live[0], live[1], live[2], m.exposureUs,
                      snapped ? ", thumbnail saved" : " - NO thumbnail (no camera frame)");
        visionStatus_ = buf;
        FD_INFO("vision", "'%s': %s", m.name.c_str(), buf);
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
        if (!canTeach)
            ImGui::SetTooltip("Teaching the view writes the detection model too - Admin.");
        else if (!hasLive)
            ImGui::SetTooltip("%s: not connected, or reports no X/Y/Z", camDev.c_str());
        else
            ImGui::SetTooltip("Record, in one go:\n"
                              "  %s at X %.4f  Y %.4f  Z %.4f (into the step)\n"
                              "  the camera's current exposure (into the model)\n"
                              "  a thumbnail of the centre half of the frame",
                              camDev.c_str(), live[0], live[1], live[2]);
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(busy || !taught);
    if (ImGui::Button("Clear")) s.params.erase(viewKey);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("Forget the taught view. The step will not run until it is "
                          "taught again.");

    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyle().Colors[ImGuiCol_TextDisabled]);
    ImGui::TextWrapped("exposure %.0f us, light %s - the model's, applied before the move",
                       m.exposureUs, AlignLightingSummary(m.lighting).c_str());
    ImGui::PopStyleColor();
}

// The left column's lower half: how the step runs around the detection.
void App::DrawDetectRunOptions(RecipeStep& s, const nlohmann::json& merged, bool busy,
                               bool centring)
{
    const std::string camDev = merged.value("camera_device", std::string("gantry-main"));
    ImGui::SeparatorText("Run");

    // A grid, one option per cell, so a new option is a new cell rather than
    // a longer column: 3 across when the column is wide, 2 when it is not.
    // Each cell is a small group - the switch or the heading on top, its
    // number underneath.
    const int   cols = ImGui::GetContentRegionAvail().x > 640.0f ? 3 : 2;
    const float numW = 90.0f;
    ImGui::BeginDisabled(busy);
    if (ImGui::BeginTable("dvRunOpts", cols, ImGuiTableFlags_SizingStretchSame)) {
        // -- the travel to the taught view (none with use_current_position) --
        ImGui::TableNextColumn();
        const bool noMove = merged.value("use_current_position", false);
        ImGui::BeginDisabled(noMove);
        bool zLift = merged.value("z_lift", true);
        if (ImGui::Checkbox("Z safe lift", &zLift)) s.params["z_lift"] = zLift;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("On: Z goes to the safe Z first, then X/Y across, then Z down\n"
                              "to the taught height. Off: one direct X/Y/Z move.");
        ImGui::BeginDisabled(!zLift);
        double safeZ = merged.value("safe_z_mm", 25.0);
        ImGui::SetNextItemWidth(numW);
        if (ImGui::InputDouble("safe Z (axis)", &safeZ, 0.0, 0.0, "%.3f"))
            s.params["safe_z_mm"] = safeZ;
        ImGui::EndDisabled();
        ImGui::EndDisabled();   // noMove

        // -- settle on arrival, before the frames --
        ImGui::TableNextColumn();
        ImGui::TextUnformatted("Settle after move");
        int settle = merged.value("settle_ms", 100);
        ImGui::SetNextItemWidth(numW);
        if (ImGui::InputInt("ms##settle", &settle, 0, 0)) {
            settle = std::clamp(settle, 0, 10000);
            s.params["settle_ms"] = settle;
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("After arriving at the taught view, wait this long before\n"
                              "the frames are taken - the stage has stopped moving, but\n"
                              "the part on it may still be ringing. Then fresh_frames.\n"
                              "With Use current position: waited at once (the move before\n"
                              "this step). 0 = none.");

        // -- the miss --
        ImGui::TableNextColumn();
        bool manual = merged.value("manual_fallback", false);
        if (ImGui::Checkbox("Ask operator if not found", &manual))
            s.params["manual_fallback"] = manual;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Off: a miss fails the step (or sets %s_ok = false when\n"
                              "require is off).\n"
                              "On: the crosshair window opens; the point the operator\n"
                              "confirms is the result, marked manual, with P = 0.",
                              merged.value("ctx_prefix", std::string("det")).c_str());
        ImGui::TextDisabled("%s", manual ? "result = the crosshair, P = 0" : "a miss fails the step");

        // -- the centring after the detection (detect_object only) --
        if (centring) {
        ImGui::TableNextColumn();
        bool center = merged.value("center_after", false);
        if (ImGui::Checkbox("Center on result", &center)) s.params["center_after"] = center;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("After a result, move %s X/Y onto it (Z unchanged) - the\n"
                              "same drive move_to_result uses.", camDev.c_str());
        ImGui::BeginDisabled(!center);
        double cmax = merged.value("center_max_mm", 5.0);
        ImGui::SetNextItemWidth(numW);
        if (ImGui::InputDouble("max mm", &cmax, 0.0, 0.0, "%.2f"))
            s.params["center_max_mm"] = cmax;
        ImGui::EndDisabled();

        // -- the pause between the detection and that move --
        ImGui::TableNextColumn();
        ImGui::BeginDisabled(!center);
        ImGui::TextUnformatted("Pause before centring");
        int pause = merged.value("pre_center_ms", 100);
        ImGui::SetNextItemWidth(numW);
        if (ImGui::InputInt("ms##precenter", &pause, 0, 0)) {
            pause = std::clamp(pause, 0, 10000);
            s.params["pre_center_ms"] = pause;
        }
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("After the detection, wait this long before the centring\n"
                              "move. 0 = none. Only when Center on result is on.");
        ImGui::EndDisabled();

        // -- then a typed offset from the centred pose --
        ImGui::TableNextColumn();
        ImGui::BeginDisabled(!center);
        bool off = merged.value("center_offset", false);
        if (ImGui::Checkbox("Then move offset", &off)) s.params["center_offset"] = off;
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("After centring, move %s by dX / dY / dZ in one move.\n"
                              "AXIS values on %s (no transform) - on gantry-main Z- is up.\n"
                              "0 on an axis leaves it where it is. Only with Center on result.",
                              camDev.c_str(), camDev.c_str());
        ImGui::BeginDisabled(!off);
        const auto offRow = [&](const char* label, const char* key) {
            double v = merged.value(key, 0.0);
            ImGui::SetNextItemWidth(numW);
            if (ImGui::InputDouble(label, &v, 0.0, 0.0, "%.4f")) s.params[key] = v;
        };
        offRow("dX mm (axis)", "center_dx_mm");
        offRow("dY mm (axis)", "center_dy_mm");
        offRow("dZ mm (axis)", "center_dz_mm");
        ImGui::EndDisabled();
        ImGui::EndDisabled();
        }   // centring

        ImGui::EndTable();
    }
    ImGui::EndDisabled();
}

void App::StartDetectViewGo(const nlohmann::json& merged, const std::string& viewKey)
{
    double vp[3] = {0.0, 0.0, 0.0};
    if (!ViewPointOf(merged, viewKey, vp)) return;
    const std::string camDev = merged.value("camera_device", std::string("gantry-main"));
    const bool   zLift = merged.value("z_lift", true);
    const double safeZ = merged.value("safe_z_mm", 25.0);
    const double vel   = merged.value("velocity_mm_s", 0.0);

    Recipe one;
    one.uid  = "detect-view-go";
    one.name = "Go to the detect view";
    const auto leg = [&](const char* axes, const nlohmann::json& t) {
        RecipeStep st;
        st.type     = "move_axis_to";
        st.nickname = std::string("detect view: ") + axes;
        st.params   = {{"device", camDev}, {"axes", axes}};
        for (const auto& el : t.items()) st.params[el.key()] = el.value();
        if (vel > 0.0) st.params["velocity_mm_s"] = vel;
        one.steps.push_back(std::move(st));
    };
    if (zLift) {
        leg("Z", {{"z_mm", safeZ}});
        leg("XY", {{"x_mm", vp[0]}, {"y_mm", vp[1]}});
        leg("Z", {{"z_mm", vp[2]}});
    } else {
        leg("XYZ", {{"x_mm", vp[0]}, {"y_mm", vp[1]}, {"z_mm", vp[2]}});
    }
    std::string err;
    if (!orch_.recipe.Start(one, session_.MakeRecipeEnv(), &err)) {
        visionStatus_ = "Go refused: " + err;
        FD_WARN("vision", "detect view Go refused: %s", err.c_str());
    } else {
        visionStatus_ = "driving to the taught view";
    }
}

bool App::EnsureViewThumbTex(PatchTex& pt, const VisionModel& m)
{
    namespace fs = std::filesystem;
    const std::string path = session_.VisionDir() + "/" + ViewThumbFile(m.uid);
    std::error_code ec;
    const auto t = fs::last_write_time(path, ec);
    if (ec) {
        pt.key.clear();
        pt.w = pt.h = 0;
        return false;
    }
    // Keyed on the file and its write time: a re-teach rewrites the same name.
    const std::string key = path + "|" + std::to_string(t.time_since_epoch().count());
    if (key != pt.key) {
        pt.key = key;
        std::vector<unsigned char> gray;
        int w = 0, h = 0;
        if (LoadGrayPgm(path, &gray, &w, &h) && w > 0 && h > 0) {
            std::vector<unsigned char> rgb(static_cast<std::size_t>(w) * h * 3);
            for (std::size_t i = 0; i < gray.size(); ++i)
                rgb[i * 3 + 0] = rgb[i * 3 + 1] = rgb[i * 3 + 2] = gray[i];
            pt.tex = host_.EnsureTextureRGB(pt.tex, w, h, rgb.data());
            pt.w   = w;
            pt.h   = h;
        } else {
            pt.w = pt.h = 0;
        }
    }
    return pt.tex != 0 && pt.w > 0 && pt.h > 0;
}

// The Recipe Editor's step form for a detect_object (and each point of a
// datum_reference): what the step's private model looks for (the taught
// template) beside what the camera saw when the view was taught (the
// centre-half thumbnail). Read-only - teaching both is the helper's job - so an
// author scanning a recipe sees which part each step finds without opening
// anything. Own texture slots (stepTmplTex_ / stepViewTex_, a datum's
// stepDatum*Tex_[i]): the teach page and the helper may be showing another
// model, and two surfaces sharing one keyed slot would re-upload every frame.
void App::DrawDetectStepThumbs(const std::string& uid, PatchTex& tmplTex, PatchTex& viewTex,
                               float tileH)
{
    const VisionModel* m = uid.empty() ? nullptr : FindVisionModel(session_.VisionModels(), uid);

    const float kTileH = tileH;
    const float gap  = ImGui::GetStyle().ItemSpacing.x;
    float       half = (ImGui::GetContentRegionAvail().x - gap) * 0.5f;
    half = std::clamp(half, 60.0f, 180.0f);

    const auto tile = [&](const PatchTex* pt, bool have, const char* empty, const char* caption,
                          const char* tip) {
        ImGui::BeginGroup();
        const ImVec2 o = ImGui::GetCursorScreenPos();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(o, ImVec2(o.x + half, o.y + kTileH), IM_COL32(20, 20, 22, 255));
        if (have) {
            const float sc = std::min(half / static_cast<float>(pt->w),
                                      kTileH / static_cast<float>(pt->h));
            const ImVec2 sz(static_cast<float>(pt->w) * sc, static_cast<float>(pt->h) * sc);
            ImGui::SetCursorScreenPos(ImVec2(o.x + (half - sz.x) * 0.5f,
                                             o.y + (kTileH - sz.y) * 0.5f));
            ImGui::Image((ImTextureID)(intptr_t)pt->tex, sz);
        } else {
            const ImVec2 ts = ImGui::CalcTextSize(empty);
            dl->AddText(ImVec2(o.x + (half - ts.x) * 0.5f, o.y + (kTileH - ts.y) * 0.5f),
                        IM_COL32(120, 120, 125, 255), empty);
        }
        dl->AddRect(o, ImVec2(o.x + half, o.y + kTileH), IM_COL32(70, 74, 82, 255));
        ImGui::SetCursorScreenPos(o);
        ImGui::Dummy(ImVec2(half, kTileH));
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tip);
        ImGui::TextDisabled("%s", caption);
        ImGui::EndGroup();
    };

    const bool haveTmpl = m && EnsurePatchTex(tmplTex, *m);
    const bool haveView = m && EnsureViewThumbTex(viewTex, *m);
    // An imported model says so under its patch: the picture is another camera's.
    tile(&tmplTex, haveTmpl, m ? "no template" : "no model",
         m && m->untaught ? "template - IMPORTED, not taught here" : "template",
         "What this step's detection model looks for - the patch it was\n"
         "taught on (NCC / corner). Teach it in the Vision detect helper.");
    ImGui::SameLine(0.0f, gap);
    tile(&viewTex, haveView, "no view taught", "view",
         "What the camera saw when this step's view was taught: the\n"
         "centre half of the frame, snapped by Teach here in the helper.");
}


// ---- The datum step's band (datum_reference) -------------------------------------
// Three columns above the point tabs (DrawDatumPointTabs): the mode; the
// reference shape (+ Use as reference); the guards and the live datum.
// docs/datum-reference-design.md §2, §6.
void App::DrawDatumHelperBand(RecipeStep& s, const nlohmann::json& merged, bool busy)
{
    const std::string name = merged.value("name", std::string("datum1"));
    const bool three = merged.value("mode", std::string("2pt")) == "3pt";

    const float numW = 100.0f;
    if (!ImGui::BeginTable("dtmBand", 3, ImGuiTableFlags_BordersInnerV |
                                         ImGuiTableFlags_SizingStretchSame))
        return;
    ImGui::TableNextRow();

    // -- the mode and the points --
    ImGui::TableSetColumnIndex(0);
    ImGui::SeparatorText(("Datum '" + name + "'").c_str());
    ImGui::BeginDisabled(busy);
    int mode = three ? 1 : 0;
    if (ImGui::RadioButton("2 points", &mode, 0)) s.params["mode"] = "2pt";
    ImGui::SameLine();
    if (ImGui::RadioButton("3 points", &mode, 1)) s.params["mode"] = "3pt";
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("3 points: a rigid least-squares fit of the reference shape onto\n"
                          "E1 / E2 / E3 - less angle noise when E3 is away from the E1-E2\n"
                          "line, and a residual per point to catch a wrong feature.");
    ImGui::TextWrapped("Each point has its OWN camera view and detection model - teach them "
                       "on the point's tab below.");

    // -- the reference shape --
    ImGui::TableSetColumnIndex(1);
    ImGui::SeparatorText("Reference");
    const double refSpan = merged.value("ref_span_mm", 0.0);
    const double refX    = merged.value("ref_e3_lx", 0.0);
    const double refY    = merged.value("ref_e3_ly", 0.0);
    ImGui::BeginDisabled(busy);
    const auto num = [&](const char* label, const char* key, double v, const char* fmt) {
        ImGui::SetNextItemWidth(numW);
        if (ImGui::InputDouble(label, &v, 0.0, 0.0, fmt)) s.params[key] = v;
    };
    num("E1-E2 span mm", "ref_span_mm", refSpan, "%.4f");
    if (three) {
        num("E3 local X mm", "ref_e3_lx", refX, "%.4f");
        num("E3 local Y mm", "ref_e3_ly", refY, "%.4f");
    }
    DatumMeasure meas;
    const bool haveMeas = workflow_.DatumMeasureFor(name, &meas);
    ImGui::BeginDisabled(!haveMeas || (three && !meas.hasE3));
    if (ImGui::Button("Use as reference")) {
        s.params["ref_span_mm"] = meas.spanMm;
        if (three && meas.hasE3) {
            s.params["ref_e3_lx"] = meas.e3lx;
            s.params["ref_e3_ly"] = meas.e3ly;
        }
        visionStatus_ = "datum reference taken from the run at " + meas.at;
    }
    ImGui::EndDisabled();
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("Copy the last run's measurement of this datum into the step:\n"
                          "the E1-E2 span%s. Run the step once on a GOOD part first -\n"
                          "the reference is what every later part is fitted to.",
                          three ? " and where E3 sat in the E1-E2 frame" : "");
    if (haveMeas) {
        if (meas.hasE3)
            ImGui::TextDisabled("last run %s: span %.4f, E3 (%.4f, %.4f)", meas.at.c_str(),
                                meas.spanMm, meas.e3lx, meas.e3ly);
        else
            ImGui::TextDisabled("last run %s: span %.4f", meas.at.c_str(), meas.spanMm);
    } else {
        ImGui::TextDisabled("no run yet - run the step on a good part, then Use as reference");
    }
    if (three) {
        const bool haveRef = refSpan > 0.0 && (refX != 0.0 || refY != 0.0);
        if (!haveRef) {
            ImGui::TextColored(kBad, "NO REFERENCE - a run measures, then fails");
        } else {
            // What E3 buys: angle noise ~ 1 / sqrt(sum r^2) about the centroid,
            // against the two-point 0.5 L^2 (design doc §2).
            const double cx = (refSpan + refX) / 3.0, cy = refY / 3.0;
            const double r2 = cx * cx + cy * cy + (refSpan - cx) * (refSpan - cx) + cy * cy +
                              (refX - cx) * (refX - cx) + (refY - cy) * (refY - cy);
            const double ratio = r2 > 0.0 ? std::sqrt(0.5 * refSpan * refSpan / r2) : 1.0;
            const bool weak = std::fabs(refY) < 0.25 * refSpan;
            ImGui::TextColored(weak ? kWarn : kGood, "angle noise x%.2f of 2 points%s", ratio,
                               weak ? " - E3 is near the E1-E2 line" : "");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("E3 adds precision only through LEVER: the further it sits\n"
                                  "from the E1-E2 line, the less the fitted angle wanders.\n"
                                  "On the line it adds nothing to the angle.");
        }
    }

    // -- the guards and the live datum --
    ImGui::TableSetColumnIndex(2);
    ImGui::SeparatorText("Guards (0 = off) - a breach fails the step");
    ImGui::BeginDisabled(busy);
    num("span tol mm", "span_tol_mm", merged.value("span_tol_mm", 0.0), "%.4f");
    num("theta ref deg", "theta_ref_deg", merged.value("theta_ref_deg", 0.0), "%.3f");
    num("theta tol deg", "theta_tol_deg", merged.value("theta_tol_deg", 0.0), "%.3f");
    if (three) num("residual tol mm", "resid_tol_mm", merged.value("resid_tol_mm", 0.0), "%.4f");
    ImGui::EndDisabled();
    if (merged.value("span_tol_mm", 0.0) > 0.0 && refSpan <= 0.0)
        ImGui::TextColored(kWarn, "span tol needs a reference span");

    ImGui::SeparatorText("Live");
    Datum d;
    std::string why;
    if (workflow_.DatumFor(name, &d, &why)) {
        ImGui::TextColored(kGood, "origin %.4f, %.4f  theta %.4f deg", d.frame.originX,
                           d.frame.originY, d.frame.thetaDeg);
        if (d.points == 3)
            ImGui::TextDisabled("span %.4f  resid %.4f / %.4f / %.4f", d.frame.spanMm,
                                d.resid[0], d.resid[1], d.resid[2]);
        else
            ImGui::TextDisabled("span %.4f mm", d.frame.spanMm);
        ImGui::TextDisabled("%d min left, %s", static_cast<int>(DatumMinutesLeft(d)),
                            d.withDut ? "or until the DUT closes"
                                      : "or the next program start (no DUT)");
    } else {
        ImGui::TextDisabled("%s", why.c_str());
    }
    ImGui::EndTable();
}

// ---- The datum step's point tabs (datum_reference) --------------------------------
// One tab per point - E1 origin / E2 X+ / E3 anchor, green once the point has
// its model AND its view - and everything under the bar (the view and Teach
// here, run options, trial detections, the teach panels) is THAT point's.
//
// The tab items are empty on purpose: the window body below has early returns
// (no model yet, a shared copy) that would otherwise each have to close the tab
// bar too; drawn straight under the bar it reads as the tab's contents.
//
// datumPointSel_ is the selection; datumTabShown_ is what the bar showed last
// frame. A selection made elsewhere (the step form's E1 / E2 / E3 buttons, a
// mode change clamping E3 away) is pushed into the bar with SetSelected, and
// until the bar has taken it the tab still showing does not overwrite it.
void App::DrawDatumPointTabs(const nlohmann::json& merged)
{
    const int nPts = merged.value("mode", std::string("2pt")) == "3pt" ? 3 : 2;
    datumPointSel_ = std::clamp(datumPointSel_, 0, nPts - 1);   // UI state, not the document
    const int force = datumPointSel_ != datumTabShown_ ? datumPointSel_ : -1;

    if (!ImGui::BeginTabBar("dtmPoints")) return;
    static const char* kRole[3] = {"origin", "X+", "anchor"};
    for (int i = 0; i < nPts; ++i) {
        const std::string mk = "model" + std::to_string(i + 1);
        const std::string vk = "view_point" + std::to_string(i + 1);
        const std::string mu = merged.value(mk, std::string());
        const bool hasModel = !mu.empty() && FindVisionModel(session_.VisionModels(), mu);
        const bool hasView  = merged.contains(vk) && merged[vk].is_object() && !merged[vk].empty();
        const bool ready    = hasModel && hasView;
        // ### keeps the tab's id fixed while its "(not taught)" comes and goes.
        char lbl[64];
        std::snprintf(lbl, sizeof(lbl), "  E%d %s%s  ###dtmPt%d", i + 1, kRole[i],
                      ready ? "" : "  (not taught)", i);
        ImGui::PushStyleColor(ImGuiCol_Text, ready ? kGood : kBad);
        const bool open = ImGui::BeginTabItem(
            lbl, nullptr, i == force ? ImGuiTabItemFlags_SetSelected : ImGuiTabItemFlags_None);
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("E%d (%s): %s", i + 1, kRole[i],
                              ready      ? "model and view taught"
                              : hasModel ? "the camera view is NOT taught - Teach here on this tab"
                                         : "no detection model yet - create it on this tab");
        if (open) {
            if (force < 0 || i == force) datumPointSel_ = datumTabShown_ = i;
            ImGui::EndTabItem();
        }
    }
    ImGui::EndTabBar();
}

} // namespace firedog
