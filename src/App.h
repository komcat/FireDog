// App.h : layer 3 (UI) — main loop, Main window + Aux window (own OS window).
// The UI only renders: it reads HardwareManager::Snapshot()/accessors and the
// DataBus. It owns no device and runs no connect — Workflow (layer 2) does that.
#pragma once

#include <array>
#include <chrono>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "imgui.h"

#include "ui/GlHost.h"
#include "ui/Widgets.h"        // MarkIcon (the pt1/pt2 step diagrams)
#include "ui/UiSettings.h"     // QuickIoRow (the Jog window's IO tab rows)
#include "ui/ScriptEditor.h"   // ScriptEditorState (the Scripts page's editor)
#include "command/CommandRegistry.h"   // ParamSpec (schema forms)
#include "command/LuaEngine.h"         // ScriptInfo (Scripts page)
#include "command/Orchestration.h"     // registry + engines + runner, one unit
#include "command/Program.h"
#include "command/Recipe.h"
#include "core/Log.h"
#include "core/MotionMap.h"
#include "core/Employees.h"
#include "core/OeeTracker.h"
#include "core/Product.h"
#include "core/SavedPositions.h"
#include "hardware/HardwareManager.h"
#include "hardware/HardwareConfig.h"
#include "session/ProductSession.h"
#include "workflow/Workflow.h"
#include "core/MosaicConfig.h"
#include "core/PanelSwitches.h"
#include "core/PositionRecords.h"
#include "core/Inspection.h"
#include "core/CycleTimes.h"
#include "mosaic/MosaicDoc.h"
#include "mosaic/MosaicWorker.h"

namespace firedog {

// Which content the Main window shows. Hardware pages are selected via the
// Hardware menu; the editor pages (View menu) REPLACE the whole panel layout
// until closed via their top-right Close button (back to the previous page).
// VisionTeach and AlignNominal are takeovers that are deliberately NOT in the
// View menu: each teaches ONE station or nominal, so the only way in is that
// thing's own button. AlignNominal Closes back to Align and VisionTeach to
// whoever opened it, rather than to prevPage_ (a takeover->takeover switch
// does not update prevPage_).
enum class Page { Overview, Camera, Keithley, CLD, Tec, PSU, Light, Motion, IO, Pneumatic,
                  WatchEdit, TransformEdit, RecipeEdit, Scripts, DutView, Run,
                  Align, VisionTeach, AlignNominal, Needle,
                  DeviceReg, Grip, Tray, Mosaic, Version, Oee, Interlocks };

class AppUpdater;   // update/AppUpdater.h - owned by main(), it outlives App

// One XCAN launch preset (a button on the Run page's Scan band): the step
// ladder + the hexapod_align.lua tunables injected at launch. Five slots;
// right-click a button to edit in the settings modal. Persisted machine-
// global in config/scan_presets.local.json (scan_presets.json fallback).
// Device / feedback topic / trace / exit target + zones are NOT here — they
// come from the button column, the band header, and the Target presets.
struct XcanPreset {
    std::string label   = "Preset";
    bool        enabled = false;        // show as a launch button
    std::string stepsUm = "10,5,2,1";   // coarse -> fine ladder, um
    std::string axes    = "Z,Y,X";      // coordinate-descent order
    double settleMs      = 150.0;       // fresh-sample ceiling
    double settleMinMs   = 0.0;         // floor for slow receivers
    int    freshSamples  = 2;           // new publishes per measure
    int    avgCount      = 3;           // baseline averaging samples
    int    consecLimit   = 3;           // stop dir after N non-improvements
    double sigDropPct    = 15.0;        // hard break on a big relative drop
    double maxTravelUm   = 200.0;       // per-direction travel cap
    double improvePct    = 1.0;         // global-peak recovery threshold
    double minSignal     = 0.0;         // abort if |baseline| below this
    double tolMm         = 0.001;       // move arrival tolerance
    double moveTimeoutMs = 10000.0;
    double velocityMmS   = 1.0;         // scan velocity, set once
    bool   skipOpposite  = true;        // skip -dir after +dir improved
    bool   dirMemory     = true;        // last winning direction first
    bool   reuseSample   = true;        // no re-measure of unmoved points

    bool operator==(const XcanPreset&) const = default;
};
inline constexpr int kXcanPresetCount = 5;

// One XCAN target preset (Target row of the Scan band): exit target + the
// adaptive step-zone range, per product power class. Five slots; left-click
// activates (yellow), RIGHT-click edits in the settings modal. Persisted in
// config/scan_presets.local.json alongside the launch presets. All in uA
// (feedback is amps; injected x1e-6 at launch).
struct XcanTarget {
    bool   enabled    = false;   // show as a Target button
    double targetUa   = 400.0;   // align_exit_threshold
    double zoneLowUa  = 20.0;    // align_zone_low  (adaptive ladder lower limit)
    double zoneHighUa = 400.0;   // align_zone_high (adaptive ladder upper limit)

    bool operator==(const XcanTarget&) const = default;
};

// The built-in slot values (PageRun.cpp): the Run page's modals and the
// Preferences window's XCAN pages both reset a slot to these.
XcanPreset DefaultXcanPreset(int i);
XcanTarget DefaultXcanTarget(int i);

// Which slots the Run page's quick-align band presses: the first-light pass
// (one button, `targetLo`) and the four production passes (`targetHi`), each
// with the `coarse` or `fine` launch preset. Indices into xcanTargets_ /
// xcanPresets_, persisted in scan_presets.local.json beside them. A target of
// kQuickTargetMax is MAX (no exit threshold, the whole ladder) rather than a
// slot - picked by right-clicking a band button, or in Preferences.
inline constexpr int kQuickTargetMax = -1;
struct QuickAlignSlots {
    int targetLo = 1;   // 400 uA by default; kQuickTargetMax = MAX
    int targetHi = 2;   // 3400 uA by default; kQuickTargetMax = MAX
    int coarse   = 0;   // "Coarse" 10,5,2,1 um
    int fine     = 1;   // "Fine"   2,1,0.5 um

    bool operator==(const QuickAlignSlots&) const = default;
};

// One climb-raster launch preset (a button on the Scan band's Climb tab): the
// climb_raster.lua tunables injected at launch. Same five-slot, right-click-to-
// edit shape as XcanPreset, persisted alongside it in scan_presets.local.json.
// Device / feedback topic / trace are NOT here (button column + band header),
// and neither is the TARGET: the climb reads the same active XcanTarget the
// XCAN tab does, because the target is a property of the product's power class,
// not of the search that drives at it. Only the exit FRACTION lives here.
struct ClimbPreset {
    std::string label   = "Preset";
    bool        enabled = false;      // show as a launch button
    double targetPct      = 85.0;     // fraction of the target that ends the run
    double zStepUm        = 1.0;      // climb travel per step
    double maxZUm         = 20.0;     // total climb travel budget
    double zProbePct      = 5.0;      // gain that means "Z alone is still paying" (0 = off)
    int    maxSkips       = 5;        // forced plane search after N skips (0 = unlimited)
    bool   spiral         = false;    // plane scan: false = cross, true = spiral
    double xyStepUm       = 0.5;      // plane grid pitch
    int    xySteps        = 6;        // grid half-width in cells (6 = 13 x 13)
    int    peakDrop       = 2;        // cross: non-improvements that mean "past the peak"
    int    ringsStop      = 2;        // spiral: rings without improvement (0 = full grid)
    double improvePct     = 2.0;      // noise margin on "is this better?"
    double contactDropPct = 10.0;     // plane best this far under the peak = contact (0 = off)
    int    stallPlanes    = 0;        // planes without a new peak before stopping (0 = off)
    std::string zAxis     = "Z";      // the climb axis
    std::string planeAxes = "X,Y";    // the two searched axes
    double settleMs       = 150.0;    // fresh-sample ceiling
    double settleMinMs    = 0.0;      // floor for slow receivers
    double zSettleMs      = 200.0;    // extra wait after a Z step
    int    freshSamples   = 2;        // new publishes per measure
    int    avgCount       = 3;        // baseline averaging samples
    double tolMm          = 0.001;    // move arrival tolerance
    double moveTimeoutMs  = 10000.0;
    double velocityMmS    = 1.0;      // scan velocity, set once
};
inline constexpr int kClimbPresetCount = 5;

// One mosaic tile's textures on the Mosaic page, at three resolutions:
// [0] 1/16 (always resident once seen - the whole picture at fit zoom),
// [1] 1/4 (the preview filed beside each frame), [2] the full frame. The two
// bigger ones are paged in by the viewer as the zoom asks for them and out
// again least-recently-used, so a mosaic of a few hundred 5 MP frames never
// has to fit on the GPU at once. `used` is the frame counter of the last draw.
struct MosaicTileTex {
    unsigned int       tex[3] = {0, 0, 0};
    int                w[3] = {0, 0, 0}, h[3] = {0, 0, 0};
    unsigned long long used[3] = {0, 0, 0};
    bool               requested[3] = {false, false, false};
};

// The access level a page demands. Anything not named in the table is Admin:
// a page added next year is locked until somebody grants it deliberately, which
// is the only default that cannot fail open. Defined in PageLogin.cpp.
UserRole MinRoleFor(Page p);

// The non-page surfaces. A window has no Page to look up, so its level lives
// here beside the table rather than inline at three call sites.
//   Jog commands motion, so it sits with the Motion page.
//   The Program Organizer edits programs, so it sits with the Recipe Editor.
//   The Aux window only ever displays, so an operator may have it.
inline constexpr UserRole kRoleJog = UserRole::Technician;
inline constexpr UserRole kRoleOrg = UserRole::Technician;
//   The header's ACTIVE position variant picks which model every run builds;
//   an operator sees it, a technician changes it.
inline constexpr UserRole kRoleVariant = UserRole::Technician;
inline constexpr UserRole kRoleAux = UserRole::Operator;
//   View Data reads the same records as the DUT Records page, so it sits with it.
inline constexpr UserRole kRoleData = UserRole::Technician;
//   Position Records only views the product's recorded poses - production
//   data, like View Data, so it sits with it.
inline constexpr UserRole kRolePosRecords = UserRole::Technician;
//   The Waffle Tray window picks the active cell and marks cavities used or
//   full - what an operator does as parts come and go. Its Drive here is
//   kRoleJog, like every other move.
inline constexpr UserRole kRoleTray = UserRole::Operator;
//   The Inspection View shows and saves inspect_object's results - what an
//   operator watches while parts are inspected. Its Open folder (leaves the
//   application) is kRoleData.
inline constexpr UserRole kRoleInspection = UserRole::Operator;
//   Inspect Motion only reads recipes, but it reads them step by step - the
//   level that may open the Recipe Editor at all.
inline constexpr UserRole kRoleInspect = UserRole::Technician;
//   Declaring the station DOWN (and bringing it UP) signs the maintenance log:
//   whoever repairs the machine, the level that may move it. The OEE page and
//   the maintenance history only read, so they are Operator.
inline constexpr UserRole kRoleDowntime = UserRole::Technician;
//   Preferences mostly changes how this station DRAWS (theme, font, chart
//   ranges), so anyone signed in may open it - it took over the Overview's old
//   Display block. Its Motion page sets what the Jog window's Tool -> cam
//   starts with, so that page edits only at kRoleJog.
inline constexpr UserRole kRolePrefs = UserRole::Operator;
//   Its Scanning > XCAN pages tune how the align moves a hexapod and when it
//   stops - what the machine knows, so Technician edits them (anyone may read).
inline constexpr UserRole kRoleScanPrefs = UserRole::Technician;
//   The Interlocks window only READS the live rule states - why a move was
//   refused is a troubleshooting question, so it sits with Motion. Editing the
//   rules is the Interlock Editor page (Admin, by the MinRoleFor default), and
//   the timed bypass switches every rule off, so it is Admin too.
inline constexpr UserRole kRoleInterlockView   = UserRole::Technician;
inline constexpr UserRole kRoleInterlockBypass = UserRole::Admin;

// The Preferences window's working copy (WndPreferences.cpp): what the dialog
// edits until OK / Apply. Apply writes back only the fields that differ from
// `prefsBase_` (the values when the window opened or last applied), so an
// untouched field is never rewritten from a stale copy.
struct AppPrefs {
    int   themeIndex = 0;
    int   fontIndex  = 0;
    float fontSize   = 26.0f;
    bool  chartYBands = true;
    std::vector<ChartYBand> chartYBandList;
    int   chartChDefault = 2;    // chart channel(s) at startup: 0 Ch1, 1 Ch2, 2 both
    std::map<std::string, std::string> auxTipLabels;   // Aux tool-tip text by device
    AuxMarkLabels auxMarks;                            // beacon / object mark text
    double      rasterMapLifeS = kRasterMapLifeDefaultS;   // Aux raster heatmap
    std::string rasterMapCmap  = "Viridis";
    double jogRegZOff  = 0.0;    // Jog "Tool -> cam" defaults
    bool   jogRegUnver = true;
    // Scanning > XCAN: machine state in scan_presets.local.json, not
    // UiSettings - Apply writes back the slots that differ and saves that file.
    std::array<XcanPreset, kXcanPresetCount> xcanPresets{};
    std::array<XcanTarget, kXcanPresetCount> xcanTargets{};
    QuickAlignSlots quickAlign;

    // The Preferences window's "anything to apply?" test compares the WHOLE
    // struct, so a field added here can never be left out of it - a hand list
    // once missed three, and their checkboxes silently did nothing.
    bool operator==(const AppPrefs&) const = default;
};

// Hysteresis state for one chart's fixed Y range: the band indices it showed
// last frame (-1 = none / auto-fit). Kept so a signal sitting on a band edge
// does not flip the axis every frame.
struct ChartBandState {
    int lo = -1;
    int hi = -1;
};

// One DUT record flattened for the View Data window: the identity columns plus
// the LAST value written under each non-event key. The append-only log may
// write a key twice (a re-run); a table has one cell per key, and the value
// the part left with is the one that describes it. Values stay json so a
// string, a number and an object all land in the same column honestly.
struct DutDataRow {
    std::string serial, opened, closed, status;
    std::vector<std::string> runs;                 // "kind 'name' - result" lines
    std::map<std::string, nlohmann::json> vals;    // key -> last value
};

// The Jog window's Pos tab: a fixed 3x3 pad of quick moves. Fixed, not
// growable, because it is a reach-without-looking surface — a pad that grows a
// row moves every button an operator had learned the place of.
inline constexpr int kPosPadCols  = 3;
inline constexpr int kPosPadRows  = 3;
inline constexpr int kPosPadSlots = kPosPadCols * kPosPadRows;

class App {
public:
    explicit App(AppUpdater& updater) : updater_(updater) {}
    int Run();

private:
    void Update(float dt);
    void DrawMainWindow();
    void ToggleEditorPage(Page p);   // enter/leave a full-page takeover (View menu + F-keys)
    void SwitchPage(Page p);         // ALL page switches route here (dirty-editor guard)

    // ---- Users & access (docs/user-access-design.md) ----------------------
    // The login gate replaces the whole frame while nobody is logged in, so the
    // menu bar, the F-keys and every window simply do not exist yet — there is
    // no surface left to forget to gate. Definitions in PageLogin.cpp.
    void DrawLoginScreen();
    bool LogIn(const std::string& id, const std::string& pw);
    void LogOut();
    bool CanAccess(Page p) const { return user_.role >= MinRoleFor(p); }
    bool CanUse(UserRole need) const { return user_.role >= need; }
    void DrawUserMenu();          // the User menu (MainWindow.cpp)
    void DrawEmployeeManager();   // admin-only roster window (WndEmployees.cpp)
    // A UI-commanded move, watched to completion. The UI must never block on a
    // move, but a surface that DRIVES somewhere before it can be used (the
    // vision teach page, opened from a station card) has to be able to say "not
    // there yet" — otherwise the operator tunes a detector against whatever the
    // camera happened to see mid-travel. Start it, and the frame reports it on
    // every page until the axes arrive. Definitions in MainWindow.cpp.
    bool StartWatchedMove(const std::string& device, const std::string& posUid,
                          const std::string& what);
    // The same, to a pose given as axis values (a computed one — a waffle tray
    // cell — has no uid). The uid form resolves the position and calls this.
    bool StartWatchedMove(const std::string& device,
                          const std::map<std::string, double>& pose,
                          const std::string& what);
    void UpdateMoveWatch(float dt);   // arrival poll; called from Update()
    void DrawMoveStatusBar();   // the banner, drawn by the main frame
    // The mascot at the right end of the quick strip, animated by what the
    // machine is doing (MainWindow.cpp). The run's OUTCOME is only knowable on
    // the frame orch_.Busy() falls, so these hold it until the next run.
    void DrawStripDog(float height);
    bool   dogWasBusy_    = false;
    bool   dogSad_        = false;   // the last run failed, until the next starts
    double dogHappyUntil_ = 0.0;     // ImGui::GetTime() a completed run hops until
    bool   dogRanProgram_ = false;   // what the run in flight is, for its outcome
    bool   dogRanLua_     = false;

    // ---- OEE (PageOee.cpp, WndMaintenance.cpp; docs/oee-design.md) ----------
    // The record is machine-wide and lives as long as App: Start before the
    // loop (online), End after it (offline). UI-thread only, like session_.
    OeeTracker oee_;
    void UpdateOee();             // from Update(): run edges, DUT units, heartbeat, tower
    void RefreshOeeReports();     // from Update(), while the page is shown
    // True while a run is blocked on the operator — a prompt, a manual adjust,
    // a crosshair pick or a step pause. The tower blinks yellow and the strip
    // dog hops on the same answer.
    bool OperatorWanted() const;
    void DrawOeePanel();          // the OEE page
    void DrawOeeDowntimeForm();   // the DOWN / UP form on that page
    void DrawMaintenanceWindow(); // the maintenance history (floating, from the page)
    // The shown day (local midnight; 0 = follow today) and its reports, cached:
    // rebuilt when the record changes, the day changes, or once a second while
    // today is shown (now moves). A report never runs inside a Draw.
    OeeMs                  oeeDay_      = 0;
    OeeReport              oeeReport_;
    std::vector<OeeReport> oeeWeek_;    // [0] = the shown day, then the six before
    unsigned               oeeRepRev_   = ~0u;
    OeeMs                  oeeRepDay_   = -1;
    double                 oeeRepAt_    = -1.0;
    // The DOWN / UP form. Not a modal: a declaration may be made while a run is
    // blocked on the always-on-top prompt window.
    bool        oeeFormOpen_ = false;
    int         oeeCategory_ = 0;
    char        oeeReason_[512]    = {};
    char        oeeRootCause_[512] = {};
    char        oeeAction_[512]    = {};
    std::string oeeMsg_;
    // The maintenance history window.
    bool        showMaint_   = false;
    int         maintDays_   = 30;
    char        maintSearch_[128] = {};
    std::string maintMsg_;
    void DrawLeftPanel();     // 20% column: hardware status + Preferences button + DUT
    // Active-DUT status + open/close (Overview left, top of the Run deck).
    // `serialScale` = the serial's font size as a multiple of the body size,
    // before it shrinks to fit the row.
    void DrawDutBlock(float serialScale = 2.0f);
    void DrawMiddlePanel();    // main content: build identity + HALCON licence
    void DrawLowerPanel();     // 15%-height strip: log viewer
    void DrawRightPanel();     // 15% column: Overview placeholder
    void DrawJogWindow();      // undocked Jog window (toggled from View menu)
    void DrawJogPanel();       // jog controls: device/velocity/step/direction/keys
    void DrawJogCameraTab();   // Jog window "Camera" tab: camera combo + exposure
    void DrawJogPosTab();      // Jog window "Pos" tab: device + 3x3 quick-move pad
    void DrawJogIoTab();       // Jog window "IO" tab: quick output rows (toggle / pulse)
    // The nine pad slots of one device, created (blank) on first ask. UI state,
    // not the document — a Draw may call it.
    std::vector<std::string>& PosPadSlots(const std::string& device);
    // Camera tab Autofocus button: runs the auto_focus command as a one-step
    // ad-hoc recipe on the engine worker (the sweep blocks; the UI must not).
    void StartQuickAutoFocus();
    void DrawVelocityCombo(std::size_t di);   // shared velocity combo (Jog + Motion page)
    // Camera page — the (single) Pylon camera.
    void DrawCameraListPanel();    // left:   status + connect/disconnect
    void DrawCameraDetailPanel();  // middle: exposure + pixel->mm + preview
    void DrawCameraExposureControls();   // exposure slider+input (page + Jog tab)
    void DrawCameraInfoPanel();    // right:  identity + stream info
    // HALCON's three gates + licence files (Camera info panel). `detail` adds
    // the install, the parsed licences and the errors in full (Overview).
    void DrawHalconPanel(bool detail);
    // Keithley page — the configured SMU (6482 picoammeter or 2602B SourceMeter;
    // the driver is chosen from hardware.json and reached through ISmu).
    std::string KeithleyModelName(); // driver's model name, for headers + legend
    void DrawKeithleyListPanel();    // left:   status + connect/disconnect
    void DrawKeithleyDetailPanel();  // middle: bias + measurement settings + chart
    void DrawKeithleyInfoPanel();    // right:  identity + settings + live values
    // CLD page — the Thorlabs CLD101x laser + TEC controller.
    void DrawCldListPanel();       // left:   status + connect/disconnect
    void DrawCldDetailPanel();     // middle: TEC + laser controls
    void DrawCldInfoPanel();       // right:  identity + live values
    // TEC page — the Arroyo TECSource temperature controller.
    void DrawTecListPanel();       // left:   status + connect/disconnect
    void DrawTecDetailPanel();     // middle: set point + output + live readings + chart
    void DrawTecInfoPanel();       // right:  identity + limits + condition

    // PSU page — the UNI-T UDP3305S 3-channel DC power supply.
    void DrawPsuListPanel();       // left:   status + connect/disconnect
    void DrawPsuDetailPanel();     // middle: per-channel V/I + output switches
    void DrawPsuInfoPanel();       // right:  identity + live values
    // The selected supply's channel controls, shared by the PSU page and the
    // Jog window's PSU tab (compact = narrow-window layout).
    void DrawPsuChannelControls(bool compact);
    void DrawJogPsuTab();          // Jog window: quick access to the PSU fleet
    void DrawPsuPresetRow();       // Jog PSU tab: the three presets (right-click = edit)

    // Light page — the CCS PD3 LED lighting controller.
    void DrawLightListPanel();     // left:   status + connect/disconnect + warnings
    void DrawLightDetailPanel();   // middle: color call-outs + per-channel sliders
    void DrawLightInfoPanel();     // right:  identity + read-back per channel
    void DrawLightCalloutControls();   // color call-out block (Light page + Jog Camera tab)
    // A detection model's "light" call-out, set NOW for judging it on the
    // live image (a LightCalloutPicker click). Queued — no socket I/O here.
    void ApplyLightingNow(const AlignLighting& l);
    // A CameraSetup applied NOW from the UI thread (the recipe editor's helper,
    // later): exposure, the light QUEUED (ApplyLightingNow - no socket I/O),
    // and the filter onto the live Aux view. The worker twin is
    // Workflow::ApplyCameraSetup. docs/camera-setup-design.md.
    void ApplyCameraSetupNow(const CameraSetup& s);
    // Motion page — all motion devices (PI + ACS) on one page. The middle
    // panel is tabbed: "Positions" (saved-position table) and "Mapped Path"
    // (node-edge graph editor + path execution).
    void DrawMotionListPanel();    // left:   device list + live axes + velocity
    void DrawMotionDetailPanel();  // middle: device header + tab bar
    void DrawMotionDevicePicture(const std::string& devName);   // the 250x250 box
    void DrawMotionPositionsPanel();  // right:  saved positions of the selected device
    void DrawMotionPivot(std::size_t devIdx, IMotionController* m);   // PI rotation pivot
    void DrawMotionBuffers(std::size_t devIdx, IMotionController* m); // ACS program buffers
    void DrawMotionProfileTab(std::size_t devIdx, IMotionController* m); // ACS VEL/ACC/DEC/JERK (read-only)
    void DrawMotionReference(std::size_t devIdx, IMotionController* m); // PI reference (FRF)
    void DrawMotionPositionsTab(std::size_t devIdx, IMotionController* m);
    void DrawMotionMapTab(std::size_t devIdx, IMotionController* m);
    void DrawMotionScanTab(std::size_t devIdx, IMotionController* m);
    // No right panel: the live axes moved under the device list, so the
    // saved-position table in the middle gets the width instead.
    // IO page — all IO devices (Ezi-IO + WAGO) on one page.
    void DrawIoListPanel();        // left:   device list + status
    void DrawIoDetailPanel();      // middle: selected device + output toggles
    void DrawIoInputPanel();       // right:  live input pin states
    // Pneumatics page — synthetic slides composed from IO pins.
    void DrawPneumaticListPanel();    // left:   slide list + position
    void DrawPneumaticDetailPanel();  // middle: selected slide + Extend/Retract/Stop
    void DrawPneumaticInfoPanel();    // right:  live output/sensor states
    void DrawWatchEditPanel();        // IO Watch editor (full-page, View menu)
    // Interlock editor (full-page, View menu, Admin): edits ilEdit_, a working
    // copy of the rule set; Apply hands it to Workflow::ApplyInterlocks, Save
    // also writes <root>/config/interlocks.local.json. PageInterlocks.cpp.
    void DrawInterlockEditPanel();
    // The floating Interlocks window (WndInterlocks.cpp, View menu): READ ONLY
    // live rule states, the last refusal, the trip, and the Admin bypass.
    void DrawInterlocksWindow();
    void DrawInterlockTripModal();    // the watch stopped a device (like the safety alert)
    void DrawInterlockMenuBadges();   // menu-bar: BYPASSED countdown, the last refusal
    void DrawTransformEditPanel();    // axis-transform editor (full-page, View menu)
    // Recipe editor (full-page, View menu) — Phase B. B1 browse+run, B2 edit.
    void DrawRecipeEditPanel();       // page body: recipes | step tree | inspector
    void DrawRecipeTreeNodes(const std::vector<RecipeStep>& steps,
                             std::vector<std::size_t>& path, bool elseBranch,
                             const std::vector<std::size_t>& runPath, bool running);
    void DrawRecipeInspector(RecipeStep& s, bool canEdit);
    // CommandSpec::helper -> its window (the inspector's "Open ..." button).
    void OpenCommandHelper(const std::string& helper);
    // The step the Recipe Editor has selected, or nullptr. What a helper
    // window edits: it follows the editor's selection rather than holding a
    // path of its own, which would point at another step after the next edit.
    RecipeStep* EditorSelectedStep();
    // The Dispense helper (WndDispenseHelper.cpp): the selected dispense_run
    // step's motion, shot and inspect settings, laid out under the needle
    // motion drawing.
    void DrawDispenseHelperWindow();
    // The ROI Filter view setup helper (WndRoiFilterView.cpp): the selected
    // roi_filter_view_setup step's exposure, light and ROI filter, beside the
    // live main camera with the step's filter drawn on it.
    void DrawRoiFilterViewHelperWindow();
    // The Vision detect helper (WndVisionDetect.cpp): a detect_object step's
    // X / Y / P ticks and its private detection model, taught with the
    // alignment teach panels (DrawVisionTeachBody). Edits the selected step.
    // A datum_reference step uses the same window with a point strip (E1 / E2
    // / E3, datumPointSel_) on top: the selected point's model and view are
    // what the rest of the window works on.
    void DrawVisionDetectHelperWindow();
    // The datum step's own band: mode, point strip, the reference (+ Use as
    // reference from Workflow::DatumMeasureFor), the guards, the live datum.
    void DrawDatumHelperBand(RecipeStep& s, const nlohmann::json& merged, bool busy);
    // One tab per point (E1 / E2 / E3) under the band; the selected tab is
    // datumPointSel_, and the rest of the window is that point's.
    void DrawDatumPointTabs(const nlohmann::json& merged);
    // Its "Camera position" section: the view taught into the step (Go / Teach
    // here / Clear, the thumbnail) and the run options (safe-Z lift, centring,
    // the manual fallback). Teach here records the pose into the step, the
    // camera's exposure into the step's model and a centre-half thumbnail
    // beside the model (ViewThumbFile).
    // `viewKey` names the step's PointXyz param: "view_point" for detect_object,
    // "view_point<i>" for a datum's point i. `offerCurrent` draws the
    // "Use current position" switch (detect_object's use_current_position).
    void DrawDetectViewSection(RecipeStep& s, const nlohmann::json& merged, VisionModel& m,
                               bool busy, bool canTeach, const std::string& viewKey,
                               bool offerCurrent);
    // Go: the same legs a run takes (safe Z, XY, Z - or one XYZ move), as an
    // ad-hoc recipe of move_axis_to steps, so Busy, Stop and the safety abort
    // come with it.
    // `centring` = draw detect_object's centre-after cells (a datum has none).
    void DrawDetectRunOptions(RecipeStep& s, const nlohmann::json& merged, bool busy,
                              bool centring);
    void StartDetectViewGo(const nlohmann::json& merged, const std::string& viewKey);
    bool EnsureViewThumbTex(PatchTex& pt, const VisionModel& m);   // reloaded on change
    // The detect_object step form's read-only pair: the taught template and
    // the taught view thumbnail of the step's private model, side by side.
    // One model's pair, into the given texture slots (a detect_object's model,
    // or one point of a datum_reference), `tileH` tall.
    void DrawDetectStepThumbs(const std::string& modelUid, PatchTex& tmplTex, PatchTex& viewTex,
                              float tileH);
    std::string AutoNickname(const RecipeStep& s) const;   // live label from params
    void DrawRecipeTreeToolbar(Recipe& r, bool canEdit);   // move/delete row
    // Recipe export / import (ui/pages/RecipeTransfer.cpp, session/RecipeBundle,
    // docs/recipe-transfer-design.md). Both buttons need a clean, idle document:
    // an export reads the step models SyncStepDetectors left on disk, and an
    // import saves everything it writes. `id` keeps the two button sets apart
    // (the step toolbar, and Import alone beside Paste for an empty library).
    void DrawRecipeTransferButtons(const char* id, bool withExport);
    void DrawRecipeTransferMessage();   // the last export / import, under the list's buttons
    void DrawRecipeImportModal();
    void ExportSelectedRecipe();
    void RefreshRecipeImportFiles();
    void LoadRecipeImportFile();        // edImportSel_ -> bundle + default actions + plan
    void ReplanRecipeImport();          // against the document as it is now
    void ApplyRecipeImportNow();
    void DrawRecipePalette(Recipe& r, bool canEdit);
    // Under the palette: every ctx key the recipe's steps declare they write
    // (CommandSpec::outputs), in run order, locations marked with their device;
    // keys the selected step cannot read yet are dimmed. Click copies {key}.
    void DrawRecipeCtxKeys(const Recipe& r);       // searchable add-step column
    bool DrawParamWidget(const CommandSpec& spec, const ParamSpec& p,
                         nlohmann::json& params);   // schema form row
    // DrawParamWidget for a step: a param that may vary per variant
    // (ParamSpec::variant) is edited as the WORKING variant's override when one
    // is set (posVariant_), with a "base" button to drop it; any other param,
    // or base, is the plain row.
    bool DrawStepParam(const CommandSpec& spec, const ParamSpec& p, RecipeStep& s);
    void DrawTeachPositionModal();    // "Teach here" confirm, raised from a form row
    // Overwrite an existing saved position (by uid) with the device's live
    // pose. In place — the uid survives, so every reference to it survives.
    bool TeachPositionByUid(const std::string& device, const std::string& uid);
    bool DrawConditionEditor(nlohmann::json& cond);   // if / loop-while / wait_until
    // A number typed with an SI prefix: a mantissa field + a prefix combo (p n
    // u m - k M), and "800u" / "0.8 mA" / "8e-4" all accepted in the field. The
    // stored value is the plain number (0.0008); the prefix is display only.
    bool InputSiDouble(const char* label, double* v, float width, const char* unit = "");
    void DrawRecipeRunStrip(float height);
    void DrawRecipePromptWindow();    // GLOBAL prompt (recipe + script) — non-modal, always on top
    // The operator's panel switches (core/PanelSwitches.h): edge-detects the
    // inputs every frame from Update() and leaves this frame's presses in
    // panelSwRose_ - the prompt window consumes confirm/cancel and the Run
    // page's strip consumes run, each like its own button; stop is acted on
    // here (a stop needs no page).
    void UpdatePanelSwitches();
    void DrawManualAdjustWindow();    // GLOBAL manual_adjust jog window — non-modal, always on top
    void DrawOperatorNoticeWindow();  // GLOBAL notify_operator window — yellow, OK only, non-modal, on top
    void DrawXcanOperatorWindow();    // GLOBAL xcan_operator window — Quick align buttons, Done / Cancel
    // The window's FORCE PASS takes two presses: the first arms it for this
    // session (id) for a few seconds, the second answers. Runtime only.
    std::uint64_t xopForceArmId_ = 0;
    double        xopForceArmAt_ = 0.0;   // ImGui::GetTime() of the first press
    void DrawAlignPickWindow();       // GLOBAL align_station crosshair pick — non-modal, always on top
    // Alignment page (View menu, full-page): teach a local frame (O1) from two
    // operator-marked features. The capture itself runs through the engines, so
    // teaching and a scripted re-run take the identical code path.
    void DrawAlignPanel();            // page body: procedures | steps | frame
    void DrawAlignListPanel();        // left:   procedures + New/Duplicate/Delete/Save
    void DrawAlignDetailPanel();      // middle: header + step selector + one step
    void DrawAlignFramePanel();       // right:  the derived frame, as a record
    // The middle panel's four steps. The selector on its left says WHERE the
    // procedure stands (a dot per station: taught auto, taught manual, or not
    // taught); the pane on its right draws exactly ONE of the four, because all
    // four stacked is what pushed Run off the bottom of the page.
    void DrawAlignStepSelector(AlignProc& a);
    void DrawAlignStationCard(AlignProc& a, int station);
    void DrawAlignRunPanel(AlignProc& a);     // Run/Stop + the frame's actions
    void DrawAlignCheckPanel(AlignProc& a);   // the guard band + the run history
    void StartAlignmentRun(const AlignProc& a);   // launches alignment_procedure.lua
    // The repeatability sweep: alignment_repeat.lua, which runs the procedure
    // above `n` times through align_run. One engine Start for the whole sweep,
    // so orch_.Busy() stays true throughout and Stop ends it — a UI-side loop
    // that relaunched between iterations would go idle between them and let a
    // second run slip in, which is the bug the program runner's comment names.
    void StartAlignmentRepeat(const AlignProc& a, int n);
    // Station positions taught from the Alignment page are PRIVATE to their
    // procedure: named "algn_<procUid>_<n>" and `hidden`, so they stay out of
    // the Motion page table and the recipe position picker. Teaching updates in
    // place (uid stable); deleting the procedure drops them, or they would
    // linger somewhere nobody looks.
    void TeachAlignStation(AlignProc& a, int station);
    void DropAlignStationPositions(const AlignProc& a);   // stations AND nominal views
    // Write `device`'s live pose into the hidden position named `name`,
    // creating it if new; "" when the device cannot be read. The uid is stable
    // across a re-teach, which is what keeps references alive.
    std::string CapturePrivatePose(const std::string& device, const std::string& name);
    // The camera's FOCUSED view of the nominal itself (its own private
    // position, `_c`), and the computed move that centres the camera on the
    // nominal so that pose can be taught in the first place.
    const SavedPos* AlignNominalCamPos(const AlignProc& a, const AlignNominal& n) const;
    void TeachAlignNominalCamPos(AlignProc& a, AlignNominal& n);
    void GoToAlignNominalCamPos(const AlignProc& a, const AlignNominal& n);
    void DropAlignNominalCamPos(const AlignProc& a, AlignNominal& n);
    void CentreCameraOnNominal(const AlignProc& a, const AlignNominal& n);
    // Nominal teach page (a takeover, reached only from the Alignment page's
    // frame panel). Two crosshair marks on the live image; their MIDPOINT is
    // converted through the LIVE frame into local (O1) and stored on the
    // procedure, so it follows the part instead of the machine.
    // Under Run in the middle panel: the frame's two ACTIONS (probe a local
    // coordinate, drive to it) and the nominals that feed the probe. Separate
    // from DrawAlignFramePanel, which only reports what was taught.
    void DrawAlignFrameActions(AlignProc& a);
    void DrawAlignNominalList(AlignProc& a);
    // The local-frame map under the nominal pane: E1, E2, the O1 axes and every
    // nominal, `sel` highlighted, plus an optional ghost at (gx, gy) - the Tune
    // preview. Read-only; a click on a nominal selects it (alignNomSel_).
    void DrawAlignNominalMap(const AlignProc& a, const AlignNominal* sel,
                             bool ghost, double gx, double gy);
    void DrawAlignNominalPanel();                  // page body (takeover frame)
    void OpenAlignNominalTeach(const AlignProc& a, const std::string& nomUid);

    // Needle page (View menu, full-page): the dispense needle's lever arm — what
    // it currently is, and the button that measures it again. Deliberately a
    // teach-and-report surface with nothing that actuates: the calibration run
    // itself fires a shot, but it does so through the engines behind the
    // procedure's own prompts, not from a UI button.
    void DrawNeedlePanel();
    void StartNeedleCalRun();   // launches needle_calibration.lua

    // Registration page (View menu, full-page): where each device's tool tip is
    // in the camera device's space. The record is machine state on Workflow;
    // this page teaches the tip from the operator's corner marks, shows the
    // record, and drives through it (tool to camera, camera to tool). The check
    // (device_reg_check.lua) is reached from a recipe's device_reg_check_run.
    void DrawDeviceRegPanel();
    // The teach: the operator's corner marks (each with the camera pose it was
    // taken at) and the registered device's pose latched at the first of them
    // become the tip, wherever the device stands. The one writer of the taught
    // pose. Machine state, handed to Workflow's queue and drained in Update.
    void CaptureDeviceRegCorner(double gx, double gy, double gz, bool haveZ);
    void ClearDeviceRegMarks();
    void CompleteDeviceRegTip();
    // The camera view section (main_camera exposure + main_camera_light) of
    // the Capture tab. Its image toolbar is the shared ui/RoiFilter.
    void DrawDeviceRegCameraView();

    // Gripped Object page (View menu, full-page): where the object in a
    // gripper's jaws sits, relative to that gripper's registered tip. The
    // measuring is a recipe step; this page exists to TEACH what a good grip
    // looks like and to SHOW the marks against the tip, which is the one thing
    // a log line cannot do.
    void DrawGripPanel();
    void StartGripMeasureRun(const GripProfile& g);   // launches grip_measure.lua

    // The Waffle Tray page (PageTray.cpp): a grid of positions taught from
    // three corners, with rows, columns and cells switched on and off. The
    // moving is a recipe step (move_to_cell); this page TEACHES the corners
    // and shows which cells a run has taken.
    void DrawTrayPanel();
    // The grid (status, All full / All empty, legend, a button per cell),
    // shared by the page and the floating window: one meaning per click.
    void DrawTrayGrid(WaffleTray* t, bool busy);
    // The floating Waffle Tray window (WndTray.cpp, View menu): the grid of
    // the selected tray beside whatever page is open, so an operator can pick
    // the ACTIVE cell a recipe's move_to_active_cell drives to, and mark
    // cavities used or full as parts come and go.
    void DrawTrayWindow();
    // The floating Position Records window (WndPositionRecords.cpp, View
    // menu): VIEW ONLY - the poses record_position appended for the loaded
    // product, one name at a time, as statistics, histograms, a trend and an
    // X-Y scatter. LoadPositionRecordsView re-reads the folder and the
    // selected name's tail (a view cache, never the document).
    void DrawPositionRecordsWindow();
    void LoadPositionRecordsView(const std::string& dir);
    // The floating Inspect Motion window (WndMotionInspect.cpp, the Run strip's
    // button): every move in what Execute would run - the selected item, else
    // the slot - with its device, target, velocity, approach and exposure.
    void DrawMotionInspectWindow();
    // The ONE writer of a corner, for "Teach here" (the live pose) and the
    // "or taught..." picker alike: both hand in COORDINATES. Stamps the date.
    void TeachTrayCorner(WaffleTray& t, TrayCornerSlot slot,
                         const std::map<std::string, double>& pose, const char* how);
    // Drive the tray's device to cell (r,c) as a watched move. Jog-armed and
    // idle only; a refusal lands in trayMsg_ (and the arm alert when unarmed).
    void GoToTrayCell(const WaffleTray& t, int r, int c);
    // The page's ONE writer of a tray's used cells: the Workflow cursor (what
    // tray_next reads) and the document (what survives a restart) together,
    // so they cannot disagree. `cells` empty = every cell.
    void SetTrayCellsUsed(const WaffleTray& t, const std::vector<TrayCell>& cells,
                          bool used, const char* why);

    // ---- Mosaic page (PageMosaic.cpp; docs/mosaic-design.md) ---------------
    // Large-area capture: an area taught by 3 or 4 corners, walked frame by
    // frame by mosaic_capture (a one-step recipe, like the quick autofocus),
    // and the result viewed, annotated and exported here. The area record is
    // MACHINE state (config/mosaic.local.json) and this page is its only writer.
    void DrawMosaicPanel();
    void DrawMosaicSetup();                // left: folder, areas, corners, plan, capture
    void DrawMosaicView();                 // centre: the picture (pan/zoom/annotate)
    void DrawMosaicSide();                 // right: markers, labels, exports
    // App::Update's share: the capture's start/tile/end events, the worker's
    // decoded tiles (GL uploads, a few per frame), texture paging, exports.
    void UpdateMosaic();
    void OpenMosaic(const std::string& dir, bool live);
    void CloseMosaic();
    void ReleaseMosaicTextures();
    void SaveMosaicCfg();                  // the one writer of config/mosaic.local.json
    void SaveMosaicAnnotationsNow();       // the one writer of annotations.json
    void StartMosaicCapture(const MosaicArea& a);
    // mosaic_calibrate over whatever is under the camera now (Admin: it
    // teaches the machine how its camera sits).
    void StartMosaicCalibrate();
    // A measured camera map becomes a PROPOSAL, never the map in use: the page
    // shows it beside the current one and an Admin applies or discards it.
    // Both measurements land here - the stepping calibration and the fit to a
    // mosaic's seams.
    void ProposeMosaicCal(const double m[4], const std::string& from, const std::string& note);
    // The plan the capture would walk right now: the live camera frame size and
    // pixel map, the calibration if there is one. The page's summary and the
    // view's preview both call this, so they cannot show two different plans.
    MosaicPlan MosaicPlanFor(const MosaicArea& a);
    // Drive the gantry so the camera centre lands on canvas point (cx, cy) of
    // the open mosaic, at the Z its nearest tile was shot at. Jog-armed, idle.
    void GoToMosaicPoint(double cx, double cy, const std::string& what);
    // Drive the gantry back to the pose tile `i` of the open mosaic was SHOT
    // at (its measured X/Y/Z), so the live camera shows what that frame shows.
    // Same gates as GoToMosaicPoint: kRoleJog, jog armed, idle.
    void GoToMosaicTile(int i);
    // ---- Version page (PageVersion.cpp; docs/software-update-design.md) ------
    // This build, and the software update: check GitHub, download, restart into
    // the new version. The update itself is applied by main() after App is
    // gone, so the page only asks for it and closes the application.
    void DrawVersionPanel();

    // The private pose sweep, by the convention the alignment procedures set:
    // the position is named after its owner, so deleting the owner drops it.
    void DropGripPositions(const GripProfile& g);
    // Vision detection teach window (GLOBAL, non-modal — a big live image does
    // not fit the Alignment page's middle column). Opened from a station card;
    // tunes that station's detection model until it finds the feature reliably.
    // Every HALCON-backed control is disabled with the licence reason when
    // HalconDetector::Available() says no.
    //
    // A model is PRIVATE to one station, on the same principle as the private
    // station positions above: parameters and a taught patch only mean anything
    // at the pose and exposure they were tuned at, so there is nothing to share
    // and nothing to name by hand. The model is named `vdet_<procUid>_<station>`
    // and that name IS the ownership record — hence the two maintenance calls.
    void DrawVisionTeachPanel();                         // page body (takeover frame)
    // The page's three-column body (image | chain + method | results, the
    // anchor window, the live re-detect, the filtered preview) for ONE model.
    // The page draws it under its owner strip; the Vision detect helper draws
    // it for a detect_object step's private model - one set of teach panels.
    // `runControls` false = the parameter column leaves out Detect and
    // Reliability, because the caller (the helper) draws them elsewhere.
    void DrawVisionTeachBody(VisionModel& m, bool runControls = true);
    // Creates the station's tier-`tier` model (1..kAlignDetectTiers), switches page.
    void OpenVisionTeach(AlignProc& a, int station, int tier = 1);
    void ResetVisionTeachState();                        // both openers start here
    const VisionModel* StationDetector(const AlignProc& a, int station, int tier = 1) const;
    void DropAlignStationDetectors(const AlignProc& a);  // with the procedure
    void CopyAlignStationDetectors(const AlignProc& src, AlignProc& dst);
    // The same three, one owner further out: a gripped-object profile's private
    // detector. Auto-named vdet_grip_<uid>, so the name is the ownership record
    // exactly as it is for a station.
    const VisionModel* GripDetector(const GripProfile& g) const;
    void OpenVisionTeachForGrip(GripProfile& g);
    void DropGripDetector(const GripProfile& g);
    void CopyGripDetector(const GripProfile& src, GripProfile& dst);
    // Copy a model under a new private name, patch file included; "" on failure.
    std::string CopyVisionModelAs(const VisionModel& src, const std::string& newName);
    // Detection clipboard: Copy takes a model's SETTINGS (method, parameters,
    // pre-process chain, ROI, exposure) plus its patch bytes into memory; Paste
    // writes them into a station tier's OWN private model (created if absent).
    // It never shares a row or a .pgm - the ownership rule stands - and the
    // pasted model's reliability record is cleared: it was earned somewhere else.
    void CopyDetectionToClip(const VisionModel& m, const std::string& from);
    void PasteDetectionToStation(AlignProc& a, int station, int tier);
    void DrawVisionTeachImage(VisionModel& m);           // live image + ROI/box drag
    void DrawVisionCameraFoot(VisionModel& m);           // under the image: camera + zoom
    // ROI, method, chain, the method's form (each a collapsing header), then
    // Detect + Reliability unless `runControls` is false.
    void DrawVisionEdgeForm(VisionModel& m, float itemW);   // stage 2: the extreme edge point
    void DrawVisionTeachParams(VisionModel& m, bool runControls = true);
    // Detect once + Live (+ the licence line), and the statistical run with its
    // Accept & save - the teach page's column and the Vision detect helper's top
    // band both call these, so there is one of each.
    void DrawVisionDetectControls(VisionModel& m, bool busyGate);
    void DrawVisionReliability(VisionModel& m);
    // The three pre-process slots and the picture they produce. Its own function
    // because it is the one band that is not about a method: the chain runs
    // before any of them and belongs to the model, not to the form below it.
    void DrawVisionFilterBand(VisionModel& m);
    // Right column: the matched scene beside the taught patch, the detection as
    // a key/value table, and the status line.
    void DrawVisionResultPanel(const VisionModel& m);
    // The pre-process preview (Preview button + the filtered ROI picture), at
    // the top of the result column.
    void DrawVisionFilterPreview(const VisionModel& m);
    // Recompute the filtered plane (and the overlay built from it) when the
    // chain, the ROI or the frame has moved on. `force` is the Preview button.
    void RefreshVisionPreview(const VisionModel& m, bool force);
    // Load (or synthesise) a model's template patch into `pt`, once per key.
    // False = this method has no picture to show (a blob chain matches a shape).
    // Shared by the teach page, the Alignment page and the manual-pick window:
    // one loader, so the picture an operator is shown at run time is the same
    // one the procedure was authored against.
    bool EnsurePatchTex(PatchTex& pt, const VisionModel& m);
    // The anchor pick, in its own window rather than on the parameter column's
    // thumbnail: there one screen pixel covers several template pixels, so a
    // click was a coarse guess dressed up as a measurement. Opens by itself
    // after a (re-)teach — a fresh patch always has its anchor back at centre.
    void DrawVisionAnchorWindow(VisionModel& m);
    void OpenVisionAnchorPicker();                       // open + refit
    void StartVisionReliabilityRun(const VisionModel& m);   // ad-hoc vision_test recipe
    // Worker->UI hand-off for a finished reliability run. Drains Workflow's
    // queue (the engine's Status ctx is already gone by the time the run reads
    // Completed) and PARKS the result; the page's Accept button is what puts it
    // on the model. Called from Update(), like the other two drains.
    void DrainVisionTestResult();
    // Worker->UI hand-off for the E points, plus the idle fallback that mirrors
    // the SELECTED procedure's taught frame. Update(), like the other drains.
    void DrainAlignPoints();
    // Scripts page (View menu, full-page): list | editor | run info, plus the
    // Lua debugger controls. The editor (design-doc item C4) is an InputText
    // under a syntax-colour overlay — see ui/ScriptEditor.h.
    void DrawScriptsPanel();          // page body: scripts | editor | run info
    void LoadScriptsList();           // session rescan + Scripts page selection sync
    void SyncScriptSelection();       // keep the selection on the same FILE across a rescan
    void SelectScript(int idx);       // list click: dirty guard, then load the file
    void LoadScriptEditor(const std::string& path);   // file -> buffer (drops the old one)
    bool SaveScriptEditor();          // buffer -> file, then rescan (description may change)
    void RevertScriptEditor();        // buffer <- last saved text
    void LexScript();                 // tokens + lint + line table, once per text change
    void VerifyScript();              // CheckLuaSyntax on the buffer, now
    void BuildScriptFdTable();        // completion candidates: registry + LuaFdBuiltins
    void JumpToScriptLine(int line, int col, int len);   // select + scroll + focus
    void DrawScriptEditor(bool thisRunning, bool paused, int execLine);   // the editor child
    void DrawScriptCompletionPopup(); // the tooltip-layer candidate list under the caret
    void DrawScriptModals();          // unsaved-changes guard + New Script
    bool ScriptDirty() const { return !scriptEd_.path.empty() && scriptEd_.text != scriptEd_.saved; }
    // DUT Records viewer (View menu, full-page, read-only) — Phase D2.
    void DrawDutViewPanel();          // serial list | entries table | summary
    void LoadDutList();               // scan the product's data/ for records
    // View Data window (View menu, read-only): every record of the loaded
    // product as ONE table, a row per serial and a column per recorded key,
    // plus a chart of one key across the parts. WndViewData.cpp.
    void DrawViewDataWindow();
    void DrawPositionHistoryWindow();   // the positions change journal + Restore
    // Recipe History (ui/windows/WndRecipeHistory.cpp): one recipe's revisions,
    // what each changed, Restore as unsaved edits.
    void DrawRecipeHistoryWindow();
    void OpenRecipeHistory(const std::string& recipeUid);
    void LoadDataRows();              // scan + flatten every dut.json under data/
    void SortDataRows();              // by dataSortCol_/dataSortAsc_ (header click, reload)
    // Run page (View menu, full-page) — programs = slots of recipes. R1.
    void DrawRunPanel();              // deck | execution + Scan band + log | DUT
    // Granularity follows the deck selection. `teachOnly` (a teach run from the
    // Teach positions window): stop only at those positions (TeachKey), and
    // drop the queue items after the last one that holds any of them.
    void StartDeckRun(RunScope scope, const std::set<std::string>* teachOnly = nullptr);
    void SelectDeckProgram(int idx);     // load a program into the deck (slot 0)
    void SelectDeckSlot(int slot);       // show one slot; drops the node selection
    void RememberDeckSelection();        // persist program uid + slot to UiSettings
    void RestoreDeckSelection();         // re-point the deck after a document load
    // The deck tree, read-only. `startUid`/`endUid` are the cycle captions and
    // arrive EMPTY when the cycle does not resolve, so an invalid one cannot
    // label a row it no longer describes. Design: docs/deck-cycle-design.md.
    void DrawDeckNodes(std::vector<ProgramNode>& items, float rowH, bool running,
                       const std::string& runningNodeUid,
                       const std::string& startUid, const std::string& endUid);
    // ---- Deck cycle: start/end states + per-node pass/fail accents ----
    // A node's last outcome for THIS part. Runtime only, never persisted: a
    // green tick describes one physical part, exactly like a live frame.
    enum class NodeMark { None, Passed, Failed };
    void DrainDeckMarks();     // runner item marks -> deckMarks_ (from App::Update)
    void AdvanceDeckCycle();   // on the run-finished edge: advance, or hold on a fail
    // The cycle as two TOP-LEVEL indices. False (and nothing written) when
    // either uid is empty, does not resolve at the top level, or end sits
    // above start — an invalid cycle is undefined, never half-defined.
    bool DeckCycleRange(const ProgramSlot& slot, int* startIdx, int* endIdx) const;
    // A folder DERIVES its mark from its leaves (only leaves become queue
    // items), so it can never disagree with what it contains.
    NodeMark DeckMarkOf(const ProgramNode& n) const;
    // ---- Cycle values: what the part's recipes wrote into their run ctx ----
    // Recipe ctx does NOT flow between recipes, so this is the UI collecting
    // each finished run's final snapshot into one list for the part.
    void DrainCycleVars();          // engine-idle edge -> cycleVars_ (App::Update)
    // ---- Cycle time (ui/RunTiming.cpp, docs/cycle-time-design.md) ----
    // From Update, AFTER programs.Tick: drains the engine's finished-run
    // timings into the product's history (the ONE writer) and computes
    // cycleEta_. The two Draw* only read cycleEta_.
    void UpdateCycleTimes();
    void DrawRecipeTimeLine();      // the recipe run: ETA / typical / operator time
    void DrawProgramTimeLine();     // the program / slot run: cycle + ETA + its bar
    // "3 / 12  0:42 of ~1:30" for a recipe run bar, and its fraction (time
    // when there is history, else steps).
    float RecipeRunBarFrac(std::size_t leafDone, std::size_t leafTotal) const;
    std::string RecipeRunBarText(std::size_t leafDone, std::size_t leafTotal) const;
    void DrawRunValuesPanel();      // the Run page's right-column "Values" list
    void DrawRunReadouts();         // the pinned instrument readouts under it
    static bool IsOperatorCtxKey(const std::string& key);   // hides engine scratch
    // True for a key under a prefix a COMMAND or standard script writes by
    // default (the registry's ctx_prefix defaults + the scripts' families).
    // A heuristic by name: a user who points ctx_prefix at their own name gets
    // a user key; one who reuses a default prefix gets a system one.
    bool IsSystemCtxKey(const std::string& key);
    // Program Organizer (its own window, opened by the Run deck's Organizer button):
    // recipe library | 1st slot tree | aisle | 2nd slot tree. The ONLY
    // program-editing surface. `panel` is 0 (1st) or 1 (2nd) throughout: each
    // panel shows a slot of its own with a selection of its own, and the aisle
    // moves or copies a selection across.
    void DrawProgramOrganizer();
    // One panel: toolbar, folder knobs, cycle line, the tree, the deferred drop.
    // `other` is the opposite panel's slot (null when hidden) - a drag from
    // there lands here as a MOVE.
    void DrawOrgPanel(ProgramSlot& slot, ProgramSlot* other, int panel);
    // `topLevel` gates the cycle context menu: only a top-level node can be a
    // cycle state, because the folder is what Execute launches.
    void DrawOrgTree(ProgramSlot& slot, std::vector<ProgramNode>& items, bool topLevel,
                     int panel);
    void DrawOrgNodeDropTarget(const std::string& anchorUid, bool intoFolder, int panel);
    // The deferred drop, after the tree draw. A node uid not in `slot` is
    // looked for in `other` and moved across.
    void ApplyOrgDrop(ProgramSlot& slot, ProgramSlot* other, int panel);
    void OrgAddRecipe(const std::string& recipeUid);   // library -> 1st panel, at its selection
    void OrgAddFolder(ProgramSlot& slot, int panel);
    // Land a node at a panel's selection: inside a selected folder (unless
    // `besideFolder`), after a selected row, else at the slot's end. The new
    // node becomes the selection.
    void OrgPlace(ProgramSlot& slot, int panel, ProgramNode n, bool besideFolder = false);
    std::string& OrgSel(int panel) { return panel == 0 ? orgSel_ : orgSel2_; }
    void DrawRunScanBlock();          // shared channel/Target/Trace header + Raster|Climb|XCAN tabs
    void DrawRunXcanBlock();          // XCAN tab: hex-left/right launch presets
    void DrawRunQuickAlign();         // operator band: 5 one-press target+ladder launches
    // The band itself, shared with the xcan_operator window: `blocked` greys
    // every launch, `onLaunch(dev, presetIdx, label)` is the hand-off.
    void DrawQuickAlignBand(bool blocked,
                            const std::function<void(const char*, int, const std::string&)>& onLaunch,
                            bool showStop);
    void DrawRunShotPanel();          // the image box above the DUT block
    // Pause / Resume of the recipe engine (every recipe run and every program
    // queue item runs on it). Shared by the Run strip and the Recipe Editor.
    void DrawPauseButton(ImVec2 size);
    void DrainCapturedView();         // worker -> UI: the captured still -> a texture
    std::string XcanPresetScript() const;   // hexapod_align.lua, the product's copy if any
    std::vector<std::pair<std::string, CtxValue>> XcanPresetKeys(const std::string& device,
                                                                 int presetIdx) const;
    void StartXcanPreset(const std::string& device, int presetIdx);
    void DrawXcanPresetModal();       // right-click settings for a launch preset
    void DrawXcanTargetModal();       // right-click settings for a target preset
    void LoadScanPresets();           // config/scan_presets.local.json -> .json
    void SaveScanPresets() const;
    void DrawRunRasterBlock();        // Raster tab: area-scan launcher (raster_scan.lua)
    void StartRasterScan(const std::string& device);
    void DrawRunClimbBlock();         // Climb tab: hex-left/right launch presets
    void StartClimbPreset(const std::string& device, int presetIdx);
    void DrawClimbPresetModal();      // right-click settings for a climb preset
    void LoadProgramsFromDisk();      // session load + deck selection reset
    void LoadRecipesFromDisk();       // session load + UI selection reset
    void DrawSafetyAlertModal();      // blocking safety alert (E-Stop etc.)
    void DrawExitConfirmModal();      // intercepts the OS close request (X / Alt+F4)
    void DrawAuxWindow();
    // Vision feedback drawn over the Aux window's live image: the detection the
    // detector just made (camera pixels) and the taught/captured E1-E2 marks
    // (machine mm, projected back into the current view). `origin`/`avail` are
    // the IMAGE rect (the window in cover mode, the letterboxed picture in fit
    // mode); `scale` is screen px per camera px.
    void DrawAuxVisionMarks(ImDrawList* dl, const ImVec2& origin, const ImVec2& avail,
                            const ImVec2& center, float scale);
    // Where each stage stands, named against the taught positions — the live
    // pose of gantry-main / hex-left / hex-right matched to the nearest saved
    // position of that device. Bottom-left of the image box; pure readout,
    // drawn straight onto `dl` so it can never eat a click meant for the image.
    void DrawAuxPositionLabels(ImDrawList* dl, const ImVec2& origin, const ImVec2& avail);
    // The registered devices' tool tips, projected onto the live image. Each
    // tip is marked by its NAME and edge arrow only; its height against focus
    // goes on the Z gauge (hex-left's pointer left of the tape, hex-right's
    // right), which with the "no tip:" lines stacks up from the bottom-right
    // corner, `bottomInset` above it - the
    // grip readout's plate sits in that corner. Returns the height it used, so
    // the cursor readout can stack above it. `origin`/`avail` = the window box
    // (where the text stacks), `imgO`/`imgS` = the image rect (where tips land).
    float DrawAuxGripperMarks(ImDrawList* dl, const ImVec2& origin, const ImVec2& avail,
                              const ImVec2& imgO, const ImVec2& imgS, float bottomInset);
    // The last grip measurement (auxGrip_): the object's cross on the image
    // and a plate in the bottom-right corner. Returns the plate's height so
    // the "no tip:" lines can stack above it; 0 when there is nothing shown.
    // Window box for the plate, image rect for the cross (as DrawAuxGripperMarks).
    float DrawAuxGripResult(ImDrawList* dl, const ImVec2& origin, const ImVec2& avail,
                            const ImVec2& imgO, const ImVec2& imgS);
    // The live beacons (plant_beacon) planted on the device posing the picture:
    // a pulse coloured and paced by the nearest tool's height against the
    // beacon, labelled with the minutes left; an edge arrow when off the image.
    // Draw only - reads Workflow::Beacons(), changes nothing.
    void DrawAuxBeacons(ImDrawList* dl, const ImVec2& imgO, const ImVec2& imgS);
    // The live datums (datum_reference) on the device posing the picture: the
    // measured E1/E2/E3 as labelled crosses (edge arrows off the image) and the
    // local X / Y axes as lines through the frame origin. Draw only - reads
    // Workflow::Datums(), changes nothing. docs/datum-reference-design.md §7.
    void DrawAuxDatums(ImDrawList* dl, const ImVec2& imgO, const ImVec2& imgS);
    // Where the CROSSHAIR (the camera centre = the device's axis X/Y) sits in
    // each live datum's local frame, one line per datum, top-centre under the W
    // key box: local x / y and dZ against the frame's focus Z. Draw only.
    void DrawAuxDatumReadout(ImDrawList* dl, const ImVec2& imgO, const ImVec2& imgS);
    // Objects registered to a gripper (grip_register_object): a diamond at the
    // gripper's LIVE tip + (dx, dy), in the gripper's colour, labelled with its
    // height against the focused plane. Nothing when the tip cannot be
    // predicted. Draw only - reads Workflow::GrippedObjects(), changes nothing.
    void DrawAuxGrippedObjects(ImDrawList* dl, const ImVec2& imgO, const ImVec2& imgS);
    void DrawSignalOverlay();  // Keithley readout + chart (floats over the image)
    // The Aux window's COMPACT chart: drawn straight onto `dl` with no plot
    // library and no child window - a trace over the picture that takes no
    // input, so a click on it still reaches the image.
    void DrawAuxCompactChart(ImDrawList* dl, const ImVec2& p0, const ImVec2& size);
    // W/A/S/D at the picture's edge midpoints and R/F (with arrows, violet)
    // bottom-right while jog is armed, lit by each
    // key stroke (jogKeyFlashAt_) - display only, it moves nothing.
    void DrawAuxJogKeys(ImDrawList* dl, const ImVec2& imgO, const ImVec2& imgS);
    void DrawLogPanel();       // log viewer (Logger ringbuffer) — Main lower panel
    void SaveUiSettings();     // persist font choice + size to disk

    // Product manifest (File menu). Load/New replace the session's positions
    // from the product's positions file; Save runs through the manifest
    // entries. Thin wrappers: they also reset the UI selections.
    void DrawProductPopups();  // Load/New modal dialogs (opened from File menu)
    bool LoadProduct(const std::string& name);
    void NewProduct(const char* name);
    void ResetDocumentSelections();   // re-point the UI after a document reload

    GlHost host_;

    // The software updater. NOT owned: main() holds it, because the update is
    // handed to Velopack only after App - and every device it owns - is gone.
    AppUpdater& updater_;

    // Layer 1 owns the hardware; layer 2 orchestrates it. The UI only renders.
    HardwareManager hardware_;
    Workflow        workflow_{hardware_};

    // Layer 2.5 — command registry + both engines + the program runner, as one
    // unit (see Orchestration.h). Declared AFTER workflow_ so it is destroyed
    // FIRST (~RecipeEngine joins its worker thread while Workflow/
    // HardwareManager are still alive — same discipline as SafetyWatch).
    // Commands are registered once in Run() after Workflow::Start; the
    // registry is read-only afterwards. Gate every Run surface on orch_.Busy().
    Orchestration orch_{workflow_, hardware_};

    // The application document: product manifest + saved positions + maps
    // (+ recipes/programs/scripts as they migrate). UI-THREAD ONLY — the
    // engines only ever see a copy, handed over through Env at Start.
    ProductSession session_;

    // UI-side camera texture — frames are pulled from hardware_.Camera() via
    // UpdateCameraTexture() by every view that shows the live image (Aux,
    // Camera page); the isNew flag makes a second call per frame a no-op.
    void UpdateCameraTexture();
    // The pt1/pt2 step diagrams (assets/icons), loaded once on first use — GL
    // has to be up, and every surface that wants them draws long after that.
    // A missing file leaves tex 0, which every drawing path skips.
    void      EnsureMarkIcons();
    MarkIcon  markIcons_[2];
    bool      markIconsTried_ = false;
    // The assets/recipe_icons set, keyed by FILE stem because several commands
    // share a picture. Loaded on first use like the mark icons, and the
    // failures are cached too: a missing PNG costs one warning, not one per
    // frame. nullptr = there is nothing to draw.
    //
    // UiIcon takes the stem (the New/Save/run_execute/Stop button glyphs);
    // StepIcon takes a step TYPE and routes through StepIconFile (ui/Widgets),
    // which owns the command -> picture mapping.
    const MarkIcon* UiIcon(const char* file);
    const MarkIcon* StepIcon(const char* type) { return UiIcon(StepIconFile(type)); }
    std::map<std::string, MarkIcon> stepIcons_;

    unsigned int               cameraTex_ = 0;
    int                        cameraW_ = 0, cameraH_ = 0;
    std::vector<unsigned char> frameBuf_;
    // frameBuf_ as a live ROI filter's input (ui/RoiFilter), with its FrameSeq.
    // Every view filtering the main camera takes its frame from here.
    RoiFilterFrame MainCameraFrame();

    // The Run page's image box: ONE still, captured by a recipe step and held
    // until the next one replaces it. Its own texture rather than a share of
    // cameraTex_ — that one streams, and the whole point of this box is a
    // picture that STOPS while the stage drives on to the next station.
    //
    // Filled only by DrainCapturedView (App::Update), from the Workflow slot a
    // worker parked it in. Nothing here is persisted: a photograph of one
    // physical part means nothing at the next boot, exactly like a taught frame
    // or a deck mark.
    unsigned int runShotTex_ = 0;
    int          runShotW_ = 0, runShotH_ = 0;   // the FRAME's size in pixels
    std::string  runShotLabel_;   // caption the step asked for
    std::string  runShotStamp_;   // when it was taken
    std::string  runShotPath_;    // where it was saved (DUT: record-relative), "" = display-only
    // The BOX's height on screen, dragged by the splitter under it and
    // persisted like every other panel size (0 = seed on the first frame). A
    // fixed height would be wrong for the one thing this box is for: how tall
    // it has to be to read a serial depends on the lens, not on the layout.
    float        runShotPanelH_ = 0.0f;

    // Camera page state: config id (for saving back into hardware.json) and
    // the exposure edit value, pulled from the camera once per connection.
    std::string cameraId_;
    float camExposureUs_ = 0.0f;
    bool  camExpoPulled_ = false;

    // Keithley page state — edit values seeded from config at startup, then
    // re-seeded from the driver once per connection (camera-exposure pattern).
    std::string keithleyId_;       // config instrument name (for saving)
    float keiBias_      = 1.0f;    // bias voltage edit (V)
    float keiNplc_      = 5.0f;    // NPLC edit
    bool  keiAutoRange_ = true;
    int   keiRangeIdx_  = 0;       // index into kKeiRanges (App.cpp)
    int   keiPollMs_    = 0;       // poll interval edit (0 = as fast as possible)
    bool  keiPulled_    = false;

    // CLD page state — same seed pattern (config at startup, then the device's
    // own setpoints once per connection).
    std::string cldId_;            // config instrument name (for saving)
    float cldTempSet_    = 25.0f;  // temperature setpoint edit (deg C)
    float cldCurrentSet_ = 50.0f;  // laser current setpoint edit (mA)
    bool  cldPulled_     = false;

    // TEC page state — the page drives ONE TEC of the fleet at a time (tecSel_,
    // a fleet index, clamped by TecSelected); the set point edit seeds from
    // THAT controller's own set point once per connection or selection.
    int   tecSel_        = 0;
    std::size_t TecSelected();
    float tecTempSet_    = 25.0f;  // set point edit (deg C)
    bool  tecPulled_     = false;
    std::vector<float> tecChartT_, tecChartV_;   // temperature history scratch (chart)

    // PSU page state — edits seed from the device's setpoints at connect
    // (same psuPulled_ pattern as the CLD page).
    // The page drives ONE supply of the fleet at a time (psuSel_, a fleet
    // index, clamped by PsuSelected); the edits re-seed when it changes.
    int   psuSel_     = 0;
    std::size_t PsuSelected();
    float psuVSet_[3] = {5.0f, 5.0f, 3.3f};      // per-channel voltage edits (V)
    float psuISet_[3] = {1.0f, 1.0f, 1.0f};      // per-channel current-limit edits (A)
    bool  psuPulled_  = false;
    // Per-supply, per-channel CV/CC choice (0 = CV, the default; 1 = CC). The
    // supply has no mode switch - the load decides - so this only says which
    // number is the TARGET and which the LIMIT, and which reading the page
    // holds it to. Keyed by PSU name.
    std::map<std::string, std::array<int, 3>> psuModes_;

    // Light page state. The per-channel sliders follow the controller's
    // read-back whenever they are not being dragged; indexed by front-panel
    // channel.
    std::string lightId_;                        // config instrument name
    float       lightPct_[9]   = {};             // per-channel edits (%), [1..8]
    std::string lightSel_;                       // light the call-out buttons drive
    float       lightCallPct_  = 50.0f;          // call-out intensity (%)
    std::string lightErr_;                       // last call-out refusal, shown under the buttons

    // Keithley chart buffers — refreshed once per frame by
    // UpdateKeithleyChartData (from Update); rendered by DrawKeithleyChart in
    // both the Aux overlay and the Keithley page.
    void UpdateKeithleyChartData(float dt);
    void DrawKeithleyChart(const ImVec2& size);
    int                       chartCh_ = 2;   // 0 ch1, 1 ch2, 2 both
    int                       chartChDef_ = 2;   // ...what it starts at (Preferences)
    // Aux view: the text beside each registered tool's tip mark, by device
    // (UiSettings aux_tip_labels, Preferences > Graphic view). AuxTipLabel
    // gives the device's entry, else its full name; "" = the mark alone.
    std::map<std::string, std::string> auxTipLabels_ = DefaultAuxTipLabels();
    std::string AuxTipLabel(const std::string& device) const;
    // ...and what the beacon / gripped-object marks say, plus whether they ride
    // the height gauge (UiSettings aux_mark_labels, Preferences > Graphic view
    // > Beacons & objects).
    AuxMarkLabels auxMarks_;
    // The raster heatmap: the current / last raster_scan's samples, LIVE
    // (copied from Workflow::RasterMapSince in Update whenever it changes),
    // shown on the left of the Aux picture from the scan's start, for as long
    // as it runs, then rasterMapLifeS_ seconds - restarted while the mouse is
    // over it - in the rasterMapCmap_ ImPlot colormap. Frame state, never
    // persisted; the two settings are UiSettings.
    double      rasterMapLifeS_ = kRasterMapLifeDefaultS;
    std::string rasterMapCmap_  = "Viridis";
    RasterMap   auxRaster_;
    bool        auxRasterHave_  = false;
    unsigned long long auxRasterSeq_ = 0;  // Workflow's counter last copied
    bool        auxRasterHover_ = false;   // set by the Draw, read by Update
    double      auxRasterT0_    = 0.0;     // ImGui time it was (re)started
    void UpdateAuxRaster();                // drain + expiry, from Update()
    void DrawAuxRasterMap(ImDrawList* dl, const ImVec2& imgO, const ImVec2& imgS);
    bool                      chartScope_ = true;  // scope look vs classic axes
    std::vector<float>        kT1_, kV1_, kT2_, kV2_;
    std::vector<float>        kX1_, kX2_;      // X shifted to relative time (t - now)
    // Display low-pass: an index into kChartSmooth* (PageKeithley.cpp), 0 = off;
    // persisted. kF*_ are kV*_ through a time-aware EMA, rebuilt each frame by
    // UpdateKeithleyChartData and EMPTY when off. DISPLAY ONLY - the DataBus
    // stream every recipe and scan reads is untouched.
    int                       chartSmooth_ = 0;
    std::vector<float>        kF1_, kF2_;
    // What a chart draws and prints: the smoothed series when on, else raw.
    const std::vector<float>& ChartV1() const { return kF1_.empty() ? kV1_ : kF1_; }
    const std::vector<float>& ChartV2() const { return kF2_.empty() ? kV2_ : kF2_; }
    std::string               ChartSmoothTag() const;   // "LP 0.2 s", "" when off
    void                      DrawChartSmoothCombo();   // the "LP" preset picker
    double                    chartClock_ = 0.0;   // smooth rolling X right-edge
    static constexpr double   kChartWindowSec = 10.0;
    // Fixed Y ranges by magnitude (UiSettings chart_y_bands, Preferences >
    // Charts). ChartBandLimits maps the visible data's [lo, hi] (A) to the
    // axis [yLo, yHi] (A); false = off, or a value inside no band -> auto-fit.
    // State per chart: [0] the ImPlot chart, [1]/[2] the compact chart's
    // channels (it scales each channel on its own).
    bool                      chartYBands_ = true;
    std::vector<ChartYBand>   chartYBandList_ = DefaultChartYBands();
    ChartBandState            chartBandSt_[3];
    bool ChartBandLimits(float dataLo, float dataHi, ChartBandState& st,
                         double& yLo, double& yHi) const;

    // Display settings (theme + font + size), edited only in Preferences >
    // Environment > Display. Theme applies via Theme::Apply; fonts bind to the
    // GlHost font API.
    int   fontIndex_  = 0;       // index into kFonts (see App.cpp)
    float uiFontSize_ = 26.0f;   // current UI font size in px
    int   themeIndex_ = 0;       // index into Theme's theme list

    // Log viewer state — snapshots the Logger ringbuffer, refreshed on change.
    std::vector<LogEntry> logView_;
    size_t                logSeen_ = 0;       // last-seen Logger::Count()
    int                   logMinLevel_ = 2;   // index into level names (2 = Info)
    bool                  logAutoScroll_ = true;

    // Resizable panel sizes in px (0 = seed from a proportion on first frame).
    // Adjusted by the splitter bars in DrawMainWindow; clamped each frame;
    // persisted to UiSettings and shared across all pages.
    float leftW_  = 0.0f;
    float rightW_ = 0.0f;
    float lowerH_ = 0.0f;
    bool  splitterWasActive_ = false;   // to save panel sizes once a drag ends

    // The UI move being watched to completion (see StartWatchedMove). One slot:
    // a second watched move replaces the first, because the operator can only be
    // waiting for the place they asked for LAST. Frame state, not document
    // state — nothing here is persisted.
    struct MoveWatch {
        bool        active = false;
        std::size_t devIdx = 0;
        std::string device;   // display name, for the banner
        std::string what;     // "station 1 of 'calibrate plate'"
        std::vector<std::pair<std::string, double>> targets;
        float       elapsed = 0.0f;   // seconds since the move was commanded
    };
    MoveWatch moveWatch_;

    // A node's LINKED moves (MotionMapNode::links), armed by the Mapped Path
    // page when its device is sent to that node and fired by UpdateMapFollow
    // once the device has ARRIVED: each enabled link a straight watched move,
    // one after another. Dropped - never fired late - when the lead does not
    // arrive, is stopped, or a run starts. Frame state, never persisted.
    struct MapFollow {
        bool        active = false;
        bool        leadDone = false;   // the lead arrived; now driving the links
        std::size_t leadIdx = 0;
        std::string leadDev;
        std::string nodeName;           // the node it was sent to, for the log
        std::vector<std::pair<std::string, double>> leadTargets;
        std::vector<MotionMapLink> pending;   // still to drive, in order
        float       elapsed  = 0.0f;    // since armed
        float       idleNotThere = 0.0f;   // lead settled, path idle, not arrived
    };
    MapFollow mapFollow_;
    // Arm the follow for a move of `devIdx` to `node` (nothing when it has no
    // enabled link). Called right after the lead move was commanded.
    void ArmMapFollow(std::size_t devIdx, const MotionMapNode& node,
                      const std::vector<std::pair<std::string, double>>& targets,
                      const char* nodeName);
    void CancelMapFollow(const char* why);
    void UpdateMapFollow(float dt);   // from Update(), beside UpdateMoveWatch

    // ---- Users & access ---------------------------------------------------
    // The roster is UI-thread-only state, like the session document: it is read
    // once at startup and rewritten only by the User Manager. `user_` with role
    // None is what raises the login gate, so it is the single source of truth
    // for "is anybody here" — never mirror it into a second bool.
    std::vector<Employee> employees_;
    ActiveUser            user_;

    // Login gate fields. loginErr_ says only "employee number or password is
    // wrong": naming which half was right tells a guesser which half to keep
    // trying, and the operator who mistyped learns nothing useful from the
    // distinction anyway.
    char        loginId_[64] = "";
    char        loginPw_[64] = "";
    std::string loginErr_;

    // Preferences window (WndPreferences.cpp; the Overview's Hardware header
    // opens it). Non-modal on purpose: a modal would block the always-on-top
    // prompt window a run may be waiting on. prefsCat_ = the selected page of
    // its category tree.
    bool        showPrefs_ = false;
    int         prefsCat_  = 0;
    AppPrefs    prefsBase_, prefsEdit_;
    std::string prefsMsg_;
    void OpenPreferences();
    void DrawPreferencesWindow();
    AppPrefs CurrentPrefs() const;
    void ApplyPreferences();

    // User Manager window (admin only). usrSel_ indexes employees_ and is
    // re-clamped after every add/remove — a stale index into a shrunk roster
    // would reset the password of whoever moved up into the slot.
    bool        showUsers_ = false;
    char        usrId_[64]   = "";
    char        usrName_[64] = "";
    char        usrPw_[64]   = "";
    int         usrLevel_    = 0;    // 0 Operator, 1 Technician, 2 Admin
    int         usrSel_      = -1;
    bool        usrArmRemove_ = false;   // the armed checkbox in front of Remove
    std::string usrErr_, usrNote_;

    // Main-window page + which motion device is selected.
    // prevPage_ = the hardware page to return to when an editor page closes.
    // selectedMotion_ is ONE selection shared by the Motion page's device list
    // and the Jog window's Jog + Pos tabs: picking a device in either picks it
    // in both, so the page and the pad never disagree about which device is
    // under the operator's hands.
    Page currentPage_    = Page::Overview;
    Page prevPage_       = Page::Overview;
    int  selectedMotion_ = -1;   // absolute index into the HardwareManager motion fleet
    bool showHiddenPos_  = false;   // reveal hidden (system) positions in the table
    // The Motion page's device pictures, by device NAME, loaded lazily once
    // (a miss is cached too, as tex 0); the box's right-click "Reload picture"
    // drops the entry so a newly dropped-in file shows without a restart.
    std::map<std::string, MarkIcon> motionDevPic_;

    // Pivot point editor (Motion page, PI hexapods). The fields re-seed from
    // the controller's cached pivot whenever the device or its read changes
    // (PivotPoint::seq), so typing survives until the next Read / Write.
    double      pivotEdit_[3] = {0.0, 0.0, 0.0};
    int         pivotEditDev_ = -1;
    unsigned    pivotEditSeq_ = 0;
    std::string pivotMsg_;           // last write's outcome, shown under the editor
    bool        pivotMsgErr_  = false;
    std::string bufMsg_;             // last ACS buffer Run/Stop outcome (Motion page)
    bool        bufMsgErr_    = false;
    bool        openRefConfirm_ = false;   // raise the Reference confirmation next frame
    std::string refMsg_;             // last Reference request's refusal (Motion page)

    // Mapped Path tab (Motion page) UI state. The maps themselves live in
    // session_ (persisted to config/maps.local.json): nodes reference saved
    // positions by uid, edges are bidirectional, and path moves run through
    // Workflow's path executor.
    int  mapSel_    = 0;         // selected map for the current device
    int  mapSelDev_ = -1;        // device the selection belongs to (reset on switch)
    bool mapEdgeMode_ = false;   // canvas clicks pick edge endpoints
    std::string mapEdgeFrom_;    // first endpoint picked in edge mode
    std::string mapDragNode_;    // node uid being dragged on the canvas
    std::string mapCtxNode_;     // node uid under the context menu
    int         mapCtxEdge_ = -1;   // edge index under the context menu
    std::string mapSelEdgeA_, mapSelEdgeB_;   // click-selected edge (empty = none)
    std::string mapSelNode_;     // click-selected node (not in edge mode): the
                                 // canvas side panel offers a path or a direct
                                 // move to it
    bool        openMapDirect_ = false;   // arm the direct-move confirm modal
    ImVec2      mapAddAt_ = ImVec2(0.0f, 0.0f);   // canvas spot for "add node here"
    int  mapFrom_ = 0, mapTo_ = -1;    // Go combos (From index 0 = nearest node)
    std::vector<std::string> mapLastPath_;   // last computed path (canvas highlight)
    bool        openMapLinks_ = false;   // the selected node's "Linked moves" popup
    std::string mapLinkDev_;             // its Add row: device ...
    std::string mapLinkPos_;             // ... and that device's position uid
    char mapNameBuf_[32] = "";
    bool openNewMap_ = false, openRenameMap_ = false, openDeleteMap_ = false;

    // IO page: selected device + the output Enable gate (defaults ON per user
    // preference — the checkbox remains as an explicit kill switch).
    int  selectedIo_ = -1;   // absolute index into the HardwareManager IO fleet
    bool ioArmed_    = true;

    // Pneumatics page: selected slide + the same Enable gate.
    int  selectedSlide_ = -1;   // absolute index into the HardwareManager slide fleet
    bool pneuArmed_     = true;

    // IO Watch editor (View menu page): edits a working copy of the io_watch
    // config; Apply rebuilds the live watch, Save also writes config/hardware.json.
    IoWatchConfig watchCfg_;

    // Interlocks (core/Interlock.h). ilEdit_ is the editor's working copy,
    // seeded from Workflow after Start and re-seeded by Revert; ilSel_ the
    // rule on the right; ilDirty_ = edited since the last Apply / Revert.
    IlConfig    ilEdit_;
    int         ilSel_   = -1;
    bool        ilDirty_ = false;
    std::string ilMsg_;              // the editor's last Apply / Save outcome
    bool        showInterlocks_ = false;   // the floating status window
    int         ilBypassMin_    = 5;       // the bypass length the Admin picks

    // Transforms editor (View menu page): the working copy of ALL device
    // transforms (including devices not in the fleet — preserved on Save).
    // Every edit is hot-pushed to Workflow::SetTransforms so the jog panel
    // reflects it immediately; Save also writes config/motion_transforms.json.
    std::map<std::string, AxisTransform> transformCfg_;

    // The Positions tab's selected row, by uid: the toolbar above the table
    // acts on it (Move / Update / Edit / Rename / Hist / Delete) instead of a
    // button per row. A uid rather than an index, so a device switch, a
    // delete or a reorder cannot land the action on a different row.
    std::string posSelUid_;
    // The Positions tab's Variants... popup: the new name, the last outcome,
    // and the variant whose Delete was pressed once (a second press deletes).
    char        posVarBuf_[32] = "";
    std::string posVarMsg_;
    std::string posVarDelArm_;

    // Rename-position dialog (name is a label; the uid never changes).
    bool openRenamePos_ = false;    // row Rename button -> popup handoff
    int  renameRow_     = -1;       // row index in the selected device's list
    char renameBuf_[32] = "";

    // New-position dialog ("+ Add current" asks for the name before saving —
    // an auto "P24" is a row nobody can identify a week later). The live
    // position is captured when OK is pressed, not when the dialog opens.
    bool openNewPos_    = false;
    char newPosBuf_[32] = "";

    // Delete-position confirmation dialog (X button asks before erasing).
    bool openDeletePos_ = false;
    int  deleteRow_     = -1;

    // Move-to-position confirmation (row Move asks before the axes go: the
    // table is dense and a mis-click sends the device somewhere else).
    bool openMovePos_ = false;
    int  moveRow_     = -1;

    // Update-position confirmation (row Upd shows saved vs live per axis and
    // asks; a delta over kPosUpdWarnMm on any axis needs a SECOND press —
    // a taught place overwritten from the wrong pose is the costliest slip
    // this table can make).
    bool openUpdPos_ = false;
    int  updRow_     = -1;
    bool updSecond_  = false;       // first press acknowledged the large delta

    // Edit-position dialog (type the axis values directly and save).
    bool                          openEditPos_ = false;
    int                           editRow_     = -1;
    std::map<std::string, double> editVals_;

    // Teach-position handoff: a PositionUid form row raises the flag, the
    // Recipe Editor panel opens the modal. A flag rather than a direct
    // OpenPopup because the row draws inside the inspector's child window.
    bool        openTeachPos_ = false;
    std::string teachPosDev_;    // motion device the step names
    std::string teachPosUid_;    // the saved position to overwrite in place

    // Camera pixel->mm calibration (loaded from CameraConfig): drives the Aux
    // world-distance overlay and the click-to-move offset.
    float pixelToMmX_ = 0.00248f;
    float pixelToMmY_ = 0.00248f;

    // Aux window view toggles. Click-to-move defaults OFF — it drives the real
    // gantry, so it must be explicitly armed via the checkbox.
    bool showChart_       = true;
    bool enableClickMove_ = false;
    int  auxZStepIndex_   = 2;   // index into kAuxZSteps (WndAux.cpp), default 100um

    // Focus ROI for the live score in the Jog window's Camera tab (px, square;
    // 0 = whole frame). The same value the auto_focus command takes as roi_px —
    // watch the number here, then put it in the recipe step.
    int focusRoiPx_ = 256;

    // Autofocus buttons (Jog window Camera tab + Aux window): sweep distance,
    // step (mm), direction (index into kAfDirections) and the last start
    // rejection. Shared App state, so both surfaces launch the SAME sweep and
    // a range widened in one is the range the other uses.
    float       afRangeMM_  = 0.5f;
    float       afStepMM_   = 0.025f;
    int         afDirIndex_ = 0;   // 0 = Z- (down), see kAfDirections
    std::string afErr_;

    // Jog tab "Tool -> cam" / "Cam -> tool": the registered move_tool_to_camera
    // and move_camera_to_tool commands for the SELECTED device, shown only
    // when it is a registered tool (never for the camera's device), started as a one-step ad-hoc recipe
    // (StartQuickRegMove) exactly like the autofocus button - so every refusal
    // (no registration, rotation guard, unverified, ceiling) is the command's,
    // never a second copy here. The two fields start at the station's defaults
    // (Preferences > Motion, UiSettings jog_reg_*_default: 0 mm and allow
    // unverified, as asked 2026-11-09) on every start and on Apply; an edit in
    // the Jog window lasts until the app closes and is never saved.
    double      jogRegZOff_    = 0.0;    // move_tool_to_camera z_offset_mm
    bool        jogRegUnver_   = true;   // move_tool_to_camera allow_unverified
    double      jogRegZOffDef_  = 0.0;   // ...their defaults (Preferences)
    bool        jogRegUnverDef_ = true;
    std::string regMoveErr_;             // the last start rejection
    void DrawJogRegRow(const std::string& selected);
    void StartQuickRegMove(bool toolToCam, const std::string& tool);

    // Window visibility (View menu) + jog arming.
    bool showAux_  = true;
    bool showJog_  = true;
    bool jogArmed_ = false;   // jog buttons + W/D·A/S·R/F keys active only when armed

    // Jog panel (Overview right panel). Transforms + commands live in Workflow.
    // Its device is selectedMotion_ (shared with the Motion page).
    int jogStepIndex_ = 9;  // index into kSteps (default 100um)
    // Key-stroke feedback (ImGui::GetTime() of the last event; display only):
    // the step readout blinks after a step change, and each direction button
    // lights and fades after its press (click or key). Order: W A S D R F.
    double jogStepFlashAt_   = -1.0e9;
    double jogKeyFlashAt_[6] = {-1.0e9, -1.0e9, -1.0e9, -1.0e9, -1.0e9, -1.0e9};
    // The last ImGui frame on which the Jog tab's keys were LIVE (armed +
    // focused + connected). A frame stamp, not a bool: a closed Jog window or
    // another tab stops stamping, so nothing reads a stale "live".
    int    jogKeysLiveFrame_ = -1;
    int jogRotAxis_   = 0;   // selected rotational axis (0 = first beyond XYZ)
    // The Jog box's position row: the taught position the device is sitting
    // on, and a HOLD on it. Checking the box while at a position keeps its
    // name while the operator jogs away; Upd then writes the live pose into
    // that record and drops the hold. The hold is a uid (a rename survives it)
    // plus the device it was taken on (switching device drops it) — never an
    // index, and never persisted: it describes an edit in progress.
    std::string jogHoldUid_;
    std::string jogHoldDev_;
    std::string jogPosStatus_;       // last Upd, one line for the box
    std::string jogPosStatusFull_;   // the same with from/to, for its tooltip
    double      jogPosStatusUntil_ = 0.0;   // ImGui time the notice leaves the box
    static constexpr double kJogPosStatusSec = 6.0;
    // Upd does not write on the click: it snapshots before/after per axis
    // here and raises the "Update Position" modal, which shows the table and
    // writes on confirm. The snapshot is what gets written — not a fresh
    // read at confirm time — so the numbers the operator approved are the
    // numbers that land.
    struct JogPosUpdate {
        std::string dev, uid, name;
        struct Row { std::string axis; double before, after; };
        std::vector<Row> rows;
        double deltaMM = 0.0;   // XYZ distance
        // The working position variant at the moment Upd was pressed: the
        // write goes there ("" = base), whatever the combo says by confirm.
        std::string variant;
    };
    JogPosUpdate jogUpd_;
    bool jogOpenUpdPos_ = false;   // row -> panel-level OpenPopup handoff
    void DrawJogPositionRow(IMotionController& dev, const std::vector<std::string>& axes);
    void DrawJogUpdatePosModal();

    // Jog window "Pos" tab: device name -> nine saved-position uids ("" = empty
    // slot). Persisted through UiSettings, keyed by name so a fleet reorder
    // does not shuffle the pad. A uid the loaded product does not contain is
    // NOT cleared — the operator switched product, they did not unassign — the
    // button just greys out until that product is back.
    std::map<std::string, std::vector<std::string>> posPad_;
    // Jog window "IO" tab: the quick-output rows (UiSettings quick_io). A row
    // names device + pin, never a fleet index - see QuickIoRow.
    std::vector<QuickIoRow> quickIo_;
    // Jog window "PSU" tab: the three quick presets (UiSettings psu_presets).
    std::array<PsuPreset, kPsuPresetCount> psuPresets_ = UiSettings{}.psuPresets;

    // Per-device velocity selection, shared by the Jog panel and the Motion
    // page so both always show the same value for a device.
    std::map<int, int>    velIndex_;      // device index -> velocity-list index
    std::map<int, bool>   velPushed_;     // device index -> user explicitly set a
                                          // velocity this session ("(device)" before;
                                          // nothing is pushed at connect or exit)
    std::map<int, double> velCustomEdit_; // device index -> custom input-box value
    std::map<int, double> velCustomSet_;  // device index -> applied custom (0 = preset)

    // Motion page: move to a saved position on a DYNAMIC profile (ACC/DEC/JERK
    // from each axis's VEL; IMotionController::MoveAbsoluteDynamic). OFF at
    // every start, deliberately not persisted: the default profile is the safe
    // one and a test option must be chosen each session. The ratios ARE kept
    // (UiSettings dynAccPerVel / dynJerkPerAcc) - they describe the machine.
    bool           motDynOn_ = false;
    DynamicProfile motDyn_;
    std::string    motDynMsg_;            // last dynamic-move refusal / restore result

    // Recipe Editor page (View menu) UI state — the recipes themselves live in
    // session_ (product recipes file, else config/recipes.local.json).
    int                 recipeSel_ = -1;   // selected recipe (editor left panel)
    std::string         recipeStartErr_;   // last Start() rejection message
    // Selected step as a numeric path into the nested step tree; components
    // >= kElsePathBase (App.cpp) address an if-step's else branch.
    std::vector<std::size_t> edStepSel_;
    bool showDispHelper_ = false;   // the Dispense helper window (follows edStepSel_)
    bool showRoiViewHelper_ = false;   // the ROI Filter view setup helper (follows edStepSel_)
    bool showVisionDetHelper_ = false; // the Vision detect helper (follows edStepSel_)
    int  datumPointSel_ = 0;           // that helper on a datum step: E1 / E2 / E3 (0..2)
    int  datumTabShown_ = -1;          // the point tab the bar showed last frame (DrawDatumPointTabs)
    bool focusVisionDetHelper_ = false; // raise the helper next frame (the form's E1/E2/E3 buttons)
    // That helper's preview of the step's filter: its own texture, never the
    // Aux view's (that one shows what a RUN asked for).
    RoiFilterState rfvFilterSt_;
    // Further selected rows beyond edStepSel_ (the ANCHOR: the inspector's
    // step, the palette's insert point). Ctrl-click toggles a row in and out,
    // Shift-click takes the visible range from the anchor. Copy, Delete, Run
    // Step, the moves (^ v > <) and the on/off toggle act on anchor + these.
    // Cleared by every plain click and every edit that does not re-address it
    // (the moves do) — a path is an index into the tree and means nothing once
    // the tree changes under it.
    std::vector<std::vector<std::size_t>> edStepMulti_;
    // A Shift-click is resolved AFTER the tree has drawn (edTreeRows_ is
    // complete only then): the clicked row waits here for one frame.
    std::vector<std::size_t> edShiftTo_;
    bool edShiftPending_ = false;
    void ClearStepSel() { edStepSel_.clear(); edStepMulti_.clear(); }
    void ClickStepRow(const std::vector<std::size_t>& path);   // plain/Ctrl/Shift
    // Anchor + multi in tree order, with any row whose ancestor is also selected
    // dropped (a container carries its subtree; both would copy it twice).
    std::vector<std::vector<std::size_t>> SelectedStepPaths() const;
    // Insert at the palette's target (after the anchor / into it / its else
    // branch / root when nothing is selected) and select what went in.
    void InsertStepsAtSelection(Recipe& r, std::vector<RecipeStep> steps);
    void CopySelectedSteps(const Recipe& r);   // JSON {"steps":[...]} to the OS clipboard
    void PasteSteps(Recipe& r);                // accepts that, a recipe, an array, one step
    // Remove the selection (subtrees included) and clear it; the Delete
    // modal's and Cut's one implementation. Returns how many rows went.
    std::size_t DeleteSelectedSteps(Recipe& r);
    // The tree toolbar's four moves (^ v > <) over the WHOLE selection — the
    // one implementation behind both the buttons and Ctrl+arrow keys, so a
    // button is disabled exactly when its key would do nothing. The selection
    // must be siblings in one list (> and < also need them contiguous); the
    // rows keep their order and stay selected. `apply` false only asks.
    enum class StepMove { Up, Down, In, Out };
    bool MoveSelectedSteps(Recipe& r, StepMove m, bool apply);
    // Space / the toolbar's on-off button: every selected row OFF if any is
    // on, else all on. Acts on every highlighted row, children included.
    void ToggleSelectedStepsEnabled(Recipe& r);
    // Visible tree rows in draw order (rebuilt every frame) — arrow-key
    // navigation walks this list; collapsed children never appear in it.
    std::vector<std::vector<std::size_t>> edTreeRows_;
    bool edScrollToSel_ = false;   // keyboard move: bring selection into view
    // Step mode: Run starts paused at the selected step (or the first leaf);
    // Next executes one leaf at a time. Toggling mid-run pauses/resumes.
    bool edStepMode_ = false;
    // Loop: the Recipe Editor's Run (only - not Run Step / Run From) runs the
    // recipe edLoopCount_ times back to back. The loop in flight: edLoopTotal_
    // runs (0 = none), edLoopDone_ completed, of recipe edLoopUid_. The next
    // run is started by UpdateEditorLoop (App::Update) when the last one
    // COMPLETED; a failure or a Stop ends the loop. Runtime only, not persisted.
    int         edLoopCount_ = 1;
    int         edLoopTotal_ = 0;
    int         edLoopDone_  = 0;
    std::string edLoopUid_;
    bool StartEditorRun(const Recipe& r, std::string* err);   // Run's one start
    void UpdateEditorLoop();                                   // from Update()
    // Editor dialogs/palette state (menu -> popup handoff, like the products).
    int  edAddMode_           = 0;       // palette insert: 0 after, 1 into, 2 else
    int  edConfirmAction_     = 0;       // unsaved-changes guard: 1 leave page, 2 reload
    Page edLeaveTarget_ = Page::Overview;   // where action 1 goes after Save/Discard
    // Width of the editor's inspector column, dragged by the splitter between
    // the step tree and the step form and persisted in UiSettings. Its own
    // field, not the main window's rightW_: the editor is a takeover that
    // replaces that five-region layout, and a step form is a different kind of
    // thing from a hardware info panel.
    float edInspectW_ = 320.0f;
    bool  edInspectSplitting_ = false;   // edge-detect the drag END
    // Width of the recipe list column, dragged by its splitter and persisted
    // (ed_list_w). Long recipe names want it wide, a long step form narrow.
    float edListW_ = 288.0f;
    bool  edListSplitting_ = false;
    // Width of the editor's command palette column, dragged by the splitter
    // between the palette and the step tree. Persisted like the inspector: a
    // long command name wants it wide, a long step list wants it narrow.
    float edPaletteW_ = 300.0f;
    bool  edPaletteSplitting_ = false;
    // Height of the Context keys panel under the command list, dragged by the
    // bar between them and persisted like the palette's width.
    float edKeysH_ = 220.0f;
    bool  edKeysSplitting_ = false;
    bool edOpenRenameRecipe_  = false;
    bool edOpenDeleteRecipe_  = false;
    bool edOpenDeleteStep_    = false;
    bool edOpenTagRecipe_     = false;
    // Recipe import dialog + the export / import result line. Runtime only.
    bool                     edOpenImport_   = false;
    std::vector<std::string> edImportFiles_;          // *.fdrecipe in the transfer folder
    int                      edImportSel_    = -1;
    bool                     edImportLoaded_ = false;
    std::string              edImportErr_;
    RecipeBundle             edImportBundle_;
    std::map<std::string, RecipeImportAction> edImportActions_;   // by source recipe uid
    RecipeImportPlan         edImportPlan_;
    std::string              edTransferMsg_;
    bool                     edTransferBad_  = false;
    char edNameBuf_[64]       = "";
    char edSearchBuf_[64]     = "";      // palette search filter
    // Step tree filter: matching rows are tinted, the rest dimmed - nothing is
    // hidden, so the tree keeps its shape and its numbers. Runtime only.
    char edTreeFilter_[64]    = "";
    int  edTreeHits_          = 0;       // matches drawn last frame
    bool edTreeFilterScroll_  = false;   // the text changed: bring the first hit into view
    char edTagBuf_[160]       = "";      // Tag modal: comma-separated tags
    // Recipe list quick search: name or tag contains this text (case-
    // insensitive). Runtime only - a search, not a way of looking at the
    // library - so unlike the filter below it is NOT persisted.
    char edListFilter_[64]    = "";
    // The recipe list's filter (persisted in UiSettings, see there). A recipe
    // that fails it still draws while SELECTED, dimmed: the editor beside the
    // list is showing it, and a list that cannot say which one would lie.
    bool        edShowHidden_ = false;
    // "loose only": list just the recipes no program deck reaches
    // (command/Program.h WorkingRecipes), for tidying the library.
    bool        edLooseOnly_  = false;
    // How the editor TYPES a DurationMs param: false = ms, true = s. Display
    // only - the step always stores ms. Persisted (ed_duration_sec).
    bool        edDurationSec_ = false;
    // The amount the Tune popup adds to / subtracts from a relative move's
    // delta (move_relative delta_mm, move_relative_global dx/dy/dz_mm) and to
    // each axis of the Motion page's Edit Position dialog (ui/Widgets
    // TuneButton). One app-wide value. Persisted (ed_tune_mm).
    double      edTuneMm_      = 0.01;
    std::string edTagFilter_;
    bool        edTagHide_    = false;
    bool RecipeListed(const Recipe& r) const;   // passes the filter above
    bool RecipeSearchHit(const Recipe& r) const;   // matches edListFilter_
    // The list's groups (persisted): recently OPENED recipe uids, newest
    // first, kept to kEdRecentKeep across products (another product's uids
    // simply do not resolve) and shown up to kEdRecentShow; plus which group
    // headers are open. edRecentSeen_ is the uid the list last noted, so a
    // selection made ANYWHERE (click, New, Paste, another page) is recorded.
    std::vector<std::string> edRecent_;
    std::string edRecentSeen_;
    bool        edRecentOpen_  = true;
    bool        edWorkingOpen_ = true;
    bool        edLooseOpen_   = true;
    static constexpr int kEdRecentShow = 10;
    static constexpr int kEdRecentKeep = 30;

    // Alignment page UI state — the procedures themselves live in session_.
    int  alignSel_      = -1;    // selected procedure
    char alignNameBuf_[48] = "";  // rename field for the selected procedure
    double alignProbeX_ = 0.0;   // right panel's local->machine check inputs
    double alignProbeY_ = 0.0;
    std::string alignStartErr_;  // why the last Run refused to start
    // Which step the middle panel's swappable area is showing. An index into a
    // fixed set of panes (kAlignViewE1 .. kAlignViewCheck, PageAlign.cpp), not a
    // document reference, so it needs no uid. Reset to E1 on every change of
    // selected procedure — a pane left on "Run" while a different, untaught
    // procedure is selected reads as a licence the new one has not earned.
    int alignView_ = 0;
    // How many runs the Frame check pane's repeatability sweep asks for, and
    // the window the Cpk beneath it is computed over. One number for both: the
    // question the sweep answers is "what did THOSE runs do", and a capability
    // figure computed over a different span than the sweep is a different claim.
    int alignRepeatN_ = kAlignRepeatDefault;
    // Which nominal the nominal pane is showing. A UID, never an index: the
    // vector is erased from and appended to while the pane is open, and an
    // index would silently start pointing at a different point. Empty = show
    // the first one.
    std::string alignNomSel_;
    // The nominal pane's inline rename. Inline and not a popup: this layer
    // raises no modal (a run may be blocked on the always-on-top prompt).
    // `alignNomRenameUid_` empty = not renaming.
    std::string alignNomRenameUid_;
    char        alignNomRenameBuf_[48] = "";
    std::string alignNomRenameErr_;
    // The nominal pane's Tune: edit lx/ly by hand, previewed on the map until
    // OK. `alignNomTuneUid_` empty = not tuning. Mode 0 = absolute (the boxes
    // ARE the new lx/ly), 1 = offset (the boxes are added to the current ones).
    std::string alignNomTuneUid_;
    int         alignNomTuneMode_ = 0;
    double      alignNomTuneX_ = 0.0, alignNomTuneY_ = 0.0;

    // Needle page state. The calibration itself lives on Workflow (machine
    // state, not a document) — these are only the run parameters the page
    // injects and the two things it has to remember between frames.
    char   ndlDevice_[32] = "gantry-main";
    char   ndlSlide_[32]  = "Dispenser_Head";
    char   ndlIo_[32]     = "IOBottom";
    char   ndlPin_[32]    = "Dispenser_Shot";
    int    ndlShotMs_     = 300;
    int    ndlSettleMs_   = 500;
    int    ndlPasses_     = 2;
    double ndlClearMm_    = 1.0;
    double ndlFirstClearMm_ = 3.0;
    double ndlGapMm_      = 0.1;
    double ndlLiftMm_     = 1.5;
    double ndlTolMm_      = 0.05;
    double ndlZTolMm_     = 0.05;
    double ndlVTraverse_  = 40.0;
    double ndlVApproach_  = 20.0;
    double ndlVFinal_     = 5.0;
    double ndlVLiftoff_   = 5.0;
    bool   ndlAutofocus_  = true;
    // Devices parked at a saved position (by name) before the calibration
    // starts; persisted in UiSettings.
    std::vector<NeedleClearMove> ndlClearMoves_ = UiSettings{}.ndlClearMoves;
    std::string ndlStartErr_;    // why the last Run refused to start
    // The bootstrap seed: with no calibration at all the first imprint lands a
    // hundred millimetres outside a three-millimetre field of view, so the
    // operator types a tape-measure estimate once and the procedure has
    // somewhere to aim. Saved INVALID — a guess must never read as a calibration.
    double ndlSeedDx_ = 0.0, ndlSeedDy_ = 0.0, ndlSeedDz_ = 0.0;

    // Registration page state. The registrations themselves live on Workflow
    // (machine state, not a document) — these are the selection, the teach in
    // progress, and the check's parameters.
    //
    // The teach is a PAGE flow rather than a procedure script: the operator
    // jogs the camera onto the tool where it stands and marks its corners.
    // Nothing moves the registered device, there is nothing for a recipe to
    // automate, and a second way to create a registration would be a second
    // answer to where the tool is.
    char   regDevice_[32]   = "hex-left";
    char   regRef_[32]      = "gantry-main";
    // The corner marks of the tool, in MACHINE mm, each latched with the camera
    // pose it was taken at (gx/gy and the focused gz) — so the operator may jog
    // between them and a mark still means the same place. Session state, never
    // persisted: the answer they produce is what is kept.
    static constexpr int kRegMarkMax = 4;
    AlignPoint regMark_[kRegMarkMax];
    bool       regMarkHave_[kRegMarkMax] = {false, false, false, false};
    int        regMarkCount_  = 4;    // 2 must be a true diameter; 4 is forgiving
    int        regMarkActive_ = 0;    // which corner the next click lands on
    int        regMarkDrag_   = -1;   // the corner being dragged on the image (MarkPicker)
    // The REGISTERED device's pose, read live at the first mark of a set: the
    // tip is computed at wherever the device stood (t = tip - R*h), so the
    // operator never moves it and never has to know where it is. Latched with
    // both device names, because a mark set taken against one pair means
    // nothing for another. Compute refuses a device that has moved since.
    bool        regMarkPoseHave_ = false;
    RegVec3     regMarkPose_;              // X Y Z, device axes
    RegVec3     regMarkRot_;               // U V W, kept as the taught rotation
    bool        regMarkHasRot_ = false;    // false for a device with no U/V/W
    std::string regMarkDev_, regMarkRef_;
    float      regPx_ = 0.0f, regPy_ = 0.0f, regZoom_ = 1.0f;   // MarkPicker state
    // Width of the right-hand control column, dragged by the splitter and
    // persisted in UiSettings. Its own field rather than the main window's
    // rightW_: this page is a takeover that replaces the five-region layout.
    // The steps carry long explanatory text and the operator's font size
    // moves all of it, so no constant width is right on every station.
    float      regCtlW_ = 430.0f;
    bool       regCtlSplitting_ = false;   // edge-detect the drag END
    // The footprint box on the page's image, as the MarkPicker edits it: seeded
    // from the record every frame it is not being dragged, written back through
    // QueueDeviceReg when a corner drag ends. Floats because the widget takes
    // floats; the record is the double that matters.
    float regBoxW_ = 0.0f, regBoxH_ = 0.0f;
    bool  regBoxDragging_ = false;
    // The image toolbar's live ROI filter (ui/RoiFilter): what the operator
    // chose (persisted in UiSettings) and this view's own texture + scratch.
    // DISPLAY ONLY - the marks are still taken on the camera frame.
    ViewFilter        regFilter_;
    RoiFilterState    regFilterSt_;
    // The camera view the tool is marked under, HARD-CODED to the one camera
    // (main_camera) and its light group, and kept for the next teach.
    // regExposureUs_ 0 = never set on this page (seeded from the camera).
    static constexpr const char* kRegLightName = "main_camera_light";
    double        regExposureUs_ = 0.0;
    AlignLighting regLight_;
    // "Move tool to camera": the registered device driven so its TIP lands
    // where the reference device stands. The Z offset is signed and in the
    // REFERENCE device's axis Z, because which way that counts is a property of
    // the machine (gantry-main's transform inverts Z) and this page must not
    // pretend to know it.
    double regSendZOff_    = 0.0;
    // "Move camera to tool": the same record read backwards. Z opt-in because
    // the tip's reference Z is the height that FOCUSES on it, which is the
    // camera descending toward a tool whose height nothing here knows.
    bool   regLookZ_       = false;
    // A move longer than kRegConfirmMm asks first, in a popup holding the move
    // exactly as it was computed at the click - Confirm issues THAT, so the
    // operator approves the numbers they read. Cleared by Cancel, Confirm, or a
    // run starting (the popup closes itself while orch_.Busy()).
    static constexpr double kRegConfirmMm = 3.0;
    bool        regConfirmOpen_ = false;
    std::string regConfirmDev_;
    std::vector<std::pair<std::string, double>> regConfirmTargets_;
    std::string regConfirmText_;
    std::string regTeachMsg_;   // what the last teach step did, or would not do

    // ---- Gripped Object page ------------------------------------------------
    // The profile list is the document's (session_.Grips()); everything here is
    // the page's own view of it, per the rule that page state lives on App.
    int   gripSel_ = -1;              // index into session_.Grips()
    float gripCtlW_ = 430.0f;         // control column width, persisted
    bool  gripCtlSplitting_ = false;  // edge-detect the drag END
    // The two marks, in MACHINE mm, each latched with the pose it was taken at
    // so the operator may jog between them. Session state, never persisted -
    // only the computed answer is worth keeping, and a mark describes one pick
    // of one part. The same bargain the registration's corner marks make.
    static constexpr int kGripMarkMax = 2;
    AlignPoint gripMark_[kGripMarkMax];
    bool       gripMarkHave_[kGripMarkMax] = {false, false};
    int        gripMarkActive_ = 0;
    float      gripPx_ = 0.0f, gripPy_ = 0.0f, gripZoom_ = 1.5f;
    // Whether the "Camera to tool" button commands Z as well. Off by default,
    // for the reason move_camera_to_tool's axes defaults to XY: that is the leg
    // that drives the lens toward a tool of unknown height.
    bool   gripFocusZ_ = false;
    // Manual offset for the camera's Z on that move, added to the tip's focused
    // height: for an object that sits above or below the tip. Non-zero commands
    // Z on its own, so a typed number never silently does nothing.
    double gripZOffsetMm_ = 0.0;
    // "Camera to tool" was clicked with jog unarmed: raise the alert modal on
    // the next draw. A flag, not an OpenPopup in the lambda, so the popup is
    // opened and drawn in one ID scope. Safe as a modal: the button that sets
    // it is disabled while orch_.Busy(), so no worker is behind a prompt.
    bool   gripOpenArmPopup_ = false;
    // What the page's Measure button injects. They are RUN options, not
    // properties of the object, which is why they live here and not in the
    // profile: a recipe step carries its own.
    bool   gripRunInspect_ = true;
    bool   gripRunLook_    = true;
    bool   gripAutofocus_  = false;
    double gripFocusRangeMm_ = 0.5;
    std::string gripStartErr_;   // why the last Measure refused to start
    std::string gripTeachMsg_;   // what the last teach step did, or would not do

    // ---- Waffle Tray page ----------------------------------------------------
    // The tray list is the document's (session_.Trays()); this is the page's
    // view of it. The consumed-cell shading is read off Workflow each frame.
    int   traySel_ = -1;              // index into session_.Trays()
    float trayCtlW_ = 430.0f;         // control column width, persisted
    bool  trayCtlSplitting_ = false;  // edge-detect the drag END
    bool  trayOpenArmPopup_ = false;  // a Go clicked with jog unarmed: raise the alert
    int   trayLineRow_ = 1, trayLineCol_ = 1;   // the line toggles' spinners (big trays)
    bool  showTray_ = false;          // the floating Waffle Tray window (View menu)
    std::string trayMsg_;             // what the last button did, or would not do

    // ---- Mosaic page ---------------------------------------------------------
    MosaicConfig mosaicCfg_;               // loaded at startup; SaveMosaicCfg writes it
    int          mosaicAreaSel_ = -1;      // index into mosaicCfg_.areas
    char         mosaicDirBuf_[260] = "";  // the save-folder edit
    std::string  mosaicMsg_;               // what the last button did, or would not do
    bool         mosaicOpenArmPopup_ = false;
    float        mosaicLeftW_  = 400.0f;   // column widths, persisted
    float        mosaicRightW_ = 340.0f;
    bool         mosaicSplitL_ = false, mosaicSplitR_ = false;   // drag-END edges
    std::vector<std::string> mosaicFolders_;   // mosaics in the save folder
    bool         mosaicFoldersStale_ = true;
    // The open mosaic: a folder, its capture record and its annotations.
    // Nothing here is persisted but the annotations file itself.
    std::string        mosaicDir_;
    MosaicRecord       mosaicRec_;
    bool               mosaicHaveRec_ = false;
    MosaicAnnotations  mosaicAnn_;
    bool               mosaicLive_ = false;       // the running capture is writing it
    int                mosaicLiveTotal_ = 0;      // tiles in the running capture's plan
    unsigned           mosaicGen_ = 0;            // bumps per open: stale loads are dropped
    std::vector<MosaicTileTex> mosaicTex_;        // index-aligned with mosaicRec_.tiles
    unsigned long long mosaicFrame_ = 0;          // draw counter for the texture LRU
    MosaicWorker       mosaicWorker_;             // decodes + exports off the UI thread
    unsigned           mosaicExportSeen_ = 0;     // last Progress::done reported
    std::string        mosaicExportMsg_;
    std::string        mosaicExportPath_;
    // The view: canvas point at the centre, and screen px per canvas px
    // (0 = fit on the next frame).
    double mosaicVcx_ = 0.0, mosaicVcy_ = 0.0, mosaicVs_ = 0.0;
    int    mosaicTool_ = 0;                 // 0 pan, 1 marker, 2 crop label
    bool   mosaicShowGrid_ = false;         // tile outlines
    bool   mosaicShowOutline_ = true;       // the area's outline
    bool   mosaicDragging_ = false;         // a crop label being dragged out
    double mosaicDragX0_ = 0.0, mosaicDragY0_ = 0.0;
    int    mosaicSelMarker_ = -1, mosaicSelLabel_ = -1;
    int    mosaicSelTile_ = -1;             // index into mosaicRec_.tiles (Tiles mode)
    // The annotation filter (right panel): a name search and one tag. Runtime
    // only; it also picks which crop labels Export crops writes.
    char        mosaicAnnFind_[64] = "";
    std::string mosaicAnnTag_;              // "" = every tag
    int    mosaicExportScale_ = 2;          // index into {1, 2, 4, 8}
    bool   mosaicUseRefined_ = true;        // draw/export at placement.json's positions
    double mosaicCalStepMm_ = 0.5;          // mosaic_calibrate's step
    // The camera map waiting for review. Runtime only: nothing reads it until
    // Apply copies it into mosaicCfg_.cal.
    bool        mosaicCalPendingHave_ = false;
    double      mosaicCalPendingM_[4] = {0.0, 0.0, 0.0, 0.0};
    std::string mosaicCalPendingFrom_;
    std::string mosaicCalPendingNote_;
    std::string mosaicFitDir_;              // the mosaic a running map fit measures

    // Nominal teach page state — the nominals themselves live in session_.
    // Page::AlignNominal IS the "open" flag; nomProcUid_ says which procedure.
    std::string nomProcUid_;              // procedure being taught against
    std::string nomEditUid_;              // nominal being re-taught ("" = a new one)
    char        nomNameBuf_[48] = "";
    // The marks, in MACHINE mm, each latched with the gantry pose it was taken
    // at — so the operator may jog between them and a mark still means the same
    // physical place. Drawn by projecting back through the live pose. 1, 2 or 3
    // of them, and the nominal is their average.
    static constexpr int kNomMarkMax = kAlignNominalTeachMax;
    AlignPoint  nomPt_[kNomMarkMax];
    bool        nomHave_[kNomMarkMax] = {false, false, false};
    int         nomCount_   = 1;          // 1..3 - how many marks are asked for
    int         nomActive_  = 0;          // which mark "Set" will write
    float       nomPx_ = 0.0f, nomPy_ = 0.0f;   // crosshair, camera px
    float       nomZoom_ = 1.5f;          // same default as the pick window
    std::string nomErr_;                  // why the last Save refused

    // Vision teach page state — the models themselves live in session_.
    // Page::VisionTeach IS the "open" flag; visionSelUid_ says which model.
    std::string visionSelUid_;          // model being tuned ("" = none)
    std::string visionOwnerLabel_;      // "calibrate plate  -  station 1 (E1)"
    // Where Close goes: the page belongs to whoever opened it (a station card on
    // Align, a detect step's helper, a grip profile), and a takeover->takeover switch does
    // not update prevPage_.
    Page        visionReturnPage_ = Page::Align;
    // Where the OWNER of this model stands, so the page can drive back there
    // without knowing what an alignment station is. Set by whichever Open*
    // brought us here (a station's private position, or a nominal's camera
    // view); empty when that owner has none taught, which only disables the
    // button.
    std::string visionOwnerDevice_;
    std::string visionOwnerPosUid_;
    // One line of "what just happened", bottom-right. Every action writes it —
    // preview, detect, teach, save, reliability — so the page always answers
    // "did that do anything?" without a trip to the log.
    std::string visionStatus_ = "Ready.";
    // Paint the filtered foreground over the live image. Off, the preview panel
    // is the only view of the chain, and a small panel is a poor place to judge
    // whether a threshold caught the FEATURE or the whole background.
    bool        visionOverlay_ = true;
    // Widths of the middle (parameters) and right (results) columns, dragged by
    // the two splitters and persisted in UiSettings. Their own fields rather
    // than the main window's rightW_: this page is a takeover that replaces
    // that five-region layout entirely. The image column takes the remainder.
    float       visionParamW_ = 380.0f;
    float       visionResultW_ = 300.0f;
    bool        visionParamSplitting_ = false;   // edge-detect the drag END
    bool        visionResultSplitting_ = false;
    // Height of the camera strip under the image (exposure, lighting, zoom),
    // dragged by a horizontal splitter and persisted: the image takes the rest,
    // so the operator trades picture for controls rather than losing either.
    float       visionFootH_ = 0.0f;              // 0 = fit the strip's rows
    bool        visionFootSplitting_ = false;
    // A detection tier's lighting was edited on the Alignment page and is not
    // saved yet; flushed by the page once no widget is active.
    bool        alignLightDirty_ = false;
    float       visionZoom_  = 1.0f;    // magnification over the cover fit
    float       visionFocusX_ = 0.0f;   // camera px the view is centred on
    float       visionFocusY_ = 0.0f;
    // Rubber-band drag over the image. 0 = idle, 1 = dragging the search ROI,
    // 2 = dragging the template box. (The anchor is picked in its own window,
    // never on the live image — see DrawVisionAnchorWindow.)
    int   visionDragMode_ = 0;
    bool  visionDragging_ = false;
    float visionDragX0_ = 0.0f, visionDragY0_ = 0.0f;
    float visionDragX1_ = 0.0f, visionDragY1_ = 0.0f;
    // Last detection + whether to redo it on every new frame. Live is off by
    // default: a full-frame pattern match is not free, and the cost only earns
    // its keep while somebody is actually turning the knobs.
    VisionDetection    visionDet_;
    bool               visionHaveDet_ = false;
    bool               visionLive_    = false;
    unsigned long long visionSeqSeen_ = 0;
    bool               visionSlowWarned_ = false;   // "detect is slow" — say it once
    std::string        visionErr_;                  // last teach/save failure
    int                visionTestRuns_ = 20;
    // A finished reliability run, parked until the operator accepts it. NOT
    // written straight onto the model: whether 20/20 at 0.05 px is good enough
    // is a judgement about this part and this feature, and the person who just
    // watched the run is the one qualified to make it.
    std::string        visionRelUid_;      // which model it belongs to
    VisionReliability  visionRelPending_;
    bool               visionRelHave_ = false;
    // The anchor-pick window (NCC only). Zoom 0 means "fit on the next draw",
    // which is what a freshly taught patch of unknown size needs.
    bool               visionAnchorOpen_ = false;
    float              visionAnchorZoom_ = 0.0f;

    // ---- the pre-process preview -------------------------------------------
    // The filtered plane, as a texture, plus the overlay built from it. Keyed by
    // the chain signature + the ROI + the frame it was computed on, so a draw
    // that runs every frame uploads nothing until something actually changed —
    // the same discipline PatchTex uses. `visionFilterX_/Y_` is the plane's
    // full-frame origin, which is what lets the overlay land on the live image.
    unsigned int visionFilterTex_ = 0;
    unsigned int visionOverlayTex_ = 0;
    int          visionFilterW_ = 0, visionFilterH_ = 0;
    int          visionFilterX_ = 0, visionFilterY_ = 0;
    std::string  visionFilterKey_;   // chain + ROI; "" = nothing computed yet
    unsigned long long visionFilterSeq_ = 0;   // frame the picture was made from
    std::string  visionFilterErr_;   // why the last preview produced nothing
    double       visionFilterMs_ = 0.0;
    // The scene at the last detection, cropped from the RAW frame — what the
    // detector claims to have found, beside the patch it was looking for.
    unsigned int visionCropTex_ = 0;
    int          visionCropW_ = 0, visionCropH_ = 0;
    std::string  visionCropKey_;

    // ---- Aux window vision overlay -----------------------------------------
    // The last detection, aged in Update rather than timed in a Draw: a marker
    // that lingers over a scene the stage has since left is worse than none.
    // Kept as an App member (not a Workflow poll in the draw) so the age and
    // the value can never disagree within a frame.
    VisionDetection    auxDet_;
    unsigned long long auxDetSeq_ = 0;
    float              auxDetAge_ = 1.0e6f;   // seconds since it arrived
    // E1/E2 in MACHINE mm — captured live during a run, else mirrored from the
    // selected procedure's taught frame. Machine space, not pixels, because the
    // two points are captured at different gantry poses: a stored pixel would be
    // meaningless the moment the stage moves.
    AlignPoint alignMarkE_[2];
    bool       alignMarkHave_[2] = {false, false};
    bool       showVisionMarks_ = true;   // Aux checkbox, persisted
    bool       showPosLabels_   = true;   // Aux checkbox, persisted — stage names
    bool       posLabelsHidden_ = true;   // ...and whether `hidden` positions rank
    // Where each registered device's TOOL TIP is, drawn on the Aux image.
    // A readout like the two above, and the same rule as the tip topics: a
    // tip that cannot be predicted draws NOTHING, never a stale cross.
    bool       showGripperMarks_ = true;   // Aux checkbox, persisted
    // The last grip measurement, held on the Aux image until the next one
    // replaces it or the strip's Clear drops it. It is a readout of one run,
    // never the document: the profile's last* is the evidence and this is the
    // picture of it - the object cross, the offset and the verdict. Filled by the App::Update drain (UI thread), and
    // cleared with the product: the profile it names is the product's.
    struct AuxGripReadout {
        bool        have = false;
        std::string name, device, at, why;
        double      cx = 0.0, cy = 0.0, dx = 0.0, dy = 0.0;
        bool        ok = false;
    };
    AuxGripReadout auxGrip_;
    // Which handle of the object's outline a press on the picker took: -1
    // none, 0..3 a corner, 4 the body. The picker latches it here (it keeps no
    // state) so the same press does not also place the crosshair, and the
    // page saves the profile on the release edge.
    int gripBoxDrag_ = -1;
    // Whether the outline is drawn on the page, and whether it answers the
    // mouse. Editing is OFF by default: a box that can be dragged swallows
    // every click on its body, and its body is exactly where the marks the
    // profile is measured by have to be placed. Session-only, like the run
    // options beside them.
    bool gripShowOutline_ = true;
    bool gripEditOutline_ = false;
    // Whether the Aux control strip is expanded. It sits over the picture,
    // so the picture has to be able to win: collapsed it is one button.
    bool       auxPanelOpen_ = true;       // Aux strip, persisted
    bool       auxImgFit_    = false;      // Aux image: false = cover, true = fit; persisted
    bool       auxChartCompact_ = false;   // Aux chart at half size, chart only; persisted
    // The Aux view's live ROI filter (ui/RoiFilter), centred on the image
    // centre (the fixed crosshair). It has NO control on the window: it is set
    // by a run (Workflow::SetLiveViewFilter, drained in Update) or by
    // ApplyCameraSetupNow. RUNTIME ONLY, never persisted - a binary picture
    // left over from yesterday's run would hide the part an operator watches.
    ViewFilter     auxFilter_;
    RoiFilterState auxFilterSt_;
    // Taught-patch thumbnails, one slot per surface that shows one. Each is
    // keyed by what it was built from (VisionModelPatchKey), so a model switch,
    // a re-teach or an anchor drag reloads it and nothing else does.
    PatchTex visionTmpl_;       // vision teach page: the NCC patch + its anchor
    PatchTex visionViewTex_;    // Vision detect helper: the step's view thumbnail
    PatchTex stepTmplTex_;      // Recipe Editor detect_object form: template ...
    PatchTex stepViewTex_;      // ... and view thumbnail
    PatchTex stepDatumTmplTex_[3];   // Recipe Editor datum_reference form: E1..E3 templates
    PatchTex stepDatumViewTex_[3];   // ... and their view thumbnails
    PatchTex alignTmpl_[2];     // grip page ([0]; [1] spare)
    // Alignment page station cards: one thumbnail per station x detection tier,
    // index (station - 1) * kAlignDetectTiers + (tier - 1).
    PatchTex alignTierTmpl_[2 * kAlignDetectTiers];
    PatchTex pickTmpl_;         // the manual-pick window, on the fallback path
    // The detection clipboard (CopyDetectionToClip). Session-only, never
    // persisted: a clipboard that survived a restart would paste settings from a
    // product that is no longer loaded.
    bool        visionClipHave_ = false;
    VisionModel visionClip_;
    std::vector<unsigned char> visionClipGray_;   // the patch, if the model had one
    int         visionClipW_ = 0, visionClipH_ = 0;
    std::string visionClipFrom_;                  // "Bench_white E1 det 1", for the tooltip

    // Scripts page UI state — the scanned list itself lives in session_.
    int                      scriptSel_ = -1;
    float scListW_ = 230.0f;           // script list width, persisted
    bool  scListSplitting_ = false;    // edge-detect the drag END
    // Per-script breakpoints (keyed by path; click a source row to toggle,
    // shift+click for a range from the anchor = last plainly clicked row).
    std::map<std::string, std::set<int>> scriptBps_;
    int scriptBpAnchor_ = -1;
    ScriptEditorState scriptEd_;       // the editor: buffer, tokens, lint, completion
    // Unsaved-changes guard, the Recipe Editor's shape: 1 = select another
    // script (scPendingSel_), 2 = leave the page (scLeaveTarget_), 3 = reload
    // the list. Raised only while the machine is idle — see SwitchPage.
    int  scConfirmAction_ = 0;
    int  scPendingSel_    = -1;
    Page scLeaveTarget_   = Page::Overview;
    bool scNewOpen_       = false;     // New Script name prompt
    char scNewName_[64]   = "";

    // serial|openedAt of the DUT record currently open, so Update can
    // edge-detect a NEW one and drop the taught frames with it.
    std::string dutOpenKey_;

    // DUT block (Overview left panel) + the input-prompt modal's text buffer
    // (barcode scanners type + Enter, so EnterReturnsTrue submits).
    char dutSerialBuf_[64]   = "";
    char promptInputBuf_[128] = "";

    // manual_adjust window: selected kSteps preset, re-seeded from the step's
    // step_um each time the window appears.
    int adjustStepIdx_ = 9;
    // Edge-detect a NEW pending prompt/adjust (the windows are non-modal, so a
    // back-to-back request may arrive while the window is still shown).
    bool promptWasPending_ = false;
    // Panel switches. panelSwRose_ holds THIS frame's presses only: Update()
    // rewrites them, the surface that owns the button consumes them, so a
    // press with nothing on screen to press does nothing - not even to a
    // prompt (or an Execute) that appears later.
    enum PanelSw { kSwConfirm, kSwCancel, kSwRun, kSwStop, kSwCount };
    struct PanelSwitchPin {
        bool prev = false, hasPrev = false;   // no edge until two valid reads
        bool hasEdge = false;
        std::chrono::steady_clock::time_point lastEdge{};
        bool resolved = false;                // the pin name exists on the device
    };
    const std::string& PanelSwName(int k) const;   // the config's pin name for k
    PanelSwitchConfig panelSw_;                // loaded once in Run()
    PanelSwitchPin    panelSwPin_[kSwCount];
    bool              panelSwRose_[kSwCount] = {};
    bool              panelSwFound_  = false;   // the device exists
    bool              panelSwOnline_ = false;   // ... and is connected + read
    // The prompt the switches may answer, and since when it has been shown
    // (PanelSwitchConfig::minShownMs).
    std::string                           promptSwKey_;
    std::chrono::steady_clock::time_point promptShownAt_{};
    // The same for the Operator Notice (notify_operator): the confirm switch is
    // its OK, armed minShownMs after THIS notice id first showed.
    std::uint64_t                         noticeSwId_ = 0;
    std::chrono::steady_clock::time_point noticeShownAt_{};
    // Draws "Switch: <pin>" (dimmed with the reason when it cannot answer)
    // centred in a cell - under a prompt's OK / Cancel and the notice's OK.
    void DrawPanelSwitchHint(int k, float cellX, float cellW, const ImVec4& col,
                             bool onLight = false);
    // The pictures of the pending prompt (ParamType::ImageFile), decoded and
    // uploaded when it appears, keyed by the resolved path; a failed load is
    // cached as tex 0 so it is drawn as missing rather than retried per frame.
    // Released the frame no prompt is pending, so an edited picture is
    // reloaded by the next prompt and nothing outlives the prompt it served.
    std::map<std::string, MarkIcon> promptImageTex_;
    // The step form's ImageFile picker: the folder listing, taken when its
    // combo opens.
    std::vector<std::string> promptImageList_;
    bool adjustWasPending_ = false;
    bool pickWasPending_   = false;
    // The crosshair the align pick window places, in ABSOLUTE camera pixels
    // (the Aux window only ever works in centre-relative offsets). Re-seeded to
    // the image centre on every new request, so OK without a click = no offset.
    float pickPx_ = 0.0f, pickPy_ = 0.0f;
    // Magnification over the cover fit (1.0 = fit). Default 1.5 = zoomed in 50%
    // so a small feature is legible; kept across picks so a chosen zoom serves
    // both stations of a procedure. Wheel over the image, or the footer slider.
    float pickZoom_ = 1.5f;
    // InputSiDouble: the prefix a field shows. While a field is being edited
    // its multiplier is FROZEN (siEditId_/siEditExp_), so typing "5" under u
    // means 5 u however the value moves; siPrefixPick_ remembers a prefix the
    // author picked (or typed) per field, so 0 under u still shows u.
    ImGuiID                siEditId_  = 0;
    int                    siEditExp_ = 0;
    std::map<ImGuiID, int> siPrefixPick_;
    // The pick window on a detection FALLBACK shows the picture the detector
    // was given: its pre-process chain over its ROI (`pickFilt*`, the plane's
    // full-frame origin and size; rebuilt per new frame, throttled), the rest
    // of the frame dimmed. `pickShowFilt_` puts the raw picture back - the
    // operator may need it to see the part at all. `pickViewTex_` is the
    // step's taught-view thumbnail, drawn top-right as the example.
    unsigned int pickFiltTex_ = 0;
    int          pickFiltX_ = 0, pickFiltY_ = 0, pickFiltW_ = 0, pickFiltH_ = 0;
    unsigned long long pickFiltSeq_ = 0;
    double       pickFiltAt_ = 0.0;
    std::string  pickFiltErr_;
    bool         pickShowFilt_ = true;
    PatchTex     pickViewTex_;
    // Set once the operator confirmed Exit; lets the intercepted GLFW
    // should-close flag through so the run loop actually ends.
    bool exitConfirmed_ = false;

    // Scanning tab (Motion page): XCAN parameter fields, injected into
    // hexapod_align.lua via LuaEngine::Env::initialCtx (same channel as
    // recipe ctx_set steps). Defaults = bobcat's XCAN coarse mode.
    int    xcanDevice_     = -1;   // -1 = seed from the page's selected device
    char   xcanTopic_[64]  = "keithley/ch1";
    char   xcanAxes_[32]   = "Z,Y,X";
    char   xcanSteps_[64]  = "10,5,2,1";
    int    xcanSettleMs_   = 300;
    int    xcanConsec_     = 3;
    int    xcanAvg_        = 3;
    double xcanSigDropPct_ = 5.0;
    double xcanTravelUm_   = 200.0;
    double xcanImprovePct_ = 1.0;
    double xcanMinSignal_  = 0.0;
    double xcanExitThr_    = 0.0;   // early-exit threshold (0 = disabled)
    double xcanTolMm_      = 0.001;
    // Per-sample CSV trace (align_trace=1): shared by the Scanning tab and the
    // Run page's XCAN band; lines persist in the daily log file for analysis.
    bool   xcanTrace_      = false;
    // Run-band exit-target slots (align_exit_threshold presets, in uA): the
    // active slot's value stops the scan the moment the feedback reaches it.
    // Left-click activates a slot, right-click edits it in a modal; 0 = off.
    int    rasterTgtSel_   = 0;   // Raster exit-target preset: 0 = 5 uA, 1 = 20 uA
    int    xcanPresetSel_  = 1;   // ACTIVE target slot (xcanTargets_; default 400 uA)
    // MAX: no exit threshold at all — the XCAN ladder runs to its end and
    // parks on the best point (align_exit_threshold 0, adaptive off, since a
    // zone needs a target). A manual maximisation, not a product power class,
    // so it is not a slot: the slot stays selected underneath and a click on
    // any target button turns MAX off. Climb cannot run under it (its target
    // is mandatory) and says so.
    bool   xcanTargetMax_  = false;
    // Run-band raster launcher knobs (raster_scan.lua): slow axis = local X steps down
    // from start, fast axis = local Y sweeps centered (kRasterSlow/FastAxis in
    // PageRun.cpp, passed explicitly); gating stays at the script defaults.
    double rasterSlowSpanUm_ = 40.0;                  // local X- total travel
    double rasterSlowStepUm_ = 4.0;                   // row pitch
    double rasterFastSpanUm_ = 40.0;                  // local Y total width (+/- half)
    double rasterFastStepUm_ = 4.0;                   // sample pitch per row

    // Run page UI state: the deck selection (recipe -1 = slot-level), light
    // edit mode, and the runner's last start rejection. The programs
    // themselves live in session_.
    //
    // deckSlot_ names the ONE slot the deck shows, and is -1 only while the
    // program has no slots at all — there is no "(all slots)" selection and no
    // whole-program run: Execute runs the selected recipe, or that one slot.
    int  progSel_       = -1;
    int  deckSlot_      = -1;
    // The deck selection is a NODE UID, not an index: a slot is a tree now, and
    // an index into a tree means nothing the moment a folder above it opens,
    // closes or is reordered. Empty = slot scope.
    std::string deckNode_;
    bool runEdit_       = false;   // mirrors orgOpen_ (the deck's Organizer button opens it)
    bool showMotionInspect_ = false;   // the strip's Inspect Motion window
    bool motionInspectAll_  = false;   // ...listing every step, not only motion
    // Teach mode (the Run strip's toggle). While on, EVERY recipe launch is a
    // teach run: the recipe is rewritten to its saved-position moves and each
    // arrival prompts fine-tune-and-Save (command/TeachMode.h). Deliberately
    // NOT in UiSettings - a mode that survives a restart would make every
    // launch silently teach - and cleared on LogOut like jogArmed_.
    bool teachMode_     = false;
    // The ACTIVE position variant ("" = base): the ONE answer to "which model
    // is this station building". Every run (the Run page's deck, the Recipe
    // Editor's Run / Run Step / Run From, scripts), every hand-driven surface
    // (Motion table, Teach here, form Go, Jog pad, StartWatchedMove) and every
    // teach uses it. Changed ONLY in the header (DrawStripProductVariant,
    // kRoleVariant, never while busy), through SetActiveVariant. Remembered per
    // product (variantByProduct_, UiSettings) and restored on product load; a
    // name the product no longer declares reads as base.
    // docs/position-variants-design.md.
    std::string posVariant_;
    std::map<std::string, std::string> variantByProduct_;   // product name -> variant
    void SetActiveVariant(const std::string& v);   // the one writer (+ persist)
    // The header's product name + variant combo, after the page buttons.
    void DrawStripProductVariant(float height);
    // The variant combo itself (base + the declared variants).
    void DrawPosVariantCombo(const char* id, float width, bool enabled);
    // The ONE place a launch's StartOpts pick up the toggle; every Run/Execute
    // surface builds its opts from this, or one of them forgets the flag.
    RecipeEngine::StartOpts RecipeStartOpts() const;
    // Teach positions window (WndTeachPick.cpp): the deck's Teach run opens it
    // instead of starting, lists every position the run would stop at, and
    // starts with the ticked ones. Runtime only, like teachMode_. The rows
    // follow the deck selection (teachPickProg_/Slot_/Node_/Scope_ say which
    // one they were built for) and keep their ticks across a rebuild by key.
    struct TeachPickRow {
        std::string key, device, uid, name;
        int  stops   = 0;      // how many times the run arrives there
        bool checked = true;
        bool untaught = false; // a placeholder: unticked, the run is refused
    };
    bool                      showTeachPick_  = false;
    int                       teachPickProg_  = -1;
    int                       teachPickSlot_  = -1;
    std::string               teachPickNode_;
    RunScope                  teachPickScope_ = RunScope::Slot;
    std::string               teachPickLabel_;
    std::vector<TeachPickRow> teachPickRows_;
    std::string               teachPickErr_;
    void OpenTeachPick();
    void RebuildTeachPick();
    void DrawTeachPickWindow();
    // Per-node outcome of the current part's cycle, cleared ONLY by running the
    // start state (App::StartDeckRun). Not in the document and not in
    // UiSettings — see NodeMark above.
    std::map<std::string, NodeMark> deckMarks_;
    // The part's measurements, keyed by ctx key, with the recipe that wrote it.
    // Cleared on the SAME boundary as deckMarks_ — running the start node — so
    // the ticks and the numbers can never describe two different parts.
    struct CycleVar {
        std::string value;    // already formatted (CtxValueToString)
        std::string source;   // recipe name that last wrote it
    };
    std::map<std::string, CycleVar> cycleVars_;
    // Values panel filter: show only keys a recipe author named, hiding the
    // program context commands and standard scripts write under their default
    // prefixes (frame_*, pos_*, xcan_* ...). Persisted in UiSettings.
    bool runValsUserOnly_ = false;
    std::vector<std::string> sysCtxPrefixes_;   // built once, see IsSystemCtxKey
    // Instrument readouts pinned under the Values list: DataBus topics chosen
    // by the operator (persisted in UiSettings), with the last value pulled
    // for each. Refreshed on a timer, not per frame — these are glanced at,
    // and the streams behind them poll at hundreds of ms anyway.
    std::vector<RunReadout>  runReadouts_;
    std::vector<double>      runReadoutVals_;     // parallel to runReadouts_
    std::vector<bool>        runReadoutHas_;      // stream has published at all
    double                   runReadoutAt_ = 0.0; // ImGui::GetTime() of the last pull
    bool engineWasRunning_ = false;   // edge-detect ONE recipe finishing
    // Cycle time (docs/cycle-time-design.md). The store follows the product's
    // data folder; cycleEta_ is rebuilt every frame in UpdateCycleTimes and
    // only READ by a Draw. The queue sums are cached on (run seq, item index,
    // store seq) - a x1000 folder must not be re-summed per frame.
    struct CycleEta {
        // The recipe engine's run (running now, or the last one).
        bool          have    = false;
        bool          running = false;
        bool          timed   = false;
        const char*   untimedWhy = "";   // "teach run" / "dry run" / "started from a step"
        bool          waiting = false;   // blocked on the operator right now
        std::int64_t  elapsedMs = 0, waitMs = 0;
        CycleEstimate est;               // n == 0: no history for this version
        float         frac     = -1.0f;  // time-based progress; < 0 = none
        std::int64_t  remainMs = -1;     // < 0 = unknown
        std::int64_t  overMs   = 0;      // machine time past the median
        // The program / slot queue.
        bool          prog        = false;   // a queue run exists to describe
        bool          progRunning = false;
        bool          progTimed   = false;   // not teach / all-dry
        std::int64_t  progElapsedMs = 0, progWaitMs = 0;
        std::int64_t  progTotalMs  = -1;     // expected whole run (< 0 unknown)
        std::int64_t  progRemainMs = -1;
        std::size_t   progUnknown  = 0;      // items with no history (ETA is a floor)
        float         progFrac     = -1.0f;  // machine-time progress; < 0 = none
    };
    CycleEta       cycleEta_;
    CycleTimeStore cycleStore_;
    std::uint64_t  cycleQSeq_ = 0, cycleQStoreSeq_ = 0;
    std::size_t    cycleQIndex_ = ~std::size_t{0};
    bool           cycleQActive_ = false;   // the LAST item ends without an index change
    std::int64_t   cycleQDoneWallMs_ = 0, cycleQDoneWaitMs_ = 0, cycleQDoneMachineMs_ = 0;
    std::int64_t   cycleQPendTypicalMs_ = 0, cycleQPendMachineMs_ = 0;
    std::size_t    cycleQPendUnknown_ = 0;
    std::string    cycleWriteErr_;   // last append failure, logged once per message
    // The node the ACTIVE run was launched on ("" = slot scope). Recorded at
    // Start because the deck stays clickable during a run: advancing off
    // deckNode_ afterwards would step from wherever the operator clicked while
    // watching, not from what actually ran.
    std::string runNodeUid_;
    bool        runWasActive_ = false;   // edge-detect the runner going idle
    bool runOpenLoad_   = false;   // request to open the Load Program modal
    // ---- Program Organizer window ----
    // Its own window (multi-viewport: drag it to a second monitor) rather than a
    // page, so the deck and the DUT panel stay readable behind it while a
    // program is reshaped. Its slot selection is its OWN: reorganising slot 3
    // must not drag the operator's deck off the station they are running.
    bool        orgOpen_  = false;
    int         orgSlot_  = -1;      // 1st panel's slot (-1 = follow the deck)
    std::string orgSel_;             // 1st panel's selected node uid
    // The 2nd panel: another slot of the same program (or the same slot twice)
    // beside the first, so a node can be moved or copied across through the
    // aisle buttons or by drag. Its slot and selection are its own.
    bool        orgTwo_   = true;
    int         orgSlot2_ = -1;
    std::string orgSel2_;
    int         orgAddPanel_ = 0;    // where the library's add / double-click lands
    // The node clipboard (Cut / Copy / Paste on either panel's toolbar). One
    // subtree; a paste inserts a CLONE with fresh uids, so it can be pasted
    // twice and neither copy answers to the original's name.
    std::vector<ProgramNode> orgClip_;
    char        orgSlotNameBuf_[48] = "";   // a panel's Rename popup (one open at a time)
    char        orgFilter_[64] = ""; // recipe-library filter box
    // A drag-drop landing is RECORDED during the tree draw and applied after
    // it: an insert reallocates the very vector the recursion is walking, so
    // acting on the spot leaves the loop holding a dangling ProgramNode&.
    float       orgLibW_ = 240.0f;   // recipe-library column, dragged + persisted
    bool        orgLooseOnly_ = false;   // library lists only recipes no program uses
    bool        orgSplitting_ = false;   // edge-detect the drag END
    std::string orgDropRecipe_;      // library payload (recipe uid)
    std::string orgDropNode_;        // tree payload (node uid being moved)
    std::string orgDropAnchor_;      // where it lands ("" = slot end, top level)
    bool        orgDropInto_    = false;   // anchor is a folder: go INSIDE it
    int         orgDropPanel_   = 0;       // which panel's tree recorded it
    bool        orgDropPending_ = false;
    bool        orgDelConfirm_  = false;   // open the delete-program confirm
    std::string runStartErr_;
    // The deck selection remembered across restarts (UiSettings run_prog_uid /
    // run_slot). By UID because a rename must not lose it; re-applied by
    // ResetDocumentSelections after every product load that still has it.
    std::string runLastProgUid_;
    int         runLastSlot_ = 0;
    // Widths of the deck and DUT columns, dragged by the two splitters beside
    // the execution view and persisted in UiSettings. Their own fields, not the
    // main window's leftW_/rightW_: Run is a takeover that replaces that
    // five-region layout, and a program deck is a different kind of thing from
    // a hardware device list.
    float runDeckW_ = 300.0f;
    float runDutW_  = 280.0f;
    bool  runSplitting_ = false;   // edge-detect the drag END (either splitter)
    // Run page XCAN block: feedback channel for the preset scans + live value.
    char runXcanTopic_[64] = "keithley/ch1";
    // XCAN launch presets (up to 5 buttons per hexapod row): defaults seeded
    // in LoadScanPresets, edited via the right-click settings modal.
    XcanPreset xcanPresets_[kXcanPresetCount];
    int  xcanCfgSel_  = 0;       // preset shown in the settings modal
    bool xcanCfgOpen_ = false;   // request to open the modal this frame
    // XCAN target presets (Target row, up to 5 buttons): defaults seeded in
    // LoadScanPresets, edited via their own right-click settings modal.
    XcanTarget xcanTargets_[kXcanPresetCount];
    int  xcanTgtCfgSel_  = 0;
    bool xcanTgtCfgOpen_ = false;
    // The quick-align band's slot assignment (Preferences > Scanning > Quick
    // align), persisted with the presets.
    QuickAlignSlots quickAlign_;
    // Climb launch presets (Climb tab, same five-slot shape). The exit TARGET
    // is not here: the Climb tab drives at the same active xcanTargets_ slot
    // the XCAN tab does — one product power class, two searches aiming at it.
    ClimbPreset climbPresets_[kClimbPresetCount];
    int  climbCfgSel_  = 0;
    bool climbCfgOpen_ = false;
    // Height of the Scan band, dragged by the splitter above it and persisted
    // in UiSettings. 0 = seed from the frame metrics on the first frame — the
    // band holds three tabs of parameter knobs now, so its old fixed six-row
    // height cropped the tab content instead of scrolling it.
    float runScanH_ = 0.0f;

    // DUT Records viewer state: scanned serials + the loaded record.
    std::vector<std::string> dutList_;
    int                      dutSel_ = -1;
    std::string              dutRecSerial_;   // which serial dutRec_ holds
    nlohmann::json           dutRec_;         // loaded dut.json (view only)

    // View Data window state. dataDir_ is the folder dataRows_ was scanned
    // from: it differs from the loaded product's the moment another product
    // loads, which is how the window knows to rescan without a callback from
    // the session. Not persisted — a viewer is opened on demand. The selection
    // is a SERIAL, not an index: a header-click re-sorts the rows under it.
    bool                     showData_ = false;
    // Position History window (View menu, or the Motion page's History /
    // Hist buttons): the journal beside the positions file in use, filtered
    // by device and optionally one uid. The rows are re-read when the
    // session's journal version or the file behind it changes.
    bool                     showPosHist_ = false;
    std::string              posHistDevice_;      // "" = every device
    std::string              posHistUid_;         // "" = every position
    std::string              posHistPath_;        // what posHistEntries_ was read from
    unsigned                 posHistVer_ = ~0u;   // session version it was read at
    std::vector<PosChange>   posHistEntries_;     // oldest first, as on disk
    // Recipe History window. The rows are re-read when the session's history
    // version, the folder or the chosen recipe changes; the diff when what it
    // compares does. Not persisted.
    bool                        showRecipeHist_ = false;
    std::string                 recipeHistUid_;         // the recipe shown
    std::string                 recipeHistLoadedUid_;   // ...and the one the rows are of
    std::string                 recipeHistDir_;         // folder the rows were read from
    unsigned                    recipeHistVer_ = ~0u;   // session version they were read at
    std::vector<RecipeRevision> recipeHistEntries_;     // oldest first, as on disk
    std::vector<std::pair<std::string, std::string>> recipeHistDeleted_;   // uid, last name
    int                         recipeHistRev_ = 0;     // selected revision NUMBER, 0 = newest
    bool                        recipeHistVsCurrent_ = false;   // diff against the editor
    std::string                 recipeHistDiffKey_;     // what recipeHistDiff_ compares
    std::vector<RecipeDiffRow>  recipeHistDiff_;
    bool                        recipeHistFirst_ = false;       // nothing before the selection
    int                         recipeHistMissingModels_ = 0;
    // Position Records window (View menu). posRecDir_ is the folder the rows
    // came from and posRecSeq_ the append counter they were read at: either
    // moving reloads, so a run that records shows up without a callback. Not
    // persisted - a viewer is opened on demand, like View Data.
    bool                        showPosRec_ = false;
    std::string                 posRecDir_;
    std::uint64_t               posRecSeq_ = ~std::uint64_t{0};
    bool                        posRecReload_ = false;
    std::vector<std::string>    posRecNames_;        // file stems in posRecDir_
    std::string                 posRecName_;         // the name on show
    std::vector<PositionRecord> posRecRows_;         // oldest first, the file's tail
    int                         posRecTail_  = 5000; // newest lines read from the file
    int                         posRecRange_ = 0;    // RecordRange
    int                         posRecN_     = 100;  // RecordRange::LastN
    int                         posRecBins_  = 20;
    bool                        posRecUvw_   = false;
    bool                        posRecTrendTime_ = true;  // trend x: time, else unit
    int                         posRecSel_   = -1;   // index into posRecRows_
    std::string                 posRecMsg_;          // load warning
    // Inspection View (View menu, and it opens itself when a collection
    // starts). inspect_ holds every inspect_object verdict since the last
    // Clear - memory only, UI thread only; App::Update drains
    // Workflow::TakeInspections into it. docs/inspection-view-design.md.
    bool                        showInspection_ = false;
    InspectionCollector         insp_;
    std::string                 inspSel_;            // component whose samples show
    char                        inspName_[96] = {};  // the save name, typed
    std::string                 inspMsg_;            // last save / copy result
    bool                        inspMsgBad_ = false;
    double                      inspClearArmAt_ = -1.0;   // Clear's confirm window
    std::string                 inspLastDir_;        // where the last save went
    void DrawInspectionWindow();
    std::string InspectionDir() const;   // <product data>/inspection, else <data>/inspection
    std::string              dataDir_;
    std::vector<DutDataRow>  dataRows_;
    std::vector<std::string> dataKeys_;       // union of keys, first-seen order
    int                      dataKeySel_  = -1;  // series A (index into dataKeys_)
    int                      dataKeySel2_ = -1;  // series B overlay (-1 = none)
    int                      dataPlotMode_ = 0;  // 0 series, 1 daily / 2 weekly / 3 monthly box
    int                      dataTimeSel_  = 0;  // 0 all, 1 this month, 2 last month, 3 YTD
    std::string              dataSelSerial_;   // the FOCUSED row: Details, the chart's marker
    // The multi-selection (click / Ctrl+click / Shift+click / Ctrl+A), by
    // serial like the focus. Copy and Export act on the selected rows that are
    // also SHOWN — a row the filter hides is never exported behind its back.
    std::set<std::string>    dataSelSet_;
    std::string              dataSelAnchor_;   // Shift+click range start
    std::string              dataMsg_;         // last copy / export result
    std::string              dataExportDir_;   // where the last export went
    char                     dataFilter_[64] = "";
    int                      dataSortCol_ = 0;     // fixed column the rows are ordered by...
    std::string              dataSortKey_;         // ...or this key's column ("" = fixed)
    bool                     dataSortAsc_ = true;  // (kept so a Reload keeps the order)
    // Key columns the table does NOT show, by NAME (UiSettings dataHiddenKeys):
    // hidden rather than shown, so a key a recipe starts recording appears on
    // its own instead of waiting for somebody to tick it. The chart's key
    // pickers ignore it — a column out of the table is still a series.
    std::set<std::string>    dataHiddenKeys_;
    char                     dataColFilter_[64] = "";   // the Columns popup's search
    // A record closed since the last scan (set by the closed-unit drain in
    // UpdateOee): the window rescans on its next draw, so a part that just
    // finished shows up without a Reload.
    bool                     dataRescan_ = false;
    std::string              scriptStartErr_;   // last Start() rejection

    bool openLoadProduct_ = false;   // menu -> popup handoff (OpenPopup must
    bool openNewProduct_  = false;   // be called outside the menu scope)
    char newProductName_[64] = "";

};

} // namespace firedog
