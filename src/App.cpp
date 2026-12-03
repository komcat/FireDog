// App.cpp : layer 3 (UI) — the composition root.
//
// What lives here: the startup sequence and the frame loop (Run), the per-frame
// tick (Update), page switching, and the UI-side wrappers around
// ProductSession. Everything that DRAWS lives in ui/pages/ and ui/windows/,
// as out-of-line definitions of the same App members declared in App.h.
//
// Layer rule, unchanged by the split: the UI owns no device and runs no
// connect. It reads HardwareManager::Snapshot()/accessors and the DataBus, and
// issues every command through Workflow.
#include "App.h"

#include "ui/Theme.h"
#include "ui/UiSettings.h"
#include "ui/Widgets.h"
#include "command/Commands.h"
#include "core/BuildInfo.h"    // the startup line names the build
#include "core/DutSession.h"   // the DUT-open edge that drops taught frames
#include "core/Employees.h"    // the roster behind the login gate
#include "core/Log.h"
#include "core/Paths.h"        // the machine root: where every file this App writes lives
#include "core/DeviceReg.h"    // SaveDeviceRegsFile (the registration hand-back)
#include "core/NeedleCal.h"    // SaveNeedleCalFile (the calibration hand-back)
#include "update/AppUpdater.h"
#include "vision/HalconEngine.h"

#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

namespace firedog {

namespace {
constexpr int kWinW = 1280;
constexpr int kWinH = 800;

// Full-page takeovers (View menu) vs the Hardware pages. Only SwitchPage
// below cares — it owns the takeover/prevPage_ bookkeeping.
bool IsTakeoverPage(Page p)
{
    return p == Page::WatchEdit || p == Page::TransformEdit ||
           p == Page::RecipeEdit || p == Page::Scripts ||
           p == Page::DutView || p == Page::Run || p == Page::Align ||
           p == Page::VisionTeach || p == Page::AlignNominal ||
           p == Page::Needle || p == Page::DeviceReg ||
           p == Page::Grip || p == Page::Tray || p == Page::Mosaic ||
           p == Page::Version || p == Page::Oee || p == Page::Interlocks;
}
} // namespace

int App::Run()
{
    FD_INFO("app", "FireDog %s starting", BuildSummary().c_str());
    // Where this machine's state lives, and what the first start migrated -
    // decided by InitPaths before the logger existed, so said here.
    for (const PathNote& n : PathNotes()) {
        if (n.error) FD_ERROR("paths", "%s", n.text.c_str());
        else         FD_INFO("paths", "%s", n.text.c_str());
    }
    Logger::Instance().SetMinLevel(static_cast<LogLevel>(logMinLevel_));
    // Read the settings BEFORE the window exists: where it goes and how big it
    // is are arguments to its creation, not something to fix up afterwards —
    // a created-then-moved window flashes at the default spot first.
    // Defaults to FireDog Dark / Segoe UI 26 px on first run, and every index
    // is validated against the current tables.
    std::string lastProduct;
    const UiSettings ui = UiSettings::Load(MachinePath(kUiSettingsPath));
    {
        fontIndex_  = (ui.fontIndex >= 0 && ui.fontIndex < kFontCount) ? ui.fontIndex : 0;
        uiFontSize_ = (ui.fontSize >= 8.0f && ui.fontSize <= 48.0f) ? ui.fontSize : 26.0f;
        themeIndex_ = (ui.themeIndex >= 0 && ui.themeIndex < Theme::Count()) ? ui.themeIndex : 0;
        // Panel sizes: keep saved px if present; 0 lets DrawMainWindow seed them.
        if (ui.leftW  > 0.0f) leftW_  = ui.leftW;
        if (ui.rightW > 0.0f) rightW_ = ui.rightW;
        if (ui.lowerH > 0.0f) lowerH_ = ui.lowerH;
        if (ui.visionParamW  > 0.0f) visionParamW_  = ui.visionParamW;
        if (ui.visionResultW > 0.0f) visionResultW_ = ui.visionResultW;
        if (ui.visionFootH   > 0.0f) visionFootH_   = ui.visionFootH;
        if (ui.edInspectW    > 0.0f) edInspectW_    = ui.edInspectW;
        if (ui.edPaletteW    > 0.0f) edPaletteW_    = ui.edPaletteW;
        if (ui.edKeysH       > 0.0f) edKeysH_       = ui.edKeysH;
        if (ui.edListW       > 0.0f) edListW_       = ui.edListW;
        edShowHidden_ = ui.edShowHidden;
        edLooseOnly_  = ui.edLooseOnly;
        edDurationSec_ = ui.edDurationSec;
        edTuneMm_      = ui.edTuneMm;
        edTagFilter_  = ui.edTagFilter;
        edTagHide_    = ui.edTagHide;
        edRecent_      = ui.edRecent;
        edRecentOpen_  = ui.edRecentOpen;
        edWorkingOpen_ = ui.edWorkingOpen;
        edLooseOpen_   = ui.edLooseOpen;
        if (ui.runDeckW      > 0.0f) runDeckW_      = ui.runDeckW;
        if (ui.runDutW       > 0.0f) runDutW_       = ui.runDutW;
        if (ui.runScanH      > 0.0f) runScanH_      = ui.runScanH;
        if (ui.runShotH      > 0.0f) runShotPanelH_ = ui.runShotH;
        if (ui.orgLibW       > 0.0f) orgLibW_       = ui.orgLibW;
        orgLooseOnly_ = ui.orgLooseOnly;
        if (ui.regCtlW       > 0.0f) regCtlW_       = ui.regCtlW;
        regFilter_     = ui.regFilter;
        regFilter_.Sanitize();
        regExposureUs_ = ui.regExposureUs > 0.0 ? ui.regExposureUs : 0.0;
        if (!ui.regLightColor.empty()) {
            regLight_.kind    = "light";
            regLight_.channel = kRegLightName;
            regLight_.color   = ui.regLightColor;
        }
        regLight_.value = ui.regLightPct;
        if (ui.gripCtlW      > 0.0f) gripCtlW_      = ui.gripCtlW;
        if (ui.trayCtlW      > 0.0f) trayCtlW_      = ui.trayCtlW;
        if (ui.scriptsListW  > 0.0f) scListW_       = ui.scriptsListW;
        showTray_        = ui.showTrayWin;
        if (ui.mosaicLeftW   > 0.0f) mosaicLeftW_   = ui.mosaicLeftW;
        if (ui.mosaicRightW  > 0.0f) mosaicRightW_  = ui.mosaicRightW;
        showChart_       = ui.showChart;
        enableClickMove_ = ui.clickToMove;
        showVisionMarks_ = ui.showVisionMarks;
        showPosLabels_   = ui.showPosLabels;
        posLabelsHidden_ = ui.posLabelsHidden;
        showGripperMarks_ = ui.showGripperMarks;
        auxPanelOpen_     = ui.auxPanelOpen;
        auxImgFit_        = ui.auxImgFit;
        auxChartCompact_  = ui.auxChartCompact;
        chartScope_      = ui.chartScope;
        chartSmooth_     = ui.chartSmooth;
        chartYBands_     = ui.chartYBands;
        chartYBandList_  = ui.chartYBandList;
        auxTipLabels_    = ui.auxTipLabels;
        auxMarks_        = ui.auxMarks;
        rasterMapLifeS_  = ui.rasterMapLifeS;
        rasterMapCmap_   = ui.rasterMapCmap;
        chartChDef_      = ui.chartChDefault;
        chartCh_         = chartChDef_;       // every start shows the chosen channel(s)
        jogRegZOffDef_   = std::clamp(ui.jogRegZOffDefault, -100.0, 100.0);
        jogRegUnverDef_  = ui.jogRegUnverDefault;
        jogRegZOff_      = jogRegZOffDef_;    // every start begins at the defaults
        jogRegUnver_     = jogRegUnverDef_;
        runLastProgUid_  = ui.runProgUid;
        runLastSlot_     = ui.runSlot > 0 ? ui.runSlot : 0;
        lastProduct      = ui.lastProduct;
        posPad_          = ui.posPad;
        variantByProduct_ = ui.variantByProduct;
        runReadouts_     = ui.runReadouts;
        runValsUserOnly_ = ui.runValsUserOnly;
        dataHiddenKeys_  = std::set<std::string>(ui.dataHiddenKeys.begin(),
                                                 ui.dataHiddenKeys.end());
        if (runReadouts_.size() > 4) runReadouts_.resize(4);
        quickIo_         = ui.quickIo;
        psuPresets_      = ui.psuPresets;
        ndlClearMoves_   = ui.ndlClearMoves;
        if (ui.dynAccPerVel  > 0.0) motDyn_.accPerVel  = ui.dynAccPerVel;
        if (ui.dynJerkPerAcc > 0.0) motDyn_.jerkPerAcc = ui.dynJerkPerAcc;
    }

    WindowPlacement place;
    place.x = ui.winX;  place.y = ui.winY;
    place.w = ui.winW;  place.h = ui.winH;
    place.maximized = ui.winMaximized;
    // The window layout is this machine's, not the build's: beside the other
    // machine state rather than in the working directory (the exe folder).
    if (!host_.Init("FireDog - Active Alignment", kWinW, kWinH,
                    MachinePath("imgui.ini"), place)) {
        FD_ERROR("app", "GlHost init failed");
        return 1;
    }

    Theme::Apply(themeIndex_);
    host_.SetFont(kFonts[fontIndex_].path, uiFontSize_);

    // The mosaic areas and save folder: machine state, like the needle
    // calibration, read once here and written only by the Mosaic page.
    {
        std::string used;
        mosaicCfg_ = LoadMosaicConfig(&used);
        FD_INFO("mosaic", "%zu mosaic area(s) from %s, saving to %s", mosaicCfg_.areas.size(),
                used.empty() ? "(defaults)" : used.c_str(), mosaicCfg_.saveDir.c_str());
    }

    const HardwareConfig hw = HardwareConfig::Load(HardwareConfigPath());
    watchCfg_ = hw.ioWatch;   // working copy for the IO Watch editor
    if (const CameraConfig* cam = hw.FirstEnabledCamera()) {
        cameraId_   = cam->id;   // for saving settings back into hardware.json
        pixelToMmX_ = static_cast<float>(cam->pixelToMmX);
        pixelToMmY_ = static_cast<float>(cam->pixelToMmY);
    }
    if (const KeithleyConfig* kc = hw.FirstEnabledKeithley()) {
        keithleyId_   = kc->name;   // for saving settings back into hardware.json
        keiBias_      = static_cast<float>(kc->biasVoltage);
        keiNplc_      = static_cast<float>(kc->nplc);
        keiAutoRange_ = kc->autoRange;
        keiRangeIdx_  = KeiRangeIndexFor(kc->fixedRange);
        keiPollMs_    = kc->pollIntervalMs;
    }
    if (const Cld101xConfig* cc = hw.FirstEnabledCld()) {
        cldId_         = cc->name;
        cldTempSet_    = static_cast<float>(cc->defaultTemperature);
        cldCurrentSet_ = static_cast<float>(cc->defaultLaserCurrentMA);
    }
    if (const LightConfig* lc = hw.FirstEnabledLight()) {
        lightId_ = lc->name;
    }
    transformCfg_ = LoadMotionTransforms(MotionTransformsPath());
    workflow_.SetTransforms(transformCfg_);   // transformCfg_ stays the editor's working copy
    session_.LoadInitial(lastProduct);   // positions/maps/recipes/programs/scripts + DUT wiring
    ResetDocumentSelections();           // the UI side of that load
    LoadScanPresets();             // XCAN launch presets (machine-global local.json)
    panelSw_ = LoadPanelSwitchConfig();   // the operator panel switches (prompt, Execute, Stop)
    // The roster, read once. It lives under products/ rather than config/
    // because config/ is what a fresh build tree or a release zip ships, and
    // would replace every registration made on this machine — see core/Employees.h.
    employees_ = LoadEmployees();
    // The station is ONLINE from here until the loop ends — the login screen
    // included: a machine waiting for somebody to sign in is standing by, not
    // switched off. Starting it also recovers a session a crash left open.
    oee_.Start();
    hardware_.ConnectAllAsync();   // simulated instruments (motion/etc.)
    workflow_.Start(hw);           // layer 2 brings camera + Keithley online
    ilEdit_ = workflow_.Interlocks();   // the Interlock Editor's working copy
    workflow_.StartTowerLight();   // the stack light follows the OEE state (not the rig's)
    RegisterBuiltinCommands(orch_.registry, workflow_, hardware_);   // layer 2.5
    FD_INFO("command", "%zu command(s) registered", orch_.registry.Count());
    // Probe HALCON once at startup (build / runtime DLLs / licence) so its
    // state is in the log band from the first frame rather than only when
    // somebody opens the Camera page. It never blocks bring-up: auto-focus and
    // every non-HALCON path work regardless of the answer.
    HalconEngine::Instance();
    // Locate the Setup install and look for a newer release once, quietly, on
    // the updater's own thread. A station without internet logs that and
    // carries on.
    updater_.Start();

    double prev = host_.Time();
    while (!host_.ShouldClose()) {
        const double now = host_.Time();
        Update(static_cast<float>(now - prev));
        prev = now;

        host_.BeginFrame();
        // THE ACCESS GATE. While nobody is signed in the login screen draws
        // INSTEAD of the main window, so the menu bar, the F-keys, the quick
        // strip and every floating window do not exist yet — there is no
        // surface left to forget to gate. Update() above still runs, so the
        // hardware connects while the operator is still typing their number.
        //
        // The windows below carry their own level check as well as their open
        // bit: a role is not something a window may outlive.
        if (!user_.LoggedIn()) {
            DrawLoginScreen();
        } else {
            DrawMainWindow();
            if (showAux_   && CanUse(kRoleAux)) DrawAuxWindow();
            if (showJog_   && CanUse(kRoleJog)) DrawJogWindow();
            if (orgOpen_   && CanUse(kRoleOrg)) DrawProgramOrganizer();
            if (showData_  && CanUse(kRoleData)) DrawViewDataWindow();
            if (showPosHist_ && CanUse(kRoleJog)) DrawPositionHistoryWindow();
            if (showTray_  && CanUse(kRoleTray)) DrawTrayWindow();
            if (showPosRec_ && CanUse(kRolePosRecords)) DrawPositionRecordsWindow();
            if (showInspection_ && CanUse(kRoleInspection)) DrawInspectionWindow();
            if (showMotionInspect_ && CanUse(kRoleInspect)) DrawMotionInspectWindow();
            if (showInterlocks_ && CanUse(kRoleInterlockView)) DrawInterlocksWindow();
            if (showDispHelper_ && CanAccess(Page::RecipeEdit)) DrawDispenseHelperWindow();
            if (showRoiViewHelper_ && CanAccess(Page::RecipeEdit)) DrawRoiFilterViewHelperWindow();
            if (showVisionDetHelper_ && CanAccess(Page::RecipeEdit)) DrawVisionDetectHelperWindow();
            if (showRecipeHist_ && CanAccess(Page::RecipeEdit)) DrawRecipeHistoryWindow();
            if (showMaint_ && CanAccess(Page::Oee)) DrawMaintenanceWindow();
            if (showUsers_) DrawEmployeeManager();   // checks Admin itself
            if (showPrefs_ && CanUse(kRolePrefs)) DrawPreferencesWindow();
            if (showTeachPick_) DrawTeachPickWindow();   // checks teach mode + level itself
        }
        host_.EndFrame();
    }

    SaveUiSettings();   // backstop in case the last change wasn't flushed
    FD_INFO("app", "shutting down");
    oee_.End();         // offline: close the open run and session
    host_.Shutdown();
    return 0;
}

void App::Update(float dt)
{
    workflow_.Update(dt);        // layer 2 (kept for future orchestration)
    // BEFORE programs.Tick(): the runner starts the next queue item the moment
    // it sees the engine idle, so a drain after it would miss the edge on every
    // recipe but the last. Ordering is the whole mechanism here.
    DrainCycleVars();
    orch_.programs.Tick();       // sequences program/slot runs between frames
    // The Recipe Editor's Run loop: the next run starts in the same frame the
    // last one is seen Completed - BEFORE the Pause drop below, so a Pause
    // pressed during one run holds the next, as it does between program items.
    UpdateEditorLoop();
    // A Pause outlives one recipe on purpose (a program's next queue item must
    // start held), so it is dropped HERE, once the whole run is over - AFTER
    // Tick, which is what starts that next item. Otherwise a Pause pressed
    // during the last step would hold the next, unrelated run.
    if (!orch_.Busy() && orch_.recipe.Paused()) orch_.recipe.SetPaused(false);
    // AFTER Tick: the runner has started the next item, so the engine status
    // and the queue index describe the same recipe (docs/cycle-time-design.md).
    UpdateCycleTimes();
    // The deck cycle, both halves of it. The marks are copied out of the
    // runner's per-item status every frame — which is what makes an accent
    // appear the moment a recipe finishes rather than only at the end of the
    // queue — and the runner going idle is edge-detected here, the same shape
    // as the dutOpenKey_ detector below. Design: docs/deck-cycle-design.md.
    DrainDeckMarks();
    {
        // A teach run proves nothing about a part: it neither marks nodes nor
        // advances the cycle (Status.teach outlives the run for this frame).
        // An all-dry run is the same (Status.dryRun).
        const bool runActive = orch_.programs.Active();
        const ProgramRunner::Status& prs = orch_.programs.GetStatus();
        if (runWasActive_ && !runActive && !prs.teach && !prs.dryRun)
            AdvanceDeckCycle();
        runWasActive_ = runActive;
    }
    UpdateKeithleyChartData(dt); // shared chart buffers (Aux + Keithley page)
    UpdateMoveWatch(dt);         // a UI move in flight (the frame's MOVING banner)
    UpdateMapFollow(dt);         // a mapped-path node's linked moves, after arrival
    UpdatePanelSwitches();       // this frame's panel-switch presses (prompt, Execute, Stop)

    // Teach hand-backs from save_position steps: engine worker threads queue
    // them on Workflow, and THIS is the worker->UI hand-off point — the
    // session is UI-thread-only, so the drain must stay here in Update().
    {
        // The journal names the run that taught: whichever engine owns the
        // worker that queued these (a program's slot is a recipe Start).
        std::vector<std::pair<std::string, SavedPos>> taught = workflow_.TakeSavedPositions();
        if (!taught.empty()) {
            std::string source = "teach";
            if (orch_.recipe.Running())   source = "recipe " + orch_.recipe.GetStatus().recipeName;
            else if (orch_.lua.Running()) source = "script " + orch_.lua.GetStatus().scriptName;
            session_.MergeTaughtPositions(taught, source);
        }
    }

    // Same hand-off for a frame taught by align_solve: the procedure document
    // is UI-thread state, so the worker queues the result and it is stored (and
    // persisted) here.
    for (const auto& [uid, frame] : workflow_.TakeAlignResults())
        session_.ApplyAlignResult(uid, frame);

    // And the same route for a freshly measured needle offset. Not a document
    // this time — it is machine state, so it goes back to Workflow and into its
    // own config file — but the reason for the hand-off is identical: a worker
    // thread must not write a config file, least of all one it might be halfway
    // through when a Stop lands.
    for (const NeedleCal& c : workflow_.TakeNeedleCals()) {
        workflow_.SetNeedleCal(c);
        if (SaveNeedleCalFile(NeedleCalLocalPath(), c))
            FD_INFO("needle", "needle calibration saved to %s", NeedleCalLocalPath().c_str());
    }

    // And a freshly measured device registration, by the same route for the same
    // reason. One difference: the file holds the WHOLE fleet, so the live map is
    // updated first and then written as a unit — writing only the record that
    // changed would drop every other device's registration on the first save.
    // What a grip run measured, by the same route and for the same reason as a
    // taught frame: the document is UI-thread state. Evidence only - the record
    // stores it as "last measured" and never as a new reference, because
    // promoting a measurement to the standard is an operator's decision.
    for (const Workflow::GripMeasurement& m : workflow_.TakeGripResults()) {
        session_.ApplyGripResult(m.uid, m.dx, m.dy);
        // ...and the Aux window's readout of it. The verdict is computed HERE,
        // against the profile the document holds, by the same GripVerdict the
        // command used - not shipped across the boundary as a second copy.
        const GripProfile* g = FindGripProfile(session_.Grips(), m.uid);
        if (!g) continue;   // already warned by ApplyGripResult
        AuxGripReadout r;
        r.have   = true;
        r.name   = g->name;
        r.device = g->device;
        r.cx     = m.cx;
        r.cy     = m.cy;
        r.dx     = m.dx;
        r.dy     = m.dy;
        r.ok     = GripVerdict(*g, m.dx, m.dy, &r.why);
        r.at     = g->measuredAt;
        auxGrip_ = std::move(r);
    }

    if (const std::vector<DeviceReg> regs = workflow_.TakeDeviceRegs(); !regs.empty()) {
        for (const DeviceReg& r : regs) workflow_.SetDeviceReg(r);
        if (SaveDeviceRegsFile(DeviceRegLocalPath(), workflow_.DeviceRegs()))
            FD_INFO("devreg", "device registrations saved to %s", DeviceRegLocalPath().c_str());
    }

    // A run's tray_next / tray_reset already moved the Workflow cursor; this
    // is the document catching up so the used cells survive a restart. The
    // cursor is not touched here — it is the worker's, and re-applying its
    // own change would be a second writer.
    // inspect_object's verdicts into the Inspection View's collector. A
    // collection STARTING (the first sample into an empty collector) opens
    // the window; one closed mid-collection stays closed until a Clear.
    for (const InspectionSample& s : workflow_.TakeInspections()) {
        if (insp_.Empty()) showInspection_ = true;
        insp_.Add(s);
        if (inspSel_.empty()) inspSel_ = s.name;
    }

    for (const Workflow::TrayUsedEvent& ev : workflow_.TakeTrayUsed()) {
        std::vector<TrayCell> cells;
        if (!ev.all) cells.push_back(ev.cell);
        session_.SetTrayCellsUsed(ev.trayUid, cells, ev.used);
    }

    // The Mosaic page's share: a capture's start / tiles / end, the worker's
    // decoded tiles (GL uploads, so here on the UI thread and a few per frame)
    // and the texture paging. Runs whichever page is open, so a capture
    // started there and left keeps its picture current.
    UpdateMosaic();

    // A finished reliability run writes its statistics into the detection model
    // it tested. Here rather than in the teach window's draw for the same reason
    // as the two above: it is DERIVED state landing on the document, and a Draw
    // function must never mutate the document.
    DrainVisionTestResult();

    // Captured E points, for the Aux window's live overlay. Same worker->UI
    // route; see DrainAlignPoints for the idle fallback.
    DrainAlignPoints();

    // A beacon is good for kBeaconLifeMin: drop and log the expired ones here,
    // once, rather than leaving the first reader to discover it.
    workflow_.ExpireBeacons();
    workflow_.ExpireGrippedObjects();   // same lifetime, same once-only log
    workflow_.ExpireDatums();           // and the datums' 30 minutes
    UpdateAuxRaster();                  // a finished raster's heatmap, and its expiry

    // A NEW DUT is a new physical part, so any taught frame stops meaning
    // anything. Edge-detected off DutSession's own state rather than hooked
    // into the two Open call sites (the dut_open command and the Overview
    // button), so a third one cannot be added without this firing.
    {
        const DutSession::Info di = DutSession::Instance().GetInfo();
        const std::string key = di.open ? di.serial + "|" + di.openedAt : std::string();
        if (key != dutOpenKey_) {
            // The DUT that WAS open is not any more - closed, or replaced by
            // another (opening one auto-closes the last). A closed DUT is a
            // finished part, and a datum describes one part: every datum goes.
            // docs/datum-reference-design.md §4.
            if (!dutOpenKey_.empty()) workflow_.ClearDatums("DUT closed");
            dutOpenKey_ = key;
            if (!key.empty()) {
                workflow_.ClearLiveFrames("new DUT opened");
                workflow_.ClearObjectResults("new DUT opened");
                // And the picture, for the same reason: a still shows ONE
                // physical part. Left up, last part's serial would sit over
                // this part's run looking like a reading somebody just took.
                runShotW_ = runShotH_ = 0;
                runShotLabel_.clear();
                runShotStamp_.clear();
                runShotPath_.clear();
            }
        }
    }

    // The still a capture_view / dut_capture_image step took, turned into a
    // texture. Here for the same reason as every drain above: the command ran
    // on an engine worker, and uploading a texture is a GL call only the UI
    // thread may make.
    //
    // AFTER the DUT edge above, and that order is load-bearing: a recipe that
    // does dut_open and then dut_capture_image can land both inside one frame,
    // and draining first would have the open wipe the picture the capture just
    // delivered.
    DrainCapturedView();

    // The live view's filter a run's roi_filter_view_setup step asked for (a
    // slot: only the newest). Taken here, not in the Aux Draw, so a closed
    // window still ends up showing what the run asked for when it is opened.
    workflow_.TakeLiveViewFilter(&auxFilter_);

    // Age the last detection here rather than timing it in a Draw, so the value
    // and its age can never disagree within a frame. A new detection is one on
    // a DIFFERENT camera frame — the detector stamps the frame it used.
    {
        const VisionDetection d = workflow_.LatestDetection();
        if (d.frameSeq != auxDetSeq_) {
            auxDetSeq_ = d.frameSeq;
            auxDet_    = d;
            auxDetAge_ = 0.0f;
        } else {
            auxDetAge_ += dt;
        }
    }

    // A motion device with no saved positions gets a zeroed "Home" to start
    // from. It needs the device's axis list, which only exists once the async
    // connect finished — so it is checked here rather than at startup, and not
    // in a Draw function (which must never mutate the document). Cheap: a map
    // lookup per device, and a no-op the moment the device has any position.
    for (std::size_t i = 0; i < hardware_.MotionCount(); ++i) {
        IMotionController* m = hardware_.MotionDevice(i);
        if (m && m->IsConnected())
            session_.SeedHomePosition(hardware_.MotionName(i), m->Axes());
    }

    UpdateOee();
    if (currentPage_ == Page::Oee) RefreshOeeReports();
}

bool App::OperatorWanted() const
{
    if (workflow_.PendingNotice().id != 0) return true;   // notify_operator
    // xcan_operator: waiting for a press or Done - not while its scan runs,
    // when the machine is working and nobody needs to be called over.
    if (const Workflow::XcanSession xs = workflow_.PendingXcanSession();
        xs.id != 0 && !xs.requested && !xs.scanning)
        return true;
    if (orch_.recipe.Running()) {
        const RecipeEngine::Status s = orch_.recipe.GetStatus();
        if (!s.pendingPrompt.empty() || s.pendingAdjust || s.pendingPick || s.stepPaused)
            return true;
    }
    if (orch_.lua.Running()) {
        const LuaEngine::Status s = orch_.lua.GetStatus();
        if (!s.pendingPrompt.empty() || s.pendingAdjust || s.pendingPick) return true;
    }
    return false;
}

// The OEE record is fed from here and nowhere else: Running is orch_.Busy() —
// the one definition every Run surface gates on, so a program's momentary idle
// between queue items is not a gap — and quality is every DUT that closed, from
// whichever thread closed it.
void App::UpdateOee()
{
    const bool busy = orch_.Busy();
    if (busy && !oee_.Running()) {
        std::string what = "path";
        if (orch_.programs.Active())  what = "program " + orch_.programs.GetStatus().label;
        else if (orch_.lua.Running()) what = "script " + orch_.lua.GetStatus().scriptName;
        else if (orch_.recipe.Running())
            what = "recipe " + orch_.recipe.GetStatus().recipeName;
        oee_.SetRunning(true, what);
    } else if (!busy && oee_.Running()) {
        oee_.SetRunning(false, std::string());
    }

    for (const DutSession::ClosedUnit& u : DutSession::Instance().TakeClosedUnits()) {
        const OeeVerdict v = u.status == "pass"   ? OeeVerdict::Pass
                             : u.status == "fail" ? OeeVerdict::Fail
                                                  : OeeVerdict::Aborted;
        oee_.RecordUnit(u.serial, u.product, v);
        dataRescan_ = true;   // the View Data table is one record behind now
    }
    oee_.Tick();

    // The stack light: down > waiting on the operator > the OEE state. Safety
    // outranks all of it, and the pump reads that itself.
    TowerMode mode = TowerMode::Off;
    switch (oee_.Status(OeeNowMs()).state) {
        case OeeState::Down:    mode = TowerMode::Down; break;
        case OeeState::Running: mode = TowerMode::Running; break;
        case OeeState::Standby: mode = TowerMode::Standby; break;
        case OeeState::Idle:    mode = TowerMode::Idle; break;
        default: break;
    }
    if (mode != TowerMode::Down && OperatorWanted()) mode = TowerMode::Waiting;
    workflow_.SetTowerMode(mode);
}

// The pt1/pt2 diagrams shown over the live image while an object is being
// marked. Loaded lazily and ONCE (success or failure): the first surface that
// wants them runs long after GL is up, and a missing assets/ folder must cost a
// diagram, never a frame of retrying every draw.
void App::EnsureMarkIcons()
{
    if (markIconsTried_) return;
    markIconsTried_ = true;

    const char* paths[2] = {"assets/icons/pt1.png", "assets/icons/pt2.png"};
    for (int i = 0; i < 2; ++i) {
        std::vector<unsigned char> rgba;
        int w = 0, h = 0;
        if (!LoadPngRGBA(paths[i], &rgba, &w, &h)) {
            FD_WARN("ui", "mark icon '%s' not loaded - the step diagram is skipped",
                    paths[i]);
            continue;
        }
        markIcons_[i].tex = host_.MakeTextureRGBA(w, h, rgba.data());
        markIcons_[i].w   = w;
        markIcons_[i].h   = h;
    }
}

// One icon from assets/recipe_icons, by FILE stem. Same lazy-once rule as the
// mark icons, but keyed per file rather than per surface: several commands
// share a glyph, and loading it twice would be two textures of the same 32x32.
const MarkIcon* App::UiIcon(const char* file)
{
    if (!file || !*file) return nullptr;

    auto it = stepIcons_.find(file);
    if (it == stepIcons_.end()) {
        MarkIcon ic;
        const std::string path = std::string("assets/recipe_icons/") + file + ".png";
        std::vector<unsigned char> rgba;
        int w = 0, h = 0;
        if (LoadPngRGBA(path.c_str(), &rgba, &w, &h)) {
            ic.tex = host_.MakeTextureRGBA(w, h, rgba.data());
            ic.w   = w;
            ic.h   = h;
        } else {
            FD_WARN("ui", "recipe icon '%s' not loaded - drawn without it",
                    path.c_str());
        }
        it = stepIcons_.emplace(file, ic).first;   // cache the miss as well
    }
    return it->second.tex ? &it->second : nullptr;
}

// ALL page switches route here. Leaving the Recipe Editor with unsaved edits
// blocks: the editor stays up and its Unsaved Changes modal (Save / Discard /
// Cancel) completes the switch to edLeaveTarget_. Entering a takeover page
// from a hardware page remembers it so the editor's Close returns there.
//
// A RUN OUTRANKS THE GUARD. The guard is an ImGui MODAL, and a modal blocks
// input to every other window - including the always-on-top prompt /
// manual_adjust / pick windows an engine worker is blocked on. Raise it while
// a run is waiting on the operator and the machine is stuck behind a dialog
// about unsaved text: the prompt is still on screen, still un-clickable, and
// the run dies on the Stop that eventually follows. So while orch_ is busy the
// switch simply goes through - the edits stay in memory and stay dirty, and
// the guard does its job the next time the machine is idle. Changing pages
// must never be able to interfere with an execution in progress.
void App::SwitchPage(Page p)
{
    if (currentPage_ == p) return;
    // THE ACCESS CHOKE POINT. Every switch in the tree routes here, so a button
    // or shortcut that forgot to check still cannot land on a page its level
    // has no business on. The menu items and strip buttons hide themselves as
    // well, but that is courtesy; this is the enforcement.
    //
    // It warns rather than failing silently: the log band is on screen on the
    // operator pages, and "F5 did nothing" is the report you get otherwise.
    if (!CanAccess(p)) {
        FD_WARN("users", "%s (%s) may not open that page - %s level required",
                user_.id.c_str(), RoleName(user_.role), RoleName(MinRoleFor(p)));
        return;
    }
    if (currentPage_ == Page::RecipeEdit && session_.RecipesDirty() && !orch_.Busy()) {
        edConfirmAction_ = 1;
        edLeaveTarget_   = p;
        return;
    }
    // Same guard, same reasoning, for the script editor's buffer.
    if (currentPage_ == Page::Scripts && ScriptDirty() && !orch_.Busy()) {
        scConfirmAction_ = 2;
        scLeaveTarget_   = p;
        return;
    }
    if (IsTakeoverPage(p) && !IsTakeoverPage(currentPage_))
        prevPage_ = currentPage_;
    currentPage_ = p;
}

// Selecting the active editor page again toggles back to the remembered page.
void App::ToggleEditorPage(Page p)
{
    SwitchPage(currentPage_ == p ? prevPage_ : p);
}

// ---- UI-side of the application document ----------------------------------
// ProductSession owns the data and the persistence rules; App owns the
// selections that point into it. These wrappers are the seam: no session ->
// UI callbacks, so every load re-points the UI here.

void App::SaveUiSettings()
{
    UiSettings s;
    s.fontIndex  = fontIndex_;
    s.fontSize   = uiFontSize_;
    s.themeIndex = themeIndex_;
    s.leftW     = leftW_;
    s.rightW    = rightW_;
    s.lowerH    = lowerH_;
    s.visionParamW  = visionParamW_;
    s.visionResultW = visionResultW_;
    s.visionFootH   = visionFootH_;
    s.edInspectW    = edInspectW_;
    s.edPaletteW    = edPaletteW_;
    s.edKeysH       = edKeysH_;
    s.edListW       = edListW_;
    s.edShowHidden  = edShowHidden_;
    s.edLooseOnly   = edLooseOnly_;
    s.edDurationSec = edDurationSec_;
    s.edTuneMm      = edTuneMm_;
    s.edTagFilter   = edTagFilter_;
    s.edTagHide     = edTagHide_;
    s.edRecent      = edRecent_;
    s.edRecentOpen  = edRecentOpen_;
    s.edWorkingOpen = edWorkingOpen_;
    s.edLooseOpen   = edLooseOpen_;
    s.runDeckW      = runDeckW_;
    s.runDutW       = runDutW_;
    s.runScanH      = runScanH_;
    s.runShotH      = runShotPanelH_;
    s.orgLibW       = orgLibW_;
    s.orgLooseOnly  = orgLooseOnly_;
    s.regCtlW       = regCtlW_;
    s.regFilter     = regFilter_;
    s.regExposureUs = regExposureUs_;
    s.regLightColor = regLight_.kind == "light" ? regLight_.color : std::string();
    s.regLightPct   = regLight_.value;
    s.gripCtlW      = gripCtlW_;
    s.trayCtlW      = trayCtlW_;
    s.scriptsListW  = scListW_;
    s.showTrayWin   = showTray_;
    s.mosaicLeftW   = mosaicLeftW_;
    s.mosaicRightW  = mosaicRightW_;
    s.showChart   = showChart_;
    s.clickToMove = enableClickMove_;
    s.showVisionMarks = showVisionMarks_;
    s.showPosLabels   = showPosLabels_;
    s.posLabelsHidden = posLabelsHidden_;
    s.showGripperMarks = showGripperMarks_;
    s.auxPanelOpen     = auxPanelOpen_;
    s.auxImgFit        = auxImgFit_;
    s.auxChartCompact  = auxChartCompact_;
    s.chartScope  = chartScope_;
    s.chartSmooth = chartSmooth_;
    s.chartYBands = chartYBands_;
    s.chartYBandList = chartYBandList_;
    s.chartChDefault     = chartChDef_;
    s.auxTipLabels       = auxTipLabels_;
    s.auxMarks           = auxMarks_;
    s.rasterMapLifeS     = rasterMapLifeS_;
    s.rasterMapCmap      = rasterMapCmap_;
    s.jogRegZOffDefault  = jogRegZOffDef_;
    s.jogRegUnverDefault = jogRegUnverDef_;
    s.runProgUid  = runLastProgUid_;
    s.runSlot     = runLastSlot_;
    s.lastProduct = session_.Product().name;
    s.posPad      = posPad_;
    s.variantByProduct = variantByProduct_;
    s.runReadouts = runReadouts_;
    s.runValsUserOnly = runValsUserOnly_;
    s.dataHiddenKeys  = std::vector<std::string>(dataHiddenKeys_.begin(), dataHiddenKeys_.end());
    s.quickIo     = quickIo_;
    s.psuPresets  = psuPresets_;
    s.ndlClearMoves = ndlClearMoves_;
    s.dynAccPerVel  = motDyn_.accPerVel;
    s.dynJerkPerAcc = motDyn_.jerkPerAcc;
    // The window's own geometry comes from the host, which is the only thing
    // that knows it — App never tracks a size it does not set.
    const WindowPlacement& place = host_.Placement();
    s.winX = place.x;  s.winY = place.y;
    s.winW = place.w;  s.winH = place.h;
    s.winMaximized = place.maximized;
    s.Save(MachinePath(kUiSettingsPath));
}

// Re-point every UI selection at a freshly (re)loaded session document. The
// session never calls back into the UI, so each load wrapper does this here.
void App::ResetDocumentSelections()
{
    recipeSel_ = -1;
    recipeStartErr_.clear();
    RestoreDeckSelection();
    runStartErr_.clear();
    alignSel_ = session_.Aligns().empty() ? -1 : 0;
    // The grip profiles are a different document too, and the page's marks
    // describe a pick of the OLD product's part: clearing them is the same
    // rule that clears a live frame at a product load.
    gripSel_ = session_.Grips().empty() ? -1 : 0;
    gripMarkHave_[0] = gripMarkHave_[1] = false;
    gripMarkActive_  = 0;
    gripStartErr_.clear();
    gripTeachMsg_.clear();
    alignNameBuf_[0] = '\0';
    alignStartErr_.clear();
    alignView_ = 0;          // the step pane lands on E1 for a new document
    // The vision models are a different document now, so the teach page's
    // selection is stale — leave the page rather than showing a uid that
    // belongs to the previous product. Cached detectors go with it.
    if (currentPage_ == Page::VisionTeach) SwitchPage(Page::Align);
    // Same for the nominal teach page: its procedure belonged to the previous
    // product, and its two marks were measured against a frame this load has
    // just cleared.
    if (currentPage_ == Page::AlignNominal) SwitchPage(Page::Align);
    nomProcUid_.clear();
    nomEditUid_.clear();
    nomHave_[0] = nomHave_[1] = false;
    nomErr_.clear();
    visionSelUid_.clear();
    visionOwnerLabel_.clear();
    // Every patch thumbnail belongs to the models that just went away.
    visionTmpl_.key.clear();
    alignTmpl_[0].key.clear();
    alignTmpl_[1].key.clear();
    pickTmpl_.key.clear();
    visionHaveDet_ = false;
    visionRelHave_ = false;
    visionRelUid_.clear();
    visionErr_.clear();
    // The E marks belong to the old product's procedure; DrainAlignPoints
    // re-seeds them from the new selection on the next frame.
    alignMarkHave_[0] = alignMarkHave_[1] = false;
    auxDetAge_ = 1.0e6f;
    // The grip readout names a profile of the old product.
    auxGrip_ = AuxGripReadout{};
    // A different product is a different part: no taught frame survives it.
    // This also covers app start, since Run() calls us before the first frame.
    workflow_.ClearLiveFrames("product loaded");
    workflow_.ClearObjectResults("product loaded");
    // Like the beacons below: not part-scoped, but a different product's
    // object means nothing.
    workflow_.ClearGrippedObjects("product loaded");
    // Beacons are not part-scoped (program start and DUT open keep them), but
    // a different product's locations mean nothing.
    workflow_.ClearBeacons("product loaded");
    // A datum is part-scoped and a measurement belongs to the product's steps.
    workflow_.ClearDatums("product loaded");
    workflow_.ClearDatumMeasures();
    // And a different product's trays are different trays: the cursor is
    // rebuilt from what THIS product's records say is used — the persisted
    // set is the truth, the cursor its live mirror.
    workflow_.ClearTrayCursor("", "product loaded");
    for (const WaffleTray& t : session_.Trays()) workflow_.TraySeed(t.uid, t.usedCells);
    traySel_ = session_.Trays().empty() ? -1 : 0;
    trayMsg_.clear();
    workflow_.InvalidateDetector("");
    SyncScriptSelection();
    // The active position variant: what this station last built of THIS
    // product, if the product still declares it; base otherwise.
    {
        posVariant_.clear();
        const auto it = variantByProduct_.find(session_.Product().name);
        if (it != variantByProduct_.end() && session_.HasPositionVariant(it->second))
            posVariant_ = it->second;
        if (!posVariant_.empty())
            FD_INFO("product", "active variant '%s' restored for '%s'", posVariant_.c_str(),
                    session_.Product().name.c_str());
    }
}

void App::SetActiveVariant(const std::string& v)
{
    if (v == posVariant_ || !session_.HasPositionVariant(v)) return;
    FD_INFO("product", "active variant: %s -> %s", posVariant_.empty() ? "base" : posVariant_.c_str(),
            v.empty() ? "base" : v.c_str());
    posVariant_ = v;
    const std::string& prod = session_.Product().name;
    if (v.empty()) variantByProduct_.erase(prod);
    else           variantByProduct_[prod] = v;
    SaveUiSettings();
}

// Scripts page selection, after the session rescanned the scripts dir: keep
// the selection on the same FILE (a Save rescans to refresh the description
// and must not hop), otherwise a still-valid index, otherwise the first
// script (or none). The editor buffer is not touched here: a clean buffer
// whose file is no longer listed (product changed) is dropped by the page on
// its next draw, and a DIRTY one is kept and shown as an orphan, because a
// product load is not a licence to discard somebody's edits.
void App::SyncScriptSelection()
{
    int found = -1;
    for (int i = 0; i < static_cast<int>(session_.Scripts().size()); ++i) {
        if (session_.Scripts()[i].path == scriptEd_.path) { found = i; break; }
    }
    if (found >= 0)
        scriptSel_ = found;
    else if (scriptSel_ >= static_cast<int>(session_.Scripts().size()))
        scriptSel_ = session_.Scripts().empty() ? -1 : 0;
    scriptStartErr_.clear();
    scriptBpAnchor_ = -1;
}

bool App::LoadProduct(const std::string& name)
{
    if (!session_.LoadProduct(name)) return false;
    ResetDocumentSelections();
    SaveUiSettings();   // remember as last product for the next startup
    return true;
}

// Thin wrapper: the session owns the data + the file-precedence rules, the UI
// selection reset stays here (no session -> UI callbacks).
void App::LoadRecipesFromDisk()
{
    session_.LoadRecipesFromDisk();
    recipeSel_ = -1;
    recipeStartErr_.clear();
}

// Thin wrapper (like LoadRecipesFromDisk): session loads, App re-points the
// deck at the remembered program/slot (or the first, if this set has neither).
void App::LoadProgramsFromDisk()
{
    session_.LoadProgramsFromDisk();
    RestoreDeckSelection();
    runStartErr_.clear();
}

void App::NewProduct(const char* name)
{
    session_.NewProduct(name);
    // The trays carried over, used cells included: the fixture on the machine
    // did not change because the product folder did. NewProduct does not go
    // through ResetDocumentSelections, so the cursor is re-seeded here.
    workflow_.ClearTrayCursor("", "new product");
    for (const WaffleTray& t : session_.Trays()) workflow_.TraySeed(t.uid, t.usedCells);
    SaveUiSettings();   // remember as last product for the next startup
}

} // namespace firedog
