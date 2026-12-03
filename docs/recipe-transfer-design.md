# Recipe export / import

One recipe, as one file, carried to another machine.

A long recipe built on one station used to be rebuilt by hand on the next: the
clipboard Copy / Paste carries every uid across unchanged, so the pasted recipe
names positions, sub-recipes and detection models that do not exist there.

## 1. The rule

Every uid is per machine, and everything taught describes ONE machine. So an
import **never trusts another machine's numbers**. It is the POR deploy's rule
(`docs/por-design.md` §7.4) applied to one recipe, through the same code:
`por/PorTranslate` is the ONE translator, used by `PlanDeploy` and by
`PlanRecipeImport`.

What is new here, and deliberately different from the POR deploy: the file
**carries** detection models, alignment procedures, grip profiles and trays. The
deploy leaves those out because a master is distributed to many machines; an
export is one engineer moving their own work, and re-typing an ROI, a filter
chain and a tray's masks is exactly the labour being saved. They arrive as a
**starting point, never a licence** — see §3.

## 2. The file

`<data root>/recipe_transfer/<name>_<yyyymmdd_hhmmss>.fdrecipe`, JSON
(`session/RecipeBundle`). Export never overwrites. Import lists the same folder:
the file is carried there by hand, because an OS file dialog would block the UI
thread.

| In the file | What |
|---|---|
| `recipes` | the exported recipe and every recipe it reaches (`sub_recipe`, `on_fail`; disabled steps included) |
| `positions` | only the rows something names, incl. the private poses of carried owners |
| `alignments` | each `AlignUid` a step names — frame (`result`) and run history stripped |
| `grips`, `trays` | each `GripUid` / `TrayUid` a step names |
| `vision` | every model referenced: a step's own (`StepDetectorParams`), a station's tiers, a grip's, a named one |
| `files` | base64: `vision/<uid>.pgm` + `<uid>_view.pgm`, product `scripts/`, `prompt_images/` |
| `script_paths` | a step stores a script as a PATH on the exporting machine: path → carried file name |

Standard and shipped scripts are not carried (they arrive with the exe).

## 3. What an import does

| Reference | On this machine |
|---|---|
| `PositionUid` | the position of the same device + name; else an **untaught placeholder** (`SavedPos::untaught`: orange, never driven to) |
| `PointXyz` (`view_point`, dispense `point`) | `{}` — the untaught point; a run refuses the step until *Teach here* |
| a step's own detection model | a copy under a fresh uid, **`VisionModel::untaught`** |
| alignment procedure | this product's of the same NAME; else ADOPTED: nominals (local frame) and settings carried, station and nominal poses as untaught placeholders, station detectors untaught, no frame |
| grip profile | same; adopted with its inspect pose a placeholder, its detector untaught, **its reference offset cleared** (no reference = no PASS) |
| waffle tray | same; adopted with rows / cols / masks, **corners untaught**, used cells cleared |
| named detection model | this product's of that name, else adopted untaught |
| `sub_recipe` / `on_fail` | the dialog's per-recipe action (below) |
| product script | written if this product has none of that name; the step is re-pointed at it |
| device, pin, light, map, topic names | as written — the editor's issue band flags what this machine lacks |

Never carried: device registration, needle calibration, transforms, maps
(machine state); beacons, datums, object results, registered objects (run time).

**Per recipe, when the name already exists here:** *Add as a copy*
(`<name> (imported)`), *Use this machine's* (nothing written — the default for a
called recipe), *Replace* (the default for nothing). A REPLACED recipe's steps
are paired with the old ones by `PorPairSteps`, and a paired step keeps **this
machine's** taught points and detection models — so re-importing an updated
recipe does not cost a re-teach.

## 4. `VisionModel::untaught`

An imported model's ROI, filters, exposure, light and patch are another
camera's. Every run-time detection refuses it with `UntaughtModelMessage`
(`detect_object`, `datum_reference` before its first point moves, `vision_detect`,
an alignment station tier — which counts as a miss, so a station with the manual
fallback asks the operator — and a grip detection). The teach page and the
helper still run it, so it can be tried.

Cleared in exactly two places, both in `DrawVisionTeachBody`: a template taught
here, and the Admin's **Accept on this machine**. `CopyVisionModelAs` keeps it.

## 5. One writer, clean document

`BuildRecipeBundle` and `PlanRecipeImport` are pure.
`ProductSession::ApplyRecipeImport` is the one writer: it APPENDS (models,
placeholder positions, adopted alignments / grips / trays, new recipes),
overwrites nothing but a recipe the plan replaces, and saves every document it
touched (positions through `SavePositions("import <file>")`, so the journal
records them by diff). Hence both buttons are disabled while the recipes are
dirty or `orch_.Busy()`: an export reads the step models `SyncStepDetectors`
left on disk, and an import must not leave a half-saved state. The recipes an
import adds or replaces get a revision with the source `import <file>`
(`docs/recipe-revision-design.md`). The dialog is a
modal like the editor's others and closes itself if a run starts.

## 6. Known limits

- A step with `use_current_position` still gets `{}` for its stored
  `view_point` and is refused until taught or the point is removed (the POR
  translator's behaviour, unchanged).
- A position is looked up on the step's `device` param, as the translator does.
- A step-owned `model` is still a `String` param: a missing one fails when the
  step runs, not at validation.
- Vision detection inside trays / other modules, when it comes, adds its model
  to `Collector` (export) and to the adoption pass (import) — nothing else.
