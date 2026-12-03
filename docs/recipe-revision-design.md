# Recipe revisions

Every Save that changes a recipe keeps what it became, who saved it and why.

Before this a Save overwrote the product's recipes file and the previous
content was gone. Positions already had a journal (`core/PositionHistory`);
this is the same idea for recipes, in the same shape.

## 1. The rules

- **A revision is made automatically, by DIFF, inside the save.**
  `ProductSession::RecordRecipeRevisions` is the one writer, called by
  `SaveRecipes` and `SaveRecipesTo` after a successful write and BEFORE
  `RebaselineRecipes` — it compares each recipe with `recipeBaselineByUid_`,
  the content at the last load or save. A caller says WHY (`source`), never
  what. A Save that changes nothing appends nothing.
- **Append-only, kept for ever.** Nothing rewrites, trims or deletes a history
  file — not Restore, not deleting the recipe.
- **There is no release step.** A revision is a record. It never decides what
  may run: a run executes what the editor holds, as before.

## 2. The file

`<product>/recipe_history/<recipe uid>.jsonl` (machine root — part of the
product document; with no product loaded, `<root>/config/recipe_history/`).
One JSON line per revision (`session/RecipeHistory`):

| Key | |
|---|---|
| `rev` | 1..n within this recipe |
| `at`, `by` | UTC stamp; the signed-in operator (the session's author, written only by `App::LogIn`) |
| `action` | `baseline`, `add`, `save`, `delete` |
| `source` | `save`, `save product`, `import <file>` |
| `note` | optional — typed in the recipe header, or `restore of rev N` |
| `name`, `steps` | the recipe's name and leaf-step count then |
| `hash` | `RecipeStepsHash` of its own steps |
| `run_hash` | `RecipeRunHash` (sub-recipes inlined): the value a cycle-time record carries, so a timing row can be matched to a revision |
| `recipe` | the WHOLE recipe (`RecipeToJson`) — any one line can put it back |

| At a save | Entry |
|---|---|
| content differs from the baseline | `save` |
| uid not in the baseline (new, duplicated, pasted, imported) | `add` |
| baseline uid gone from the library | `delete`, carrying what it was |
| the recipe has no history file yet | first `baseline` (its content BEFORE this save), then the change if any |

The last row is how history starts: on the first Save after this feature, and
in a new product's folder (history is per product folder; `NewProduct` copies
nothing). Without it the first change would have nothing to be compared with.

`run_hash` moves when a called sub-recipe changes; the parent then gets no
revision of its own, because its own content did not change.

## 3. Note

The recipe header (no step selected) has a *revision note* field. The note is a
pending value in the session, per recipe uid; the save that records that recipe
consumes it, and a reload (discard) drops it.

## 4. The Recipe History window

`ui/windows/WndRecipeHistory.cpp` — the header's **History** button, or View >
Recipe History. Technician, like the editor. It only reads, stays open during a
run and raises no modal.

- Left: the revisions, newest first. The recipe picker also lists DELETED
  recipes (a history file with no recipe).
- Right: what the selected revision changed — against the revision before it,
  or against the editor's content now.
- The diff is `DiffRecipes`: steps paired by `PorPairSteps` (type + nickname,
  then type), through children and else branches; a paired step compared key by
  key (params, `variants.<name>.<param>`, enabled, nickname, on_error); plus
  the recipe's own fields. A step that MOVED reads as one removed and one
  added. A value that is a uid is shown with the name it has today.
  The POR compare is not used: it reports a taught point as "measured" and a
  model by existence only, which is right between machines and wrong here.

## 5. Restore

**Restore never writes history.** `ProductSession::RestoreRecipeRevision` loads
the revision's content into the editor as UNSAVED edits (in place under its
uid; a deleted recipe is added back) and sets the pending note. The operator
looks at it, then Save records a new revision like any other. Disabled while
`orch_.Busy()`.

A revision does not carry detection models, positions or alignments. A restored
step that owned a model which was swept when the step was removed
(`SyncStepDetectors`) names a model that no longer exists: the window counts
them, and such a step needs a new model in its helper. Positions have their own
journal.

## 6. Not built

- No approval / release, no "production runs revision N".
- A DUT's `$run` entry does not name the revision that ran (it carries no hash
  today); `run_hash` is the hook.
