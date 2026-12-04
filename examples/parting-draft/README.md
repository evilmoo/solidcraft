# Draft and Parting Draft after an edit

The same part, a 60 × 40 × 15 mm block with a Ø16 boss on top, drafted 3° from the XY plane two ways, then edited the way a design usually changes: the history is rolled back to before the draft, a feature is added, and the history is rolled forward again.

| Script | Draft | Edit | Result |
|---|---|---|---|
| `draft-notch.json` | Draft, five picked faces | a Box (Cut) notch through the front wall | Draft1 fails: "the reference `F1:-y` no longer exists as it was picked; reselect it" |
| `draft-rib.json` | Draft, five picked faces | a Box (Join) rib on top | rebuilds with no message, but the rib's four walls are square to the pull (0°) |
| `parting-draft-notch.json` | Parting Draft, the XY plane | the same notch | rebuilds; all 8 walls at 3°, including both halves of the front wall and the notch's walls |
| `parting-draft-rib.json` | Parting Draft, the XY plane | the same rib | rebuilds; all 8 walls at 3°, including the rib's |

The boss's side is a 3° cone in every script that builds. Each script ends with `model.faces`, which lists every face's plane normal (and a cone's half-angle), so each wall's angle to the pull can be checked: a normal's Z part is sin(angle).

Run with `solidcraft-cli run <script> --results`. The Draft scripts run on main; the Parting Draft scripts need the prototype on this branch (`solid.parting_draft`).
