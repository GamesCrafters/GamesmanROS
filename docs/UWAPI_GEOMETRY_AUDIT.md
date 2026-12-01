# UWAPI center audit

Scope: local GamesCraftersUWAPI checkout, commit
`ec1c207f23a43288f19116ae95530e64824500ef` (including current working-tree contents).
Geometry file SHA-256: `f59359d62e96ec64063484bf669254a16284398fa30ce56d5c206b67414d5a6a`.
The checkout has uncommitted geometry changes; this hash identifies the audited contents.

This is an offline source audit, not verification of the deployed service or
physical board artwork. Current metadata exclusions and validation are documented
below, alongside remaining geometry discrepancies.

## Coverage and method

Enumerated all 113 registered games and all 363 explicitly registered variants,
including dictionary comprehensions. Evaluated the registry assignment using stub
constructors to avoid importing solver/network dependencies. Executed the actual
`get_image_autogui_data(game_id, variant_id)` for each pair and inspected every
theme, not only the default. Custom/unbounded variant IDs are not exhaustive.
All 107 registered geometry generators were exercised.

356 variants across 107 games returned geometry: 366 theme records total.
365 themes parsed successfully; Beeline had one malformed center. The successfully
parsed themes contained 19,590 center entries. Checked dimensions, coordinate shape,
finite values, defaults, duplicates, negative coordinates, declared-bound overflows,
and current normalized coordinates. All successfully parsed outputs were within
[0,1] to tolerance 1e-12. This numerical success does not establish that indices
represent physical piece locations.

An exploratory extreme-coordinate flag was set when x < -W, y < -H, x > 2W,
or y > 2H. Source inspection was then used to interpret flags; this is not a
proposed production sentinel rule. There were 22 out-of-bounds theme records
across 10 games, 15 with negative coordinates, and 86 with duplicate coordinates.
270 parsed themes had none of those flags. These flags overlap and are not all bugs.

## Additional discrepancies

- **Beeline/regular**, basic theme, index 2: `[90,37,3]` has three values.
  The intended value appears to be `[90,37.3]` from symmetry, but that correction
  requires upstream confirmation. Current parsing rejects the complete geometry.
- **Kani Nari Ebi**: `3x5` and `5x3` both yield `[5,5]` and 25 centers.
  The generator branches on integer 2/3, while the route passes public string
  variant IDs. Normalization cannot correct selection of the wrong geometry.
- **Kayles**, kings theme, variants 5–9: last control center is at x=size+0.25.
  Expanded bounds retain 95.24–97.30% of declared-board scale. The geometry includes
  pin locations plus additional move-control positions; these are not all pins.
- **Klotski**, two variants and four themes each: centers extend 0.5 beyond board
  edges. The generator constructs these from move endpoints for pieces of several
  shapes. They are plausible UI positions, not necessarily legal physical targets.
  Each declared board retains 83.33% of its previous linear scale.
- **Spinout/5_piece**, red theme, index 12: `[6.25,1]` exceeds space `[6,2]`.
  Expanded bounds retain 96% of declared scale. Confirm whether this is an intended
  off-board destination or an incorrect canvas extent before interpreting it physically.
- **Topitop** additionally has y≈-0.07 at indices 0,6,12: these are rendered stacked
  component offsets, distinct from the extreme hidden-state entries.

## Duplicates and UI geometry

Duplicated positions occur in Klotski (8 themes), L Game (1), Marble Circuit (64),
Nine Men's Morris (2), Quixo (3), Shift-Tac-Toe (1), Snake (1), Stormy Seas (4),
Tic-Tac-Two (1), and Topitop (1). These include overlapping entity/control layers,
alternative piece placements, padding, and metadata. They should not be deduplicated:
AutoGUI indices have distinct meanings even when coordinates match.

Marble Circuit explicitly documents slots, inventory icons/counts, goals/results,
padding, placement controls, confirmation, and removal indices within one list.
L Game also contains 48 L-shaped move-button centers. Other generators include
pass/end-game buttons. A finite in-bounds center is therefore not sufficient evidence
of a physical movable space. The Image AutoGUI schema does not provide a universal
robot-usable-center mask. `defaultAnimationWindow` is useful evidence but not a
universal definition of robot targets.

## Missing geometry

- `abalone/regular`
- `hopndrop/map1`
- `mancala/regular`
- `quarto/regular`
- `sim/regular`
- `tictactoe/regular`
- `tictactoe/misere`

These return no Image AutoGUI geometry and cannot use this loader as-is.

## Follow-up and implemented normalization policy

Retain uniform scaling and centered padding for real board geometry, including
legitimate negative coordinates. Keep index ordering, but separate raw centers
from robot-usable targets. Exclude confirmed hidden metadata from fitting and
reject motion to those indices. Prefer explicit index-role metadata upstream;
until available, use reviewed exclusions/configuration and warnings, rather than
silently declaring every fitted center usable. A magnitude heuristic alone cannot
distinguish every legitimate negative coordinate from hidden state.

Fix or report the Beeline malformed pair and Kani Nari Ebi public-ID mismatch
upstream. Review the remaining small overflows before physical use.
The normalization fix below addresses reviewed metadata only; upstream geometry
issues and other UI-versus-physical-position distinctions remain unresolved.

## Implemented metadata exclusions

`centers.py` now excludes these reviewed slots from normalization bounds:

- 3-Spot/regular, standard theme: index 13, `[-98.9875,-98.9875]`.
- Chung-Toi/regular, regular theme: index 9, `[-99,-99]`.
- L Game/regular, regular theme: indices 16–20, `[-99,99]`.
- Nine Men's Morris/regular, wikipedia theme: indices 26–27, `[-999,-999]`.
- Nine Men's Morris/6mmNoFly, wikipedia theme: indices 18–19, `[-999,-999]`.
- Tic-Tac-Two/regular, regular theme: indices 35–37, `[-999,-999]`.
- Topitop/regular, beach theme: indices 54–55, `[-99,-99]`.
- Adugo/5x5, regular theme: index 0, `[100,100]` (off-screen slot preceding
  the declared animation window).

Exclusions require the exact game/variant/theme/index and matching raw coordinates
(absolute tolerance 1e-8). There is no global negative-coordinate or magnitude
filter. If upstream changes an index or coordinate, that entry is not automatically
excluded; the reviewed list must be reassessed. This policy does not classify all
possible metadata or UI control centers.

The original `centers` list preserves every raw point and index.
`excluded_indices` identifies reviewed metadata. `normalized_centers`, `center(i)`,
and `get_centers()` retain list length and return `None` in excluded slots.
The existing converter rejects those `None` targets through `is_usable_center`
before robot motion, without changes to action interfaces or move handlers.
Callers must not remove the `None` entries, which would shift AutoGUI indexing.

Fitting uses the union of the declared board rectangle and non-excluded centers,
a shared denominator `max(expanded_width, expanded_height)`, and centered padding.
Legitimate negative coordinates remain included. Topitop's small y≈-0.07 offsets
remain included; its fitted scale is 4.07 rather than 103. Klotski's negative
move endpoints also remain included. Centered padding centers the combined bounds;
the original rectangle may be offset if valid outlying centers expand one side.

## CLI verification

From `ros2_ws/src/gamesmanros`:

```bash
python3 -m gamesmanros.centers_cli 3spot regular --indices 12 13 14
python3 -m gamesmanros.centers_cli 3spot regular --indices 12 13 14 --json
```

For offline verification, add `--input /absolute/path/to/variant.json` using a
saved UWAPI response or imageAutoGUIData object. This never sends robot commands.

Index 13 shows its original raw coordinate, no normalized/robot target, and
`excluded metadata center`. JSON uses `excluded: true`, `normalized: null`,
`robot_m: null`; all indices remain present. Bounds are `[0,0,3.025,4]` and shared
scale is 4. Neighbors 12 and 14 remain valid at their original indices.

Validation: 23 unit/CLI tests pass, including every reviewed exclusion, index
preservation, coordinate matching, negative-coordinate fitting, and converter
rejection. Rechecked all 365 parseable themes from the audited local UWAPI checkout:
17 metadata slots across eight theme records were excluded and rejected for motion;
all remaining normalized centers fit [0,1]. Beeline still fails schema validation
as documented above. No upstream source, robot move handlers, launch files,
calibration settings, or ROS interfaces were changed for this fix.
