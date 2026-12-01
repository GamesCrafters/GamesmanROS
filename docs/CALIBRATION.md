# UWAPI geometry and coordinate inspection

`centers.py` reads `imageAutoGUIData.themes[defaultTheme]` from the UWAPI
variant endpoint. Each theme provides `space: [width, height]` and an ordered
`centers` list. It fits geometry uniformly into a centered unit square, preserving aspect ratio
and all indices. Start with bounds `[0,width] × [0,height]`, expand them to include
every center, then compute:

```text
X = max(xmax-xmin, ymax-ymin)
u = (x-xmin)/X + (1-(xmax-xmin)/X)/2
v = (y-ymin)/X + (1-(ymax-ymin)/X)/2
```

The combined bounds are centered at `(0.5,0.5)`, with the longer side length 1.
For an 8×2 board, corners map to `(0,0.375)` and `(1,0.625)`.
Negative and out-of-board centers expand the bounds so every center fits within
`[0,1]`. Zero is allowed at the boundary. This includes sentinel values such as
`[-99,-99]`: they now affect scaling and are no longer rejected as placeholders.
When bounds expand, the original board occupies a smaller, potentially offset
region of the centered bounds. Geometry is cached
in memory by game, variant, and theme. Set `GAMESCRAFTERS_API_URL` to override
the default `https://nyc.cs.berkeley.edu/universal/v1` base URL.

## Inspect from the CLI (no ROS or robot required)

From `ros2_ws/src/gamesmanros`:

```bash
python3 -m gamesmanros.centers_cli dao regular
python3 -m gamesmanros.centers_cli dao regular --indices 0 5 15
python3 -m gamesmanros.centers_cli 1dchess standard --board-width-mm 200 --board-height-mm 50 --json
```

Use actual variant IDs from UWAPI. The CLI prints the selected theme and space,
then each original AutoGUI index, raw center, normalized center, robot target
in meters, and rejection status. Shared capture and pickup targets are included.
It never sends motion commands.

For offline inspection, save a variant response (or just its imageAutoGUIData
object) to JSON and pass `--input /absolute/path/to/variant.json`. To inspect
another theme, pass `--theme NAME`. `--help` lists all calibration options.

The physical mapping is:

```text
u' = 1-u if flip_x else u
v' = 1-v if flip_y else v
x_mm = u' * board_width_mm - origin_x_mm
y_mm = v' * board_height_mm + origin_y_mm
```

Physical width and height describe the destination of the entire normalized square.
Use equal physical dimensions to preserve the UWAPI aspect ratio on the robot;
unequal dimensions deliberately stretch it along the two axes.

Defaults are width/height 150 mm, origin X 75 mm (board centred on the base x axis), origin Y 100 mm, X unflipped,
Y flipped, pickup Z 135 mm, and travel Z 185 mm. CLI options include
`--board-width-mm`, `--board-height-mm`, `--origin-x-mm`, `--origin-y-mm`,
`--flip-x`, `--no-flip-y`, and `--z-mm`.

Compare indexed positions against the UWAPI board artwork, then compare robot
coordinates against measured board locations. The SVG space can include margins;
its outer boundaries are not necessarily the outermost cell centers. The mapping
supports axis flips, not arbitrary rotation. Shared storage is defined separately
in `calibration.py` in robot-frame millimeters and needs physical calibration.
The usable-center check is a range heuristic, not a collision or reachability check.

## Automated verification

From `ros2_ws/src/gamesmanros`:

```bash
PYTHONPATH=. python3 -m unittest discover -s tests -v
```

Tests use offline geometry and mocked HTTP responses. They do not establish live
API availability, motion planning, or physical alignment.

## ROS integration and physical verification

Only `variant_id` is added to `ExecuteMove`; the manager passes the selected
variant and the executor loads its geometry. No center arrays are sent in goals.
API failures abort the move; cached geometry remains available within the process.
Rebuild the workspace and source its setup after changing the action interface.

For ROS dry-run testing, start the executor directly:

```bash
ros2 run gamesmanros robot_control --ros-args -p dry_run:=true
```

The launch file does not expose a dry_run launch argument. Send valid ExecuteMove
goals with game_id, variant_id, and the existing move/position fields. Inspect
logged approach, pickup, lift, and destination targets. Full MoveIt simulation
requires separately configured mock hardware.

The robot reads the same calibration defaults as the CLI. Override node parameters
`board_width_mm`, `board_height_mm`, `origin_x_mm`, `origin_y_mm`, `flip_x`,
`flip_y`, `pickup_z_mm`, and `lift_z_mm` at startup. CLI overrides are inspection-only;
apply the same values to the robot explicitly. Restart after calibration changes.

Begin physical checks above an empty board at a measured clearance height. Verify
edge and interior cell centers and index orientation before lowering to piece height.
Then check a legal pick-and-place, shared storage, captures, and game/variant switches.
Use measured piece/gripper clearance as the alignment tolerance. See SETUP.md for
hardware prerequisites. Geometry support does not add new game move semantics.
