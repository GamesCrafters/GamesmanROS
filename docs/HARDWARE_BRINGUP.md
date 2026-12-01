# ACTUALLY DO THIS

CHANGE THE DOCKER COMPOSE YML

add device ttyAMA0


xhost +local:
docker compose -f docker/docker-compose.yml run --rm -e DISPLAY=$DISPLAY -e LIBGL_ALWAYS_SOFTWARE=1 dev

colcon build --symlink-install

source install/setup.bash


ros2 launch mycobot_280_moveit_config demo.launch.py hardware:=true
ros2 launch gamesmanros gamesmanros.launch.py hardware:=true port:=/dev/ttyAMA0 baud:=1000000
ros2 run gamesmanros game_manager


# Real-arm runbook (Raspberry Pi)

You'll use 2 terminals, plus a third for emergencies. Every command is one line — paste only the command, not the code fences.

**Before you start:** the Pi needs the latest code (push from your laptop, then `git pull` on the Pi). Power on the arm, clear the area, and keep your hand near the power switch.

## Terminal 1: the container and the launch

Run these on the Pi over SSH:

```
cd ~/GamesmanROS
docker run -it --rm --name gm --net=host --ipc=host -w /ws --device=/dev/ttyAMA0 -v $HOME/GamesmanROS/ros2_ws:/ws -v $HOME/GamesmanROS/scripts:/scripts gamesmanros:humble
```

The prompt becomes `root@…:/ws#`. Rebuild only if the code changed since your last build:

```
colcon build --symlink-install
source install/setup.bash
```

Then start everything:

```
ros2 launch gamesmanros gamesmanros.launch.py game_id:=dodgem hardware:=true port:=/dev/ttyAMA0 baud:=1000000
```

Wait for `MycobotTopics ready`, `JointTrajectoryActionServer ready` and `ArmController ready`. Leave this terminal running.

## Terminal 2: checks and commands

```
docker exec -it gm bash
ros2 topic echo /mycobot/angles_real --once
```

**Look at the angles.** Every joint must be inside its planning limit: J1 ±165°, J2 ±132°, J3 ±147°, J4 ±142°, J5 ±162°, J6 ±177°. If one isn't, see the tip at the bottom before going on.

```
ros2 topic hz /joint_states
ros2 param set /joint_trajectory speed 20
```

`/joint_states` should print a steady rate.

**First move** (board centre, travel height):

```
ros2 action send_goal /move_arm gamesmanros_interfaces/action/MoveArm "{x: 0.0, y: 0.19, z: 0.185}" --feedback
```

Watch the path. Cut the power if anything looks wrong. A good run ends with `success: true`.

**Then a short hop**, and back:

```
ros2 action send_goal /move_arm gamesmanros_interfaces/action/MoveArm "{x: -0.03, y: 0.16, z: 0.185}" --feedback
ros2 action send_goal /move_arm gamesmanros_interfaces/action/MoveArm "{x: 0.0, y: 0.19, z: 0.185}" --feedback
```

The numbers are metres from the base, not radians. Stay at z = 0.185 for now.

## Check the board position before any pick

The layout follows the thesis (EECS-2025-128): the 150 mm board is centred on
the arm with its near edge 100 mm from the base centre, so it spans
**x −75 … +75 mm, y 100 … 250 mm**. The jig's base cutout puts it there. Every
game's whole UWAPI image is fitted into that square (dodgem: 4×4 including the
exit bars, 37.5 mm cells), so nothing is set per game.

With the thesis gripper orientation (`eef_orientation:=full`, the default) all
16 dodgem cells plan as straight-line moves in simulation. With `down`, cells 13
and 14 (120 mm from the base) cannot be picked — do not use `down` with this
layout.

Hover over cell 14 and check the gripper is over it before any pick:

```
ros2 action send_goal /move_arm gamesmanros_interfaces/action/MoveArm "{x: 0.0188, y: 0.1188, z: 0.185}" --feedback
```

If the paper sits elsewhere, fix the paper. To test a different placement
without the arm: `ros2 run gamesmanros reach_sweep --ros-args -p origin_x_mm:=… -p origin_y_mm:=…`
(the same names work as launch arguments).

## Move one piece

Put a piece on cell 4 (second row from the far edge, leftmost column of the 4×4 dodgem grid):

```
ros2 action send_goal /execute_move gamesmanros_interfaces/action/ExecuteMove "{game_id: dodgem, variant_id: regular, move_string: M_4_5_x, current_position: '1_----o---o----xx-', new_position: '2_-----o--o----xx-'}" --feedback
```

It picks from cell 4 and places on cell 5. The pick height is
`PICKUP_Z_MM = 135` (flange height, not fingertip); if the gripper closes above
or presses into the piece, override it the same way: `-p pickup_z_mm:=…`.

## Play a game

`game_manager` prompts for the game and players, so it needs its own terminal
(the launch does not start it):

```
docker exec -it gm bash
source install/setup.bash && ros2 run gamesmanros game_manager
```

## Terminal 3 (only when needed): make the arm limp

Support the arm with one hand first, since it drops. Cut the power switch, or Ctrl-C Terminal 1 and then run this in a container shell:

```
python3 -c "from pymycobot import MyCobot; MyCobot('/dev/ttyAMA0', 1000000).release_all_servos()"
```

## Tip: stiff arm, or a joint outside its range

The arm rejects any angle outside its own range (J1 ±168°, J2 ±135°). If a joint is resting beyond that, the first point of every trajectory (the current pose) is rejected, so the arm does not move even though the log says `Executing trajectory`. Ctrl-C alone does **not** release the servos; they keep holding their last pose, which is why the arm stays stiff.

**To fix it: release the servos and restart.**

1. Ctrl-C the launch in Terminal 1, so nothing else holds the serial port.
2. Support the arm, then run the release command from the Terminal 3 section.
3. Move the arm by hand until every joint is inside its planning limit (an upright pose is a good target).
   If a joint will not move even when released, stop — that is a mechanical problem. Do not force it. Power-cycle the arm and try again.
4. Restart the launch in Terminal 1.
5. In Terminal 2, run `ros2 topic echo /mycobot/angles_real --once` and check the angles against the limits above, then retry the first move.

To lock the servos again without power-cycling, run `MyCobot('/dev/ttyAMA0', 1000000).focus_all_servos()` the same way, or send any joint command. The arm then holds wherever it is.

## If planning fails

With `2>&1 | tee ~/b.log` added to the end of the launch line, this shows the likely cause:

```
grep -n -i -E "start state|collision|bounds|IK solution|Planning failed|died" ~/b.log | tail -30
```
