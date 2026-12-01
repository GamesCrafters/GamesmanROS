#!/usr/bin/env python3
"""
ExecuteMove action server — owns the Type1-Type11 game class taxonomy.

Decodes UWAPI move strings and drives the arm + gripper via action clients.

Coordinate pipeline:
  UWAPI centers → normalize (u, v) in centers.py → robot meters in coords.py

Capture and pickup are shared physical workspace points from calibration.py.
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, ActionClient, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from gamesmanros_interfaces.action import ExecuteMove, MoveArm, MoveGripper
from gamesmanros_interfaces.msg import BoardState

from .calibration import (
    BOARD_HEIGHT_MM,
    BOARD_WIDTH_MM,
    FLIP_X,
    FLIP_Y,
    LIFT_Z_MM,
    ORIGIN_X_MM,
    ORIGIN_Y_MM,
    PICKUP_Z_MM,
    get_capture,
    get_pickup,
)
from .centers import GeometryError, get_centers
from .coords import CoordinateError, CoordConverter


SERVER_WAIT_S = 5.0   # fail a move instead of hanging when a server is down


def board_string(position: str) -> str:
    """UWAPI position without its turn prefix: '1_--x-' -> '--x-'.

    Move indices (M_4_5_x) count from the first board character, so indexing
    the raw position is off by two.
    """
    if len(position) > 1 and position[1] == '_':
        return position[2:]
    return position


# ---------------------------------------------------------------------------
# Motion sequencer — fully async, no spin_until_future_complete
# ---------------------------------------------------------------------------

class MotionSequencer:
    def __init__(
        self,
        arm_client: ActionClient,
        gripper_client: ActionClient,
        logger=None,
        dry_run: bool = False,
        move_retries: int = 2,
    ):
        self._arm = arm_client
        self._gripper = gripper_client
        self._logger = logger
        self.dry_run = dry_run
        self.move_retries = move_retries   # extra attempts after the first

    async def _send_arm(self, x, y, z) -> bool:
        if self.dry_run:
            if self._logger:
                self._logger.info(f"[dry-run] arm → ({x:.4f}, {y:.4f}, {z:.4f})")
            return True
        if not self._arm.wait_for_server(timeout_sec=SERVER_WAIT_S):
            if self._logger:
                self._logger.error('move_arm action server not available')
            return False
        goal = MoveArm.Goal()
        goal.x, goal.y, goal.z = float(x), float(y), float(z)
        gh = await self._arm.send_goal_async(goal)
        if not gh.accepted:
            return False
        result = await gh.get_result_async()
        return result.result.success

    async def _send_gripper(self, open_: bool) -> bool:
        if self.dry_run:
            if self._logger:
                self._logger.info(f"[dry-run] gripper {'open' if open_ else 'close'}")
            return True
        if not self._gripper.wait_for_server(timeout_sec=SERVER_WAIT_S):
            if self._logger:
                self._logger.error('move_gripper action server not available')
            return False
        goal = MoveGripper.Goal()
        goal.open = open_
        gh = await self._gripper.send_goal_async(goal)
        if not gh.accepted:
            return False
        result = await gh.get_result_async()
        return result.result.success

    async def pick_and_place(self, conv: CoordConverter, before, after) -> bool:
        try:
            pickup_z_mm = conv.pickup_z * 1000.0
            bx, by, bz = conv.to_meters(before, pickup_z_mm)
            ax, ay, az = conv.to_meters(after, pickup_z_mm)
        except CoordinateError as exc:
            if self._logger:
                self._logger.error(f"Rejected motion target: {exc}")
            return False
        lz = conv.lift_z

        # Every step is an absolute pose or gripper command, so it is safe to
        # re-send. Index into this list is what recovery resumes from.
        steps = [
            lambda: self._send_gripper(open_=True),    # 0 open before approaching
            lambda: self._send_arm(bx, by, lz),        # 1 hover above piece
            lambda: self._send_arm(bx, by, bz),        # 2 descend onto piece
            lambda: self._send_gripper(open_=False),   # 3 grip
            lambda: self._send_arm(bx, by, lz),        # 4 lift
            lambda: self._send_arm(ax, ay, lz),        # 5 travel to target column
            lambda: self._send_arm(ax, ay, az),        # 6 descend to target
            lambda: self._send_gripper(open_=True),    # 7 release
            lambda: self._send_arm(ax, ay, lz),        # 8 retreat upward
        ]

        attempts = self.move_retries + 1
        start    = 0
        for attempt in range(1, attempts + 1):
            failed = None
            for i in range(start, len(steps)):
                if not await steps[i]():
                    failed = i
                    break
            if failed is None:
                return True

            self._warn(f'pick_and_place step {failed} failed '
                       f'(attempt {attempt}/{attempts}); returning home')
            # Home after EVERY failure, including the last one.
            if not await self._send_arm(*conv.home()):
                self._warn('could not reach home pose; giving up')
                return False

            # Resume point: once the piece is gripped (steps 4-7) keep holding
            # it — re-opening the gripper at home would drop it. Steps 0-3 and
            # the retreat restart where they failed / from the top.
            if failed <= 3:
                start = 0
            elif failed <= 7:
                start = 4 if failed == 4 else 5
            else:
                start = 8
        return False

    def _warn(self, text: str):
        if self._logger:
            self._logger.warn(text)


# ---------------------------------------------------------------------------
# Type class hierarchy (preserves ROS 1 taxonomy)
# ---------------------------------------------------------------------------

class BaseType:
    def __init__(self, game: str, seq: MotionSequencer,
                 centers: list[list[float]], conv: CoordConverter,
                 observe=None):
        self.game = game
        self.seq = seq
        self.centers = centers
        self.pickup = get_pickup()
        self.capture = get_capture()
        self.conv = conv
        # callable(cell_index) -> [x, y] or None. Corrects PICK coordinates when
        # vision is running; falls back to the ideal centre when it is not.
        self._observe = observe

    def pick_coord(self, cell_index: int):
        """Observed position of the piece if vision has it, else the ideal centre."""
        if self._observe is not None:
            seen = self._observe(cell_index)
            if seen is not None:
                return seen
        return self.centers[cell_index]


class Type1(BaseType):
    """Place: pick from the shared off-board stack, place at target cell."""

    def __init__(self, game, seq, centers, conv, observe=None):
        super().__init__(game, seq, centers, conv, observe)
        self.counter = 0

    async def process_move(self, move: str, positions=None) -> bool:
        parts = move.split("_")
        end_index = int(parts[2])
        before = self.pickup[self.counter]
        after = self.centers[end_index]
        self.counter += 1
        return await self.seq.pick_and_place(self.conv, before, after)


class Type2(BaseType):
    """Captures only."""
    async def process_move(self, move: str, positions=None) -> bool:
        parts       = move.split('_')
        start_index = int(parts[1])
        end_index   = int(parts[2])
        start_pos, end_pos = (board_string(p) for p in positions)
        if start_pos[end_index] != end_pos[end_index] and start_pos[end_index] != '-':
            ok = await self.seq.pick_and_place(
                self.conv, self.pick_coord(end_index), self.capture)
            return ok and await self.seq.pick_and_place(
                self.conv, self.pick_coord(start_index), self.centers[end_index])
        return await self.seq.pick_and_place(
            self.conv, self.pick_coord(start_index), self.centers[end_index])


class Type4(BaseType):
    """Re-arrange (slide piece from cell to cell)."""
    async def process_move(self, move: str, positions=None) -> bool:
        parts       = move.split('_')
        start_index = int(parts[1])
        end_index   = int(parts[2])
        return await self.seq.pick_and_place(
            self.conv, self.pick_coord(start_index), self.centers[end_index])


class Type6(BaseType):
    """Re-arrange + Removal."""
    async def process_move(self, move: str, positions=None) -> bool:
        parts       = move.split('_')
        start_index = int(parts[1])
        end_index   = int(parts[2])
        return await self.seq.pick_and_place(
            self.conv, self.pick_coord(start_index), self.centers[end_index])


class Type7(BaseType):
    """Re-arrange + Capture."""
    async def process_move(self, move: str, positions=None) -> bool:
        parts       = move.split('_')
        start_index = int(parts[1])
        end_index   = int(parts[2])
        start_pos, end_pos = (board_string(p) for p in positions)
        if start_pos[end_index] != end_pos[end_index] and start_pos[end_index] != '-':
            ok = await self.seq.pick_and_place(
                self.conv, self.pick_coord(end_index), self.capture)
            return ok and await self.seq.pick_and_place(
                self.conv, self.pick_coord(start_index), self.centers[end_index])
        return await self.seq.pick_and_place(
            self.conv, self.pick_coord(start_index), self.centers[end_index])


_GAME_TYPES = {
    "Type1": (Type1, ["dawsonschess"]),
    "Type4": (Type4, ["3spot", "allqueenschess", "beeline", "change", "dao",
                      "fivefieldkono", "foxandhounds", "hareandhounds",
                      "jan", "joust", "hobaggonu"]),
    "Type6": (Type6, ["dinododgem", "dodgem"]),
    "Type7": (Type7, ["1dchess"]),
}


def _get_type_class(game_id: str):
    for cls, games in _GAME_TYPES.values():
        if game_id in games:
            return cls
    return None


# ---------------------------------------------------------------------------
# ROS 2 node
# ---------------------------------------------------------------------------

class RobotControl(Node):
    def __init__(self):
        super().__init__("robot_control")

        cb_group = ReentrantCallbackGroup()

        self.declare_parameter("board_width_mm", BOARD_WIDTH_MM)
        self.declare_parameter("board_height_mm", BOARD_HEIGHT_MM)
        self.declare_parameter("origin_x_mm", ORIGIN_X_MM)
        self.declare_parameter("origin_y_mm", ORIGIN_Y_MM)
        self.declare_parameter("flip_x", FLIP_X)
        self.declare_parameter("flip_y", FLIP_Y)
        self.declare_parameter("pickup_z_mm", PICKUP_Z_MM)
        self.declare_parameter("lift_z_mm", LIFT_Z_MM)
        self.declare_parameter("dry_run", False)

        self._conv = CoordConverter(
            board_width_mm=self.get_parameter("board_width_mm").value,
            board_height_mm=self.get_parameter("board_height_mm").value,
            origin_x_mm=self.get_parameter("origin_x_mm").value,
            origin_y_mm=self.get_parameter("origin_y_mm").value,
            flip_x=self.get_parameter("flip_x").value,
            flip_y=self.get_parameter("flip_y").value,
            pickup_z_mm=self.get_parameter("pickup_z_mm").value,
            lift_z_mm=self.get_parameter("lift_z_mm").value,
        )

        self._arm_client = ActionClient(
            self, MoveArm, "move_arm", callback_group=cb_group)
        self._gripper_client = ActionClient(
            self, MoveGripper, "move_gripper", callback_group=cb_group)

        self._action_server = ActionServer(
            self,
            ExecuteMove,
            "execute_move",
            execute_callback=self._execute,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.REJECT,
            callback_group=cb_group,
        )

        # Latest observation from vision_node.
        self._board_state: str = ''
        self._piece_cells: dict = {}   # cell_index -> PieceDetection
        self.create_subscription(
            BoardState, '/vision/board_state', self._on_board_state, 10,
            callback_group=cb_group)

        dry_run = bool(self.get_parameter("dry_run").value)
        # Extra attempts after a failed move (each preceded by a return home).
        self.declare_parameter("move_retries", 2)
        self._seq = MotionSequencer(
            self._arm_client, self._gripper_client,
            logger=self.get_logger(), dry_run=dry_run,
            move_retries=int(self.get_parameter("move_retries").value))
        self._game_instance = None
        self._current_game = None

        self.get_logger().info(
            "RobotControl ready "
            f"(board {self._conv.board_width_mm}×{self._conv.board_height_mm} mm"
            f"{', dry_run' if dry_run else ''})"
        )

    def _on_board_state(self, msg: BoardState):
        self._board_state = msg.occupancy
        self._piece_cells = {d.cell_index: d for d in msg.pieces
                             if d.cell_index >= 0}

    def observed_cell(self, cell_index: int):
        """Where vision actually sees the piece in this cell, in board units.

        Returns [x, y] in the same space as centers.py, or None if vision has
        not seen a piece there. Used to correct PICK coordinates only — placement
        always targets the ideal cell centre, which is fixed and calibrated
        (EECS-2025-128 section 3.4).
        """
        d = self._piece_cells.get(cell_index)
        if d is None:
            return None
        return [d.board_x, d.board_y]

    def _get_game_instance(self, game_id: str, variant_id: str):
        try:
            centers = get_centers(game_id, variant_id)
        except GeometryError as exc:
            self.get_logger().error(str(exc))
            return None

        game_key = (game_id, variant_id)
        if self._current_game != game_key:
            cls = _get_type_class(game_id)
            if cls is None:
                self.get_logger().error(f"Unknown game: {game_id}")
                return None
            self._game_instance = cls(game_id, self._seq, centers, self._conv,
                                      self.observed_cell)
            self._current_game = game_key
        elif self._game_instance is not None:
            self._game_instance.centers = centers
        return self._game_instance

    async def _execute(self, goal_handle):
        req = goal_handle.request
        result = ExecuteMove.Result()

        feedback = ExecuteMove.Feedback()
        feedback.status = f"Processing: {req.move_string}"
        goal_handle.publish_feedback(feedback)

        instance = self._get_game_instance(
            req.game_id, req.variant_id)
        if instance is None:
            result.success = False
            goal_handle.abort()
            return result

        if self._board_state:
            self.get_logger().info(f"Board before move: {self._board_state}")

        positions = (req.current_position, req.new_position)
        ok = await instance.process_move(req.move_string, positions)

        result.success = ok
        if ok:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result


def main():
    rclpy.init()
    node = RobotControl()
    from rclpy.executors import MultiThreadedExecutor
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()
