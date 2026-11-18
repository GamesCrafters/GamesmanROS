#!/usr/bin/env python3
"""
ExecuteMove action server — owns the Type1-Type11 game class taxonomy.

Decodes UWAPI move strings and drives the arm + gripper via action clients,
replacing the blocking direct calls from the ROS 1 robotControl.py.

Coordinate pipeline (preserved from ROS 1):
  SVG index → svg_to_meters() affine flip → scale + offset → meters → arm_controller

Fixes over original version:
  - All motion calls are async (eliminates spin_until_future_complete deadlock)
  - game_id comes from the ExecuteMove goal, not a ROS param
  - Subscribes to /vision/board_state for live board state monitoring
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, ActionClient, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from gamesmanros_interfaces.action import ExecuteMove, MoveArm, MoveGripper
from gamesmanros_interfaces.msg import BoardState
from .centers import get_centers, get_pickup, get_capture, get_dim

BOARD_SIZE_MM = 150.0
Y_OFFSET_MM   = 100.0
PICKUP_Z_MM   = 135.0
LIFT_Z_MM     = 185.0


# ---------------------------------------------------------------------------
# Coordinate conversion
# ---------------------------------------------------------------------------

class CoordConverter:
    def __init__(self, dim: int):
        self._dim     = dim
        self.dim      = dim        # public; scene.py sizes the board from it
        self.scaling  = BOARD_SIZE_MM / dim
        self.x_offset = BOARD_SIZE_MM / 2 + 50.0
        self.y_offset = Y_OFFSET_MM
        self.pickup_z = PICKUP_Z_MM / 1000.0
        self.lift_z   = LIFT_Z_MM   / 1000.0

    def home(self) -> tuple:
        """Recovery pose: board centre at travel height.

        The centre of the board is the point most likely to be reachable
        whatever cell a move failed on, and travel height clears every piece.
        """
        c = (self._dim + 1) / 2          # centre of the 1..dim SVG range
        return self.svg_to_meters([c, c], LIFT_Z_MM)

    def svg_to_meters(self, svg: list, z_mm: float) -> tuple:
        """Convert SVG [col, row] to robot base-frame (x, y, z) in meters."""
        # Flip Y: SVG row 0 is top of board, robot row 0 is closest to base
        flipped_row = abs(-svg[1] + (self._dim + 1))
        x = (svg[0] * self.scaling - self.x_offset) / 1000.0
        y = (flipped_row * self.scaling + self.y_offset) / 1000.0
        z = z_mm / 1000.0
        return x, y, z


# ---------------------------------------------------------------------------
# Motion sequencer — fully async, no spin_until_future_complete
# ---------------------------------------------------------------------------

class MotionSequencer:
    def __init__(self, arm_client: ActionClient, gripper_client: ActionClient,
                 move_retries: int = 2, logger=None):
        self._arm     = arm_client
        self._gripper = gripper_client
        self.move_retries = move_retries   # extra attempts after the first
        self._log     = logger

    async def _send_arm(self, x, y, z) -> bool:
        goal            = MoveArm.Goal()
        goal.x, goal.y, goal.z = x, y, z
        gh              = await self._arm.send_goal_async(goal)
        if not gh.accepted:
            return False
        result          = await gh.get_result_async()
        return result.result.success

    async def _send_gripper(self, open_: bool) -> bool:
        goal      = MoveGripper.Goal()
        goal.open = open_
        gh        = await self._gripper.send_goal_async(goal)
        if not gh.accepted:
            return False
        result    = await gh.get_result_async()
        return result.result.success

    async def pick_and_place(self, conv: CoordConverter,
                             before_svg: list, after_svg: list) -> bool:
        bx, by, bz = conv.svg_to_meters(before_svg, PICKUP_Z_MM)
        ax, ay, az = conv.svg_to_meters(after_svg,  PICKUP_Z_MM)
        lz         = conv.lift_z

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
        if self._log is not None:
            self._log.warn(text)


# ---------------------------------------------------------------------------
# Type class hierarchy (preserves ROS 1 taxonomy)
# ---------------------------------------------------------------------------

class BaseType:
    def __init__(self, game: str, seq: MotionSequencer, observe=None):
        self.game    = game
        self.seq     = seq
        # callable(cell_index) -> [x, y] or None. Corrects pick coordinates
        # when vision is running; falls back to the ideal centre when not.
        self._observe = observe
        self.centers = get_centers(game)
        self.pickup  = get_pickup(game)
        self.capture = get_capture(game)
        self.dim     = get_dim(game)
        self.conv    = CoordConverter(self.dim)

    def pick_coord(self, cell_index: int):
        """Observed position of the piece if vision has it, else the ideal centre."""
        if self._observe is not None:
            seen = self._observe(cell_index)
            if seen is not None:
                return seen
        return self.centers[cell_index]


class Type1(BaseType):
    """Place: pick from off-board stack, place at target cell."""
    def __init__(self, game, seq, observe=None):
        super().__init__(game, seq, observe)
        self.counter = 0

    async def process_move(self, move: str, positions=None) -> bool:
        parts     = move.split('_')
        end_index = int(parts[2])
        before    = self.pickup[0][self.counter]
        after     = self.centers[end_index]
        self.counter += 1
        return await self.seq.pick_and_place(self.conv, before, after)


class Type2(BaseType):
    """Captures only."""
    async def process_move(self, move: str, positions=None) -> bool:
        parts       = move.split('_')
        start_index = int(parts[1])
        end_index   = int(parts[2])
        start_pos, end_pos = positions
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
        start_pos, end_pos = positions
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
        super().__init__('robot_control')

        cb_group = ReentrantCallbackGroup()

        self._arm_client = ActionClient(
            self, MoveArm, 'move_arm', callback_group=cb_group)
        self._gripper_client = ActionClient(
            self, MoveGripper, 'move_gripper', callback_group=cb_group)

        self._action_server = ActionServer(
            self,
            ExecuteMove,
            'execute_move',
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

        # Extra attempts after a failed move (each preceded by a return home).
        self.declare_parameter('move_retries', 2)
        self._seq           = MotionSequencer(
            self._arm_client, self._gripper_client,
            move_retries=self.get_parameter('move_retries').value,
            logger=self.get_logger())
        self._game_instance = None
        self._current_game  = None

        self.get_logger().info('RobotControl ready')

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

    def _get_game_instance(self, game_id: str):
        if self._current_game != game_id:
            cls = _get_type_class(game_id)
            if cls is None:
                self.get_logger().error(f'Unknown game: {game_id}')
                return None
            self._game_instance = cls(game_id, self._seq, self.observed_cell)
            self._current_game  = game_id
        return self._game_instance

    async def _execute(self, goal_handle):
        req    = goal_handle.request
        result = ExecuteMove.Result()

        feedback        = ExecuteMove.Feedback()
        feedback.status = f'Processing: {req.move_string}'
        goal_handle.publish_feedback(feedback)

        # game_id now comes directly from the goal (not a ROS param hack)
        instance = self._get_game_instance(req.game_id)
        if instance is None:
            result.success = False
            goal_handle.abort()
            return result

        if self._board_state:
            self.get_logger().info(f'Board before move: {self._board_state}')

        positions = (req.current_position, req.new_position)
        ok        = await instance.process_move(req.move_string, positions)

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
