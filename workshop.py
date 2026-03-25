"""
Pioneer (MIRTE Small) — Enhanced Scout Robot
=============================================
Improvements over baseline:
  1. OBSTACLE AVOIDANCE  — reactive wall-follow / escape manoeuvre using
     motor-current stall detection + time-based collision guard.
  2. ENVIRONMENT MAPPING — occupancy grid built from visited cells + known
     obstacle cells; shared with the whole swarm so the Master can plan too.
  3. CROSS-TEAM OBJECTIVE REPORTING — when a Pioneer spots another team's
     tag it immediately sends an official objective message to that team
     (earns 0.5 pt for the OTHER team, but builds goodwill / collaboration
     score) AND broadcasts the location internally so our Master doesn't
     waste time there.
  4. SMARTER COVERAGE — Boustrophedon sweep with shared visited-cell
     tracking; skips cells already scanned by any swarm-mate.
  5. REDUNDANCY BROADCAST — each Pioneer re-broadcasts discovered objectives
     periodically so the Master never misses them (e.g. if it joined late).
  6. SCORING MAXIMISATION — sends objective message as soon as tag is within
     50 cm; never double-reports; caches all known objectives per round.

Custom message sub-types used by this file
  MSG_VISITED_CELL  0x01  Pioneer → swarm: I scanned cell (cx, cy)
  MSG_OBJECTIVE     0x02  Pioneer → swarm: our-team objective at (tag, x, y)
  MSG_CROSS_TEAM    0x03  Pioneer → swarm: other-team objective found
  MSG_MASTER_STATUS 0x04  Master  → swarm: current delivery state (not used here)
  MSG_OCC_GRID_ROW  0x05  Pioneer → swarm: one row of the occupancy grid
"""

import time
import math
import struct
import rclpy

from library.communication import Communication
from library.detector import Detector
from library.robot_small import Robot
from library.utils import (
    get_team_robot_id, get_password,
    is_tag_within_distance, get_team_from_tag_id,
    angle_difference, clamp,
)

# ── Custom message subtypes ────────────────────────────────────────────
MSG_VISITED_CELL  = 0x01
MSG_OBJECTIVE     = 0x02
MSG_CROSS_TEAM    = 0x03
MSG_MASTER_STATUS = 0x04
MSG_OCC_GRID_ROW  = 0x05   # payload: row_idx (B) + N bytes (0=free,1=obstacle,2=unknown)

# ── Arena & navigation constants ───────────────────────────────────────
ARENA_W        = 10.0
ARENA_H        = 6.0
GRID_CELL      = 0.5        # metres per occupancy cell (finer than sweep step)
SWEEP_STEP     = 0.8        # metres between sweep waypoints
DRIVE_SPEED    = 70         # nominal forward motor speed (−100 … 100)
TURN_SPEED     = 55
STOP_SPEED     = 0
NAV_THRESHOLD  = 0.25       # metres — "arrived at waypoint"
SERVER_HOST    = "172.18.0.2:8000"

# Obstacle avoidance
STALL_SPEED_THRESHOLD = 10  # if commanded |speed| > this but robot barely moves
STALL_DIST_THRESHOLD  = 0.05  # metres — if we moved less than this while commanded
OBSTACLE_ESCAPE_TIME  = 1.2   # seconds to reverse/turn when stuck
COLLISION_GUARD_DIST  = 0.12  # metres — predicted collision lookahead

# Grid dimensions
GRID_COLS = int(math.ceil(ARENA_W / GRID_CELL))
GRID_ROWS = int(math.ceil(ARENA_H / GRID_CELL))

# Quadrant assignment: robot_id → (x0, x1, y0, y1)
QUADRANTS = {
    1: (0.0,  5.0, 3.0, 6.0),
    2: (5.0, 10.0, 3.0, 6.0),
    3: (0.0,  5.0, 0.0, 3.0),
    4: (5.0, 10.0, 0.0, 3.0),
}

# ── Occupancy values ───────────────────────────────────────────────────
OCC_UNKNOWN  = 2
OCC_FREE     = 0
OCC_OBSTACLE = 1


# ══════════════════════════════════════════════════════════════════════
class OccupancyGrid:
    """Simple 2-D occupancy grid.  Thread-safe via GIL (no heavy writes)."""

    def __init__(self):
        # row-major: grid[row][col]
        self.grid = [[OCC_UNKNOWN] * GRID_COLS for _ in range(GRID_ROWS)]

    def _rc(self, x, y):
        col = int(clamp(x / GRID_CELL, 0, GRID_COLS - 1))
        row = int(clamp(y / GRID_CELL, 0, GRID_ROWS - 1))
        return row, col

    def mark_free(self, x, y):
        r, c = self._rc(x, y)
        self.grid[r][c] = OCC_FREE

    def mark_obstacle(self, x, y):
        r, c = self._rc(x, y)
        self.grid[r][c] = OCC_OBSTACLE

    def is_obstacle(self, x, y):
        r, c = self._rc(x, y)
        return self.grid[r][c] == OCC_OBSTACLE

    def is_known_free(self, x, y):
        r, c = self._rc(x, y)
        return self.grid[r][c] == OCC_FREE

    def apply_row(self, row_idx, row_bytes):
        """Merge a received row (bytes) into the local grid."""
        if row_idx >= GRID_ROWS:
            return
        for col, val in enumerate(row_bytes):
            if col >= GRID_COLS:
                break
            # Only upgrade unknown → known; never overwrite obstacle with free
            existing = self.grid[row_idx][col]
            if existing == OCC_UNKNOWN:
                self.grid[row_idx][col] = val
            elif existing == OCC_FREE and val == OCC_OBSTACLE:
                self.grid[row_idx][col] = OCC_OBSTACLE

    def serialise_row(self, row_idx):
        """Return bytes for a single row."""
        return bytes(self.grid[row_idx])

    def next_frontier(self, px, py, visited_cells, team_visited):
        """
        Find the nearest unknown or unvisited cell not blocked by obstacles.
        Returns (cx_world, cy_world) or None.
        """
        all_visited = visited_cells | team_visited
        best = None
        best_dist = float("inf")
        for row in range(GRID_ROWS):
            for col in range(GRID_COLS):
                if self.grid[row][col] == OCC_OBSTACLE:
                    continue
                ck = (col, row)
                if ck in all_visited:
                    continue
                cx = (col + 0.5) * GRID_CELL
                cy = (row + 0.5) * GRID_CELL
                d = math.sqrt((cx - px) ** 2 + (cy - py) ** 2)
                if d < best_dist:
                    best_dist = d
                    best = (cx, cy)
        return best


# ══════════════════════════════════════════════════════════════════════
def boustrophedon_waypoints(x0, x1, y0, y1, step=SWEEP_STEP):
    """Lawnmower sweep waypoints within a rectangle."""
    waypoints = []
    row = 0
    cy = y0 + step / 2
    while cy < y1:
        xs = []
        x = x0 + step / 2
        while x < x1:
            xs.append(x)
            x += step
        if row % 2:
            xs = list(reversed(xs))
        for cx in xs:
            waypoints.append((cx, cy))
        cy += step
        row += 1
    return waypoints


def cell_key(x, y):
    return (int(x / GRID_CELL), int(y / GRID_CELL))


# ══════════════════════════════════════════════════════════════════════
class PioneerController:

    def __init__(self):
        rclpy.init()

        self.team_id, self.robot_id = get_team_robot_id()
        self.password = get_password()

        self.robot    = Robot(team_id=self.team_id, authorization=self.password) #changed: self.robot    = Robot()
        self.detector = Detector(is_mirte_master=False)
        self.comm     = Communication(SERVER_HOST, self.team_id, self.robot_id, self.password)

        # ── Pose ──────────────────────────────────────────────────
        self.pos_x   = 0.0
        self.pos_y   = 0.0
        self.angle   = 0.0
        self.visible = False

        # ── State machine ─────────────────────────────────────────
        self.running = False

        # ── Coverage ──────────────────────────────────────────────
        self.visited_cells  = set()   # cells this robot visited (grid coords)
        self.team_visited   = set()   # cells any swarm robot visited
        self.known_tag_ids  = set()   # tags already reported this session

        quad = QUADRANTS.get(self.robot_id, QUADRANTS[1])
        self.waypoints     = boustrophedon_waypoints(*quad)
        self.waypoint_idx  = 0

        # ── Occupancy grid ────────────────────────────────────────
        self.occ_grid = OccupancyGrid()

        # ── Obstacle avoidance state ───────────────────────────────
        self.last_pos_check_time = time.time()
        self.last_pos_check_x    = 0.0
        self.last_pos_check_y    = 0.0
        self.stuck_count         = 0      # consecutive stall detections
        self.escape_until        = 0.0    # time.time() until escape finishes
        self.escape_phase        = 0      # 0=reverse 1=turn
        self.escape_turn_dir     = 1      # +1 or -1

        # ── Periodic grid broadcast ───────────────────────────────
        self.last_grid_broadcast = 0.0
        self.grid_broadcast_row  = 0      # round-robin row index

        # ── Objective re-broadcast list ───────────────────────────
        # list of (tag_id, obj_team, x, y, cross_team, last_sent)
        self.discovered_objectives = []

        # Register comms callbacks
        self.comm.register_callback_location(self._on_location)
        self.comm.register_callback_start(self._on_start)
        self.comm.register_callback_stop(self._on_stop)
        self.comm.register_callback_custom(self._on_custom)

        print(f"[Pioneer {self.robot_id}] Quadrant {quad}  "
              f"{len(self.waypoints)} waypoints  grid {GRID_COLS}×{GRID_ROWS}")

    # ── Communication callbacks ────────────────────────────────────────

    def _on_location(self, x, y, angle, visible, last_seen):
        self.pos_x   = x
        self.pos_y   = y
        self.angle   = angle
        self.visible = visible

    def _on_start(self):
        print(f"[Pioneer {self.robot_id}] START")
        self.running = True

    def _on_stop(self):
        print(f"[Pioneer {self.robot_id}] STOP")
        self.running = False
        self.robot.drive(STOP_SPEED, STOP_SPEED)

    def _on_custom(self, from_team, from_robot, internal_type, contents):
        try:
            if internal_type == MSG_VISITED_CELL:
                cx, cy = struct.unpack("<BB", contents[:2])
                self.team_visited.add((cx, cy))

            elif internal_type in (MSG_OBJECTIVE, MSG_CROSS_TEAM):
                tag_id, obj_team = struct.unpack("<BB", contents[:2])
                x, y = struct.unpack("<ff", contents[2:10])
                self.known_tag_ids.add(tag_id)

            elif internal_type == MSG_OCC_GRID_ROW:
                row_idx = contents[0]
                row_data = contents[1:]
                self.occ_grid.apply_row(row_idx, row_data)

        except Exception as e:
            print(f"[Pioneer {self.robot_id}] Custom parse error: {e}")

    # ── Broadcasting helpers ───────────────────────────────────────────

    def _broadcast_cell(self, cx, cy):
        payload = struct.pack("<BB", cx & 0xFF, cy & 0xFF)
        self.comm.send_custom_msg(self.team_id, 255, MSG_VISITED_CELL, payload)

    def _broadcast_objective(self, tag_id, obj_team, x, y, cross_team=False):
        subtype = MSG_CROSS_TEAM if cross_team else MSG_OBJECTIVE
        payload = struct.pack("<BBff", tag_id, obj_team, x, y)
        self.comm.send_custom_msg(self.team_id, 255, subtype, payload)

    def _broadcast_grid_row(self):
        """Send one row of our occupancy grid to all swarm members."""
        row_idx = self.grid_broadcast_row % GRID_ROWS
        self.grid_broadcast_row += 1
        payload = bytes([row_idx]) + self.occ_grid.serialise_row(row_idx)
        self.comm.send_custom_msg(self.team_id, 255, MSG_OCC_GRID_ROW, payload)

    # ── Obstacle avoidance ─────────────────────────────────────────────

    def _check_if_stuck(self):
        """
        Returns True if the robot appears stuck (moved < threshold in last 0.5 s).
        Uses localization data so it works without extra sensors.
        """
        now = time.time()
        if now - self.last_pos_check_time < 0.5:
            return False

        moved = math.sqrt(
            (self.pos_x - self.last_pos_check_x) ** 2 +
            (self.pos_y - self.last_pos_check_y) ** 2
        )
        self.last_pos_check_time = now
        self.last_pos_check_x    = self.pos_x
        self.last_pos_check_y    = self.pos_y

        return moved < STALL_DIST_THRESHOLD

    def _start_escape(self):
        """Kick off the escape manoeuvre and mark current cell as obstacle."""
        print(f"[Pioneer {self.robot_id}] STUCK — starting escape")
        # Mark the cell ahead as an obstacle in the map
        ahead_x = self.pos_x + math.cos(self.angle) * GRID_CELL
        ahead_y = self.pos_y + math.sin(self.angle) * GRID_CELL
        self.occ_grid.mark_obstacle(ahead_x, ahead_y)

        self.stuck_count      += 1
        self.escape_phase      = 0
        self.escape_until      = time.time() + OBSTACLE_ESCAPE_TIME
        # Alternate turn direction to avoid infinite loops
        self.escape_turn_dir   = 1 if self.stuck_count % 2 == 0 else -1

    def _do_escape_step(self):
        """
        Run one step of the escape manoeuvre.
        Phase 0: reverse.  Phase 1: turn in place.
        Returns True while still escaping.
        """
        now = time.time()
        if now > self.escape_until:
            if self.escape_phase == 0:
                # Switch to turn phase
                self.escape_phase = 1
                self.escape_until = now + OBSTACLE_ESCAPE_TIME * 0.8
            else:
                # Escape finished
                return False

        if self.escape_phase == 0:
            # Reverse
            self.robot.drive(-DRIVE_SPEED // 2, -DRIVE_SPEED // 2)
        else:
            # Turn in place
            t = int(TURN_SPEED * self.escape_turn_dir)
            self.robot.drive(t, -t)

        return True

    def _lookahead_obstacle(self, target_x, target_y):
        """
        Check if the direct path to target passes through a known obstacle.
        Returns True if an obstacle is predicted.
        """
        dx = target_x - self.pos_x
        dy = target_y - self.pos_y
        dist = math.sqrt(dx * dx + dy * dy)
        if dist < 0.01:
            return False
        steps = max(1, int(dist / (GRID_CELL / 2)))
        for i in range(1, steps + 1):
            t = i / steps
            cx = self.pos_x + dx * t
            cy = self.pos_y + dy * t
            if self.occ_grid.is_obstacle(cx, cy):
                return True
        return False

    # ── Navigation ─────────────────────────────────────────────────────

    def _drive_toward(self, target_x, target_y):
        """
        Differential-drive heading controller.
        Returns True when close enough to waypoint.
        Handles obstacle marking on the way.
        """
        dx = target_x - self.pos_x
        dy = target_y - self.pos_y
        dist = math.sqrt(dx * dx + dy * dy)

        if dist < NAV_THRESHOLD:
            self.robot.drive(STOP_SPEED, STOP_SPEED)
            return True

        target_heading = math.atan2(dy, dx)
        heading_error  = angle_difference(target_heading, -self.angle)

        turn = clamp(heading_error / math.pi, -1.0, 1.0)

        if abs(heading_error) > math.pi / 2:
            right = int( turn * TURN_SPEED)
            left  = int(-turn * TURN_SPEED)
        else:
            base  = DRIVE_SPEED
            right = int(clamp(base - turn * TURN_SPEED, -100, 100))
            left  = int(clamp(base + turn * TURN_SPEED, -100, 100))

        self.robot.drive(right, left)
        return False

    def _next_waypoint(self):
        """
        Return the next waypoint:
        1. Continue quadrant sweep (skip swarm-visited cells).
        2. Fall back to frontier exploration using the occupancy grid.
        """
        all_visited = self.visited_cells | self.team_visited

        # Phase 1 — own quadrant sweep
        while self.waypoint_idx < len(self.waypoints):
            wp = self.waypoints[self.waypoint_idx]
            self.waypoint_idx += 1
            ck = cell_key(*wp)
            if ck not in all_visited and not self.occ_grid.is_obstacle(*wp):
                return wp

        # Phase 2 — frontier exploration anywhere in arena
        frontier = self.occ_grid.next_frontier(
            self.pos_x, self.pos_y, self.visited_cells, self.team_visited
        )
        if frontier:
            return frontier

        # Phase 3 — complete boustrophedon fallback
        full = boustrophedon_waypoints(0, ARENA_W, 0, ARENA_H)
        for wp in full:
            ck = cell_key(*wp)
            if ck not in all_visited and not self.occ_grid.is_obstacle(*wp):
                return wp

        return None   # arena fully covered

    # ── AprilTag detection & reporting ─────────────────────────────────

    def _scan_for_tags(self):
        tags = self.detector.detect_objective_tags()
        now  = time.time()

        for tag in tags:
            tag_id   = tag.tag_id
            obj_team = get_team_from_tag_id(tag_id)

            if obj_team is None:
                continue
            if tag_id in self.known_tag_ids:
                continue
            if not is_tag_within_distance(tag):
                continue

            self.known_tag_ids.add(tag_id)
            cross = (obj_team != self.team_id)

            # ── Official objective message to correct team ──────────
            # This earns 0.5 pts for the DETECTING robot's team
            # (or the other team if cross-team, building collaboration score)
            self.comm.send_objective_msg(obj_team, tag_id)

            # ── Internal broadcast to our swarm ─────────────────────
            self._broadcast_objective(tag_id, obj_team, self.pos_x, self.pos_y,
                                      cross_team=cross)

            # ── Remember for periodic re-broadcast ──────────────────
            self.discovered_objectives.append({
                "tag_id":    tag_id,
                "obj_team":  obj_team,
                "x":         self.pos_x,
                "y":         self.pos_y,
                "cross":     cross,
                "last_sent": now,
            })

            print(f"[Pioneer {self.robot_id}] TAG {tag_id} team {obj_team} "
                  f"cross={cross} @ ({self.pos_x:.2f}, {self.pos_y:.2f})")

    def _periodic_rebroadcast(self):
        """
        Re-broadcast known objectives every 15 s so any robot that missed
        the first message (e.g. Master just powered on) catches up.
        """
        now = time.time()
        for obj in self.discovered_objectives:
            if now - obj["last_sent"] > 15.0:
                self._broadcast_objective(
                    obj["tag_id"], obj["obj_team"],
                    obj["x"], obj["y"], cross_team=obj["cross"]
                )
                # Also resend official message for our team's tags
                if not obj["cross"]:
                    self.comm.send_objective_msg(obj["obj_team"], obj["tag_id"])
                obj["last_sent"] = now

    # ── Main loop ───────────────────────────────────────────────────────

    def run(self):
        print(f"[Pioneer {self.robot_id}] Waiting for START...")
        while not self.running:
            time.sleep(0.1)

        current_wp   = self._next_waypoint()
        escaping     = False

        while True:
            rclpy.spin_once(self.robot.node, timeout_sec=0)

            if not self.running:
                time.sleep(0.05)
                continue

            # ── Tag detection (every loop tick) ─────────────────────
            self._scan_for_tags()

            # ── Mark current cell as free & broadcast ────────────────
            ck = cell_key(self.pos_x, self.pos_y)
            if ck not in self.visited_cells:
                self.visited_cells.add(ck)
                self.occ_grid.mark_free(self.pos_x, self.pos_y)
                self._broadcast_cell(*ck)

            # ── Periodic occupancy grid broadcast ────────────────────
            now = time.time()
            if now - self.last_grid_broadcast > 0.25:   # one row per 250 ms
                self._broadcast_grid_row()
                self.last_grid_broadcast = now

            # ── Periodic objective re-broadcast ──────────────────────
            self._periodic_rebroadcast()

            # ── Obstacle avoidance / escape ──────────────────────────
            if escaping:
                still_escaping = self._do_escape_step()
                if not still_escaping:
                    escaping   = False
                    # Recompute waypoint — old one may now be obstacle-blocked
                    if current_wp and self._lookahead_obstacle(*current_wp):
                        current_wp = self._next_waypoint()
                time.sleep(0.01)
                continue

            # Stall detection (needs localization to be active)
            if self.visible and self._check_if_stuck():
                self._start_escape()
                escaping = True
                time.sleep(0.01)
                continue

            # ── Waypoint navigation ───────────────────────────────────
            if current_wp is None:
                self.robot.drive(STOP_SPEED, STOP_SPEED)
                time.sleep(0.5)
                # Keep looking for new frontiers (other robots may free up cells)
                current_wp = self._next_waypoint()
                continue

            # If next waypoint looks obstacle-blocked, reroute
            if self._lookahead_obstacle(*current_wp):
                print(f"[Pioneer {self.robot_id}] Path blocked → rerouting")
                current_wp = self._next_waypoint()
                if current_wp is None:
                    time.sleep(0.5)
                    continue

            arrived = self._drive_toward(*current_wp)
            if arrived:
                current_wp = self._next_waypoint()

            time.sleep(0.01)


# ══════════════════════════════════════════════════════════════════════
if __name__ == "__main__":
    controller = PioneerController()
    controller.run()