"""Run lane, obstacle and sharp-curve test scenarios in CARLA across several towns and log one CSV per run.

Scenarios (Trello card "Obstacle + avoidance: test scenarios + docs"):
    empty_lane     - no obstacle, just lane following
    obstacle_stop  - parked car ahead AND adjacent lane blocked -> must stop
    obstacle_avoid - parked car ahead, adjacent lane free       -> must steer around
    curve_lane     - sharp curve, no obstacle                  -> follow lane
    curve_stop     - parked car at curve apex, adjacent blocked -> must stop

Every run is randomised (seeded, so reproducible): start location, obstacle
distance and cruise speed. On towns without a same-direction second lane
(Town01/02) the car overtakes through the oncoming lane, which is empty.

Usage (CARLA server running on localhost:2000):
    python -m scenarios.run_scenarios --towns Town01 Town03 Town04 --runs 5
Output: results/<town>/<scenario>_run<N>.csv  (consumed by analysis/analyze_results.py)
"""

from __future__ import annotations

import argparse
import csv
import logging
import math
import random
import time
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Callable, Optional

import carla

from avoidance.carla_adapter import (
    CarlaAvoidanceBridge, ObstacleFn, ground_truth_obstacle_distance, speed_of, waypoint_lane_steer,
)
from avoidance.collision_avoidance import AvoidanceConfig, CollisionAvoidance, Mode
from perception.camera_sensor import CameraLaneModule
from perception.lidar_sensor import LidarMount, LidarObstacleDetector

from navigation.route_planner import plan_route
from navigation.route_follower import STEER_MODES, RouteFollower
from navigation.traffic_lights import RouteTrafficLights
from scenarios.cluster import ClusterState, InstrumentCluster
from scenarios.hud_colors import HUD_COLORS
from scenarios.rule_monitor import rule_values
from scenarios.traffic import release_traffic, spawn_traffic
from scenarios.video_recorder import VideoRecorder

log = logging.getLogger("scenarios")

SCENARIOS = ("empty_lane", "obstacle_stop", "obstacle_avoid")
CURVE_SCENARIOS = ("curve_lane", "curve_stop")
MOVING_SCENARIOS = ("lead_vehicle", "lead_brake", "oncoming_overtake")
NAVIGATION_SCENARIOS = ("route", "route_obstacle")
CITY_SCENARIOS = ("pedestrian_crossing", "emergency_vehicle")   # from Prithiv's traffic ideas
AMBULANCE_BEHIND_M = 45.0
PEDESTRIAN_PLANS: dict[int, tuple] = {}   # walker id -> (direction, crossing distance)
AMBULANCE_SPEED = 11.0          # m/s (~40 km/h), well above our cruise speed
AMBULANCE_PASS_START_M = 30.0   # pull out when this close behind us
AMBULANCE_PASS_DONE_M = 15.0    # pull back in when this far ahead of us
AMBULANCE_DONE_M = 40.0         # scenario ends when the ambulance is this far ahead
PEDESTRIAN_TRIGGER_M = 28.0     # pedestrian starts crossing when we are this close
PEDESTRIAN_SPEED = 1.4          # m/s, normal walking pace
PEDESTRIAN_PAST_M = 30.0        # scenario ends this far past the crossing point
CURVE_WINDOW_M = 80.0
CURVE_HEADING_RANGE = (45.0, 120.0)


DEFAULT_TOWNS = ("Town01", "Town02", "Town03", "Town04", "Town05", "Town10HD")
FIXED_DT = 0.05
MAX_SECONDS = 50.0
STOP_HOLD_SECONDS = 3.0
PASS_DONE_M = 25.0
EMPTY_LANE_M = 100.0
OBSTACLE_RANGE_M = (35.0, 55.0)
TARGET_SPEED_RANGE = (6.0, 10.0)   # m/s, ~22-36 km/h urban speeds
ROAD_AFTER_OBSTACLE_M = 45.0       # room needed to pass and merge back
LEAD_DRIVE_M = 40.0
LEAD_BRAKING_M = 8.0
LEAD_DECEL_MPS2 = 3.0
PROBE_STEP_M = 5.0
MAX_HEADING_CHANGE_DEG = 25.0      # mild curves allowed, no sharp turns
CSV_FIELDS = (
    "t", "x", "y", "speed", "mode", "obstacle_distance", "lateral_offset",
    "adjacent_lane_clear", "throttle", "steer", "brake", "odometer", "collision",
    "gt_obstacle_distance",     # ground truth, logged alongside to measure perception error
    "gt_adjacent_lane_clear",
    "det_tag", "adj_tag",
    "obstacle_speed", "other_speed", "other_gap",
    "lane_conf", "lane_offset_cam", "gt_lane_steer",
    "speed_limit_map", "speeding", "off_road", "near_miss",   # rule checks (Prithiv's monitor)
)
NAVIGATION_FIELDS = ("route_progress", "route_remaining", "in_junction", "speed_limit",
                     "light_gap", "red_light_violations")
ROUTE_SECONDS = 90.0
ROUTE_SECONDS_WITH_LIGHTS = 300.0   # CARLA red phases last 20-30 s; a route can meet 5 lights
PERCEPTION_SOURCES = ("groundtruth", "lidar")


class NoUsableRoad(RuntimeError):
    """No road stretch in this town satisfies the scenario's layout requirements."""


class NoUsableCurve(RuntimeError):
    """The town has no available stretch for a curve run."""


class NoOncomingRoad(RuntimeError):
    """No available road has an adjacent lane in the opposite direction."""



@dataclass(frozen=True)
class RunParams:
    town: str
    scenario: str
    run: int
    obstacle_m: float
    target_speed: float
    realtime: bool = False   # pace ticks to wall-clock time (for demo videos)
    hud: bool = False        # draw controller mode / speed / gap above the car
    obstacle_source: str = "groundtruth"  # "lidar" = Abir's LiDAR module (E3)
    adjacent_source: str = "groundtruth"  # "lidar" = adjacent-lane check from LiDAR too
    lane_source: str = "groundtruth"
    lane_debug: Optional[str] = None
    lidar_debug: bool = False
    record_video: Optional[str] = None
    route: Optional[RouteFollower] = None
    lidar_noise: float = 0.0   # LiDAR range noise std-dev in metres (robustness test)
    route_steer: str = "stanley"   # route steering: Stanley (Prithiv) or pure pursuit
    traffic_lights: bool = True     # stop at red/amber lights on routes
    obey_markings: bool = False     # overtake only across broken lines
    cluster: bool = False           # show the instrument cluster window
    traffic: int = 0                # Traffic-Manager cars around us (Prithiv's traffic_node)
    night: bool = False             # night: headlights with high-beam dipping


def scripted_speed_control(speed: float, target: float) -> tuple[float, float]:
    """Small feed-forward/P controller returning throttle and brake."""
    if target <= 0 and speed < 0.3:
        return 0.0, 1.0
    error = target - speed
    if error < -0.2:
        return 0.0, min(1.0, -0.4 * error)
    return max(0.0, min(0.75, 0.25 + 0.3 * error)), 0.0


def scripted_target_speed(scenario: str, target: float, travelled: float) -> float:
    return 0.0 if scenario == "lead_brake" and travelled >= LEAD_DRIVE_M else target


def scripted_deceleration_target(previous: float, dt: float) -> float:
    """Ramp the lead's speed target down at a comfortable 3 m/s²."""
    return max(0.0, previous - LEAD_DECEL_MPS2 * dt)


def lead_brake_blocker_distance(lead_start: float, usable_length: float) -> float:
    """Arc length beside the planned stop, bounded by the usable road."""
    return min(lead_start + LEAD_DRIVE_M + LEAD_BRAKING_M, usable_length)


def scenario_road_length(params: RunParams) -> float:
    """Road required for actor placement and the manoeuvre."""
    length = params.obstacle_m + ROAD_AFTER_OBSTACLE_M
    if params.scenario in CURVE_SCENARIOS:
        length = max(EMPTY_LANE_M, CURVE_WINDOW_M)
    if params.scenario in MOVING_SCENARIOS:
        length = max(140.0 if params.scenario != "oncoming_overtake" else params.obstacle_m + 60.0, length)
    if params.scenario == "lead_brake":
        length = max(length, params.obstacle_m + LEAD_DRIVE_M + LEAD_BRAKING_M + 20.0)
    if params.scenario == "emergency_vehicle":
        length = max(length, 160.0)
    if params.scenario == "pedestrian_crossing":
        length = max(length, params.obstacle_m + PEDESTRIAN_PAST_M + 10.0)
    return length


def lidar_mount(params: "RunParams", cfg: AvoidanceConfig) -> LidarMount:
    """Standard 32-channel / 70 m LiDAR; long-range 64-channel unit for moving traffic.

    An overtake against oncoming traffic needs ~150 m of visibly free lane. At 60-70 m a
    32-channel scan puts too few points on a car (detections flicker), so the moving-traffic
    scenarios use a 64-channel, 185 m sensor (typical of long-range automotive LiDAR).
    """
    if params.scenario in MOVING_SCENARIOS:
        return LidarMount(semantic=params.lidar_debug, range=max(70.0, cfg.adjacent_detection_range + 5.0),
                          channels=64, points_per_second=1_300_000, noise_stddev=params.lidar_noise)
    return LidarMount(semantic=params.lidar_debug, noise_stddev=params.lidar_noise)


def scenario_config(base: AvoidanceConfig, params: RunParams, lane_width: float) -> AvoidanceConfig:
    cfg = replace(base, target_speed=params.target_speed, lane_width=lane_width,
                  obey_lane_markings=params.obey_markings)
    if params.scenario in MOVING_SCENARIOS:
        # Hold outside the emergency zone so a waiting ego can resume its overtake.
        cfg = replace(cfg, adjacent_detection_range=180.0,
                      safety_margin=max(cfg.safety_margin, cfg.standstill_gap))
    if params.scenario == "oncoming_overtake":
        cfg = replace(cfg, safety_margin=max(cfg.safety_margin, 10.0))
    return cfg


class ScriptedDriver:
    """One moving actor, controlled once per simulation tick."""

    def __init__(self, world: carla.World, actor: carla.Vehicle,
                 scenario: str, target_speed: float) -> None:
        self.actor, self.scenario, self.target_speed = actor, scenario, target_speed
        self.steer = waypoint_lane_steer(world)
        self.gap = ground_truth_obstacle_distance(world)
        self.travelled = 0.0
        self._speed_target = target_speed
        self._last_location: Optional[carla.Location] = None

    def step(self) -> None:
        loc = self.actor.get_location()
        if self._last_location is not None:
            self.travelled += loc.distance(self._last_location)
        self._last_location = loc
        target = scripted_target_speed(self.scenario, self.target_speed, self.travelled)
        if self.scenario == "lead_brake" and target == 0.0:
            target = scripted_deceleration_target(self._speed_target, FIXED_DT)
        self._speed_target = target
        throttle, brake = scripted_speed_control(speed_of(self.actor), target)
        self.actor.apply_control(carla.VehicleControl(
            throttle=throttle, brake=brake, steer=self.steer(self.actor)))

    def log_values(self, ego: carla.Vehicle) -> dict:
        half_lengths = ego.bounding_box.extent.x + self.actor.bounding_box.extent.x
        distance = ego.get_location().distance(self.actor.get_location())
        gap = distance - half_lengths
        if self.scenario != "oncoming_overtake":
            gap = self.gap(ego)
        return {"other_speed": speed_of(self.actor), "other_gap": _blank(gap)}


def _signed_gap(ego: carla.Vehicle, actor: carla.Actor) -> float:
    """Bumper gap along ego's heading: + = actor ahead of us, - = behind."""
    tf = ego.get_transform()
    d = actor.get_location() - tf.location
    fwd = tf.get_forward_vector()
    along = d.x * fwd.x + d.y * fwd.y
    half = ego.bounding_box.extent.x + actor.bounding_box.extent.x
    return along - half if along > 0 else along + half


class AmbulanceDriver:
    """Ambulance with blue lights coming up from behind; it pulls into the other lane to
    pass us and returns (Prithiv's traffic_node emergency event, scripted so runs repeat)."""

    def __init__(self, world: carla.World, actor: carla.Vehicle, ego: carla.Vehicle,
                 cfg: AvoidanceConfig) -> None:
        self.actor, self.ego, self.cfg = actor, ego, cfg
        self.map = world.get_map()
        self.home = self.map.get_waypoint(actor.get_location())
        self.shift = 0.0
        lights = (carla.VehicleLightState.Special1 | carla.VehicleLightState.LowBeam
                  | carla.VehicleLightState.Position)
        actor.set_light_state(carla.VehicleLightState(lights))   # blue lights / siren

    def _advance_home(self) -> None:
        loc, tf = self.actor.get_location(), self.home.transform
        d = loc - tf.location
        fwd = tf.get_forward_vector()
        along = d.x * fwd.x + d.y * fwd.y
        if along > 0.05:
            options = self.home.next(along) or [self.home]
            self.home = min(options, key=lambda w: w.transform.location.distance(loc))

    def step(self) -> None:
        self._advance_home()
        gap = _signed_gap(self.ego, self.actor)
        if -AMBULANCE_PASS_START_M < gap < AMBULANCE_PASS_DONE_M:
            self.shift = self.cfg.avoid_side * self.cfg.lane_width   # pass in the other lane
        elif gap >= AMBULANCE_PASS_DONE_M:
            self.shift = 0.0
        ahead = self.home.next(8.0)
        target_wp = ahead[0] if ahead else self.home
        right = target_wp.transform.get_right_vector()
        target = target_wp.transform.location + carla.Location(x=right.x * self.shift, y=right.y * self.shift)
        tf = self.actor.get_transform()
        d = target - tf.location
        fwd_v, right_v = tf.get_forward_vector(), tf.get_right_vector()
        forward = d.x * fwd_v.x + d.y * fwd_v.y
        sideways = d.x * right_v.x + d.y * right_v.y
        steer = max(-1.0, min(1.0, math.atan2(sideways, max(forward, 0.1)) / math.radians(35)))
        throttle, brake = scripted_speed_control(speed_of(self.actor), AMBULANCE_SPEED)
        self.actor.apply_control(carla.VehicleControl(throttle=throttle, brake=brake, steer=steer))

    def log_values(self, ego: carla.Vehicle) -> dict:
        return {"other_speed": speed_of(self.actor), "other_gap": _signed_gap(ego, self.actor)}


class PedestrianDriver:
    """A pedestrian waits on the pavement and crosses the road when we approach."""

    def __init__(self, walker: carla.Actor, ego: carla.Vehicle, direction: carla.Vector3D,
                 crossing_m: float) -> None:
        self.walker, self.ego, self.direction, self.crossing_m = walker, ego, direction, crossing_m
        self.start: Optional[carla.Location] = None
        self.done = False

    def step(self) -> None:
        if self.done:
            self.walker.apply_control(carla.WalkerControl(direction=self.direction, speed=0.0))
            return
        if self.start is None:
            if self.ego.get_location().distance(self.walker.get_location()) > PEDESTRIAN_TRIGGER_M:
                return
            self.start = self.walker.get_location()
        if self.walker.get_location().distance(self.start) >= self.crossing_m:
            self.done = True
            return
        self.walker.apply_control(carla.WalkerControl(direction=self.direction, speed=PEDESTRIAN_SPEED))

    def log_values(self, ego: carla.Vehicle) -> dict:
        return {"other_speed": speed_of(self.walker),
                "other_gap": ego.get_location().distance(self.walker.get_location())}


def spawn_pedestrian(world: carla.World, road_wp: carla.Waypoint,
                     side: int) -> Optional[tuple[carla.Actor, carla.Vector3D, float]]:
    """Walker on the pavement beside `road_wp`, facing across the road.

    Tries our own kerb first, then the far side of the overtaking lane. Returns
    (walker, walking direction, crossing distance) or None."""
    width = road_wp.lane_width
    right = road_wp.transform.get_right_vector()
    bp = world.get_blueprint_library().filter("walker.pedestrian.*")[0]
    if bp.has_attribute("is_invincible"):
        bp.set_attribute("is_invincible", "false")
    for lateral in (width / 2 + 1.5, side * (1.5 * width + 1.5)):
        loc = road_wp.transform.location + carla.Location(x=right.x * lateral, y=right.y * lateral, z=1.0)
        walker = world.try_spawn_actor(bp, carla.Transform(loc, road_wp.transform.rotation))
        if walker is not None:
            sign = -1.0 if lateral > 0 else 1.0     # walk toward the other kerb
            direction = carla.Vector3D(x=right.x * sign, y=right.y * sign, z=0.0)
            return walker, direction, 2 * width + 3.0
    return None


def _adjacent(wp: carla.Waypoint, side: int) -> Optional[carla.Waypoint]:
    adj = wp.get_left_lane() if side < 0 else wp.get_right_lane()
    if adj is None or adj.lane_type != carla.LaneType.Driving:
        return None
    return adj


def _yaw_delta(a: float, b: float) -> float:
    d = math.radians(a - b)
    return abs(math.degrees(math.atan2(math.sin(d), math.cos(d))))


def road_is_usable(start: carla.Waypoint, length: float, side: int) -> bool:
    """Whole stretch: no junction, adjacent driving lane present, no sharp curve."""
    probe, travelled = start, 0.0
    while travelled < length:
        if probe.is_junction or _adjacent(probe, side) is None:
            return False
        if _yaw_delta(probe.transform.rotation.yaw, start.transform.rotation.yaw) > MAX_HEADING_CHANGE_DEG:
            return False
        nxt = probe.next(PROBE_STEP_M)
        if not nxt:
            return False
        probe, travelled = nxt[0], travelled + PROBE_STEP_M
    return True


def _curve_profile(start: carla.Waypoint, length: float) -> list[tuple[float, float]]:
    """Arc length and cumulative absolute heading change at each probe."""
    profile = [(0.0, 0.0)]
    probe, travelled, total = start, 0.0, 0.0
    while travelled < length:
        step = min(PROBE_STEP_M, length - travelled)
        nxt = probe.next(step)
        if not nxt:
            return []
        total += _yaw_delta(nxt[0].transform.rotation.yaw, probe.transform.rotation.yaw)
        probe, travelled = nxt[0], travelled + step
        profile.append((travelled, total))
    return profile


def curve_is_usable(start: carla.Waypoint, length: float, side: int) -> bool:
    """Smooth sharp curve in the first 80 m, with a usable whole stretch."""
    probe, travelled, total = start, 0.0, 0.0
    length = max(length, CURVE_WINDOW_M)
    while True:
        if probe.is_junction or _adjacent(probe, side) is None:
            return False
        if travelled >= length:
            break
        step = min(PROBE_STEP_M, length - travelled)
        nxt = probe.next(step)
        if not nxt:
            return False
        delta = _yaw_delta(nxt[0].transform.rotation.yaw, probe.transform.rotation.yaw)
        if delta > MAX_HEADING_CHANGE_DEG:
            return False
        if travelled < CURVE_WINDOW_M:
            total += delta
        probe, travelled = nxt[0], travelled + step
    return CURVE_HEADING_RANGE[0] <= total <= CURVE_HEADING_RANGE[1]


def curve_obstacle_distance(start: carla.Waypoint) -> float:
    """Interpolate the half-heading apex, clamped to the obstacle range."""
    profile = _curve_profile(start, CURVE_WINDOW_M)
    half = profile[-1][1] / 2
    for (before_m, before), (after_m, after) in zip(profile, profile[1:]):
        if after >= half and after > before:
            apex = before_m + (after_m - before_m) * (half - before) / (after - before)
            return max(25.0, min(55.0, apex))
    raise ValueError("Curve has no heading change")


def candidate_starts(cmap: carla.Map, length: float, side: int, rng: random.Random,
                     predicate: Callable[[carla.Waypoint, float, int], bool] = road_is_usable,
                     ) -> list[carla.Waypoint]:
    wps = [w for w in cmap.generate_waypoints(10.0) if w.lane_type == carla.LaneType.Driving]
    rng.shuffle(wps)
    return [w for w in wps if predicate(w, length, side)]


def spawn_at(world: carla.World, bp_name: str, wp: carla.Waypoint) -> Optional[carla.Actor]:
    bp = world.get_blueprint_library().find(bp_name)
    tf = carla.Transform(wp.transform.location + carla.Location(z=0.5), wp.transform.rotation)
    return world.try_spawn_actor(bp, tf)


def _scenario_vehicles(start: carla.Waypoint, params: RunParams,
                       cfg: AvoidanceConfig, rng: random.Random) -> list[tuple[str, carla.Waypoint, bool]]:
    if params.scenario in ("empty_lane", "curve_lane", "pedestrian_crossing"):
        return []
    if params.scenario == "emergency_vehicle":
        behind = start.previous(AMBULANCE_BEHIND_M)
        return [("vehicle.ford.ambulance", behind[0], True)] if behind else []
    distance = curve_obstacle_distance(start) if params.scenario == "curve_stop" else params.obstacle_m
    obstacle = start.next(distance)[0]
    moving_lead = params.scenario in ("lead_vehicle", "lead_brake")
    vehicles = [("vehicle.audi.a2", obstacle, moving_lead)]
    if params.scenario in ("obstacle_stop", "curve_stop", "lead_brake"):
        anchor = (start.next(lead_brake_blocker_distance(
            params.obstacle_m, scenario_road_length(params)))[0] if moving_lead else obstacle)
        vehicles.append(("vehicle.nissan.patrol", _adjacent(anchor, cfg.avoid_side), False))
    if params.scenario == "oncoming_overtake":
        anchor = start.next(distance + rng.uniform(40.0, 60.0))[0]
        adjacent = _adjacent(anchor, cfg.avoid_side)
        if adjacent is None or adjacent.lane_id * anchor.lane_id >= 0:
            return []
        vehicles.append(("vehicle.nissan.micra", adjacent, True))
    return vehicles


def _spawn_scenario_actors(world: carla.World, start: carla.Waypoint, params: RunParams,
                           cfg: AvoidanceConfig, rng: random.Random) -> list[carla.Actor]:
    vehicles = _scenario_vehicles(start, params, cfg, rng)
    if params.scenario == "oncoming_overtake" and len(vehicles) != 2:
        return []
    if params.scenario == "emergency_vehicle" and len(vehicles) != 1:
        return []
    ego = spawn_at(world, "vehicle.tesla.model3", start)
    if ego is None:
        return []
    actors = [ego]
    for name, wp, moving in vehicles:
        actor = spawn_at(world, name, wp) if wp is not None else None
        if actor is None:
            for spawned in actors:
                spawned.destroy()
            return []
        actor.set_simulate_physics(moving)
        actors.append(actor)
    if params.scenario == "pedestrian_crossing":
        crossing = start.next(params.obstacle_m)
        placed = spawn_pedestrian(world, crossing[0], cfg.avoid_side) if crossing else None
        if placed is None:
            for spawned in actors:
                spawned.destroy()
            return []
        walker, direction, distance = placed
        PEDESTRIAN_PLANS[walker.id] = (direction, distance)
        actors.append(walker)
    return actors


def choose_navigation_route(cmap: carla.Map, rng: random.Random,
                            steer_mode: str = "stanley") -> RouteFollower:
    candidates = [w for w in cmap.generate_waypoints(20.0)
                  if w.lane_type == carla.LaneType.Driving and not w.is_junction]
    if len(candidates) < 2:
        raise NoUsableRoad("Too few driving waypoints for navigation")
    for _ in range(min(300, len(candidates)*3)):
        start, goal = rng.sample(candidates, 2)
        try:
            points = plan_route(cmap,start.transform.location,goal.transform.location)
        except ValueError:
            continue
        if not points:
            continue
        route = RouteFollower(points, steer_mode=steer_mode)
        entries = sum(p.is_junction and (i == 0 or not points[i-1].is_junction)
                      for i,p in enumerate(points))
        if 250 <= route.remaining_m <= 450 and entries >= 2:
            return route
    raise NoUsableRoad("No usable navigation route (250-450 m, two junctions)")


def route_obstacle_index(route, rng: random.Random, near: float = 25.0, far: float = 60.0) -> Optional[int]:
    """Route index for the parked obstacle: 25-60 m after the exit of SOME junction, with
    no junction between that exit and 10 m past the obstacle (room to see it and stop)."""
    points, arc = route.route, route.arc
    exits = [i for i in range(1, len(points)) if points[i - 1].is_junction and not points[i].is_junction]
    rng.shuffle(exits)
    for exit_i in exits:
        valid = []
        for i in range(exit_i, len(points)):
            gap = arc[i] - arc[exit_i]
            if points[i].is_junction or gap > far:
                break
            clear_after = all(not points[k].is_junction for k in range(i, len(points))
                              if arc[k] - arc[i] <= 10.0)
            if gap >= near and clear_after:
                valid.append(i)
        if valid:
            return rng.choice(valid)
    return None


def setup_navigation(world: carla.World, params: RunParams,
                     cfg: AvoidanceConfig, rng: random.Random) -> tuple[list, carla.Waypoint]:
    route = params.route
    cmap = world.get_map()
    def waypoint(index: int) -> carla.Waypoint:
        p = route.route[index]
        return cmap.get_waypoint(carla.Location(x=p.x,y=p.y,z=p.z))
    start = waypoint(0)
    vehicles = []
    if params.scenario == "route_obstacle":
        index = route_obstacle_index(route, rng)
        if index is None:
            raise NoUsableRoad("No straight stretch of 25-60 m after any junction on the route")
        obstacle = waypoint(index)
        vehicles.append(("vehicle.audi.a2",obstacle))
        adjacent = _adjacent(obstacle,cfg.avoid_side)
        if adjacent is not None and adjacent.lane_type == carla.LaneType.Driving:
            vehicles.append(("vehicle.nissan.patrol",adjacent))
    actors = []
    for name,wp in [("vehicle.tesla.model3",start)]+vehicles:
        actor = spawn_at(world,name,wp)
        if actor is None:
            for spawned in actors:
                spawned.destroy()
            raise NoUsableRoad("Navigation actor spawn failed")
        if actors:
            actor.set_simulate_physics(False)
        actors.append(actor)
    return actors,start


def setup_scenario(world: carla.World, params: RunParams, cfg: AvoidanceConfig, rng: random.Random):
    """Spawn ego (+ obstacle, + blocker). Returns (actors, start_waypoint)."""
    if params.route is not None:
        return setup_navigation(world,params,cfg,rng)
    cmap = world.get_map()
    length = scenario_road_length(params)
    is_curve = params.scenario in CURVE_SCENARIOS
    predicate = curve_is_usable if is_curve else road_is_usable
    for start in candidate_starts(cmap, length, cfg.avoid_side, rng, predicate)[:40]:
        if params.scenario == "oncoming_overtake" and _adjacent(start, cfg.avoid_side).lane_id * start.lane_id >= 0:
            continue
        actors = _spawn_scenario_actors(world, start, params, cfg, rng)
        if actors:
            return actors, start
    if is_curve:
        raise NoUsableCurve(f"{params.town}: no usable curve for {params.scenario}")
    if params.scenario == "oncoming_overtake":
        raise NoOncomingRoad(f"{params.town}: no usable oncoming lane for {params.scenario}")
    raise NoUsableRoad(f"{params.town}: no usable road for {params.scenario}")


def waiting_at_light(light_gap: Optional[float], obstacle_distance: Optional[float], stop_shift: float) -> bool:
    """True when the controller is stopping for a red/amber stop line, not a real obstacle.

    The adapter reports a stop line to the controller as light_gap + stop_shift."""
    if light_gap is None or obstacle_distance is None:
        return False
    return abs(obstacle_distance - (light_gap + stop_shift)) < 1e-6


def is_finished(scenario: str, row: dict, stopped_for: float, passed_m: float) -> bool:
    if row["collision"]:
        return True
    if scenario == "route":
        return row.get("route_remaining", float("inf")) <= 5
    if scenario in ("obstacle_stop", "curve_stop", "lead_brake", "route_obstacle"):
        return stopped_for >= STOP_HOLD_SECONDS
    if scenario in ("obstacle_avoid", "oncoming_overtake"):
        return passed_m >= PASS_DONE_M and row["mode"] == Mode.CRUISE.value
    if scenario == "emergency_vehicle":
        gap = row.get("other_gap")
        return gap not in (None, "") and float(gap) >= AMBULANCE_DONE_M
    if scenario == "pedestrian_crossing":
        return passed_m >= PEDESTRIAN_PAST_M
    return row["odometer"] >= (120.0 if scenario == "lead_vehicle" else EMPTY_LANE_M)


def follow_camera(world: carla.World, ego: carla.Actor) -> None:
    tf = ego.get_transform()
    world.get_spectator().set_transform(carla.Transform(
        tf.location - tf.get_forward_vector() * 10 + carla.Location(z=6),
        carla.Rotation(pitch=-20, yaw=tf.rotation.yaw),
    ))





def draw_hud(world: carla.World, ego: carla.Actor, mode: Mode, speed: float,
             obstacle_distance: Optional[float]) -> None:
    gap = "clear" if obstacle_distance is None else f"obstacle {obstacle_distance:.0f} m"
    text = f"{mode.value}  {speed * 3.6:.0f} km/h  {gap}"
    world.debug.draw_string(
        ego.get_location() + carla.Location(z=2.5), text, draw_shadow=True,
        color=carla.Color(*HUD_COLORS[mode]), life_time=FIXED_DT * 1.5,
    )


def _blank(value: Optional[float]) -> object:
    return "" if value is None else value


def draw_detection(world: carla.World, detector: Optional[LidarObstacleDetector]) -> None:
    """Red dot on the LiDAR point the obstacle distance was measured to."""
    point = detector.nearest_point_world() if detector is not None else None
    if point is not None:
        world.debug.draw_point(point, size=0.15, color=carla.Color(255, 0, 0), life_time=FIXED_DT * 1.5)


def lane_log_values(camera: Optional[CameraLaneModule], gt_steer: float) -> dict:
    estimate = camera.last_estimate if camera is not None else None
    return {"lane_conf": estimate.confidence if estimate is not None else "",
            "lane_offset_cam": _blank(estimate.lateral_offset_m) if estimate is not None else "",
            "gt_lane_steer": gt_steer}


def drive_and_log(world, ego, bridge, ctrl, params, out: Path, collided: dict,
                  gt_fn: ObstacleFn, detector: Optional[LidarObstacleDetector] = None,
                  other: Optional[ScriptedDriver] = None,
                  camera: Optional[CameraLaneModule] = None,
                  recorder: Optional[VideoRecorder] = None) -> None:
    gt_lane_fn = waypoint_lane_steer(world)
    cluster = InstrumentCluster() if params.cluster else None
    try:
        _drive_loop(world, ego, bridge, ctrl, params, out, collided, gt_fn, gt_lane_fn,
                    detector, other, camera, recorder, cluster)
    finally:
        if cluster is not None:
            cluster.close()


def cluster_state(bridge, params, p, cmd, detector) -> ClusterState:
    """Snapshot for the instrument cluster (Prithiv's dashboard)."""
    limit = None
    try:
        limit = bridge.vehicle.get_speed_limit() / 3.6
    except (AttributeError, RuntimeError):
        pass
    blink = bridge._blinker
    out_left = bridge.config.avoid_side < 0
    side = {"out": "left" if out_left else "right", "back": "right" if out_left else "left",
            "right": "right"}.get(blink) if blink else None
    points = getattr(detector, "_points", None) if detector is not None else None
    return ClusterState(
        speed=p.speed, limit=limit, mode=cmd.mode.value, blinker=side,
        obstacle=bridge.raw_obstacle_distance, lateral_offset=p.lateral_offset,
        heading_error=p.heading_error,
        curvature=params.route.curvature() if params.route else 0.0,
        lane_width=bridge.config.lane_width, overtake_side=bridge.config.avoid_side,
        adjacent_clear=p.adjacent_lane_clear, light_gap=bridge.light_gap,
        emergency_distance=bridge.emergency_distance, emergency_kind=bridge.emergency_kind,
        pedestrian_near=bridge.pedestrian_near,
        **({"points": points} if points is not None else {}),
    )


def _drive_loop(world, ego, bridge, ctrl, params, out: Path, collided: dict, gt_fn, gt_lane_fn,
                detector, other, camera, recorder, cluster) -> None:
    partial = out.with_suffix(".partial")  # renamed only when the run ends normally
    with partial.open("w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=CSV_FIELDS + (NAVIGATION_FIELDS if params.route else ()))
        writer.writeheader()
        t, stopped_for = 0.0, 0.0
        limit = ((ROUTE_SECONDS_WITH_LIGHTS if bridge.traffic_lights is not None else ROUTE_SECONDS)
                 if params.route else MAX_SECONDS)
        while t < limit:
            tick_start = time.perf_counter()
            if other is not None:
                other.step()
            p = bridge.perceive()
            cmd = ctrl.step(p)
            bridge.apply(cmd)
            loc = ego.get_location()
            row = dict(
                t=round(t, 3), x=loc.x, y=loc.y, speed=p.speed, mode=cmd.mode.value,
                obstacle_distance=_blank(bridge.raw_obstacle_distance),  # perception, without lights
                lateral_offset=p.lateral_offset, adjacent_lane_clear=int(p.adjacent_lane_clear),
                throttle=cmd.throttle, steer=cmd.steer, brake=cmd.brake,
                odometer=p.distance_travelled, collision=int(collided["hit"]),
                gt_obstacle_distance=_blank(
                    gt_fn(ego) if params.obstacle_source == "lidar" else p.obstacle_distance
                ),
                gt_adjacent_lane_clear=int(
                    bridge.ground_truth_adjacent_lane_clear()
                ),
            )
            row["det_tag"], row["adj_tag"] = (
                detector.debug_tags() if detector is not None and params.lidar_debug else ("", "")
            )
            row["obstacle_speed"] = _blank(p.obstacle_speed)
            row.update(other.log_values(ego) if other is not None else
                       {"other_speed": "", "other_gap": ""})
            row.update(lane_log_values(camera, gt_lane_fn(ego)))
            row.update(rule_values(world, ego, p.speed, bridge.map_speed_limit_kmh))
            if params.route:
                row.update(route_progress=params.route.progress_m if params.route else "",
                       route_remaining=params.route.remaining_m if params.route else "",
                       in_junction=int(params.route.current.is_junction) if params.route else "",
                       speed_limit=_blank(p.speed_limit), light_gap=_blank(bridge.light_gap),
                       red_light_violations=(bridge.traffic_lights.violations
                                             if bridge.traffic_lights is not None else ""))
            writer.writerow(row)
            if recorder is not None:
                recorder.add_frame(cmd.mode, p.speed, p.obstacle_distance, {
                    "scenario": params.scenario, "town": params.town, "run": params.run,
                    "lane_source": params.lane_source, "obstacle_source": params.obstacle_source,
                })
            # Waiting at a red light is not the stop the scenario asks for.
            at_light = waiting_at_light(bridge.light_gap, p.obstacle_distance, bridge.config.light_stop_shift)
            stopped_for = stopped_for + FIXED_DT if cmd.mode == Mode.STOPPED and not at_light else 0.0
            if ((params.route.done if params.scenario == "route" else
                 is_finished(params.scenario, row, stopped_for, p.distance_travelled - params.obstacle_m))
                    or row["collision"]):
                break
            follow_camera(world, ego)
            if cluster is not None:
                cluster.update(cluster_state(bridge, params, p, cmd, detector))
            if params.hud:
                draw_hud(world, ego, cmd.mode, p.speed, p.obstacle_distance)
                draw_detection(world, detector)
            world.tick()
            t += FIXED_DT
            if params.realtime:
                time.sleep(max(0.0, FIXED_DT - (time.perf_counter() - tick_start)))
    partial.replace(out)


def _teardown(client: carla.Client, world: carla.World, settings: carla.WorldSettings,
              actors: list[carla.Actor]) -> None:
    """Flush stopped sensors and batch destruction before leaving synchronous mode."""
    sensors: list[carla.Actor] = []
    others: list[carla.Actor] = []
    for actor in actors:
        try:
            if actor.type_id.startswith("sensor."):
                sensors.append(actor)
                if actor.is_alive:
                    actor.stop()
            else:
                others.append(actor)
        except Exception as exc:
            log.warning("Could not stop or classify actor during teardown: %s", exc)

    for _ in range(2):
        _teardown_tick(world)
    try:
        responses = client.apply_batch_sync(
            [carla.command.DestroyActor(actor) for actor in sensors + others], True,
        )
        for response in responses:
            if response.error:
                log.warning("Could not destroy actor during teardown: %s", response.error)
    except Exception as exc:
        log.warning("Could not batch destroy actors during teardown: %s", exc)
    _teardown_tick(world)
    try:
        settings.synchronous_mode, settings.fixed_delta_seconds = False, None
        world.apply_settings(settings)
    except Exception as exc:
        log.warning("Could not restore asynchronous mode during teardown: %s", exc)


def _teardown_tick(world: carla.World) -> None:
    """Allow cleanup to continue even if the server no longer accepts ticks."""
    try:
        world.tick()
    except RuntimeError as exc:
        log.warning("Could not tick world during teardown: %s", exc)
    except Exception as exc:
        log.warning("Unexpected error ticking world during teardown: %s", exc)


def _drive_actors(world: carla.World, actors: list[carla.Actor], cfg: AvoidanceConfig,
                  params: RunParams, rng: random.Random, out: Path,
                  start: carla.Waypoint) -> bool:
    ego = actors[0]
    collided = {"hit": False}
    sensor = world.spawn_actor(
        world.get_blueprint_library().find("sensor.other.collision"), carla.Transform(), attach_to=ego
    )
    sensor.listen(lambda _e: collided.__setitem__("hit", True))
    actors.append(sensor)
    detector = None
    if "lidar" in (params.obstacle_source, params.adjacent_source):
        detector = LidarObstacleDetector(world, ego, mount=lidar_mount(params, cfg),
                                         avoidance_config=cfg,
                                         path_fn=params.route.path_ahead if params.route else None)
        actors.append(detector.sensor)
    camera = None
    if params.lane_source == "camera":
        debug_dir = (Path(params.lane_debug) / params.town / f"{params.scenario}_run{params.run}"
                     if params.lane_debug else None)
        camera = CameraLaneModule(world, ego, debug_dir=debug_dir)
        actors.append(camera.sensor)
    world.tick()
    gt_fn = ground_truth_obstacle_distance(world, route=params.route)
    bridge = CarlaAvoidanceBridge(
        world, ego, cfg, lane_steer_fn=camera, home_waypoint=start, route=params.route,
        obstacle_distance_fn=detector if params.obstacle_source == "lidar" else gt_fn,
        adjacent_clear_fn=detector.adjacent_lane_clear if params.adjacent_source == "lidar" else None,
        tracking_distance_fn=(ground_truth_obstacle_distance(world, interpolate=True, route=params.route)
                              if params.obstacle_source == "groundtruth" else None),
        traffic_lights=(RouteTrafficLights.from_world(world, params.route)
                        if params.route is not None and params.traffic_lights else None),
    )
    bridge.night = params.night
    other = None
    if params.scenario in MOVING_SCENARIOS:
        oncoming = params.scenario == "oncoming_overtake"
        actor = actors[2] if oncoming else actors[1]
        target = rng.uniform(6.0, 8.0) if oncoming else params.target_speed * rng.uniform(0.4, 0.6)
        other = ScriptedDriver(world, actor, params.scenario, target)
    elif params.scenario == "emergency_vehicle":
        other = AmbulanceDriver(world, actors[1], ego, cfg)
    elif params.scenario == "pedestrian_crossing":
        direction, distance = PEDESTRIAN_PLANS.pop(actors[1].id)
        other = PedestrianDriver(actors[1], ego, direction, distance)
    recorder = None
    try:
        if params.record_video:
            path = Path(params.record_video) / f"{params.town}_{params.scenario}_run{params.run}.mp4"
            recorder = VideoRecorder(world, ego, path, fps=round(1 / FIXED_DT))
            actors.append(recorder.sensor)
            world.tick()  # first chase-camera measurement before recording
        drive_and_log(world, ego, bridge, CollisionAvoidance(cfg), params, out, collided,
                      gt_fn, detector, other, camera, recorder)
    finally:
        if recorder is not None:
            recorder.close()
    return collided["hit"]


def run_once(client: carla.Client, params: RunParams, out_dir: Path, base_cfg: AvoidanceConfig) -> Optional[Path]:
    world = client.get_world()
    settings = world.get_settings()
    settings.synchronous_mode, settings.fixed_delta_seconds = True, FIXED_DT
    world.apply_settings(settings)
    rng = random.Random(f"{params.town}-{params.scenario}-{params.run}")

    actors: list = []
    try:
        try:
            if params.scenario in NAVIGATION_SCENARIOS:
                params = replace(params, route=choose_navigation_route(world.get_map(), rng, params.route_steer))
            actors, start = setup_scenario(world, params, base_cfg, rng)
        except (NoUsableCurve, NoOncomingRoad, NoUsableRoad) as exc:
            log.warning("%s; skipping run %d", exc, params.run)
            return None
        if params.scenario == "curve_stop":
            params = replace(params, obstacle_m=curve_obstacle_distance(start))
        adj = _adjacent(start, base_cfg.avoid_side)
        lane_gap = (start.transform.location.distance(adj.transform.location)
                    if adj is not None else base_cfg.lane_width)
        cfg = scenario_config(base_cfg, params, lane_gap)
        if params.night:
            world.set_weather(carla.WeatherParameters.ClearNight)
        traffic = spawn_traffic(client, world, actors[0], params.traffic, rng,
                                keep_clear=[a.get_location() for a in actors[1:]])
        actors.extend(traffic)
        out = out_dir / f"{params.scenario}_run{params.run}.csv"
        collision = _drive_actors(world, actors, cfg, params, rng, out, start)
        oncoming = adj is not None and adj.lane_id * start.lane_id < 0
        log.info("%s %s run %d: obstacle %.0f m, %.1f m/s, lane %.2f m%s -> collision=%s",
                 params.town, params.scenario, params.run, params.obstacle_m, params.target_speed,
                 lane_gap, " (overtake via oncoming lane)" if oncoming else "", collision)
        return out
    finally:
        if params.traffic:
            release_traffic(client, [a for a in actors if a.attributes.get("role_name", "").startswith("traffic_")])
        _teardown(client, world, settings, actors)


def _parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--timeout", type=float, default=180.0,
                    help="seconds to wait for CARLA (map loads on a cold start can exceed 60 s)")
    ap.add_argument("--towns", nargs="+", default=list(DEFAULT_TOWNS))
    ap.add_argument("--scenario", choices=(*SCENARIOS, *CURVE_SCENARIOS, *MOVING_SCENARIOS, *NAVIGATION_SCENARIOS,
                                         *CITY_SCENARIOS, "all", "curves", "moving", "navigation", "city",
                                         "everything"), default="all")
    ap.add_argument("--runs", type=int, default=5)
    ap.add_argument("--first-run", type=int, default=1, help="start numbering at this run (re-run one seed)")
    ap.add_argument("--out", default="results")
    ap.add_argument("--resume", action="store_true", help="skip runs whose CSV already exists")
    ap.add_argument("--realtime", action="store_true", help="run at real speed (for recording a demo video)")
    ap.add_argument("--record-video", metavar="DIR", help="save chase-camera MP4s with a video HUD")
    ap.add_argument("--hud", action="store_true", help="show controller mode, speed and obstacle gap above the car")
    ap.add_argument("--obstacle", choices=PERCEPTION_SOURCES, default="groundtruth",
                    help="obstacle_distance source: CARLA ground truth or Abir's LiDAR module")
    ap.add_argument("--adjacent", choices=PERCEPTION_SOURCES, default="groundtruth",
                    help="adjacent-lane-free check: CARLA ground truth or LiDAR")
    ap.add_argument("--lidar-noise", type=float, default=0.0,
                    help="LiDAR range noise std-dev in metres (semantic LiDAR ignores it)")
    ap.add_argument("--lidar-debug", action="store_true",
                    help="use semantic LiDAR and log the object tag behind detections")
    ap.add_argument("--lane", choices=("groundtruth", "camera"), default="groundtruth")
    ap.add_argument("--lane-debug", metavar="DIR", help="save camera lane overlays")
    ap.add_argument("--route-steer", choices=STEER_MODES, default="stanley",
                    help="route steering: Stanley + curve feed-forward, or the old pure pursuit")
    ap.add_argument("--ignore-lights", action="store_true",
                    help="drive routes without stopping at traffic lights (old behaviour)")
    ap.add_argument("--traffic", type=int, default=0, metavar="N",
                    help="add N Traffic-Manager cars around us: lorry, police, cars (Prithiv's traffic_node)")
    ap.add_argument("--night", action="store_true", help="night: headlights, high beam dipped for other cars")
    ap.add_argument("--ignore-limits", action="store_true",
                    help="ignore speed limits / signs / sight distance (old behaviour)")
    ap.add_argument("--cluster", action="store_true",
                    help="show the instrument cluster window (from Prithiv's Lanebot)")
    ap.add_argument("--obey-markings", action="store_true",
                    help="overtake only across broken lines where lane changes are allowed")
    return ap.parse_args()


def main() -> None:
    args = _parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    base_cfg = AvoidanceConfig(obey_speed_limits=not args.ignore_limits)
    groups = {"all": SCENARIOS, "curves": CURVE_SCENARIOS, "moving": MOVING_SCENARIOS,
              "navigation": NAVIGATION_SCENARIOS, "city": CITY_SCENARIOS,
              "everything": SCENARIOS + CURVE_SCENARIOS + MOVING_SCENARIOS + NAVIGATION_SCENARIOS
              + CITY_SCENARIOS}
    scenarios = groups.get(args.scenario, (args.scenario,))
    for town in args.towns:
        # Reloading the map that is already loaded has crashed CARLA 0.9.16 on Windows.
        if not client.get_world().get_map().name.endswith(town):
            client.load_world(town)
        out_dir = Path(args.out) / town
        out_dir.mkdir(parents=True, exist_ok=True)
        for scenario in scenarios:
            for i in range(args.first_run, args.runs + 1):
                rng = random.Random(f"params-{town}-{scenario}-{i}")
                params = RunParams(
                    town=town, scenario=scenario, run=i,
                    obstacle_m=round(rng.uniform(*( (30.0, 40.0) if scenario in
                        ("lead_vehicle", "lead_brake") else OBSTACLE_RANGE_M)), 1),
                    target_speed=round(rng.uniform(*TARGET_SPEED_RANGE), 2),
                    lane_source=args.lane, lane_debug=args.lane_debug, record_video=args.record_video,
                    lidar_debug=args.lidar_debug, lidar_noise=args.lidar_noise, realtime=args.realtime, hud=args.hud, obstacle_source=args.obstacle, adjacent_source=args.adjacent,
                    route_steer=args.route_steer, traffic_lights=not args.ignore_lights,
                    obey_markings=args.obey_markings, cluster=args.cluster,
                    traffic=args.traffic, night=args.night,
                )
                if args.resume and (out_dir / f"{scenario}_run{i}.csv").exists():
                    continue
                run_once(client, params, out_dir, base_cfg)


if __name__ == "__main__":
    main()
