from typing import NamedTuple, Optional, Tuple

import numpy as np


class Keys:
    R1 = 1 << 0
    L1 = 1 << 1
    R2 = 1 << 4
    L2 = 1 << 5


BALANCE_STAND_MODE = 1
LOCOMOTION_MODE = 3
ROUTE_POINT_SPACING = 0.4
LOOKAHEAD_POINTS = 3
LOOKAHEAD_DISTANCE = LOOKAHEAD_POINTS * ROUTE_POINT_SPACING
LOOKAHEAD_STEP = ROUTE_POINT_SPACING
MAX_LOOKAHEAD_DISTANCE = LOOKAHEAD_DISTANCE + 5 * ROUTE_POINT_SPACING
MAX_CROSS_TRACK_ERROR = 1.0
PROGRESS_SEARCH_POINTS = 12
MIN_FORWARD_TARGET_ALIGNMENT = 0.2


class RouteTarget(NamedTuple):
    segment_index: int
    point: np.ndarray
    cross_track_error: float
    progress_offset: int


def newly_pressed_keys(current_keys: int, previous_keys: int) -> Tuple[int, int]:
    current_keys = int(current_keys)
    return current_keys, current_keys & (current_keys ^ previous_keys)


def is_route_mode_supported(mode: int) -> bool:
    return mode in (BALANCE_STAND_MODE, LOCOMOTION_MODE)


def project_route_position(
    route: np.ndarray,
    position: np.ndarray,
    start_index: int,
    search_points: int,
) -> Optional[Tuple[int, float, float, int]]:
    best_projection = None
    best_distance = float("inf")
    search_points = min(search_points, len(route) - 1)

    for offset in range(search_points + 1):
        segment_index = (start_index + offset) % len(route)
        segment_start = route[segment_index]
        segment = route[(segment_index + 1) % len(route)] - segment_start
        segment_length_squared = float(np.dot(segment, segment))
        if segment_length_squared <= 1e-12:
            continue

        fraction = float(
            np.clip(
                np.dot(position - segment_start, segment) / segment_length_squared,
                0.0,
                1.0,
            )
        )
        projection = segment_start + fraction * segment
        distance = float(np.linalg.norm(position - projection))
        if distance < best_distance:
            best_projection = (segment_index, fraction, distance, offset)
            best_distance = distance

    return best_projection


def point_along_route(
    route: np.ndarray,
    segment_index: int,
    fraction: float,
    distance: float,
) -> Optional[np.ndarray]:
    point = route[segment_index] + fraction * (
        route[(segment_index + 1) % len(route)] - route[segment_index]
    )
    remaining = distance
    current_segment = segment_index

    for _ in range(len(route)):
        endpoint = route[(current_segment + 1) % len(route)]
        segment = endpoint - point
        segment_length = float(np.linalg.norm(segment))
        if segment_length > 1e-6:
            if remaining <= segment_length:
                return point + (remaining / segment_length) * segment
            remaining -= segment_length
        point = endpoint
        current_segment = (current_segment + 1) % len(route)

    return None


def select_route_target(
    route: np.ndarray,
    route_index: int,
    position: np.ndarray,
    forward: np.ndarray,
    search_entire_loop: bool = False,
) -> Tuple[Optional[RouteTarget], Optional[str]]:
    if len(route) < 2:
        return None, "route contains fewer than two points"

    search_points = (
        len(route) - 1
        if search_entire_loop
        else PROGRESS_SEARCH_POINTS
    )
    projection = project_route_position(
        route,
        position,
        route_index,
        search_points,
    )
    if projection is None:
        return None, "route contains no usable line segments"

    segment_index, fraction, cross_track_error, progress_offset = projection
    if cross_track_error > MAX_CROSS_TRACK_ERROR:
        return (
            None,
            f"route tracking error {cross_track_error:.2f}m exceeds "
            f"{MAX_CROSS_TRACK_ERROR:.2f}m",
        )

    lookahead_steps = int(
        round((MAX_LOOKAHEAD_DISTANCE - LOOKAHEAD_DISTANCE) / LOOKAHEAD_STEP)
    )
    for step in range(lookahead_steps + 1):
        lookahead_distance = LOOKAHEAD_DISTANCE + step * LOOKAHEAD_STEP
        target = point_along_route(
            route, segment_index, fraction, lookahead_distance
        )
        if target is None:
            continue

        delta = target - position
        target_distance = float(np.linalg.norm(delta))
        if target_distance <= 1e-6:
            continue
        alignment = float(np.dot(delta, forward)) / target_distance
        if alignment >= MIN_FORWARD_TARGET_ALIGNMENT:
            return (
                RouteTarget(
                    segment_index,
                    target,
                    cross_track_error,
                    progress_offset,
                ),
                None,
            )

    return None, (
        f"no sufficiently forward route target within "
        f"{MAX_LOOKAHEAD_DISTANCE:.1f}m"
    )
