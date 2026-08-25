import typing as T
import math

from src.data_model import Camera, DatasetSpec, Waypoint
from src.camera_utils import (
    compute_image_footprint_on_surface,
    compute_ground_sampling_distance,
)


def compute_distance_between_images(
    camera: Camera, dataset_spec: DatasetSpec
) -> tuple[float, float]:
    """Compute the distance between images in the horizontal and vertical directions for specified overlap and sidelap.

    Args:
        camera: Camera model used for image capture.
        dataset_spec: user specification for the dataset.

    Returns:
        The horizontal and vertical distance between images (in meters).
    """
    footprint_x, footprint_y = compute_image_footprint_on_surface(camera, dataset_spec.height)
    distance_x = footprint_x * (1 - dataset_spec.overlap)
    distance_y = footprint_y * (1 - dataset_spec.sidelap)
    return (distance_x, distance_y)


def compute_speed_during_photo_capture(
    camera: Camera, dataset_spec: DatasetSpec, allowed_movement_px: float = 1
) -> float:
    """Compute the speed of drone during an active photo capture to prevent more than 1px of motion blur.

    Args:
        camera: Camera model used for image capture.
        dataset_spec: user specification for the dataset.
        allowed_movement_px: The maximum allowed movement in pixels. Defaults to 1 px.

    Returns:
        The speed at which the drone should move during photo capture.
    """
    gsd = compute_ground_sampling_distance(camera, dataset_spec.height)
    max_allowed_movement_m = gsd * allowed_movement_px
    exposure_time_s = dataset_spec.exposure_time_ms / 1000.0
    speed = max_allowed_movement_m / exposure_time_s
    return speed


def generate_photo_plan_on_grid(
    camera: Camera, dataset_spec: DatasetSpec
) -> T.List[Waypoint]:
    """Generate the complete photo plan as a list of waypoints in a lawn-mower pattern.

    Args:
        camera: Camera model used for image capture.
        dataset_spec: user specification for the dataset.

    Returns:
        Scan plan as a list of waypoints.
    """
    distance_x, distance_y = compute_distance_between_images(camera, dataset_spec)
    speed = compute_speed_during_photo_capture(camera, dataset_spec)

    num_x = math.ceil(dataset_spec.scan_dimension_x / distance_x)
    num_y = math.ceil(dataset_spec.scan_dimension_y / distance_y)

    spacing_x = dataset_spec.scan_dimension_x / num_x
    spacing_y = dataset_spec.scan_dimension_y / num_y

    x_positions = [(i + 0.5) * spacing_x for i in range(num_x)]
    y_positions = [(j + 0.5) * spacing_y for j in range(num_y)]

    waypoints = []
    for row_idx, y in enumerate(y_positions):
        row_x_positions = x_positions if row_idx % 2 == 0 else list(reversed(x_positions))
        for x in row_x_positions:
            waypoints.append(Waypoint(x=x, y=y, z=dataset_spec.height, speed=speed))

    return waypoints


def compute_time_between_waypoints(
    waypoint1: Waypoint, waypoint2: Waypoint, max_speed: float = 16.0, max_acceleration: float = 3.5
) -> float:
    """Compute the time to travel between two waypoints using a trapezoidal/triangular speed profile.

    The drone starts and ends each leg at the waypoint's photo-capture speed, accelerating
    up to max_speed (if there's room) before decelerating back down for the next photo.

    Args:
        waypoint1: starting waypoint.
        waypoint2: ending waypoint.
        max_speed: maximum drone speed (m/s).
        max_acceleration: maximum drone acceleration (m/s^2).

    Returns:
        Time to travel between the two waypoints (in seconds).
    """
    distance = math.sqrt(
        (waypoint2.x - waypoint1.x) ** 2
        + (waypoint2.y - waypoint1.y) ** 2
        + (waypoint2.z - waypoint1.z) ** 2
    )
    v0 = waypoint1.speed

    distance_needed_for_full_trapezoid = (max_speed**2 - v0**2) / max_acceleration

    if distance >= distance_needed_for_full_trapezoid:
        t_accel = (max_speed - v0) / max_acceleration
        d_accel = (max_speed**2 - v0**2) / (2 * max_acceleration)
        d_cruise = distance - 2 * d_accel
        t_cruise = d_cruise / max_speed
        return 2 * t_accel + t_cruise
    else:
        v_peak = math.sqrt(v0**2 + max_acceleration * distance)
        t_accel = (v_peak - v0) / max_acceleration
        return 2 * t_accel


def compute_total_flight_time(waypoints: T.List[Waypoint]) -> float:
    """Compute the total time to fly through all waypoints in order.

    Args:
        waypoints: ordered list of waypoints.

    Returns:
        Total flight time (in seconds), summing the time for each leg.
    """
    total_time = 0.0
    for i in range(len(waypoints) - 1):
        total_time += compute_time_between_waypoints(waypoints[i], waypoints[i + 1])
    return total_time
