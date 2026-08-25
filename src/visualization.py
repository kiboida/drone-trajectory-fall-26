import typing as T

import plotly.graph_objects as go

from src.data_model import Waypoint


def plot_photo_plan(waypoints: T.List[Waypoint]) -> go.Figure:
    """Plot the photo plan as a 3D scatter/line plot showing the drone's flight path.

    Args:
        waypoints: ordered list of waypoints forming the flight plan.

    Returns:
        A plotly Figure showing the flight path, colored by waypoint order,
        with speed shown on hover.
    """
    x = [wp.x for wp in waypoints]
    y = [wp.y for wp in waypoints]
    z = [wp.z for wp in waypoints]
    speed = [wp.speed for wp in waypoints]
    idx = list(range(len(waypoints)))

    hover_text = [
        f"Waypoint {i}<br>x={wp.x:.2f}, y={wp.y:.2f}, z={wp.z:.2f}<br>speed={wp.speed:.2f} m/s"
        for i, wp in enumerate(waypoints)
    ]

    fig = go.Figure()

    fig.add_trace(
        go.Scatter3d(
            x=x,
            y=y,
            z=z,
            mode="lines+markers",
            line=dict(color="gray", width=2),
            marker=dict(
                size=4,
                color=idx,
                colorscale="Viridis",
                colorbar=dict(title="Waypoint order"),
            ),
            text=hover_text,
            hoverinfo="text",
            name="Flight path",
        )
    )

    fig.update_layout(
        title=f"Drone Flight Plan ({len(waypoints)} waypoints)",
        scene=dict(
            xaxis_title="X (m)",
            yaxis_title="Y (m)",
            zaxis_title="Z / Height (m)",
        ),
        margin=dict(l=0, r=0, b=0, t=40),
    )

    return fig
