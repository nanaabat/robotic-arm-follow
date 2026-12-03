"""Record the follow behavior on the dummy torso and draw it.

The left hand traces a circle in the lateral-vertical plane. The right
hand is commanded with the same ``follow_hand`` used by ``robo.py``, so
the picture is the real control loop rather than a hand-drawn sketch.
"""

import os

import numpy as np

from arm_follow import (
    DEFAULT_DELTA,
    chain_points,
    effector,
    follow_hand,
    ik_goto,
    make_robot,
    set_compliance,
    tracking_error,
    wait_until_still,
)

LEFT_COLOR = "#e07a3d"
RIGHT_COLOR = "#1f6f8b"
SPINE_COLOR = "#3a3632"
PAPER = "#f6f3ee"
INK = "#2c2825"


def follow_path(poppy, frames=24, duration=0.12, delta=None, accurate=True):
    """Move the left hand around a circle and follow with the right.

    Returns a list of snapshots. Each snapshot holds both arm polylines,
    both fingertips, and the position that was commanded for the right hand.
    """
    if delta is None:
        delta = DEFAULT_DELTA.copy()
    else:
        delta = np.asarray(delta, dtype=float)

    home = effector(poppy.l_arm_chain)
    # Raised circle, no change in depth (y). Radius stays inside the
    # region where the 15 cm x-offset is reachable from the zero pose.
    center = home + np.array([0.0, -0.02, 0.06])
    snapshots = []
    for turn in np.linspace(0.0, 2.0 * np.pi, frames, endpoint=False):
        target = center + np.array([0.04 * np.cos(turn), 0.0, 0.04 * np.sin(turn)])
        ik_goto(poppy.l_arm_chain, target, duration, wait=True, accurate=accurate)
        wait_until_still(poppy, timeout=1.0)
        commanded = follow_hand(
            poppy, delta, duration=duration, wait=True, accurate=accurate
        )
        wait_until_still(poppy, timeout=1.0)
        snapshots.append(
            {
                "left_arm": chain_points(poppy.l_arm_chain),
                "right_arm": chain_points(poppy.r_arm_chain),
                "left": effector(poppy.l_arm_chain),
                "right": effector(poppy.r_arm_chain),
                "commanded": np.asarray(commanded, dtype=float),
                "error": tracking_error(poppy, delta),
            }
        )
    return snapshots


def tracking_stats(snapshots):
    errors = np.array([frame["error"] for frame in snapshots], dtype=float)
    return {
        "frames": len(snapshots),
        "mean_m": float(errors.mean()) if len(errors) else float("nan"),
        "max_m": float(errors.max()) if len(errors) else float("nan"),
    }


def _style():
    import matplotlib.pyplot as plt

    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "figure.facecolor": PAPER,
            "savefig.facecolor": PAPER,
            "text.color": INK,
            "axes.labelcolor": INK,
            "xtick.color": "#6b6560",
            "ytick.color": "#6b6560",
        }
    )
    return plt


def _limits(snapshots):
    points = np.vstack(
        [frame["left_arm"] for frame in snapshots]
        + [frame["right_arm"] for frame in snapshots]
    )
    center = (points.min(axis=0) + points.max(axis=0)) / 2.0
    half = max(float((points.max(axis=0) - points.min(axis=0)).max()) / 2.0, 0.08)
    half *= 1.35
    return center, half


def _xz_limits(snapshots):
    tips = np.vstack(
        [
            np.array([frame["left"] for frame in snapshots]),
            np.array([frame["right"] for frame in snapshots]),
        ]
    )
    x_span = float(tips[:, 0].max() - tips[:, 0].min())
    z_span = float(tips[:, 2].max() - tips[:, 2].min())
    pad_x = max(x_span * 0.28, 0.03)
    pad_z = max(z_span * 0.45, 0.03)
    return (
        (float(tips[:, 0].min()) - pad_x, float(tips[:, 0].max()) + pad_x),
        (float(tips[:, 2].min()) - pad_z, float(tips[:, 2].max()) + pad_z),
    )


def _draw_frame(ax3d, ax_xz, snapshots, index, center, half, xz_limits):
    frame = snapshots[index]
    # Close the circle so the trail is the whole path on every frame.
    left_trail = np.array([item["left"] for item in snapshots])
    right_trail = np.array([item["right"] for item in snapshots])
    left_trail = np.vstack([left_trail, left_trail[:1]])
    right_trail = np.vstack([right_trail, right_trail[:1]])

    ax3d.set_xlim(center[0] - half, center[0] + half)
    ax3d.set_ylim(center[1] - half, center[1] + half)
    ax3d.set_zlim(center[2] - half, center[2] + half)
    try:
        ax3d.set_box_aspect((1, 1, 1))
    except Exception:
        pass

    spine = frame["left_arm"][:4]
    ax3d.plot(spine[:, 0], spine[:, 1], spine[:, 2], color=SPINE_COLOR, lw=3.0, solid_capstyle="round")
    for chain, color in (
        (frame["left_arm"][3:], LEFT_COLOR),
        (frame["right_arm"][3:], RIGHT_COLOR),
    ):
        ax3d.plot(chain[:, 0], chain[:, 1], chain[:, 2], color=color, lw=2.6, solid_capstyle="round")
        ax3d.scatter(chain[-1, 0], chain[-1, 1], chain[-1, 2], color=color, s=28, zorder=5)

    ax3d.plot(left_trail[:, 0], left_trail[:, 1], left_trail[:, 2], color=LEFT_COLOR, lw=1.2, alpha=0.85)
    ax3d.plot(right_trail[:, 0], right_trail[:, 1], right_trail[:, 2], color=RIGHT_COLOR, lw=1.2, alpha=0.85)
    ax3d.plot(
        [frame["left"][0], frame["right"][0]],
        [frame["left"][1], frame["right"][1]],
        [frame["left"][2], frame["right"][2]],
        color="#b9a48a",
        lw=1.0,
        ls=(0, (2, 2)),
    )
    ax3d.set_xlabel("x (m)", labelpad=6)
    ax3d.set_ylabel("y (m)", labelpad=6)
    ax3d.set_zlabel("z (m)", labelpad=6)
    ax3d.locator_params(axis="both", nbins=4)
    ax3d.view_init(elev=18, azim=-58)
    ax3d.set_title("Both arms", loc="left", color=INK, fontsize=11, pad=8)
    for pane in (ax3d.xaxis.pane, ax3d.yaxis.pane, ax3d.zaxis.pane):
        pane.set_facecolor("#efeae3")
        pane.set_alpha(0.85)
    ax3d.tick_params(labelsize=8)

    ax_xz.plot(left_trail[:, 0], left_trail[:, 2], color=LEFT_COLOR, lw=2.0, label="Left hand")
    ax_xz.plot(right_trail[:, 0], right_trail[:, 2], color=RIGHT_COLOR, lw=2.0, label="Right hand")
    ax_xz.scatter(frame["left"][0], frame["left"][2], color=LEFT_COLOR, s=36, zorder=5)
    ax_xz.scatter(frame["right"][0], frame["right"][2], color=RIGHT_COLOR, s=36, zorder=5)
    ax_xz.annotate(
        "",
        xy=(frame["right"][0], frame["right"][2]),
        xytext=(frame["left"][0], frame["left"][2]),
        arrowprops={"arrowstyle": "-", "color": "#b9a48a", "ls": "dashed", "lw": 1.0},
    )
    ax_xz.set_xlim(*xz_limits[0])
    ax_xz.set_ylim(*xz_limits[1])
    ax_xz.set_aspect("equal", adjustable="box")
    ax_xz.set_xlabel("x, lateral (m)")
    ax_xz.set_ylabel("z, up (m)")
    ax_xz.set_title("Same circle, 15 cm apart", loc="left", color=INK, fontsize=11)
    ax_xz.grid(True, color="#e0dbd3", lw=0.6)
    ax_xz.ticklabel_format(useOffset=False, style="plain")
    for spine_name in ("top", "right"):
        ax_xz.spines[spine_name].set_visible(False)
    ax_xz.spines["left"].set_color("#d9d3cb")
    ax_xz.spines["bottom"].set_color("#d9d3cb")


def render(snapshots, out_dir, stem="follow-demo"):
    """Write a still PNG and an animated GIF. Returns the two paths and stats."""
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib.animation import PillowWriter

    plt = _style()
    os.makedirs(out_dir, exist_ok=True)
    center, half = _limits(snapshots)
    xz_limits = _xz_limits(snapshots)
    stats = tracking_stats(snapshots)
    subtitle = "mean miss {:.1f} mm".format(stats["mean_m"] * 1000.0)

    fig = plt.figure(figsize=(8.4, 4.5))
    ax3d = fig.add_subplot(1, 2, 1, projection="3d")
    ax_xz = fig.add_subplot(1, 2, 2)
    from matplotlib.lines import Line2D

    fig.suptitle("Right hand follows the left", fontsize=15, color=INK, x=0.06, ha="left")
    fig.text(0.06, 0.90, "Poppy Torso, dummy motors  ·  " + subtitle, color="#6b6560", fontsize=9)
    fig.legend(
        handles=[
            Line2D([0], [0], color=LEFT_COLOR, lw=2.4),
            Line2D([0], [0], color=RIGHT_COLOR, lw=2.4),
        ],
        labels=["Left hand", "Right hand"],
        loc="lower center",
        bbox_to_anchor=(0.73, 0.01),
        ncol=2,
        frameon=False,
        fontsize=9,
    )
    fig.subplots_adjust(left=0.05, right=0.98, bottom=0.16, top=0.80, wspace=0.28)

    def draw(index):
        ax3d.cla()
        ax_xz.cla()
        _draw_frame(ax3d, ax_xz, snapshots, index, center, half, xz_limits)

    draw(len(snapshots) - 1)
    png_path = os.path.join(out_dir, stem + ".png")
    fig.savefig(png_path, dpi=120)

    writer = PillowWriter(fps=8)
    gif_path = os.path.join(out_dir, stem + ".gif")
    with writer.saving(fig, gif_path, dpi=100):
        for index in range(len(snapshots)):
            draw(index)
            writer.grab_frame()
    plt.close(fig)
    return {"png": png_path, "gif": gif_path, "stats": stats}


def generate_demo(out_dir="assets", frames=24, duration=0.12, simulator="dummy"):
    """Run the dummy torso, follow a circle, and save the figure."""
    if simulator != "dummy":
        raise ValueError("The demo plot is generated from the dummy robot.")
    if frames < 2:
        raise ValueError("frames must be at least 2")

    poppy = make_robot(simulator)
    try:
        set_compliance(poppy)
        snapshots = follow_path(poppy, frames=frames, duration=duration)
    finally:
        poppy.close()
    result = render(snapshots, out_dir)
    result["snapshots"] = snapshots
    return result
