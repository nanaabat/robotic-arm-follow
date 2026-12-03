"""Follow the left hand with the right hand of a Poppy Torso.

Examples
--------
Run three steps on the dummy robot (no hardware, no CoppeliaSim)::

    python robo.py --steps 3 --move-duration 0.4 --follow-duration 0.2 --delay 0

Save a plot and a GIF of the right hand copying a circle::

    python robo.py --demo

Connect to CoppeliaSim the way the 2019 script did::

    python robo.py --simulator vrep
"""

import argparse
import sys

from arm_follow import DEFAULT_DELTA, run


def build_parser():
    parser = argparse.ArgumentParser(
        description="Move a Poppy Torso's right hand to follow its left."
    )
    parser.add_argument(
        "--simulator",
        choices=("dummy", "vrep"),
        default="dummy",
        help="dummy: pypot's simulated motors (default). vrep: CoppeliaSim.",
    )
    parser.add_argument(
        "--steps",
        type=int,
        default=None,
        help="Stop after this many follow steps. Default: run until Ctrl-C.",
    )
    parser.add_argument(
        "--delay",
        type=float,
        default=1.0,
        help="Seconds to wait between follow steps (default: 1).",
    )
    parser.add_argument(
        "--move-duration",
        type=float,
        default=5.5,
        help="Seconds for the opening left-hand move (default: 5.5).",
    )
    parser.add_argument(
        "--follow-duration",
        type=float,
        default=0.5,
        help="Seconds for each right-hand follow move (default: 0.5).",
    )
    parser.add_argument(
        "--demo",
        action="store_true",
        help="Sweep the left hand in a circle and write assets/follow-demo.gif.",
    )
    parser.add_argument(
        "--demo-frames",
        type=int,
        default=24,
        help="Poses in the demo animation (default: 24).",
    )
    parser.add_argument(
        "--out-dir",
        default="assets",
        help="Directory for the demo PNG and GIF (default: assets).",
    )
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.steps is not None and args.steps < 0:
        parser.error("--steps must be >= 0")
    if args.demo_frames < 2:
        parser.error("--demo-frames must be >= 2")

    try:
        if args.demo:
            from demo_plot import generate_demo

            result = generate_demo(
                out_dir=args.out_dir,
                frames=args.demo_frames,
                duration=min(args.follow_duration, 0.2),
            )
            stats = result["stats"]
            print(
                "Dummy Poppy Torso followed for {frames} poses. "
                "Mean miss {mean:.2f} mm, max {max:.2f} mm.".format(
                    frames=stats["frames"],
                    mean=stats["mean_m"] * 1000.0,
                    max=stats["max_m"] * 1000.0,
                )
            )
            print("Wrote {} and {}.".format(result["png"], result["gif"]))
            return 0

        where = "dummy motors" if args.simulator == "dummy" else "CoppeliaSim"
        print(
            "Poppy Torso ({}). Left hand steps {:.0f} mm along +x, "
            "right hand holds a {:.0f} mm offset. Ctrl-C to stop.".format(
                where,
                abs(float(DEFAULT_DELTA[0])) * 1000.0,
                abs(float(DEFAULT_DELTA[0])) * 1000.0,
            )
        )
        completed = run(
            simulator=args.simulator,
            steps=args.steps,
            delay=args.delay,
            move_duration=args.move_duration,
            follow_duration=args.follow_duration,
        )
        print("Completed {} follow step{}.".format(completed, "" if completed == 1 else "s"))
    except KeyboardInterrupt:
        print("\nStopped.")
        return 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
