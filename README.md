# Right hand, follow the left

A Poppy Torso's right hand tracks its left, fifteen centimeters to the side. One inverse-kinematics loop, and a simulated torso so you can watch it without servos or CoppeliaSim.

![Right hand follows the left. The right hand draws the same circle as the left, 15 cm away.](assets/follow-demo.gif)

*Dummy motors. Both hands draw one circle, 15 cm apart along x. The run that produced this figure reported a mean miss of 0.0 mm.*

The whole path in a single frame is [`assets/follow-demo.png`](assets/follow-demo.png).

## What it does

`follow_hand` reads the left fingertip and sends the right fingertip to that point plus `[-0.15, 0, 0]` meters. Before the loop, the left hand steps the other way, so the hands open 15 cm apart along x and then hold that gap.

The solver is pypot's `IKChain` on the Poppy Torso URDF. The three torso joints stay put. Each arm uses shoulder pitch, shoulder roll, arm roll, and elbow, plus an 18 cm hand. Copying joint angles across the body would roll the far shoulder the wrong way. Following in Cartesian space keeps the hands on the same shape in the world, with a gap between them.

## Why this is a good one to hack on

[Poppy](https://www.poppy-project.org/) is a 3D-printed, open humanoid aimed at schools and labs. A lot of its examples move one motor to a fixed angle. This repo is the next sentence: put a hand somewhere, and have the other hand come with it. The program is short enough to read in one sitting. The dummy robot is the same `PoppyTorso` object the Poppy stack uses for a real torso, with simulated motors in place of a serial port, so a change to the follow loop can be tested before anyone powers a servo.

## Hardware

| Piece | Role |
| --- | --- |
| Poppy Torso | The upper body. Thirteen Dynamixel motors, named in `poppy-torso`'s `poppy_torso.json`. |
| Dynamixel MX-28 | Torso (`abs_z`, `bust_y`, `bust_x`) and both arms (shoulder, arm roll, elbow). |
| Dynamixel AX-12 | Head yaw and pitch. The follow loop does not command the head. |
| USB-to-Dynamixel adapter | How a real torso reaches the computer. Poppy boards use a USB2AX. This script does not open a serial port. |
| CoppeliaSim, formerly V-REP | The simulator the 2019 script asked for. `--simulator vrep` still connects when CoppeliaSim is listening on `127.0.0.1:19997`. |
| Camera | The torso config lists an OpenCV camera. This program never opens it. |

There is no Arduino in this program. The figure above is pypot's dummy controller driving the URDF that ships inside the `poppy-torso` package.

## Install

Checked on Python 3.12, from a clean virtualenv. pypot's own docs still list 3.6–3.9.

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

`pypot` pulls in ikpy, SciPy, and OpenCV, so the environment is larger than this repository.

### Quick start

Three follow steps, then exit:

```bash
python robo.py --steps 3 --move-duration 0.4 --follow-duration 0.2 --delay 0
```

That prints `Completed 3 follow steps.`

Regenerate the figure:

```bash
python robo.py --demo
```

Run the tests:

```bash
python -m unittest discover -s tests
```

Twelve tests. One of them asks CoppeliaSim for a connection and expects the failure, so the run spends a few seconds there.

Leave `--steps` off and the loop runs until Ctrl-C, which is what the original script did. The opening move then lasts 5.5 seconds, each follow lasts 0.5 seconds, and the pause between steps is 1 second.

With CoppeliaSim open, and its connection popup closed:

```bash
python robo.py --simulator vrep --steps 3
```

## What changed so it runs

The 2019 notebook stored `OSError: Connection to V-REP failed!`. `--simulator vrep` still ends that way when CoppeliaSim is closed. The default is now the dummy torso, which is what the commands above run.

Three compatibility fixes sit in front of current pypot, in `arm_follow.py`:

- The 2019 calls were `chain.end_effector` and `goto(position, duration)`. pypot 5 names the tip `position` and takes an orientation argument before the duration. Both shapes are accepted.
- ikpy 3.0.1 (the version pypot 5.0.2 installs) still uses `numpy.float`. NumPy 1.24 removed that alias, which made every inverse-kinematics call crash. The alias is restored before the solver runs.
- pypot 5 stops the solver after three iterations unless asked for a full solve. Three iterations missed the 15 cm shift by about 10 cm on the dummy torso. The follow loop requests the full solve.

`make_robot("dummy")` also waits until the startup pose has actually been reached. Poppy writes `goal_position = 0` to correct a bad initial orientation, and the dummy controller arrives there a fraction of a second later. Reading the chain during that move returns a half-posed arm.

## Project structure

```
robo.py            command line
arm_follow.py      follow loop, compliance flags, dummy and V-REP setup
demo_plot.py       circle recording and the figure
tests/             unittest discovery
assets/            follow-demo.gif and follow-demo.png
requirements.txt
ROADMAP.md
CONTRIBUTING.md
```

`_config.yml` selects the original GitHub Pages theme. The script does not read it.

## Roadmap

Scoped tasks are in [ROADMAP.md](ROADMAP.md). The two smallest ones are already visible in the source: the 2019 comments disagree with the compliance flags they sit above, and startup still calls `goto_position(100, 200)` on every motor, including joints whose limits do not include 100°.

## Contributing

[CONTRIBUTING.md](CONTRIBUTING.md) has the setup and the test command. The dummy torso is enough to check a change. A pull request that touches `follow_hand` should keep the tracking test green.

## License

[MIT](LICENSE) for this repository. Copyright 2019–2026 [Nana Aba Turkson](https://www.linkedin.com/in/nana-aba-turkson/).

`pypot` and `poppy-torso`, which this program imports, are GPL-3.
