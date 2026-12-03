# Roadmap

The follow loop works on pypot's dummy motors. The items below are the next useful changes, smallest first.

## Good first issues

### 1. Make the compliance comments match the code

In `set_compliance` the 2019 comments say the left arm is compliant and the torso is not. The assignments do the opposite: both arms are stiff (`compliant = False`) and the torso is loose (`compliant = True`).

A person can lead the left hand only if that arm is compliant. Decide which behavior this project wants, update the comments, and add a test that locks the choice in.

**Done when:** `tests/test_arm_follow.py` asserts the compliance flags you picked, and the comments in `arm_follow.py` describe those flags.

### 2. Replace `goto_position(100, 200)`

`configure_robot` sends every motor toward 100° over 200 seconds. Several joints cannot get there. Head pitch is limited to 0–50°, and the left elbow to −140–0°. Setting an arm stiff afterwards also overwrites that goal with the current angle, so the command does not stick for the arms.

**Done when:** startup uses a named pose inside each motor's `angle_limit`, the dummy robot finishes that pose in under a second, and `test_run_stops_after_requested_steps` still passes.

### 3. Delete the `numpy.float` shim

`arm_follow.py` aliases `numpy.float` because ikpy 3.0.1 (required by pypot 5.0.2) still uses it. NumPy removed that alias in 1.24.

**Done when:** the dependency set no longer needs the alias, the alias is gone, and `test_original_shift_and_follow_land` passes on NumPy 2.

### 4. Say so when the hand cannot reach

`follow_hand` returns the commanded point and does not look at where the fingertip actually stopped. A target outside the workspace fails quietly.

**Done when:** a follow step whose fingertip is more than 1 cm from the command prints one line with the miss in millimeters, and a test with a 1 m offset covers that line.

### 5. Record a follow and replay it

pypot already knows how to store moves. This repo does not use that yet.

**Done when:** `python robo.py --steps 5 --record assets/follow.json` writes the joint angles and both fingertip positions, `python robo.py --replay assets/follow.json` plays them on the dummy torso, and the replayed fingertips stay within 1 cm of the file. No servos required.

## Later

- Launch the CoppeliaSim scene that ships inside `poppy-torso` (`vrep-scene/poppy_torso.ttt`) and document the popup that has to be closed. `--simulator vrep` already connects if CoppeliaSim is listening on `127.0.0.1:19997`.
- A checked procedure for a real torso on the bench: adapter, baud rate, which motor ids match `poppy_torso.json`.
- Lead the arm from the camera listed in that same config, instead of from the other hand.
- A Snap! block for `follow_hand`, since pypot already speaks Snap.
