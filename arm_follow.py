"""Right-hand-follows-left for a Poppy Torso.

The 2019 script talked to ``pypot``'s V-REP backend and to an older
inverse-kinematics API (``chain.end_effector`` and
``chain.goto(position, duration)``). This module keeps that behavior and
also runs it on ``PoppyTorso(simulator='dummy')``, which needs no servos
and no CoppeliaSim.
"""

import inspect
import time

import numpy as np

# ikpy 3.0.1 (pinned by pypot 5) still passes dtype=np.float. NumPy removed
# that alias in 1.24, so inverse kinematics crashes on any current NumPy.
if not hasattr(np, "float"):
    np.float = float

# Published offset: the right hand is commanded 15 cm from the left along x.
DEFAULT_DELTA = np.array([-0.15, 0.0, 0.0])


def effector(chain):
    """Cartesian position of a chain tip, in meters.

    Older pypot exposed this as ``end_effector``. pypot 4+ renamed it
    ``position`` and kept the same frame.
    """
    if hasattr(chain, "end_effector"):
        return np.asarray(chain.end_effector, dtype=float)
    return np.asarray(chain.position, dtype=float)


def ik_goto(chain, position, duration, wait=True, accurate=True):
    """Move a chain tip to ``position``.

    pypot 5's signature is ``goto(position, orientation, duration, ...)``.
    The original script called ``goto(position, duration, wait=True)``.
    ``accurate=True`` asks ikpy for a full solve. pypot 5 otherwise stops
    after three iterations, which misses the 15 cm target by about 10 cm.
    """
    position = np.asarray(position, dtype=float)
    try:
        names = inspect.signature(chain.goto).parameters
    except (TypeError, ValueError):
        names = {}

    if "orientation" in names:
        kwargs = {"wait": wait}
        if "accurate" in names:
            kwargs["accurate"] = accurate
        return chain.goto(position, None, duration, **kwargs)
    return chain.goto(position, duration, wait=wait)


def follow_hand(poppy, delta, duration=0.5, wait=True, accurate=True):
    """Tell the right hand to follow the left hand.

    The right fingertip is sent to the left fingertip plus ``delta``.
    Returns the commanded right-hand position.
    """
    delta = np.asarray(delta, dtype=float)
    right_arm_position = effector(poppy.l_arm_chain) + delta
    ik_goto(poppy.r_arm_chain, right_arm_position, duration, wait=wait, accurate=accurate)
    return right_arm_position


def tracking_error(poppy, delta):
    """Distance, in meters, between the right hand and left hand + delta."""
    delta = np.asarray(delta, dtype=float)
    return float(np.linalg.norm(effector(poppy.r_arm_chain) - (effector(poppy.l_arm_chain) + delta)))


def chain_points(chain):
    """Joint positions of a chain, shape (n, 3), base first and tip last."""
    angles = chain.convert_to_ik_angles(chain.joints_position)
    frames = chain.forward_kinematics(angles, full_kinematics=True)
    return np.array([frame[:3, 3] for frame in frames], dtype=float)


def set_compliance(poppy):
    """Compliance flags from the 2019 script.

    The comments in that script disagree with the assignments (the left arm
    is described as compliant, and the torso as stiff). The values below are
    what the script actually wrote. See ROADMAP.md.
    """
    # Left arm is compliant, right arm is active
    for motor in poppy.l_arm:
        motor.compliant = False

    for motor in poppy.r_arm:
        motor.compliant = False

    # The torso itself must not be compliant
    for motor in poppy.torso:
        motor.compliant = True


def configure_robot(poppy):
    """Startup sequence from the 2019 script, then the compliance flags."""
    # Initialize the robot
    for motor in poppy.motors:
        motor.goto_position(100, 200)
    set_compliance(poppy)


def wait_until_still(robot, timeout=2.0, poll=0.02, repeats=3):
    """Block until dummy (or real) motors stop changing, or ``timeout``."""
    deadline = time.time() + timeout
    previous = None
    stable_reads = 0
    while time.time() < deadline:
        current = tuple(round(float(motor.present_position), 2) for motor in robot.motors)
        if current == previous:
            stable_reads += 1
            if stable_reads >= repeats:
                return True
        else:
            stable_reads = 0
            previous = current
        time.sleep(poll)
    return False


def make_robot(simulator="dummy"):
    """Create a Poppy Torso.

    ``dummy`` uses pypot's built-in simulated motors and the torso URDF.
    ``vrep`` connects to CoppeliaSim (formerly V-REP) on 127.0.0.1:19997,
    which is what the original script requested.
    """
    if simulator not in ("dummy", "vrep"):
        raise ValueError('simulator must be "dummy" or "vrep", not {!r}'.format(simulator))

    from pypot.creatures import PoppyTorso

    try:
        robot = PoppyTorso(simulator=simulator)
    except OSError as exc:
        if simulator == "vrep":
            raise OSError(
                "Connection to V-REP/CoppeliaSim failed. Open CoppeliaSim "
                "(remote API on 127.0.0.1:19997) and close its connection "
                "popup, or run with --simulator dummy."
            ) from exc
        raise

    # PoppyTorso.setup() writes goal_position 0 to fix a bad startup pose,
    # but the dummy controller reaches that pose a fraction of a second
    # later. Reading the chains before then returns a half-moved arm.
    if simulator == "dummy":
        wait_until_still(robot)
    return robot


def run(
    simulator="dummy",
    steps=None,
    delta=None,
    delay=1.0,
    move_duration=5.5,
    follow_duration=0.5,
    accurate=True,
):
    """Run the original follow loop.

    The left hand first moves by ``-delta`` (15 cm along +x by default).
    Each step then places the right hand at the left hand plus ``delta``.
    ``steps=None`` repeats until KeyboardInterrupt, as the 2019 script did.
    Returns the number of follow steps completed.
    """
    if delta is None:
        delta = DEFAULT_DELTA.copy()
    else:
        delta = np.asarray(delta, dtype=float)

    poppy = make_robot(simulator)
    completed = 0
    try:
        configure_robot(poppy)
        ik_goto(
            poppy.l_arm_chain,
            effector(poppy.l_arm_chain) - delta,
            move_duration,
            wait=True,
            accurate=accurate,
        )
        while steps is None or completed < steps:
            follow_hand(
                poppy,
                delta,
                duration=follow_duration,
                wait=True,
                accurate=accurate,
            )
            completed += 1
            if delay and (steps is None or completed < steps):
                time.sleep(delay)
    finally:
        poppy.close()
    return completed
