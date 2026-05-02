"""
Hardware-free unit tests for the parts of robot_client and coordinate_navigation
that have no chassis dependency.
"""

import math
import sys
from pathlib import Path

# Make `src/` importable when running with plain `pytest` from the repo root.
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from moonknight.coordinate_navigation import euler_yaw_to_quaternion, Goal  # noqa: E402
from moonknight.robot_client import _PendingFragments  # noqa: E402


def test_yaw_to_quaternion_zero() -> None:
    q = euler_yaw_to_quaternion(0.0)
    assert q == {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}


def test_yaw_to_quaternion_quarter_turn() -> None:
    q = euler_yaw_to_quaternion(math.pi / 2)
    assert math.isclose(q["z"], math.sin(math.pi / 4))
    assert math.isclose(q["w"], math.cos(math.pi / 4))
    assert q["x"] == 0.0 and q["y"] == 0.0


def test_yaw_to_quaternion_unit_norm() -> None:
    for yaw in [-math.pi, -1.0, 0.0, 0.7, math.pi]:
        q = euler_yaw_to_quaternion(yaw)
        norm = sum(v * v for v in q.values())
        assert math.isclose(norm, 1.0, rel_tol=1e-9)


def test_goal_dataclass_defaults() -> None:
    g = Goal(1.0, 2.0)
    assert g.x == 1.0 and g.y == 2.0 and g.theta == 0.0


def test_fragment_reassembly_in_order() -> None:
    acc = _PendingFragments(total=3)
    assert acc.add(0, "abc") is None
    assert acc.add(1, "def") is None
    assert acc.add(2, "ghi") == "abcdefghi"


def test_fragment_reassembly_out_of_order() -> None:
    acc = _PendingFragments(total=3)
    assert acc.add(2, "ghi") is None
    assert acc.add(0, "abc") is None
    assert acc.add(1, "def") == "abcdefghi"
