"""
apps/MicroDuck/tests/test_v024_upstream_sync.py

Deterministic unit tests for `pollen-robotics/microduck` v0.24.2 upstream contracts:
1. Model API v3 mouth-driven policy family (`obs[1,65] -> actions[1,15]`, commit 2f83597).
2. Mixed policy shape refusal `(65, 14)` and `(61, 15)`.
3. Battery-compensated `~6 V` Goal PWM (`goal_pwm_for`, commit e45f417) & XL330 bus cap.
"""

import math
import sys
from pathlib import Path
import pytest

SRC_DIR = Path(__file__).resolve().parent.parent / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from kinematics_obs import (
    BodyPoseCommand,
    Command,
    build_observation_mouth,
    classify_policy_family,
)
from models import (
    DEFAULT_POSITION,
    GOAL_PWM_MAX,
    MOUTH_CLOSED_RAD,
    MOUTH_INDEX,
    MOUTH_OPEN_RAD,
    NUM_JOINTS,
    OBS_LEN_MOUTH,
    goal_pwm_for,
    mouth_command,
)
from prehardware_subsystems import Xl330BusSimulator


def test_policy_family_shape_classification_and_mixed_refusal() -> None:
    assert classify_policy_family(61, 14) == "legacy"
    assert classify_policy_family(65, 15) == "mouth"
    with pytest.raises(ValueError):
        classify_policy_family(65, 14)
    with pytest.raises(ValueError):
        classify_policy_family(61, 15)
    with pytest.raises(ValueError):
        classify_policy_family(51, 14)


def test_model_api_v3_65d_mouth_observation_layout() -> None:
    positions = list(DEFAULT_POSITION)
    positions[MOUTH_INDEX] = 0.25  # +0.25 rad from home (0.0)
    velocities = [0.01 * i for i in range(NUM_JOINTS)]
    prev_act = [0.02 * i for i in range(NUM_JOINTS)]
    cmd = Command(
        twist=(0.3, -0.1, 0.2),
        head=(0.1, 0.2, 0.3, 0.4),
        body=BodyPoseCommand(z=0.05, roll=0.06, pitch=0.07),
    )

    obs65 = build_observation_mouth(
        gyro=(0.1, 0.2, 0.3),
        gravity=(0.0, 0.0, -1.0),
        positions15=positions,
        velocities15=velocities,
        previous_action15=prev_act,
        command=cmd,
        mouth_cmd_rad=0.40,
    )
    assert len(obs65) == OBS_LEN_MOUTH == 65
    # Mouth joint is included at 6 + 9 = 15, velocity at 21 + 9 = 30, prev_act at 36 + 9 = 45
    assert math.isclose(obs65[15], 0.25, abs_tol=1e-9)
    assert math.isclose(obs65[30], 0.09, abs_tol=1e-9)
    assert math.isclose(obs65[45], 0.18, abs_tol=1e-9)
    # Command block starts at 51
    assert obs65[51:54] == [0.3, -0.1, 0.2]
    assert obs65[54:58] == [0.1, 0.2, 0.3, 0.4]
    assert obs65[58:60] == [0.0, 0.0]
    assert obs65[60:63] == [0.05, 0.06, 0.07]
    assert obs65[63] == 0.0
    # Mouth command at index 64
    assert math.isclose(obs65[64], 0.40, abs_tol=1e-9)

    # mouth_command: None -> 0.0 (home), out-of-range clamped to [-5 deg, +30 deg]
    assert mouth_command(None) == 0.0
    assert math.isclose(mouth_command(-1.5), MOUTH_CLOSED_RAD, abs_tol=1e-9)
    assert math.isclose(mouth_command(2.0), MOUTH_OPEN_RAD, abs_tol=1e-9)


def test_battery_compensated_6v_goal_pwm_and_bus_cap() -> None:
    # At 8.2 V full 2S pack: 885 * 6 / 8.2 = 647.56 -> 648 (~73%)
    assert goal_pwm_for(8.2) == 648
    # At 6.2 V low pack: 885 * 6 / 6.2 = 856.45 -> 856 (~97%)
    assert goal_pwm_for(6.2) == 856
    # At <= 6.0 V or non-finite: full 885
    assert goal_pwm_for(6.0) == GOAL_PWM_MAX
    assert goal_pwm_for(5.5) == GOAL_PWM_MAX
    assert goal_pwm_for(float("nan")) == GOAL_PWM_MAX

    bus = Xl330BusSimulator()
    bus.battery_voltage_based_pwm_limit = True
    bus.bus_volts = 8.2
    # Large target error would saturate to 885 without compensation, must clamp to 648
    targets = [p + 2.5 for p in DEFAULT_POSITION]
    snap = bus.step_bus(targets, list(DEFAULT_POSITION), [0.0] * NUM_JOINTS)
    assert snap["goal_pwm_limit"] == 648
    assert max(abs(p) for p in snap["pwm_counts"]) <= 648
