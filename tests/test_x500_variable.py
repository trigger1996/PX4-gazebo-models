import math
import sys
from pathlib import Path
from xml.etree import ElementTree


GZ_DIR = Path(__file__).resolve().parents[1]
BASE_MODEL = GZ_DIR / "models" / "x500_variable_base" / "model.sdf"
VEHICLE_MODEL = GZ_DIR / "models" / "x500_variable" / "model.sdf"
AIRFRAME = GZ_DIR.parents[2] / "ROMFS" / "px4fmu_common" / "init.d-posix" / "airframes" / "4012_gz_x500_variable"
SCRIPTS_DIR = GZ_DIR / "scripts"

sys.path.insert(0, str(SCRIPTS_DIR))

from set_x500_variable_arm_length import (
    BASE_COORDINATE_M,
    MAX_EXTENSION_M,
    MIN_EXTENSION_M,
    px4_control_allocation_positions,
    rotor_positions,
)


def parse_model(path):
    return ElementTree.parse(path).getroot().find("model")


def links_by_name(model):
    return {link.attrib["name"]: link for link in model.findall("link")}


def joints_by_name(model):
    return {joint.attrib["name"]: joint for joint in model.findall("joint")}


def link_xy(link):
    x, y, *_ = map(float, link.findtext("pose").split())
    return x, y


def test_motor_mass_and_thrust_points_follow_sliding_arms():
    base_model = parse_model(BASE_MODEL)
    links = links_by_name(base_model)
    joints = joints_by_name(base_model)
    base_link = links["base_link"]

    assert not base_link.findall("./visual[@name='5010_motor_base_0']")
    assert not any(
        visual.attrib["name"].startswith("ring_rotor_body_part")
        for visual in base_link.findall("visual")
    )
    assert not any(
        collision.attrib["name"].startswith("ring_rotor_body_part")
        for collision in base_link.findall("collision")
    )

    for index in range(4):
        arm_name = f"arm_{index}"
        rotor_name = f"rotor_{index}"
        arm_link = links[arm_name]
        rotor_link = links[rotor_name]

        assert float(arm_link.findtext("./inertial/mass")) == 0.105
        assert arm_link.find(f"./visual[@name='5010_motor_base_{index}']") is not None
        assert not any(
            visual.attrib["name"].startswith("ring_rotor_body_part")
            for visual in arm_link.findall("visual")
        )
        assert not any(
            collision.attrib["name"].startswith("ring_rotor_body_part")
            for collision in arm_link.findall("collision")
        )

        arm_joint = joints[f"{arm_name}_joint"]
        assert arm_joint.findtext("parent") == "base_link"
        assert arm_joint.findtext("child") == arm_name
        assert arm_joint.attrib["type"] == "prismatic"
        assert float(arm_joint.findtext("./axis/limit/lower")) == MIN_EXTENSION_M
        assert float(arm_joint.findtext("./axis/limit/upper")) == MAX_EXTENSION_M

        assert rotor_link.find("pose").attrib["relative_to"] == arm_name
        rotor_joint = joints[f"{rotor_name}_joint"]
        assert rotor_joint.findtext("parent") == arm_name
        assert rotor_joint.findtext("child") == rotor_name

    vehicle_model = parse_model(VEHICLE_MODEL)
    plugins = vehicle_model.findall(
        "./plugin[@filename='gz-sim-multicopter-motor-model-system']"
    )
    assert len(plugins) == 4

    for index, plugin in enumerate(plugins):
        assert plugin.findtext("linkName") == f"rotor_{index}"
        assert plugin.findtext("jointName") == f"rotor_{index}_joint"


def test_moving_motor_mass_increases_vehicle_inertia_when_arms_extend():
    base_model = parse_model(BASE_MODEL)
    links = links_by_name(base_model)
    joints = joints_by_name(base_model)

    def moving_mass_yaw_inertia(extension):
        inertia = 0.0

        for index in range(4):
            arm_link = links[f"arm_{index}"]
            rotor_link = links[f"rotor_{index}"]
            x, y, *_ = map(float, arm_link.findtext("pose").split())
            axis_x, axis_y, *_ = map(
                float, joints[f"arm_{index}_joint"].findtext("./axis/xyz").split()
            )
            radius = math.hypot(x + extension * axis_x, y + extension * axis_y)
            arm_mass = float(arm_link.findtext("./inertial/mass"))
            rotor_mass = float(rotor_link.findtext("./inertial/mass"))
            inertia += (arm_mass + rotor_mass) * radius ** 2

        return inertia

    assert moving_mass_yaw_inertia(MAX_EXTENSION_M) > moving_mass_yaw_inertia(0.0)


def test_thrust_links_move_with_rotors_and_lift_coefficient_is_constant():
    base_model = parse_model(BASE_MODEL)
    links = links_by_name(base_model)
    vehicle_model = parse_model(VEHICLE_MODEL)
    plugins = vehicle_model.findall(
        "./plugin[@filename='gz-sim-multicopter-motor-model-system']"
    )

    for index, plugin in enumerate(plugins):
        rotor_name = f"rotor_{index}"
        rotor_link = links[rotor_name]

        assert plugin.findtext("linkName") == rotor_name
        assert rotor_link.find("pose").attrib["relative_to"] == f"arm_{index}"
        assert float(plugin.findtext("motorConstant")) == 1.15e-05


def test_px4_rotor_geometry_matches_gazebo_rotor_order():
    base_model = parse_model(BASE_MODEL)
    links = links_by_name(base_model)
    joints = joints_by_name(base_model)

    helper_positions = rotor_positions(0.0)

    for index, (helper_x, helper_y) in enumerate(helper_positions):
        arm_link = links[f"arm_{index}"]
        arm_joint = joints[f"arm_{index}_joint"]
        arm_x, arm_y = link_xy(arm_link)
        axis_x, axis_y, *_ = map(
            float, arm_joint.findtext("./axis/xyz").split()
        )

        assert math.isclose(helper_x, arm_x, abs_tol=1e-6)
        assert math.isclose(helper_y, arm_y, abs_tol=1e-6)

        extended_x, extended_y = rotor_positions(0.10)[index]
        assert math.isclose(
            extended_x,
            arm_x + 0.10 * axis_x,
            abs_tol=1e-6,
        )
        assert math.isclose(
            extended_y,
            arm_y + 0.10 * axis_y,
            abs_tol=1e-6,
        )


def test_airframe_initial_rotor_geometry_matches_px4_control_allocation_order():
    text = AIRFRAME.read_text()
    expected = px4_control_allocation_positions(0.0)

    for index, (expected_x, expected_y) in enumerate(expected):
        assert f"param set CA_ROTOR{index}_PX {expected_x: .3f}" in text
        assert f"param set CA_ROTOR{index}_PY {expected_y: .3f}" in text


def test_px4_control_allocation_inverts_gazebo_lateral_axis():
    gazebo_positions = rotor_positions(0.10)
    ca_positions = px4_control_allocation_positions(0.10)

    for (gazebo_x, gazebo_y), (ca_x, ca_y) in zip(gazebo_positions, ca_positions):
        assert math.isclose(ca_x, gazebo_x, abs_tol=1e-6)
        assert math.isclose(ca_y, -gazebo_y, abs_tol=1e-6)


def test_initial_arm_extension_matches_reference_wheelbase():
    x, y = rotor_positions(0.0)[0]
    diagonal_m = 2.0 * math.hypot(x, y)

    assert math.isclose(diagonal_m, 0.6105, abs_tol=1e-6)


def test_minimum_arm_extension_matches_initial_reference_wheelbase():
    x, y = rotor_positions(MIN_EXTENSION_M)[0]
    diagonal_m = 2.0 * math.hypot(x, y)

    assert math.isclose(diagonal_m, 0.6105, abs_tol=1e-6)


def test_ring_rotor_body_part_pose_table_is_fixed():
    base_model = parse_model(BASE_MODEL)
    links = links_by_name(base_model)
    joints = joints_by_name(base_model)
    expected_poses = {
        0: (
            "arm_0_joint",
            "0.234995655 -0.052408235 0.020 1.57079632679 0 3.14159265359",
        ),
        1: (
            "arm_2_joint",
            "0.052408235 0.234995655 0.020 1.57079632679 0 -1.57079632679",
        ),
        2: (
            "arm_1_joint",
            "-0.234995655 0.052408235 0.020 1.57079632679 0 0",
        ),
        3: (
            "arm_3_joint",
            "-0.052408235 -0.234995655 0.020 1.57079632679 0 1.57079632679",
        ),
    }

    for index, (matching_arm_joint_name, expected_pose) in expected_poses.items():
        link_name = f"ring_rotor_body_part_{index}"
        body_link = links[link_name]
        visual_name = f"ring_rotor_body_part_{index}_visual"
        collision_name = visual_name.replace("_visual", "_collision")
        visual = body_link.find(f"./visual[@name='{visual_name}']")
        collision = body_link.find(f"./collision[@name='{collision_name}']")
        body_joint = joints[f"{link_name}_joint"]
        matching_arm_joint = joints[matching_arm_joint_name]

        assert " ".join(body_link.findtext("pose").split()) == expected_pose
        assert visual is not None
        assert collision is not None
        assert " ".join(visual.findtext("pose").split()) == "0 0 0 0 0 0"
        assert " ".join(collision.findtext("pose").split()) == "0 0 0 0 0 0"
        assert body_joint.findtext("parent") == "base_link"
        assert body_joint.findtext("child") == link_name
        assert body_joint.attrib["type"] == "prismatic"
        assert body_joint.findtext("./axis/xyz") == matching_arm_joint.findtext("./axis/xyz")
        assert float(body_joint.findtext("./axis/limit/lower")) == MIN_EXTENSION_M
        assert float(body_joint.findtext("./axis/limit/upper")) == MAX_EXTENSION_M
