"""The Gazebo model and drive settings must match the robot's URDF."""
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

SRC = Path(__file__).resolve().parents[2]
URDF = ET.parse(SRC / "daro_description/urdf/daro_min.urdf").getroot()
SDF = ET.parse(SRC / "daro_description/urdf/daro.sdf").getroot().find("model")
MEASURED_WIDTH = 0.25  # m, widest part of the real car, measured January 2027


def urdf_origin(joint):
    origin = URDF.find(f"joint[@name='{joint}']/origin")
    return [float(x) for x in origin.get("xyz").split()]


def sdf_position(link):
    return [float(x) for x in SDF.find(f"link[@name='{link}']/pose").text.split()][:3]


@pytest.mark.parametrize("joint,link", [
    ("left_wheel_joint", "left_wheel"), ("right_wheel_joint", "right_wheel"),
    ("caster_joint", "caster_wheel")])
def test_wheel_positions(joint, link):
    assert sdf_position(link) == pytest.approx(urdf_origin(joint))


def test_lidar_position_on_the_floor_plan():
    assert sdf_position("laser")[:2] == pytest.approx(urdf_origin("laser_joint")[:2])


def test_lidar_faces_backwards_in_both():
    urdf = URDF.find("joint[@name='laser_joint']/origin").get("rpy").split()
    sdf = SDF.find("link[@name='laser']/pose").text.split()[3:]
    assert [float(x) for x in urdf] == pytest.approx([0, 0, 3.14159265])
    assert [float(x) for x in sdf] == pytest.approx([0, 0, 3.14159265])


@pytest.mark.parametrize("part", ["visual", "collision"])
def test_sizes(part):
    wheel = URDF.find(f"link[@name='left_wheel']/{part}/geometry/cylinder")
    for side in ("left", "right"):
        cylinder = SDF.find(f"link[@name='{side}_wheel']/{part}/geometry/cylinder")
        assert float(cylinder.find("radius").text) == float(wheel.get("radius"))
        assert float(cylinder.find("length").text) == float(wheel.get("length"))
    box = URDF.find(f"link[@name='base_link']/{part}/geometry/box").get("size")
    assert SDF.find(f"link[@name='base_link']/{part}/geometry/box/size").text == box


def test_drive_and_odometry_settings():
    x, y, z = urdf_origin("left_wheel_joint")
    config = SRC / "daro_bringup/config"
    for name, node in (("wheel_odom", "wheel_odom_node"),
                       ("twist_to_drv", "twist_to_drv")):
        params = yaml.safe_load(
            (config / f"{name}.yaml").read_text())[node]["ros__parameters"]
        assert params["wheel_radius_m"] == pytest.approx(z)
        assert params["wheel_separation_m"] == pytest.approx(2 * y, abs=2e-4)


def test_car_turns_around_base_link():
    """Wheel odometry and Nav2 both assume base_link is midway between the wheels."""
    left, right = urdf_origin("left_wheel_joint"), urdf_origin("right_wheel_joint")
    assert (left[0], right[0]) == (0, 0)
    assert left[1] == -right[1]


def test_chassis_is_in_the_same_place():
    for part in ("visual", "collision"):
        urdf = URDF.find(f"link[@name='base_link']/{part}/origin").get("xyz").split()
        sdf = SDF.find(f"link[@name='base_link']/{part}/pose").text.split()
        assert [float(v) for v in sdf[:2]] == pytest.approx([float(v) for v in urdf[:2]])


@pytest.mark.parametrize("costmap", ["local_costmap", "global_costmap"])
def test_nav2_outline_covers_the_car(costmap):
    """The outline Nav2 keeps clear of obstacles must reach every edge of the car."""
    params = yaml.safe_load((SRC / "daro_nav/config/nav2_params.yaml").read_text())
    outline = yaml.safe_load(params[costmap][costmap]["ros__parameters"]["footprint"])
    xs, ys = [p[0] for p in outline], [p[1] for p in outline]
    body = URDF.find("link[@name='base_link']/collision")
    middle = float(body.find("origin").get("xyz").split()[0])
    length = float(body.find("geometry/box").get("size").split()[0])
    wheel = float(URDF.find("link[@name='left_wheel']/collision/geometry/cylinder").get("radius"))
    assert max(xs) >= middle + length / 2
    assert min(xs) <= min(middle - length / 2, urdf_origin("left_wheel_joint")[0] - wheel)
    assert max(ys) - min(ys) >= MEASURED_WIDTH
