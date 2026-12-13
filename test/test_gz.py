import math

from robotica_inteligente.utils.gz import parse_model_pose, parse_world_name

GZ_MODEL = """
Requesting state for world [escenario3]...

Model: [9]
  - Name: turtlebot4
  - Parent: escenario3 [1]
  - Pose [ XYZ (m) ] [ RPY (rad) ]:
    [1.199000 5.359000 0.003000]
    [0.000000 -0.001000 1.570796]
"""


def test_parse_model_pose():
    x, y, z, yaw = parse_model_pose(GZ_MODEL)
    assert (x, y, z) == (1.199, 5.359, 0.003)
    assert math.isclose(yaw, math.pi / 2, abs_tol=1e-5)


def test_parse_model_pose_error():
    assert parse_model_pose('') is None
    assert parse_model_pose('Model: [9]\n - Pose [ XYZ (m) ] [ RPY (rad) ]:') is None


def test_parse_world_name():
    assert parse_world_name('data: "escenario3"\n') == 'escenario3'
    assert parse_world_name('') is None
