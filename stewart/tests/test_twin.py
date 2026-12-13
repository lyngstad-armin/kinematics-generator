import numpy as np
import pytest
from stewart.geometry import Geometry, rotation
from stewart.twin import Twin, apply, cad_frame, rigid, smallest_rotation, build_twin, transform_of, leg_states

# Joint centres in the CAD (Inventor, y up), from the ball sockets in ExportAssembly.stp.
# Housing k holds base joint k, rod k holds top joint k, in the CAD's own instance order.
CAD_BASE_JOINTS = [[118.963, 16.25, 106.049], [118.963, 16.25, -106.049], [32.36, 16.25, -156.049],
                   [-151.322, 16.25, -50.0], [-151.322, 16.25, 50.0], [32.36, 16.25, 156.049]]
CAD_TOP_JOINTS = [[101.322, 182.25, 30.0], [101.322, 182.25, -30.0], [-24.68, 182.25, -102.748],
                  [-76.642, 182.25, -72.748], [-76.642, 182.25, 72.748], [-24.68, 182.25, 102.748]]
FRAME = cad_frame(turn_deg=30.0, base_height=16.25)
LEG_OF_INSTANCE = [5, 0, 1, 2, 3, 4]     # CAD instance k is controller leg LEG_OF_INSTANCE[k]


def in_leg_order(cad_points):
    points = np.zeros((6, 3))
    for instance, leg in enumerate(LEG_OF_INSTANCE):
        points[leg] = apply(FRAME, np.array(cad_points[instance]))
    return points


def make_twin():
    return Twin(in_leg_order(CAD_BASE_JOINTS), in_leg_order(CAD_TOP_JOINTS), FRAME)


def test_the_cad_frame_puts_the_joints_where_the_geometry_has_them():
    geometry = Geometry()
    assert np.allclose(in_leg_order(CAD_BASE_JOINTS), geometry.base, atol=3.0)
    assert np.allclose(in_leg_order(CAD_TOP_JOINTS), geometry.top_joints(np.zeros(6)), atol=3.0)


def test_smallest_rotation_turns_one_direction_into_the_other():
    u, v = np.array([0.2, -0.3, 1.0]), np.array([0.5, 0.4, 0.9])
    R = smallest_rotation(u, v)
    assert np.allclose(R @ R.T, np.eye(3))
    assert np.isclose(np.linalg.det(R), 1.0)
    assert np.allclose(R @ (u / np.linalg.norm(u)), v / np.linalg.norm(v))
    assert np.allclose(R @ np.cross(u, v), np.cross(u, v))       # the axis stays put


def test_at_home_nothing_moves():
    twin = make_twin()
    drawn = twin.transforms(np.zeros(6))
    for transform in [drawn["top"], *drawn["housings"], *drawn["rods"]]:
        assert np.allclose(transform, FRAME)


def test_the_top_moves_with_the_pose():
    twin = make_twin()
    pose = np.array([5.0, -3.0, 12.0, 0.05, -0.02, 0.1])
    drawn = twin.transforms(pose)
    R = rotation(*pose[3:6])
    for cad_point in CAD_TOP_JOINTS:
        home = apply(FRAME, np.array(cad_point))
        expected = R @ (home - twin.centre) + twin.centre + pose[:3]
        assert np.allclose(apply(drawn["top"], np.array(cad_point)), expected)


def test_each_leg_stays_on_its_base_joint_and_reaches_the_top():
    twin = make_twin()
    pose = np.array([-8.0, 6.0, 20.0, -0.04, 0.06, -0.08])
    drawn = twin.transforms(pose)
    for instance, leg in enumerate(LEG_OF_INSTANCE):
        base, top = np.array(CAD_BASE_JOINTS[instance]), np.array(CAD_TOP_JOINTS[instance])
        moved_top = apply(drawn["top"], top)
        assert np.allclose(apply(drawn["housings"][leg], base), apply(FRAME, base))
        assert np.allclose(apply(drawn["rods"][leg], top), moved_top)


def test_the_rod_slides_out_along_the_leg():
    twin = make_twin()
    pose = np.array([0, 0, 15.0, 0, 0, 0])
    drawn = twin.transforms(pose)
    for leg in range(6):
        housing, rod = drawn["housings"][leg], drawn["rods"][leg]
        assert np.allclose(rod[:3, :3], housing[:3, :3])             # the same turn...
        slide = rod[:3, 3] - housing[:3, 3]
        new_leg = apply(twin.top_motion(pose), twin.top_joints[leg]) - twin.base_joints[leg]
        assert np.allclose(np.cross(slide, new_leg), 0, atol=1e-9)   # ...then a slide along the leg
        assert np.dot(slide, new_leg) > 0                            # outwards, as the leg got longer


def test_rigid_moves_points():
    transform = rigid(rotation(0, 0, np.pi / 2), [1.0, 2.0, 3.0])
    assert np.allclose(apply(transform, np.array([1.0, 0, 0])), [1.0, 3.0, 3.0])

# Every sphere of every body in ExportAssembly.stp, in the CAD's body order:
# base, top, then rod 1, housing 1, rod 2, housing 2 and so on.
def leg_spheres(centre):
    return [centre, centre]                  # a rod end has two spheres around one centre


CAD_SPHERES = ([CAD_BASE_JOINTS, CAD_TOP_JOINTS]
               + [spheres for instance in range(6)
                  for spheres in (leg_spheres(CAD_TOP_JOINTS[instance]), leg_spheres(CAD_BASE_JOINTS[instance]))])


def test_the_bodies_are_found_from_their_spheres():
    twin, roles = build_twin(CAD_SPHERES, Geometry(), turn_deg=30.0)
    assert roles[0] == ("base",) and roles[1] == ("top",)
    for instance, leg in enumerate(LEG_OF_INSTANCE):
        assert roles[2 + 2 * instance] == ("rod", leg)
        assert roles[3 + 2 * instance] == ("housing", leg)
    assert np.allclose(twin.frame, FRAME)
    assert np.allclose(twin.base_joints, in_leg_order(CAD_BASE_JOINTS))
    assert np.allclose(twin.top_joints, in_leg_order(CAD_TOP_JOINTS))


def test_bodies_without_spheres_are_left_alone():
    twin, roles = build_twin(CAD_SPHERES + [[]], Geometry(), turn_deg=30.0)
    assert 14 not in roles


def test_a_cad_that_does_not_match_the_geometry_is_refused():
    with pytest.raises(ValueError, match="near leg"):
        build_twin(CAD_SPHERES, Geometry(), turn_deg=0.0)

def test_every_body_gets_its_own_transform():
    twin, roles = build_twin(CAD_SPHERES, Geometry(), turn_deg=30.0)
    drawn = twin.transforms(np.array([3.0, 0, 10.0, 0, 0.05, 0]))
    assert transform_of(drawn, ("base",)) is drawn["base"]
    assert transform_of(drawn, ("top",)) is drawn["top"]
    assert transform_of(drawn, ("housing", 2)) is drawn["housings"][2]
    assert transform_of(drawn, ("rod", 5)) is drawn["rods"][5]

def test_legs_are_ok_at_home():
    assert leg_states(Geometry(), np.zeros(6)) == ["ok"] * 6


def test_a_leg_near_full_extension_is_a_warning():
    assert leg_states(Geometry(), [0, 0, 63.0, 0, 0, 0]) == ["near"] * 6


def test_a_leg_past_its_stroke_is_marked_at_either_end():
    assert leg_states(Geometry(), [0, 0, 70.0, 0, 0, 0]) == ["past"] * 6
    states = leg_states(Geometry(), [0, 0, 0, 0.05, 0, 0])     # tilting at home
    assert states.count("past") == 2 and "near" not in states