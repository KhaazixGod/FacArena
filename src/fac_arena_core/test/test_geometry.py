import math

from fac_arena_core import geometry as geo


def test_overlap_and_separation():
    a = geo.transform(geo.rect(1.0, 1.0), 0.0, 0.0, 0.0)
    assert geo.overlap(a, geo.transform(geo.rect(1.0, 1.0), 0.9, 0.0, 0.0))
    assert not geo.overlap(a, geo.transform(geo.rect(1.0, 1.0), 1.1, 0.0, 0.0))
    # rotated 45 deg: the corner reaches 0.707 m, so a box 1.15 m away is clear only when not rotated
    assert geo.overlap(a, geo.transform(geo.rect(1.0, 1.0), 1.15, 0.0, math.pi / 4))


def test_inside_rect_and_point_in_polygon():
    poly = geo.transform(geo.rect(0.96, 0.79), 0.4, 3.0, 0.0)  # x from -0.08: through the wall
    assert not geo.inside_rect(poly, 0, 0, 30, 20)
    assert geo.inside_rect(geo.transform(geo.rect(0.96, 0.79), 3.0, 3.0, 0.3), 0, 0, 30, 20)
    square = [(0, 0), (2, 0), (2, 2), (0, 2)]
    assert geo.point_in_polygon((1, 1), square) and not geo.point_in_polygon((3, 1), square)


def test_yaw_of():
    assert geo.yaw_of({"yaw_deg": 90}) == math.pi / 2
    assert geo.yaw_of({"yaw": 0.5}) == 0.5
    assert geo.yaw_of({}) == 0.0
