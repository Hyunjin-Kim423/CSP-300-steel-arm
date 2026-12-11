import math

from target_logic import PAN_FRONT_RAW, TAUGHT_DIST_M, TAUGHT_PAN_RAW, check_target, parse_grab


# a point in base_link at the taught pan and distance
def taught_point(extra=0.0, more_deg=0.0):
    angle = (TAUGHT_PAN_RAW - PAN_FRONT_RAW) / -1 * 2 * math.pi / 4096 + math.radians(more_deg)
    dist = TAUGHT_DIST_M + extra
    return (-dist * math.cos(angle), -dist * math.sin(angle), 0.1)


def test_parse_grab():
    assert parse_grab('{"action":"grab","kind":"grab","object":"bottle"}') == "bottle"
    assert parse_grab('{"action":"wave","kind":"motion","object":"cup"}') is None
    assert parse_grab("not json") is None
    assert parse_grab("[1]") is None


def test_taught_place_is_ok():
    ok, text = check_target("bottle", taught_point(), 0.1)
    assert ok, text
    assert "+0 ticks" in text or "-0 ticks" in text


def test_rejects():
    assert not check_target("cup", taught_point(), 0.1)[0]
    assert not check_target("bottle", None, None)[0]
    assert not check_target("bottle", taught_point(), 5.0)[0]
    assert not check_target("bottle", taught_point(extra=0.1), 0.1)[0]
    assert not check_target("bottle", taught_point(extra=-0.1), 0.1)[0]
    assert not check_target("bottle", taught_point(more_deg=40), 0.1)[0]
    assert not check_target("bottle", (float("nan"), 0.0, 0.0), 0.1)[0]
