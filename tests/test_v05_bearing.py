import cadquery as cq
import pytest

from monkey_carousel.v05_bearing import (BALL,WASHER, BUSH_BORE_OPTIONS, SEAT_OPTIONS,
                                       carrier,export,printed_bushes,radial_gauge,
                                       seat_gauge,verify)


def test_same_six_lower_envelopes_and_both_thrust_options():
    c=verify()['configurations']
    assert c[WASHER.label]['collar_top_z_mm']==pytest.approx(-21.5)
    assert c[BALL.label]['collar_top_z_mm']==pytest.approx(-18.5)
    assert c[BALL.label]['gap_below_lower_hub_mm']==pytest.approx(6.1)
    assert all(x['all_six_envelopes_match'] for x in c.values())
    assert all(x['collar_wall_radial_lower_mm']>=1 for x in c.values())
    assert c[BALL.label]['sleeve_below_thrust_plane_mm']==pytest.approx(.2)


def test_carrier_shoulder_pushout_and_driver_clearance():
    part=carrier().val()
    assert part.isValid() and len(part.Solids())==1
    b=part.BoundingBox()
    assert (b.xlen,b.ylen,b.zlen)==pytest.approx((24,24,23))
    # Shoulder area exists immediately below the thrust component, not
    # above it. The guide drops onto a separate lower shoulder.
    for xyz,expected in [((5,0,-32.1),True), ((5,0,-31.9),False),
                         ((3.8,0,-38.3),True),((3.8,0,-38.1),False),
                         ((3.2,0,-41),False),((11,5.51,-25),False),
                         ((11,5.51,-29.2),True)]:
        assert part.isInside(cq.Vector(*xyz)) is expected


def test_fit_gauges_and_bushes_have_exact_cad_dimensions():
    for x,d,s,b in zip((-21,-7,7,21),BUSH_BORE_OPTIONS,SEAT_OPTIONS,printed_bushes()):
        assert not radial_gauge().val().isInside(cq.Vector(x+d/2-.01,0,3))
        assert radial_gauge().val().isInside(cq.Vector(x+d/2+.01,0,3))
        assert not seat_gauge().val().isInside(cq.Vector(x+s/2-.01,0,6))
        assert seat_gauge().val().isInside(cq.Vector(x+s/2+.01,0,6))
        assert not b.val().isInside(cq.Vector(x+d/2-.01,0,3))
        assert b.val().isInside(cq.Vector(x+d/2+.01,0,3))


def test_roundtrip_step_coupons(tmp_path):
    export(tmp_path)
    files=sorted(tmp_path.glob('*.step'))
    assert len(files)==4
    for path in files:
        shape=cq.importers.importStep(str(path)).val()
        assert shape.isValid()
        assert len(shape.Solids())==(4 if 'printed_bush_set' in path.name else 1)
