
import pytest

from monkey_carousel.v05_shell import (FIT, DOME_ANGLES, TABLE_Z, eval_shell,
                                      make_parts, polar)


def test_shell_clearance_and_card_stroke():
    r=eval_shell()
    assert r['proxy_pass'], r
    assert r['dome_mounts_deg']==(15,135,255)
    assert r['card_max_z_mm']==pytest.approx(306.4)
    assert r['dome_opening_mm']==pytest.approx(170)
    assert r['table_z_mm']==TABLE_Z
    assert r['checks']['card_removal_vs_all_new_parts']['lower_mm']==pytest.approx(9.2)
    assert r['checks']['skirt_above_table']['lower_mm']==pytest.approx(2.6)
    assert r['checks']['dome_vertical_removal']['lower_mm']>10
    assert r['checks']['base_tabs_after_2mm_drop']['lower_mm']==pytest.approx(1.6)


def test_dome_has_exactly_three_independent_flange_holes_and_skirt_is_solid():
    import cadquery as cq
    dome,bridges,skirt=make_parts()
    assert len(bridges)==3
    for part in [dome,skirt,*bridges]:
        solid=part.val()
        assert solid.isValid()
        assert len(solid.Solids())==1
    for phi,bridge in zip(DOME_ANGLES,bridges):
        x,y=polar(261,phi)
        x1,y1=polar(213,phi)
        assert not dome.val().isInside(cq.Vector(x,y,340))
        assert not bridge.val().isInside(cq.Vector(x,y,335))
        assert not bridge.val().isInside(cq.Vector(x1,y1,335))
        x2,y2=polar(261+FIT/2+1,phi)
        assert dome.val().isInside(cq.Vector(x2,y2,340))
        assert bridge.val().isInside(cq.Vector(x2,y2,335))
