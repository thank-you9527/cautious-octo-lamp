from dataclasses import replace
import math

import pytest

from monkey_carousel.v05_frame import SELECTED, Frame, card_and_rails, evaluate
from monkey_carousel.v03 import Design


@pytest.fixture(scope='module')
def cases():
    return (
        evaluate(Frame()),
        evaluate(Frame(guide_height=50, stand_off=5.25)),
        evaluate(SELECTED),
    )


def test_central_a5_and_exterior_envelope():
    card, rails, guide_top = card_and_rails(Design(), Frame(), 0)
    assert card.z == (42.5, 252.5)
    assert card.xy[:, 0].min() == 16
    assert card.xy[:, 0].max() == 164
    assert max(p.xy[:, 1].max() for p in rails) == -3
    assert guide_top == 252.5
    with pytest.raises(ValueError):
        card_and_rails(Design(), Frame(width=167), 0)
    for invalid in (math.nan, math.inf, -1):
        with pytest.raises(ValueError):
            Frame(width=invalid)


def test_full_a5_blocked_without_dome(cases):
    full, _, _ = cases
    assert len(full['removal_without_dome']) == 12
    bearing_hits = []
    for route in full['removal_without_dome']:
        assert not route['modeled_pass']
        assert route['lift_mm'] == pytest.approx(211.4)
        lift = route['stages'][0]
        roof = next(b for b in lift['blockers'] if b['part'] == 'fixed/roof')
        assert roof['nominal_overlap']
        assert roof['first_lift_contact_mm'] == pytest.approx(67.5)
        bearing_hits.extend(b['first_lift_contact_mm'] for b in lift['blockers']
                            if 'upper_bearing' in b['part'] and b['nominal_overlap'])
    assert len(bearing_hits) == 8
    assert bearing_hits == pytest.approx([57.5]*8)


def test_same_door_strap_is_not_exempt(cases):
    full, _, _ = cases
    assert any(b['pair']==['door0/card','door0/torso_strap'] and b['nominal_overlap']
               for b in full['installed_motion']['blockers'])


@pytest.mark.parametrize(('index', 'lift'), [(1, 51.4), (2, 106.4)])
def test_alternatives_pass_modeled_route_and_full_motion(cases, index, lift):
    result = cases[index]
    assert result['slot_fit_pass']
    assert result['outer_projection_mm'] == pytest.approx(10.5)
    assert result['installed_motion']['modeled_pass']
    routes = result['removal_without_dome']
    assert {(r['door'],r['angle_deg']) for r in routes} == {(i,q) for i in range(6) for q in (0,240)}
    assert all(r['modeled_pass'] and r['lift_mm']==pytest.approx(lift) for r in routes)
    assert min(s['min_lower_mm'] for r in routes for s in r['stages']) >= 1


def test_two_mm_card_fits_nominally_but_not_under_slot_tolerances():
    result = evaluate(replace(Frame(guide_height=50, stand_off=5.25), card=2))
    assert result['minimum_slot_face_clearance_mm'] < 0
    assert not result['slot_fit_pass']


def test_candidate_frame_and_coupon_are_connected_step_solids(tmp_path):
    import cadquery as cq
    from monkey_carousel.v05_preview import frame_solid, slot_coupon

    for name, part, dimensions in [
        ('frame', frame_solid(), (155, 10.5, 107.75)),
        ('coupon', slot_coupon(), (5.5, 10.5, 25)),
    ]:
        path = tmp_path / f'{name}.step'
        cq.exporters.export(part, str(path))
        reloaded = cq.importers.importStep(str(path)).val()
        assert reloaded.isValid() and len(reloaded.Solids()) == 1
        box = reloaded.BoundingBox()
        assert (box.xlen, box.ylen, box.zlen) == pytest.approx(dimensions)
    # Left rail cross-section: rear and front lips enclose an unobstructed
    # 2.5 mm slot in which the card's edge can travel.
    coupon = slot_coupon().val()
    assert coupon.isInside(cq.Vector(17, -7.5, 120))
    assert not coupon.isInside(cq.Vector(17, -9.5, 120))
    assert coupon.isInside(cq.Vector(17, -11.5, 120))
