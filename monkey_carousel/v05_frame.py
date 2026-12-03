"""V0.5 gate: rigid card fit and removal on the V0.3 assembly.

No V0.4 per-cell approval is reused. Straight lifting and outward release
are checked as swept prisms, including both endpoints and every translation.
No new dome, fastener, or manufacturing geometry is represented here.
"""
from dataclasses import dataclass, asdict
import argparse
import json
import math

import numpy as np
from shapely.geometry import Polygon, MultiPoint

from .v03 import (Body, Design, bodies, transformed, rectangle,
                  prism_gaps, motion_radius, invariant_circle_clearance)


@dataclass(frozen=True)
class Frame:
    width: float = 148
    height: float = 210
    guide_height: float | None = None
    slot: float = 2.5
    card: float = 1.5
    side_play: float = 0.75
    wall: float = 2.75
    lip_overlap: float = 2.0
    stand_off: float = 0.75
    release: float = 20.0

    def __post_init__(self):
        positive = (self.width, self.height, self.slot, self.card, self.side_play,
                    self.wall, self.lip_overlap, self.stand_off, self.release)
        if any(not math.isfinite(value) or value <= 0 for value in positive):
            raise ValueError("All dimensions must be positive")
        if self.card >= self.slot or 2 * self.lip_overlap >= self.width:
            raise ValueError("Card must fit a visible two-sided slot")
        if self.guide_height is not None and not 0 < self.guide_height <= self.height:
            raise ValueError("Guide height must be within card height")


def card_and_rails(d, f, door):
    if d.layout != 'framed':
        raise ValueError('Only the prioritized framed V0.3 design is supported')
    x, z = d.radius / 2, d.height / 2
    lo, hi = z - f.height / 2, z + f.height / 2
    top = lo + (f.guide_height if f.guide_height is not None else f.height)
    if f.width + 2*(f.side_play+f.wall) > d.radius-2*d.end_trim or lo < f.wall or hi > d.height:
        raise ValueError('Frame leaves the specified door panel footprint')
    inner = -d.thickness/2 - f.stand_off
    outer = inner - f.slot
    back = -d.thickness/2
    card_y = (inner+outer)/2
    origin = tuple(d.radius*np.array([math.cos(math.radians(door*60)),
                                      math.sin(math.radians(door*60))]))

    def box(name, x0, x1, y0, y1, z0, z1):
        return Body(f'door{door}/{name}', door,
                    rectangle((x0+x1)/2, (y0+y1)/2, x1-x0, y1-y0),
                    (z0,z1), origin, door*60+120, -1)

    left, right = x-f.width/2, x+f.width/2
    rails = [
        box('frame_left', left-f.side_play-f.wall, left-f.side_play, outer-f.wall, back, lo, top),
        box('frame_right', right+f.side_play, right+f.side_play+f.wall, outer-f.wall, back, lo, top),
        box('lip_left', left-f.side_play, left+f.lip_overlap, outer-f.wall, outer, lo, top),
        box('lip_right', right-f.lip_overlap, right+f.side_play, outer-f.wall, outer, lo, top),
        box('back_left', left-f.side_play, left+f.lip_overlap, inner, back, lo, top),
        box('back_right', right-f.lip_overlap, right+f.side_play, inner, back, lo, top),
        box('frame_bottom', left-f.side_play-f.wall, right+f.side_play+f.wall, outer-f.wall, back, lo-f.wall, lo),
    ]
    card = box('card', left, right, card_y-f.card/2, card_y+f.card/2, lo, hi)
    return card, rails, top


def poly_at(body, angle):
    return Polygon(transformed(body, [angle])[0])


def phase_mm(body, d):
    return float(np.linalg.norm(body.xy, axis=1).max() *
                 2*math.sin(math.radians(abs(body.rate)*d.phase_deg)/2))


def release_path(d, f, door, angle, base, assemblies):
    card, rails, guide_top = assemblies[door]
    poly = poly_at(card, angle)
    lift = guide_top - card.z[0] + d.required_clearance + 2*d.surface_error_mm
    yaw = math.radians(card.initial+card.rate*angle)
    delta = f.release*np.array([math.sin(yaw), -math.cos(yaw)])
    xy = np.asarray(poly.exterior.coords)[:-1]
    path = [('lift', poly, (card.z[0], card.z[1]+lift)),
            ('outward', MultiPoint(np.vstack((xy,xy+delta))).convex_hull,
             tuple(z+lift for z in card.z))]
    obstacles = base + [b for i,(c,rr,_) in enumerate(assemblies) if i != door for b in [c,*rr]]
    limiting = []
    for stage, moving_xy, z in path:
        card_phase = phase_mm(card,d) + (f.release*2*math.sin(math.radians(d.phase_deg)/2) if stage=='outward' else 0)
        gaps = []
        for obstacle in obstacles:
            zsep = max(obstacle.z[0]-z[1],z[0]-obstacle.z[1])
            fixed_xy = poly_at(obstacle,angle)
            # Independent XY and Z separation bounds; report nominal overlap
            # separately, so failure to prove clearance is not called a collision.
            hgap = moving_xy.distance(fixed_xy)
            # Same-door relative XY has no door phase uncertainty.
            xy_err = 0 if obstacle.actor==door else card_phase+phase_mm(obstacle,d)
            lower = max(hgap-xy_err, zsep)-2*d.surface_error_mm
            penetrates = zsep < 0 and moving_xy.intersection(fixed_xy).area > 1e-8
            first_lift_contact = None
            if stage=='lift' and penetrates:
                first_lift_contact = max(0., obstacle.z[0]-card.z[1])
            gaps.append(dict(part=obstacle.name, lower_mm=lower, nominal_overlap=penetrates,
                             first_lift_contact_mm=first_lift_contact))
        limiting.append(dict(stage=stage, min_lower_mm=min(a['lower_mm'] for a in gaps),
                             blockers=[a for a in gaps if a['lower_mm']<d.required_clearance-1e-8]))
    return dict(door=door, angle_deg=angle, lift_mm=lift, swept_top_mm=card.z[1]+lift,
                modeled_pass=all(x['min_lower_mm']>=d.required_clearance-1e-8 for x in limiting),
                stages=limiting)


def installed_motion(d, base, assemblies):
    """Joint installed-frame check for all six doors, conservative Lipschitz bound."""
    pieces = [b for c, rails, _ in assemblies for b in [c,*rails]]
    angles = np.linspace(0,240,481)
    failures = []
    minimum = math.inf
    for i,a in enumerate(pieces):
        for b in base+pieces[i+1:]:
            if a.actor == b.actor:
                if b.name.endswith(('/frame_left','/frame_right','/lip_left','/lip_right','/back_left','/back_right','/frame_bottom','/card')):
                    continue
                if b.name.endswith('/panel') and not a.name.endswith('/card'):
                    continue  # intentional mounting plane only
                zgap = max(b.z[0]-a.z[1], a.z[0]-b.z[1])
                lower = max(zgap,poly_at(a,0).distance(poly_at(b,0)))-2*d.surface_error_mm
                minimum = min(minimum,lower)
                if lower < d.required_clearance:
                    failures.append(dict(pair=[a.name,b.name],lower_mm=lower,angle_deg=0,
                                         nominal_overlap=zgap<0 and poly_at(a,0).intersection(poly_at(b,0)).area>1e-8))
                continue
            zgap = max(b.z[0]-a.z[1], a.z[0]-b.z[1])
            static = max(zgap,invariant_circle_clearance(a,b))-2*d.surface_error_mm
            if static >= d.required_clearance:
                minimum = min(minimum, static)
                continue
            gaps = prism_gaps(a,b,angles)
            # Nearest angular sample <= .25 deg; per-body phase <= .25 deg.
            dynamic = float(gaps.min()) - 2*d.surface_error_mm - math.radians(.25+d.phase_deg)*(motion_radius(a)+motion_radius(b))
            lower = max(static,dynamic)
            minimum = min(minimum,lower)
            if lower < d.required_clearance:
                failures.append(dict(pair=[a.name,b.name], lower_mm=lower,
                                     angle_deg=float(angles[gaps.argmin()]),
                                     nominal_sat_gap_mm=float(gaps.min())))
    return dict(modeled_pass=not failures,min_lower_mm=minimum,blockers=failures)


def evaluate(frame, design=Design()):
    base = bodies(design)
    assemblies = [card_and_rails(design,frame,i) for i in range(6)]
    slot_lower = (frame.slot-frame.card)/2-2*design.surface_error_mm
    return dict(spec=asdict(frame), lateral_edge_budget_mm=(design.radius-2*design.end_trim-frame.width)/2,
                edge_margin_after_rail_mm=(design.radius-2*design.end_trim-frame.width)/2-frame.side_play-frame.wall,
                minimum_slot_face_clearance_mm=slot_lower,
                slot_fit_pass=slot_lower>0 and frame.side_play>2*design.surface_error_mm,
                outer_projection_mm=frame.stand_off+frame.slot+frame.wall,
                card_thickness_with_positive_face_clearance_mm=frame.slot-4*design.surface_error_mm,
                installed_motion=installed_motion(design,base,assemblies),
                removal_without_dome=[release_path(design,frame,i,q,base,assemblies)
                                     for q in (0,240) for i in range(6)],
                dome_on='UNVERIFIED: actual dome and fasteners not yet modelled; fixed-part blockers still apply.',
                limitations='Rigid conservative V0.3 proxies; no strength, grip, fit/finish or print release.')


SELECTED = Frame(height=105, stand_off=5.25)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--width',type=float,default=SELECTED.width)
    parser.add_argument('--height',type=float,default=SELECTED.height)
    parser.add_argument('--guide-height',type=float)
    parser.add_argument('--stand-off',type=float,default=SELECTED.stand_off)
    parser.add_argument('--card-thickness',type=float,default=1.5)
    args=parser.parse_args()
    print(json.dumps(evaluate(Frame(width=args.width,height=args.height,guide_height=args.guide_height,stand_off=args.stand_off,card=args.card_thickness)),
                     indent=2,allow_nan=False))


if __name__=='__main__':
    main()
