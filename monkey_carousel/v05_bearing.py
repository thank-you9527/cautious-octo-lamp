"""V0.5 lower shaft support and inexpensive fit coupons, mm.

The Ø6 axis and V0.3 external geometry are retained. The three exported
coupons are deliberately not full-rack parts. Load capacity remains untested.
"""
import argparse
from dataclasses import dataclass
import json
from pathlib import Path

import cadquery as cq

from .v03 import Design, bodies


SHAFT = 6.0
BUSH_OD = 8.0
BUSH_HEIGHT = 6.0
BUSH_BORE_OPTIONS = (6.10,6.20,6.30,6.40)
SEAT_OPTIONS = (7.90,8.00,8.10,8.20)
SEAT_D = 8.10  # starting coupon only; actual fit measured before release
BUSH_BOTTOM = -38.2
SHOULDER = -32.0
CARRIER_BOT = -43.0
CARRIER_TOP = -20.0
CARRIER_WIDTH = 24.0
RELIEF_D = 6.7
COLLAR_OD = 16.0
COLLAR_H = 9.0
COLLAR_POCKET = 19.0
THRUST_POCKET = 13.0
DRIVER_OFFSET_MM = 5.51  # Ruland model, projected nominal screw axis
DRIVER_R = 2.5
TOOL_FLOOR = -29.0
TOOL_Y0,TOOL_Y1 = -3.0,8.5


@dataclass(frozen=True)
class Thrust:
    label: str
    od: float
    height: float


WASHER = Thrust('iglidur GTM-0612-015',12.0,1.5)
BALL = Thrust('F6-12M',12.0,4.5)


def cyl(d,z0,z1,x=0,y=0):
    return cq.Workplane('XY').center(x,y).circle(d/2).extrude(z1-z0).translate((0,0,z0))


def box(x0,x1,y0,y1,z0,z1):
    return (cq.Workplane('XY').moveTo((x0+x1)/2,(y0+y1)/2)
            .rect(x1-x0,y1-y0).extrude(z1-z0).translate((0,0,z0)))


def carrier():
    w=CARRIER_WIDTH/2
    c=box(-w,w,-w,w,CARRIER_BOT,CARRIER_TOP)
    # The shaft never bottoms out. The Ø6.7 hole is also the way to push
    # out a sleeve from below with a smaller-than-Ø6.7 punch.
    c=c.cut(cyl(RELIEF_D,CARRIER_BOT-1,CARRIER_TOP+1))
    c=c.cut(cyl(SEAT_D,BUSH_BOTTOM,CARRIER_TOP+1))
    c=c.cut(cyl(THRUST_POCKET,SHOULDER,SHOULDER+1))
    c=c.cut(cyl(COLLAR_POCKET,SHOULDER+1,CARRIER_TOP+1))
    c=c.cut(box(0,w+1,TOOL_Y0,TOOL_Y1,TOOL_FLOOR,CARRIER_TOP+1))
    for x,y in [(-8.7,-8.7),(8.7,-8.7)]:
        c=c.cut(cyl(3.4,CARRIER_BOT-1,CARRIER_TOP+1,x,y))
    return c.clean()


def radial_gauge():
    # Viewed with the two corner marks at the left, bores increase L->R.
    g=box(-32,32,-9,9,0,6)
    for x,d in zip((-21,-7,7,21), BUSH_BORE_OPTIONS):
        g=g.cut(cyl(d,-1,7,x,0))
    for y in (-5,5):
        g=g.cut(cyl(2,5.5,7,-29,y))
    return g.clean()


def seat_gauge():
    # Real 6.2 mm deep stepped seats, not just through holes.
    g=box(-32,32,-9,9,0,10)
    for x,d in zip((-21,-7,7,21), SEAT_OPTIONS):
        g=g.cut(cyl(RELIEF_D,-1,11,x,0)).cut(cyl(d,3.8,11,x,0))
    for y in (-5,5):
        g=g.cut(cyl(2,9.5,11,-29,y))
    return g.clean()


def printed_bushes():
    # Separate removable test inserts. Positions match the gauge's bores.
    return [cyl(BUSH_OD,0,BUSH_HEIGHT,x,0).cut(cyl(d,-1,7,x,0)).clean()
            for d,x in zip(BUSH_BORE_OPTIONS,(-21,-7,7,21))]


def verify(d=Design()):
    original=bodies(d)
    positions=[(next(b for b in original if b.name==f'fixed/lower_bearing{i}'),
                next(b for b in original if b.name==f'fixed/shaft{i}'),
                next(b for b in original if b.name==f'door{i}/lower_hub')) for i in range(6)]
    # The carrier is an exact subset of each old lower-bearing envelope;
    # all old collisions remain checked by the existing tests. Its exposed
    # rotating upper stack is concentric and bounded separately by Z.
    configs={}
    for t in (WASHER,BALL):
        neck_top=SHOULDER+t.height+COLLAR_H
        drv_z=SHOULDER+t.height+COLLAR_H/2
        proud=max(0,neck_top-CARRIER_TOP)
        overlap=0
        for h,s,hub in positions:
            assert h.z==(CARRIER_BOT,CARRIER_TOP)
            assert h.origin==s.origin==hub.origin
            assert abs(float(h.xy[:,0].max()-h.xy[:,0].min())-CARRIER_WIDTH)<1e-8
            assert s.z[0] < BUSH_BOTTOM < SHOULDER
            assert hub.z[0] > neck_top
            overlap=max(overlap,proud)
        tol=2*d.surface_error_mm
        # Never claim a direct nominal 6-on-6 fit from geometry. These are
        # bounds outside the explicitly close-fitting contacts, or nominal
        # bench interface clearances which still need measurement.
        configs[t.label]=dict(
            collar_top_z_mm=neck_top,collar_above_carrier_mm=overlap,
            gap_below_lower_hub_mm=min(hub.z[0]-neck_top for h,s,hub in positions)-tol,
            collar_wall_radial_lower_mm=(COLLAR_POCKET-COLLAR_OD)/2-tol,
            thrust_seat_radial_nominal_mm=(THRUST_POCKET-t.od)/2,
            tool_channel_nominal_mm=min(DRIVER_OFFSET_MM-TOOL_Y0,TOOL_Y1-DRIVER_OFFSET_MM,
                                        drv_z-TOOL_FLOOR)-DRIVER_R,
            sleeve_below_thrust_plane_mm=SHOULDER-(BUSH_BOTTOM+BUSH_HEIGHT),
            all_six_envelopes_match=True)
        assert configs[t.label]['gap_below_lower_hub_mm'] >= d.required_clearance
        assert configs[t.label]['collar_wall_radial_lower_mm'] >= d.required_clearance
        assert configs[t.label]['tool_channel_nominal_mm']>0
    return dict(configurations=configs, shaft_mm=SHAFT,carrier_mm=[24,24,23],
                print_bore_nominals_mm=BUSH_BORE_OPTIONS,seat_nominals_mm=SEAT_OPTIONS,
                qualification='Geometric and bench-fit candidates only. No axial capacity, wear, or complete fixture qualification.')


def export(out):
    out.mkdir(parents=True,exist_ok=True)
    for name,part in [('lower_carrier',carrier()),('shaft_bore_gauge',radial_gauge()),
                      ('bush_seat_gauge',seat_gauge())]:
        cq.exporters.export(part,str(out/f'{name}_COUPON.step'))
    assembly=cq.Assembly(name='printed_bush_comparison')
    for part,d in zip(printed_bushes(),BUSH_BORE_OPTIONS):
        assembly.add(part,name=f'ID_{d:.2f}')
    assembly.export(str(out/'printed_bush_set_COUPON.step'))
    (out/'bearing_fit_CANDIDATE.json').write_text(json.dumps(verify(),indent=2)+'\n')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,default=Path('outputs/v05/bearing'))
    args=p.parse_args()
    print(json.dumps(verify(),indent=2))
    export(args.output)


if __name__=='__main__':
    main()
