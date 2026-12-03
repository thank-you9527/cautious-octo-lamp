"""V0.5 external shell candidates; rigid geometry, not a print release."""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union

from .v03 import Design, bodies, motion_radius, transformed
from .v05_frame import SELECTED, card_and_rails, evaluate as evaluate_card

# Shell comes off with only the three OUTBOARD screws. The radial bridge
# brackets and their inward fasteners stay on the roof under the shell.
DOME_ANGLES = (15,135,255)
BASE_ANGLES = (15,75,135,195,255,315)
DOME_LIFT = 220
BASE_SLIDE = 40
FEET_ANGLES = (0,120,240)
TABLE_Z = -70
FIT = 3.5  # candidate clearance-hole diameter for the selected nominal M3 screw


def dome_section():
    inner, outer = [(244,338)], [(247,338)]
    for t in np.linspace(0, np.pi/2, 41):
        c,s = np.cos(t),np.sin(t)
        point = np.array([85+159*c, 500+48*s])
        n = np.array([c/159,s/48])
        inner.append(tuple(point))
        outer.append(tuple(point+3*n/np.linalg.norm(n)))
    return inner,outer


def base_section():
    # Non-structural wrap: arc bulge at the lower third, no contact with shafts.
    z1,z2 = -67,-32
    outer = [(231+13*math.sin(math.pi*t)**1.25, z1+(z2-z1)*t)
             for t in np.linspace(0,1,41)]
    return [(228,z1),(228,z2)], outer


def bound_profile(inner,outer):
    # Each polygon interval is enclosed by a constant radial/Z bound.
    return [(min(a[0],b[0],c[0],e[0]),max(a[0],b[0],c[0],e[0]),
             min(a[1],b[1],c[1],e[1]),max(a[1],b[1],c[1],e[1]))
            for a,b,c,e in zip(inner,inner[1:],outer,outer[1:])]


def polar(r,deg):
    a=math.radians(deg)
    return (r*math.cos(a),r*math.sin(a))


def rect(r0,r1,width,deg):
    a=math.radians(deg)
    c,s=math.cos(a),math.sin(a)
    return Polygon([(r*c-y*s,r*s+y*c)
                    for r,y in [(r0,-width/2),(r1,-width/2),(r1,width/2),(r0,width/2)]])


def disk(r,deg,rad):
    # Circumscribed polygon, not an inscribed approximation.
    return Point(*polar(r,deg)).buffer(rad/math.cos(math.pi/128),quad_segs=32)


def eval_shell(d=Design()):
    base=bodies(d)
    base += [b for i in range(6) for card,rails,_ in [card_and_rails(d,SELECTED,i)]
             for b in [card,*rails]]
    di,do=dome_section()
    bi,bo=base_section()
    pad=2*d.surface_error_mm

    def continuous_xy(b):
        # Sampled XY plus a conservative Hausdorff displacement from the
        # sample to every intermediate angle, including the phase error.
        span=np.linspace(0,240,241) if b.rate else [0]
        xy=transformed(b,span)
        displacement=math.radians(.5+d.phase_deg)*motion_radius(b) if b.rate else 0.
        return shapely_buffer(unary_union([Polygon(p) for p in xy]),displacement)

    def check_radial(bounds,lift=0):
        floor=math.inf; closest=None
        for ri,ro,z0,z1 in bounds:
            for b in base:
                radial_outer=np.linalg.norm(b.origin)+np.linalg.norm(b.xy,axis=1).max()
                gap=max(ri-radial_outer,z0-b.z[1],b.z[0]-(z1+lift))-pad
                if gap<floor:
                    floor,closest=gap,b.name
        return summary(floor,closest)

    def summary(gap,part):
        return dict(lower_mm=float(gap),limiting=part,passes=bool(gap>=d.required_clearance-1e-8))

    def check_parts(parts):
        floor=math.inf; closest=None
        for name,xy,(z0,z1),intentional in parts:
            for b in base:
                if b.name in intentional:
                    continue
                zsep=max(z0-b.z[1],b.z[0]-z1)
                if zsep-pad>=floor:
                    # XY might give extra clearance but can't improve this
                    # already non-limiting pair.
                    continue
                radial_outer=np.linalg.norm(b.origin)+np.linalg.norm(b.xy,axis=1).max()
                rsep=xy.distance(Point(0,0))-radial_outer
                if max(zsep,rsep)-pad>=floor:
                    continue
                if max(zsep,rsep)-pad>=10:
                    gap=max(zsep,rsep)-pad
                else:
                    if b.name not in cache:
                        cache[b.name]=continuous_xy(b)
                    sep=xy.distance(cache[b.name])
                    gap=max(zsep,rsep,sep)-pad
                if gap<floor:
                    floor,closest=gap,f'{name} / {b.name}'
        return summary(floor,closest)

    cache={}
    brackets,flanges,tools,base_tabs=[],[],[],[]
    for i,a in enumerate(FEET_ANGLES):
        base_tabs.append((f'load_foot{i}',disk(150,a,16),(TABLE_Z,-55),{'fixed/base'}))
    for i,a in enumerate(DOME_ANGLES):
        brackets += [(f'bridge{i}',rect(207,270,16,a),(332,338),{'fixed/roof'}),
                     (f'roof_M3_hardware{i}',disk(213,a,3.5),(316,341),{'fixed/roof'})]
        flanges += [(f'flange{i}',rect(242,271,16,a),(338,342+DOME_LIFT),set())]
        tools += [(f'outboard_M3_head{i}',disk(261,a,3.5),(332,346),set()),
                  (f'outboard_driver{i}',disk(261,a,6),(342,550),set())]
    for i,a in enumerate(BASE_ANGLES):
        base_tabs += [(f'base_tab{i}',rect(208,234,14,a),(-60,-55),{'fixed/base'}),
                      (f'base_M3_hardware{i}',disk(213,a,3.5),(-64,-38),{'fixed/base'})]

    dome_lift=check_radial(bound_profile(di,do),DOME_LIFT)
    dome_lift_flange=check_parts(flanges)
    frame=evaluate_card(SELECTED,d)
    max_card_z=max(r['swept_top_mm'] for r in frame['removal_without_dome'])
    # Base shell moves outward along each sector's bisector. For an annular
    # sector <180°, the translation never decreases the radius of any point.
    base_bounds=bound_profile(bi,bo)
    base_removal=check_radial(base_bounds)
    # Inner base tabs also translate outwards. At rest their only intentional
    # host is the bottom of the support disk. First drop 2 mm below its face
    # (candidate assembly on a raised bench), then translate outboard.
    base_tab_removal=check_parts([(f'base_tab{i}_detached',rect(208,234+BASE_SLIDE,14,a),
                                  (-62,-57),set()) for i,a in enumerate(BASE_ANGLES)])
    # Driver above the outward screw must clear BOTH new dome shell and all
    # the existing mechanism. Hole contact at the screw is intentional.
    tool_shell=261-6-max(x[0] for x in do)-pad
    knob_candidates=[b for b in base if b.name=='drive/knob_clutch']
    report=dict(dome_mounts_deg=DOME_ANGLES, base_tabs_deg=BASE_ANGLES,
                dome_diameter_mm=2*max(p[0] for p in do),
                dome_opening_mm=2*di[-1][0], dome_top_z_mm=do[-1][1],
                shell_lift_mm=DOME_LIFT,base_slide_mm=BASE_SLIDE,
                base_diameter_mm=2*max(r for r,z in bo), card_max_z_mm=max_card_z,
                table_z_mm=TABLE_Z, feet_angles_deg=FEET_ANGLES,
                checks={
                  'dome_installed_all_motion':check_radial(bound_profile(di,do)),
                  'dome_vertical_removal':dome_lift,
                  'dome_flange_vertical_removal':dome_lift_flange,
                  'fixed_bridges_and_fastener_proxies':check_parts(brackets),
                  'outboard_driver_vs_mechanism':check_parts(tools),
                  'outboard_driver_vs_shell':summary(tool_shell,'dome OD'),
                  'central_knob_radial_space':summary(di[-1][0]-max(np.linalg.norm(b.xy,axis=1).max() for b in knob_candidates)-pad,'top opening / knob proxy'),
                  'base_wrap_and_radial_removal':base_removal,
                  'base_tabs_and_fasteners':check_parts(base_tabs),
                  'skirt_above_table':summary(bi[0][1]-TABLE_Z-pad,'non-load-bearing wrap over table'),
                  'base_tabs_after_2mm_drop':base_tab_removal,
                  'card_removal_vs_all_new_parts':summary(316-max_card_z-pad,'lowest new roof fastener envelope')
                })
    report['proxy_pass']=all(x['passes'] for x in report['checks'].values())
    return report


def shapely_buffer(poly,d):
    if not d:
        return poly
    # Use circumscribed offset, so arc discretization cannot underinflate.
    return poly.buffer(d/math.cos(math.pi/64),quad_segs=16)


def revolved(inner,outer,angle=360):
    import cadquery as cq
    return (cq.Workplane('XZ').polyline([*inner,*outer[::-1]]).close()
            .revolve(angle,(0,0),(0,1)))


def prism(footprint,z0,z1):
    import cadquery as cq
    return (cq.Workplane('XY').polyline(list(footprint.exterior.coords)[:-1])
            .close().extrude(z1-z0).translate((0,0,z0)))


def drilled(part,positions,z0,z1):
    import cadquery as cq
    for r,a in positions:
        hole=cq.Workplane('XY').center(*polar(r,a)).circle(FIT/2).extrude(z1-z0).translate((0,0,z0))
        part=part.cut(hole)
    return part


def make_parts():
    dome=revolved(*dome_section())
    bridges=[]
    for a in DOME_ANGLES:
        flange=prism(rect(242,271,16,a),338,342)
        dome=dome.union(drilled(flange,[(261,a)],337,343))
        bridges.append(drilled(prism(rect(207,270,16,a),332,338),[(213,a),(261,a)],331,339))
    skirt=revolved(*base_section())
    for a in BASE_ANGLES:
        tab=drilled(prism(rect(208,234,14,a),-60,-55),[(213,a)],-61,-54)
        skirt=skirt.union(tab)
    return dome.clean(),bridges,skirt.clean()


def export(path):
    import cadquery as cq
    path.mkdir(parents=True,exist_ok=True)
    dome,bridges,base=make_parts()
    cq.exporters.export(dome,str(path/'dome_3point_CANDIDATE.step'))
    cq.exporters.export(base,str(path/'rounded_base_wrap_CANDIDATE.step'))
    a=cq.Assembly(name='dome_fixed_bridges_CANDIDATE')
    for i,bridge in enumerate(bridges):
        a.add(bridge,name=f'bridge_{i+1}')
    a.export(str(path/'dome_fixed_bridges_CANDIDATE.step'))
    foot = cq.Workplane('XY').circle(16).extrude(15).edges('>Z').chamfer(0.6)
    cq.exporters.export(foot,str(path/'base_support_foot_CANDIDATE.step'))
    export_preview(path, dome, bridges, base, foot)
    sizes={}
    for name,profile in [('dome',dome_section()),('base',base_section())]:
        for beds,n,tiers in [(180,12,2 if name=='dome' else 1),(256,8,1)]:
            # Bounding boxes are conservative profile-only planning results.
            # Actual seams, tabs, screws and supports are not included.
            sector=revolved(*profile,angle=360/n).rotate((0,0,0),(0,0,1),-180/n)
            box=sector.val().BoundingBox()
            sizes[f'{name}_{beds}']=dict(sectors=n,tiers=tiers,nominal_parts=n*tiers,
                   uncut_sector_bbox_mm=[box.xlen,box.ylen,box.zlen],
                   max_tier_height_mm=box.zlen/tiers,plate_and_seam_validation=False)
    (path/'shell_sections_CANDIDATE.json').write_text(json.dumps(sizes,indent=2)+'\n')


def export_preview(path,dome,bridges,skirt,foot):
    import trimesh
    from .v03_visual import prism_mesh
    d=Design()
    for angle,label in [(0,'closed'),(240,'display')]:
        scene=trimesh.Scene()

        def add_solid(name,part,color):
            vertices,faces=part.val().tessellate(0.5)
            mesh=trimesh.Trimesh(vertices=[x.toTuple() for x in vertices],faces=faces)
            mesh.visual.face_colors=color
            scene.add_geometry(mesh,node_name=name)

        add_solid('dome_candidate',dome,(51,123,126,255))
        add_solid('rounded_base_candidate',skirt,(51,123,126,255))
        for i,b in enumerate(bridges):
            add_solid(f'bridge{i}',b,(83,100,110,255))
        for i,a in enumerate(FEET_ANGLES):
            add_solid(f'foot{i}',foot.translate((*polar(150,a),TABLE_Z)),(52,62,66,255))
        for b in bodies(d):
            mesh=prism_mesh(transformed(b,[angle])[0],b.z)
            mesh.visual.face_colors=(147,156,165,255)
            scene.add_geometry(mesh,node_name=b.name)
        for i in range(6):
            card,rails,_=card_and_rails(d,SELECTED,i)
            for b in [card,*rails]:
                mesh=prism_mesh(transformed(b,[angle])[0],b.z)
                mesh.visual.face_colors=(249,184,102,255) if b is card else (51,123,126,255)
                scene.add_geometry(mesh,node_name=b.name)
        scene.export(str(path/f'{label}_with_shell_PROXY.glb'))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path)
    a=p.parse_args()
    result=eval_shell()
    print(json.dumps(result,indent=2,allow_nan=False))
    if not result['proxy_pass']:
        raise SystemExit('One or more shell clearance checks failed')
    if a.output:
        export(a.output)


if __name__=='__main__':
    main()
