"""V0.5 engineering previews: actual frame solid and slot coupon, proxy assembly.

The narrower full-height frame is the selected route. STEP/GLB only; not a
manufacturing release. Never include the card or V0.3 proxies in the frame STEP.
"""
import argparse
from pathlib import Path

import cadquery as cq
import trimesh

from .v03 import Design, bodies, transformed
from .v03_visual import prism_mesh
from .v05_frame import SELECTED, card_and_rails, evaluate


def shape(body, angle=None):
    xy = body.xy if angle is None else transformed(body, [angle])[0]
    return (cq.Workplane('XY').polyline(xy.tolist()).close()
            .extrude(body.z[1]-body.z[0]).translate((0,0,body.z[0])))


def frame_solid(design=Design(), frame=SELECTED):
    _, parts, _ = card_and_rails(design, frame, 0)
    solid = shape(parts[0])
    for part in parts[1:]:
        solid = solid.union(shape(part))
    return solid.clean()


def slot_coupon(design=Design(), frame=SELECTED):
    card, parts, _ = card_and_rails(design,frame,0)
    # Crop a 25 mm length from one complete guide. Both slot faces are
    # retained, so fit and printing orientation can be checked cheaply.
    mid = card.xy[:,0].min()
    window = cq.Workplane('XY').box(20,25,25).translate((mid,-7,card.z[0]+25))
    guide = shape(parts[0]).union(shape(parts[2])).union(shape(parts[4]))
    return guide.intersect(window).clean()


def preview(output, d=Design(), f=SELECTED):
    output.mkdir(parents=True,exist_ok=True)
    evidence = evaluate(f,d)
    if not (evidence['slot_fit_pass'] and evidence['installed_motion']['modeled_pass']
            and all(r['modeled_pass'] for r in evidence['removal_without_dome'])):
        raise ValueError('Preview candidate did not pass its proxy envelope checks')
    for name,solid in [('frame_148x105_CANDIDATE',frame_solid(d,f)),
                       ('frame_slot_coupon_CANDIDATE',slot_coupon(d,f))]:
        cq.exporters.export(solid,str(output/f'{name}.step'))
    for angle,label in [(0,'closed'),(120,'mid'),(240,'display')]:
        assembly = cq.Assembly(name=f'V05_{label}_PROXY_ONLY')
        scene = trimesh.Scene()
        for b in bodies(d):
            # Keep the support plates and bearing envelopes visible.
            color=(105,111,123,255) if b.actor<0 else (171,177,186,255)
            mesh=prism_mesh(transformed(b,[angle])[0],b.z)
            mesh.visual.face_colors=color
            scene.add_geometry(mesh,node_name=b.name)
        for i in range(6):
            card, rails, _ = card_and_rails(d,f,i)
            for b in [card,*rails]:
                mesh=prism_mesh(transformed(b,[angle])[0],b.z)
                mesh.visual.face_colors=(251,185,86,255) if b is card else (45,142,130,255)
                scene.add_geometry(mesh,node_name=b.name)
                assembly.add(shape(b,angle),name=b.name.replace('/','_'))
        scene.export(str(output/f'{label}_assembly_PROXY.glb'))
        assembly.export(str(output/f'{label}_card_and_rails_CANDIDATE.step'))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=Path('outputs/v05'))
    args=parser.parse_args()
    preview(args.output)


if __name__=='__main__':
    main()
