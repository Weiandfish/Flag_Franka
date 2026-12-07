"""Convert the eight official COLLADA link meshes to indexed binary PLY, in metres."""
import argparse
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET


def convert(source, dest):
    root = ET.parse(source)
    for e in root.iter():
        e.tag = e.tag.split('}')[-1]
    ids = {e.get('id'): e for e in root.iter() if e.get('id')}
    vertices, triangles = [], []
    for node in root.findall('.//visual_scene/node'):
        matrix = list(map(float, node.findtext('matrix').split()))
        inst = node.find('instance_geometry')
        geom = ids[inst.get('url')[1:]]
        materials = {e.get('symbol'): ids[e.get('target')[1:]] for e in inst.findall('.//instance_material')}
        for tri in geom.findall('mesh/triangles'):
            effect = ids[materials[tri.get('material')].find('instance_effect').get('url')[1:]]
            rgb = list(map(float, effect.findtext('.//diffuse/color').split()))[:3]
            color = [round(255*min(1,max(0,c))**(1/2.2)) for c in rgb]
            inp = {e.get('semantic'): e for e in tri.findall('input')}
            def get_data(key):
                ref = ids[inp[key].get('source')[1:]]
                if key == 'VERTEX':
                    ref = ids[ref.find("input[@semantic='POSITION']").get('source')[1:]]
                return list(map(float,ref.findtext('float_array').split()))
            pos,norm = get_data('VERTEX'),get_data('NORMAL')
            indices = list(map(int,tri.findtext('p').split()))
            stride = 1+max(int(i.get('offset')) for i in inp.values())
            offsets = [int(inp[k].get('offset')) for k in ('VERTEX','NORMAL')]
            seen = {}
            for j in range(0,len(indices),stride):
                key = tuple(indices[j+k] for k in offsets)
                if key not in seen:
                    def transform(data,index,offset):
                        return [sum(matrix[4*r+c]*data[3*index+c] for c in range(3))+offset*matrix[4*r+3] for r in range(3)]
                    p = transform(pos,key[0],1)
                    n = transform(norm,key[1],0)  # uniform scale and rotation in upstream DAE
                    length = math.sqrt(sum(x*x for x in n)) or 1
                    seen[key] = len(vertices)
                    vertices.append(struct.pack('<6f4B',*p,*(x/length for x in n),*color,255))
                triangles.append(seen[key])
    header = ['ply','format binary_little_endian 1.0',f'element vertex {len(vertices)}',
              *('property float '+k for k in ('x','y','z','nx','ny','nz')),
              *('property uchar '+k for k in ('red','green','blue','alpha')),
              f'element face {len(triangles)//3}','property list uchar int vertex_indices','end_header','']
    with dest.open('wb') as f:
        f.write('\n'.join(header).encode());f.writelines(vertices)
        for i in range(0,len(triangles),3):
            f.write(struct.pack('<B3i',3,*triangles[i:i+3]))


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('visual',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    for index in range(8):
        convert(args.visual/f'link{index}.dae',args.output/f'link{index}.ply')
