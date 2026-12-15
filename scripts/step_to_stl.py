#!/usr/bin/env python3
# Copyright 2026 Stereolabs
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Convert the Stereolabs camera STEP files into the STL meshes of this package.

For each mesh listed in camera_meshes.json the script:

1. reads the STEP file and drops the "Field of View" bodies,
2. rotates and translates the model into the ROS frame (X forward, Y left,
   Z up, origin on the mounting thread under the housing),
3. optionally removes the tilting bracket of the ZED R cameras,
4. tessellates it and writes a binary STL in metres.

It also prints the position of the field-of-view cones in the ROS frame, to
check the orientation and the height of the optical axis.

Requirements: numpy and the OpenCascade Python bindings
(``pip install cadquery-ocp numpy``).

Usage::

    scripts/step_to_stl.py --download --step-dir /tmp/step --out-dir meshes
    scripts/step_to_stl.py --step-dir /tmp/step --out-dir meshes zedx_wide
"""

import argparse
import html
import json
import os
import re
import struct
import sys
import urllib.parse
import urllib.request

import numpy as np

from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.gp import gp_Pnt, gp_Trsf
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.XCAFDoc import XCAFDoc_DocumentTool

MODELS_PAGE = 'https://www.stereolabs.com/3dmodels'
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))


def download_step_files(names, step_dir):
    """Download the STEP files listed in the configuration from the 3D models page."""
    request = urllib.request.Request(MODELS_PAGE, headers={'User-Agent': 'Mozilla/5.0'})
    page = urllib.request.urlopen(request, timeout=60).read().decode('utf-8', 'ignore')
    page = html.unescape(page.replace('\\u0026', '&').replace('\\"', '"'))
    links = {}
    pattern = r'https://cdn\.sanity\.io/files/[^"\\<>]+?\.(?:step|stp)(?:/[^"\\<>?]*)?'
    for url in re.findall(pattern, page, re.IGNORECASE):
        # The URLs look like <file id>.step/<display name>.step: the id part is the file.
        file_url, _, display_name = url.partition('.step/')
        if display_name:
            links[urllib.parse.unquote(display_name).rstrip('\\')] = file_url + '.step'
    os.makedirs(step_dir, exist_ok=True)
    for name in sorted(set(names)):
        if name not in links:
            sys.exit(f'{name} is not on {MODELS_PAGE} any more: update camera_meshes.json')
        path = os.path.join(step_dir, name)
        print(f'Downloading {name}')
        urllib.request.urlretrieve(links[name], path)


def load_step(path):
    """Return the camera bodies and the field-of-view bodies of a STEP file."""
    doc = TDocStd_Document(TCollection_ExtendedString('doc'))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(path) != 1:
        sys.exit(f'Cannot read {path}')
    reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name(label):
        attr = TDataStd_Name()
        if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
            return attr.Get().ToExtString()
        return ''

    bodies, fovs = [], []

    def walk(label, location, in_fov):
        target = label
        if tool.IsReference_s(label):
            target = TDF_Label()
            tool.GetReferredShape_s(label, target)
            location = location.Multiplied(tool.GetLocation_s(label))
        in_fov = in_fov or 'field of view' in (name(label) + name(target)).lower()
        children = TDF_LabelSequence()
        tool.GetComponents_s(target, children)
        if children.Length() == 0:
            (fovs if in_fov else bodies).append(tool.GetShape_s(target).Moved(location))
        for i in range(1, children.Length() + 1):
            walk(children.Value(i), location, in_fov)

    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location(), False)
    return bodies, fovs


def compound(shapes):
    """Group shapes in a compound."""
    result = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(result)
    for shape in shapes:
        builder.Add(result, shape)
    return result


def ros_transform(axes, origin):
    """
    Build the STEP to ROS transform.

    axes gives the ROS X, Y and Z axes as signed STEP axes, e.g. '-y,x,z';
    origin is the ROS origin in STEP coordinates [mm].
    """
    rot = np.zeros((3, 3))
    for i, axis in enumerate(axes.split(',')):
        rot[i, 'xyz'.index(axis[-1])] = -1.0 if axis.startswith('-') else 1.0
    if abs(np.linalg.det(rot) - 1.0) > 1e-9:
        sys.exit(f'{axes} is not a rotation (left-handed frame)')
    trans = -rot @ np.array(origin, float)
    trsf = gp_Trsf()
    trsf.SetValues(*rot[0], trans[0], *rot[1], trans[1], *rot[2], trans[2])
    return trsf


def box(x0, y0, z0, x1, y1, z1):
    """Make an axis-aligned box."""
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()


def remove_bracket(shape, half_width, x_min):
    """
    Remove the tilting bracket of a ZED R camera (ROS frame, mm).

    Keep what is above the housing bottom (z >= 0) and either between the
    housing sides (|y| <= half_width) or in front of the bracket arms
    (x >= x_min).
    """
    far = 1000.0
    keep = BRepAlgoAPI_Fuse(box(-far, -half_width, 0, far, half_width, far),
                            box(x_min, -far, 0, far, far, far)).Shape()
    common = BRepAlgoAPI_Common(shape, keep)
    common.SetFuzzyValue(1e-4)
    common.Build()
    if not common.IsDone():
        sys.exit('Bracket removal failed')
    return common.Shape()


def triangles(shape, linear, angular):
    """Tessellate a shape, return an (N, 3, 3) array of triangles."""
    BRepMesh_IncrementalMesh(shape, linear, False, angular, True)
    result = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face_s(explorer.Current())
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh is not None:
            trsf = location.Transformation()
            nodes = np.array([
                (lambda p: (p.X(), p.Y(), p.Z()))(mesh.Node(i).Transformed(trsf))
                for i in range(1, mesh.NbNodes() + 1)])
            index = np.array([mesh.Triangle(i).Get()
                              for i in range(1, mesh.NbTriangles() + 1)]) - 1
            if face.Orientation() == TopAbs_REVERSED:
                index = index[:, [0, 2, 1]]
            result.append(nodes[index])
        explorer.Next()
    return np.concatenate(result) if result else np.zeros((0, 3, 3))


def write_stl(path, tris, header):
    """Write a binary STL, drop the degenerate triangles."""
    tris = tris.astype('<f4')
    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    length = np.linalg.norm(normals, axis=1)
    valid = length > 0
    records = np.zeros(int(valid.sum()), dtype=np.dtype(
        [('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    records['n'] = normals[valid] / length[valid, None]
    records['v'] = tris[valid]
    with open(path, 'wb') as stl:
        stl.write(header.encode()[:80].ljust(80, b' '))
        stl.write(struct.pack('<I', len(records)))
        stl.write(records.tobytes())
    return len(records)


def fov_summary(fovs, trsf):
    """Return the lens position (narrow end of each field-of-view cone) in mm."""
    result = []
    for fov in fovs:
        shape = BRepBuilderAPI_Transform(fov, trsf, True).Shape()
        explorer = TopExp_Explorer(shape, TopAbs_SOLID)
        solids = []
        while explorer.More():
            solids.append(explorer.Current())
            explorer.Next()
        for solid in solids or [shape]:
            pts = triangles(solid, 0.05, 0.2).reshape(-1, 3)
            narrow_end = pts[pts[:, 0] < pts[:, 0].min() + 0.05].mean(0)
            result.append('x=%.2f y=%.2f z=%.2f' % tuple(narrow_end))
    return result


def main():
    """Parse the arguments and convert the meshes."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--config', default=os.path.join(SCRIPT_DIR, 'camera_meshes.json'))
    parser.add_argument('--step-dir', required=True, help='folder of the STEP files')
    parser.add_argument('--out-dir', default=os.path.join(SCRIPT_DIR, '..', 'meshes'))
    parser.add_argument('--download', action='store_true',
                        help=f'download the STEP files from {MODELS_PAGE} first')
    parser.add_argument('meshes', nargs='*', help='meshes to convert (default: all)')
    args = parser.parse_args()

    config = json.load(open(args.config))
    meshes = config['meshes']
    unknown = set(args.meshes) - set(meshes)
    if unknown:
        sys.exit(f'Unknown meshes: {", ".join(sorted(unknown))}')
    selected = args.meshes or list(meshes)
    linear = config['tessellation']['linear_deflection_mm']
    angular = config['tessellation']['angular_deflection_rad']

    if args.download:
        download_step_files([meshes[n]['step'] for n in selected], args.step_dir)

    for name in selected:
        entry = meshes[name]
        step = os.path.join(args.step_dir, entry['step'])
        bodies, fovs = load_step(step)
        trsf = ros_transform(entry['axes'], entry['origin'])
        shape = BRepBuilderAPI_Transform(compound(bodies), trsf, True).Shape()
        if 'bracket_crop' in entry:
            crop = entry['bracket_crop']
            shape = remove_bracket(shape, crop['half_width'], crop['x_min'])
        tris = triangles(shape, linear, angular)
        count = write_stl(os.path.join(args.out_dir, name + '.stl'), tris / 1000.0,
                          f'{name} - Stereolabs, from {entry["step"]}')
        pts = tris.reshape(-1, 3)
        print(f'{name}: {count} triangles, bounds [mm] {np.round(pts.min(0), 2)} '
              f'{np.round(pts.max(0), 2)}, lens {fov_summary(fovs, trsf)}')


if __name__ == '__main__':
    main()
