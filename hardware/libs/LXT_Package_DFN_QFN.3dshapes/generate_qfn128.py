"""Generate the CH32H417QEU6 package as a colored STEP assembly.

Run with Python 3.12 and cadquery-ocp-novtk==7.8.1.1.post1, for example:
    uv run --python 3.12 --with cadquery-ocp-novtk==7.8.1.1.post1 generate_qfn128.py

Dimensions: document/CH32H417DS0.PDF, V1.9, section 4.1, printed page 124
(PDF page 128). All dimensions are nominal millimeters:
12.3 x 12.3 body, 0.85 overall height, 0.025 mold standoff,
0.15 terminal thickness, 0.40 x 0.15 terminals at 0.35 pitch, 9 x 9 EP.
The undimensioned inner terminal radii, top bevel, EP corner chamfer and
pin-1 recess are cosmetic approximations of the package drawing.

Coordinates follow KiCad STEP conventions: XY origin at the body center,
Z=0 at the seating plane, +Z above the PCB. CAD +Y is footprint -Y.
Pin 1 is at (-X,+Y), matching the footprint's upper-left pin-1 marker.
The assembly contains one molded body, 128 terminals and exposed pad 129.
"""

from pathlib import Path
import argparse
import math

from OCP.BRep import BRep_Builder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon,
    BRepBuilderAPI_MakeWire, BRepBuilderAPI_Transform,
)
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepFilletAPI import BRepFilletAPI_MakeChamfer
from OCP.BRepGProp import BRepGProp
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism
from OCP.Bnd import Bnd_Box
from OCP.GC import GC_MakeArcOfCircle
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_SOLID, TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_DocumentTool
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec

NAME = 'QFN-128-1EP_12.3x12.3mm_P0.35mm_EP9x9mm'
BODY_SIZE = 12.3
HEIGHT = 0.85
STANDOFF = 0.025
TERMINAL_HEIGHT = 0.15
TERMINAL_LENGTH = 0.4
TERMINAL_WIDTH = 0.15
PITCH = 0.35
EXPOSED_PAD_SIZE = 9.0


def compound(shapes):
    result = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(result)
    for shape in shapes:
        builder.Add(result, shape)
    return result


def count_solids(shape):
    explorer = TopExp_Explorer(shape, TopAbs_SOLID)
    count = 0
    while explorer.More():
        count += 1
        explorer.Next()
    return count


def bounds(shape):
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    return box.Get()


def prism(points, height):
    wire = BRepBuilderAPI_MakePolygon()
    for x, y in points:
        wire.Add(gp_Pnt(x, y, 0))
    wire.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(wire.Wire()).Face(), gp_Vec(0, 0, height)).Shape()


def make_terminal():
    """Left-edge terminal at Y=0, with the inner end semicircular."""
    x_outer = -BODY_SIZE / 2
    x_inner = x_outer + TERMINAL_LENGTH
    radius = TERMINAL_WIDTH / 2
    cx = x_inner - radius
    a, b = gp_Pnt(x_outer, -radius, 0), gp_Pnt(cx, -radius, 0)
    c, d = gp_Pnt(cx, radius, 0), gp_Pnt(x_outer, radius, 0)
    wire = BRepBuilderAPI_MakeWire()
    wire.Add(BRepBuilderAPI_MakeEdge(a, b).Edge())
    arc = GC_MakeArcOfCircle(b, gp_Pnt(x_inner, 0, 0), c).Value()
    wire.Add(BRepBuilderAPI_MakeEdge(arc).Edge())
    wire.Add(BRepBuilderAPI_MakeEdge(c, d).Edge())
    wire.Add(BRepBuilderAPI_MakeEdge(d, a).Edge())
    face = BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    return BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, TERMINAL_HEIGHT)).Shape()


def build_parts():
    half = BODY_SIZE / 2
    body = BRepPrimAPI_MakeBox(gp_Pnt(-half, -half, STANDOFF),
                               BODY_SIZE, BODY_SIZE, HEIGHT - STANDOFF).Shape()
    bevel = BRepFilletAPI_MakeChamfer(body)
    edges = TopExp_Explorer(body, TopAbs_EDGE)
    while edges.More():
        edge = TopoDS.Edge_s(edges.Current())
        curve = BRepAdaptor_Curve(edge)
        a, b = curve.Value(curve.FirstParameter()), curve.Value(curve.LastParameter())
        if abs(a.Z() - HEIGHT) < 1e-8 and abs(b.Z() - HEIGHT) < 1e-8:
            bevel.Add(0.08, edge)
        edges.Next()
    body = bevel.Shape()

    prototype = make_terminal()
    terminals = []
    for side in range(4):
        for i in range(32):
            move = gp_Trsf()
            move.SetTranslation(gp_Vec(0, (15.5 - i) * PITCH, 0))
            shifted = BRepBuilderAPI_Transform(prototype, move, True).Shape()
            rotate = gp_Trsf()
            rotate.SetRotation(gp_Ax1(gp_Pnt(), gp_Dir(0, 0, 1)), side * math.pi / 2)
            terminals.append(BRepBuilderAPI_Transform(shifted, rotate, True).Shape())

    e = EXPOSED_PAD_SIZE / 2
    exposed_pad = prism([(-e, -e), (e, -e), (e, e), (-e + 0.6, e), (-e, e - 0.6)], TERMINAL_HEIGHT)
    # Remove the metal cavities from the molding: no interpenetrating solids.
    body = BRepAlgoAPI_Cut(body, compound(terminals + [exposed_pad])).Shape()
    dot = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-5.5, 5.5, 0.80), gp_Dir(0, 0, 1)), 0.22, 0.10).Shape()
    body = BRepAlgoAPI_Cut(body, dot).Shape()

    # Quantity_TOC_RGB is linear RGB, so use a low reflectance for black epoxy.
    parts = [('Molded_body', body, (0.025, 0.025, 0.030))]
    parts += [(f'Pin_{i:03d}', shape, (0.60, 0.62, 0.65)) for i, shape in enumerate(terminals, 1)]
    parts += [('Exposed_pad_129', exposed_pad, (0.60, 0.62, 0.65))]
    for name, shape, _ in parts:
        assert BRepCheck_Analyzer(shape).IsValid(), f'Invalid shape: {name}'
        assert count_solids(shape) == 1, f'Expected one solid: {name}'
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(shape, props)
        assert props.Mass() > 0, f'Nonpositive volume: {name}'
    assert len(parts) == 130
    return parts


def write_step(parts, path):
    doc = TDocStd_Document(TCollection_ExtendedString(NAME))
    shapes = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    colors = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    assembly = shapes.NewShape()
    TDataStd_Name.Set_s(assembly, TCollection_ExtendedString(NAME))
    for name, shape, rgb in parts:
        definition = shapes.AddShape(shape, False)
        TDataStd_Name.Set_s(definition, TCollection_ExtendedString(name))
        colors.SetColor(definition, Quantity_Color(*rgb, Quantity_TOC_RGB), XCAFDoc_ColorGen)
        instance = shapes.AddComponent(assembly, definition, TopLoc_Location())
        TDataStd_Name.Set_s(instance, TCollection_ExtendedString(name))
    shapes.UpdateAssemblies()
    Interface_Static.SetCVal_s('write.step.schema', 'AP214IS')
    Interface_Static.SetCVal_s('write.step.unit', 'MM')
    writer = STEPCAFControl_Writer()
    writer.SetColorMode(True)
    writer.SetNameMode(True)
    assert writer.Transfer(doc, STEPControl_AsIs), 'STEP transfer failed'
    assert writer.Write(str(path)) == IFSelect_RetDone, 'STEP write failed'


def verify_step(path):
    reader = STEPControl_Reader()
    assert reader.ReadFile(str(path)) == IFSelect_RetDone
    reader.TransferRoots()
    shape = reader.OneShape()
    assert BRepCheck_Analyzer(shape).IsValid(), 'Exported STEP is invalid'
    assert count_solids(shape) == 130, 'Expected body + 128 terminals + EP'
    actual = bounds(shape)
    expected = (-6.15, -6.15, 0, 6.15, 6.15, HEIGHT)
    assert all(abs(a - b) < 1e-6 for a, b in zip(actual, expected)), actual
    print('Verified STEP: 130 valid solids; 12.3 x 12.3 x 0.85 mm; seating plane Z=0.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path(__file__).with_name(NAME + '.step'))
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    write_step(build_parts(), args.output)
    verify_step(args.output)
    print(args.output)


if __name__ == '__main__':
    main()
