"""Reading CAD files: STEP assemblies into named bodies. No Qt in here."""
from OCC.Core.STEPCAFControl import STEPCAFControl_Reader
from OCC.Core.TDocStd import TDocStd_Document
from OCC.Core.XCAFDoc import XCAFDoc_DocumentTool
from OCC.Core.TDF import TDF_LabelSequence, TDF_Label
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_FACE
from OCC.Core.TopoDS import topods
from OCC.Core.GeomAbs import GeomAbs_Sphere
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
import json, zipfile

def write_kin(path, step_bytes, project):
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("model.step", step_bytes)
        z.writestr("project.json", json.dumps(project, indent=2))

def read_kin(path):
    with zipfile.ZipFile(path,"r") as z:
        data = json.loads(z.read("project.json"))
        step_bytes = z.read("model.step")
    if data.get("format") != 1:
        raise ValueError(f"Unsupported project format: {data.get('format')}")
    return data, step_bytes

## Read Step Body
def read_step_bodies(path):
    doc = TDocStd_Document("step-doc")
    shape_tool = XCAFDoc_DocumentTool.ShapeTool(doc.Main())
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(path) != IFSelect_RetDone:
        raise RuntimeError(f"Could not read {path}")
    reader.Transfer(doc)

    bodies = []
    roots = TDF_LabelSequence()
    shape_tool.GetFreeShapes(roots)
    root = roots.Value(1)

    if not shape_tool.IsAssembly(root):
        return [(root.GetLabelName(), shape_tool.GetShape(root))]

    components = TDF_LabelSequence()
    shape_tool.GetComponents(root, components)
    for i in range(1, components.Length() + 1):
        comp = components.Value(i)
        name = comp.GetLabelName()
        if not name:
            ref = TDF_Label()
            shape_tool.GetReferredShape(comp, ref)
            name = ref.GetLabelName()
        bodies.append((name, shape_tool.GetShape(comp)))
    return bodies

# Centre of spherical face
def sphere_centres(shape):
    centres = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        surface = BRepAdaptor_Surface(topods.Face(explorer.Current()))
        if surface.GetType() == GeomAbs_Sphere:
            centre = surface.Sphere().Location()
            centres.append([centre.X(),centre.Y(),centre.Z()])
        explorer.Next()
    return centres