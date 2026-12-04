"""Reading CAD files: STEP assemblies into named bodies. No Qt in here."""
from OCC.Core.STEPCAFControl import STEPCAFControl_Reader
from OCC.Core.TDocStd import TDocStd_Document
from OCC.Core.XCAFDoc import XCAFDoc_DocumentTool
from OCC.Core.TDF import TDF_LabelSequence, TDF_Label
from OCC.Core.IFSelect import IFSelect_RetDone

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