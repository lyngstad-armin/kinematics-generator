""" Read JSON Kinematics exported by the viewer"""
import json
import symengine as se
from .lie import make_E
from .chain import Frame, Chain

def clean(x, tol = 1e-12):
    """
    Round floating point numbers
    """
    for exact in (0, 1, -1):
        if abs(x - exact) < tol:
            return exact
    return x

def matrix(values):
    "JSON list (or list of lists) -> column vector (or matrix)"
    if isinstance(values[0], list):
        return se.Matrix([[clean(v) for v in row] for row in values])
    return se.Matrix([clean(v) for v in values])

def load_kinematics(path, check_tol = 1e-9):
    with open(path) as f:
        data = json.load(f)
    return chain_from_dict(data, check_tol)

def chain_from_dict(data,check_tol = 1e-9):
    if data.get("format") != 1:
        raise ValueError(f"Unsupported kinematics format: {data.get('format')}")

    frames = []
    for fd in data["frames"]:
        R0, p0 = matrix(fd["R_rel"]), matrix(fd["p_rel"])
        j = fd["joint"]
        joint_args = {}
        if j is not None:
            joint_args = {"joint": j["type"], "axis": (j["axis"], j["sign"]),
                        "rotation": j.get("rotation", "post")}
            if j["type"] == "revolute":
                s = matrix(j["s_cm_from_joint"])
                joint_args["s"] = s
                
                # Consistency check
                if "s_joint_from_parent_cm" in j:
                    diff = p0 - (matrix(j["s_joint_from_parent_cm"])+R0*s)
                    if max(abs(float(diff[i])) for i in range(3)) > check_tol:
                        raise ValueError(f"{fd['name']}: p_rel doesn't match the joint offsets")
        
        inertia = None if fd["inertia"] is None else matrix(fd["inertia"])
        frame = Frame(name=fd["name"], parent=fd["parent"], E0 = make_E(R0,p0), mass = fd["mass"],
                    inertia=inertia, **joint_args)
        if j is not None and j["min"] is not None:
            frame.limits = (j["min"], j["max"])
        else:
            frame.limits = None
        frames.append(frame)

    g = data.get("gravity")
    gravity = (g["axis"],g["sign"]) if g is not None else None
    return Chain(frames), gravity