# Kinematics Generator

Set up the kinematics of a mechanism directly on its CAD model, and generate its equations of motion symbolically with the Moving Frame Method.

The repository has two parts:

- **Kinematic Configurer** (```kmatic_cfg.py```): a desktop app built on Qt and Open CASCADE.
You load a STEP assembly, define the kinematic tree (ground, parents, body frames, motion links, limits & gravity), and export it.

- **MFM Library** (```MFM/```): a Python library that turns that description into the symbolic matrices of the equations of motion.

The app also uses the library directly, to show the matrices in a LaTeX view and to run a small RK4 preview simulation under gravity.

![UI Preview](./UI.png)

---

## Features

**Kinematic Configurer**

- Opens STEP assemblies. Each top-level component of the assembly becomes one rigid body, keeping its name from CAD.
- Object tree with parenting, renaming, hiding and deleting bodies, plus each body's mass and motion link.
- Body frames at each body's centre of mass, which can be oriented to the normal or axis of a picked face.
- Revolute and prismatic motion links picked from cylindrical or flat faces, with limits, axis flipping, and free rotation for revolute joints.
- A ground body with a gravity direction ($\pm$ e1,$\pm$ e2,$\pm$ e3)
- Joint sliders that animate the chain, with children following their parents.
- Project files (```.kin```) with the STEP model embedded, so a setup can't drift from its geometry.
- Kinematics export (.json) in SI units for the MFM library or other tools.
- A Matrices tab that shows per-body matrices ($E, \Psi, \Omega$) and whole-chain matrices ($B,\dot B,M,D,M^*,N^*$) as LaTeX.
- An RK4 preview simulation under gravity, with light damping, joint limits as plastic impacts, and a "virtual servo" when you drag a joint's slider while it runs.

**MFM library**

- SE(3) building blocks ($E,E^{-1},\text{Ad},\text{ad},T$).
- Revolute and prismatic joints (pre- and post-rotated).
- Chains of moving frames, including massless frames, with B built as $[B]_{a,k} = [T^{(a)}][\mathrm{Ad}_{(a\leftarrow k)}]\{\Psi^{(k)}\}$.
- $[\dot B]$ from the Lie algebra adjoint, without differentiating B symbolically.
- $[M^*] = [B]^T[M][B]$ and $[N^*] = [B]^T([M][\dot B] + [D][M][B])$.
- A reader for the exported JSON, and a numeric RK4 simulator.
- A test suite that checks every part against independent references.

---

## Installation

The app is developed and tested on Windows, with conda (e.g [Miniforge](https://github.com/conda-forge/miniforge))

```bat
conda create -n occ -c conda-forge python=3.12 pythonocc-core pyqt pyqtwebengine python-symengine sympy numpy pytest
conda activate occ
```

**KaTeX** (for the Matrices tab): download a release from the [KaTeX GitHub page](https://github.com/KaTeX/KaTeX/releases) and put the `katex` folder (with `katex.min.js`,
`katex.min.css` and `fonts/`) next to `kmatic_cfg.py`

---

## Running the app

```bat
conda activate occ
python kmatic_cfg.py
```

To open a STEP file at startup, pass its path:

```bat
python kmatic_cfg.py C:/path/to/model.stp
```

---

## File formats

### Project files (`.kin`)

A zip file containing:

- `model.step`: the STEP model, exactly as it was loaded
- `project.json`: bodies (by their position in the STEP file), names, parents, ground, densities, frame orientations, motion links with limits, and gravity

The STEP is embedded so that a project always matches its geometry. To change the CAD model, set the project up again from the new STEP file.

### Kinematics export (`.json`)

Everything in SI units, with all values at the rest pose (q = 0)

```json
{
  "format": 1,
  "units": {"length": "m", "mass": "kg", "angle": "rad"},
  "gravity": {"axis": 3, "sign": -1},
  "frames": [
    {
      "name": "L1",
      "parent": null,
      "R_rel": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
      "p_rel": [x, y, z],
      "joint": {
        "type": "revolute",
        "axis": 3,
        "sign": 1,
        "rotation": "post",
        "s_cm_from_joint": [x, y, z],
        "s_joint_from_parent_cm": [x, y, z],
        "min": -1.57,
        "max": 1.57
      },
      "mass": 0.045,
      "inertia": [[...], [...], [...]]
    }
  ]
}
```

## MFM Library

| Module | Contents |
| --- | --- |
| `lie.py` | `skew`, `make_E`, `inv_E`, `Ad`, `ad`, `transmute`, `vee`, ...|
| `joints.py` | Relative transforms $E(q)$ and {$\Psi$} for revolute and prismatic joints |
| `chain.py` | `Frame`, `Chain`: E, Ad, twists, B and Ḃ |
| `dynamics.py` | `Dynamics`: M, D, M\*, N\* |
| `loader.py` | `load_kinematics(path)`, `chain_from_dict(data)` |
| `simulate.py` | `Simulator`: gravity forces, numeric RK4 |

### Conventions

- Each frame sits at its body's centre of mass.
- Twists in column form are ordered $\{\Omega\} = \{v;\ \omega\}$, linear part first.
- $E$ maps child-frame coordinates to parent-frame coordinates.
- $\{\dot X\}$ holds, per body with mass, $\{\dot x_c$ (inertial)$;\ \omega$ (body)$\}$.

### Example

```python
from MFM.loader import load_kinematics
from MFM.dynamics import Dynamics
 
chain, gravity = load_kinematics("my_robot.json")
dyn = Dynamics(chain)
 
print(dyn.B.shape)       # (6 x bodies with mass, number of coordinates)
print(dyn.M_star)        # symbolic in q1, q2, ...
print(dyn.N_star)        # symbolic in q1, ... and qd1, ...
```
