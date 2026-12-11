# Kinematics Generator

Set up the kinematics of a mechanism directly on its CAD model, generate its equations of motion symbolically with the Moving Frame Method, simulate it, and drive real hardware with the same model.

The repository holds three apps on top of a shared set of modules:

- **Kinematic Configurer** (`kmatic_cfg.py`): load a STEP assembly, define the kinematic tree (ground, parents, body frames, motion links, limits and gravity), save it as a project and export it.
- **Kinematic Simulator** (`kmatic_sim.py`): open a project and run its dynamics in real time, with live plots.
- **Stewart platform control** (`stewart/`, in progress): the closed-loop controller, encoder handling and firmware for a six-legged Stewart platform, with a Qt app and a 3D digital twin to follow.

Underneath sits the **MFM library** (`MFM/`), which turns a kinematic description into the symbolic matrices of the equations of motion, and evaluates them numerically.

![UI Preview](./UI.png)

---

## Repository layout

| Path | Contents |
| --- | --- |
| `kmatic_cfg.py` | The configurator app |
| `kmatic_sim.py` | The simulator app |
| `scene.py` | What both apps show: bodies, placement from joint values, frames, axes, gravity, projects |
| `model.py` | `Body`, `Joint` and small conversion helpers (no Qt) |
| `step_io.py` | Reading STEP assemblies and `.kin` project files |
| `preferences.py` | Settings shared by the apps, and the Preferences dialog |
| `widgets.py` | Shared Qt widgets: the 3D viewer, the view toolbar |
| `plot.py` | Live plots for the simulator (pyqtgraph) |
| `sim_engine.py` | The simulation engine: systems, force elements, recorder (no Qt) |
| `MFM/` | The Moving Frame Method library and its tests |
| `stewart/` | The Stewart platform package, its firmware (`stewart/firmware/`) and tests |

Shared code never logs or shows dialogs: it raises an error or returns a result, and the apps decide how to show it.

---

## Features

**Kinematic Configurer**

- Opens STEP assemblies. Each top-level component becomes one rigid body, keeping its name from CAD.
- Object tree with parenting, renaming, hiding and deleting bodies, plus each body's mass and motion link.
- One body menu, the same in the tree and in the 3D view. Parents can be picked in either.
- Body frames at each body's centre of mass, oriented to the normal or axis of a picked face.
- Revolute and prismatic motion links picked from cylindrical or flat faces, with limits, axis flipping, and free rotation for revolute joints.
- Massless frames, for universal, spherical and planar joints built from simple ones.
- A ground body with a gravity direction (±e1, ±e2, ±e3).
- Joint sliders that animate the chain, with children following their parents.
- Project files (`.kin`) with the STEP model embedded, so a setup can't drift from its geometry.
- Kinematics export (`.json`) in SI units for the MFM library or other tools.
- A Matrices tab with per-body matrices ($E, \Psi, \Omega$) and whole-chain matrices ($B, \dot B, M, D, M^*, N^*$) as LaTeX.
- An RK4 preview simulation under gravity, with light damping, joint limits as plastic impacts, and a "virtual servo" when you drag a joint's slider while it runs.
- Preferences for colours, frame and axis sizes, and simulation settings, plus a view toolbar with standard views and visibility toggles.

**Kinematic Simulator**

- Opens `.kin` projects and shows them with the same scene as the configurator.
- Start, pause and stop, running on real time with a time scale (0.1× to 2×) and a readout of the rate actually achieved when the model can't keep up.
- Live plots over the 3D view: pick a signal per plot (position, velocity, torque or force of any motion link, in degrees and millimetres), and add or remove plots as needed.
- Built on `sim_engine.py`, which steps in whole time steps without losing time between frames, sums force elements per chain, and records every state for plots and playback.

**MFM library**

- SE(3) building blocks ($E, E^{-1}, \mathrm{Ad}, \mathrm{ad}, T$).
- Revolute and prismatic joints (pre- and post-rotated).
- Chains and trees of moving frames, including massless frames, with B built as $[B]_{a,k} = [T^{(a)}][\mathrm{Ad}_{(a\leftarrow k)}]\{\Psi^{(k)}\}$.
- $[\dot B]$ from the Lie algebra adjoint, without differentiating $B$ symbolically.
- $[M^*] = [B]^T[M][B]$ and $[N^*] = [B]^T([M][\dot B] + [D][M][B])$.
- A numeric model (`NumericModel`) that evaluates $M^*$, $N^*$ and the gravity forces at any state, with forward dynamics and inverse dynamics $\tau = M^*\ddot q + N^*\dot q - F^*$.
- Force elements (joint damping, servo) with a common `generalized_force(q, qd, t)` interface.
- An RK4 simulator with hard stops at joint limits, and a reader for the exported JSON.

**Stewart platform** (in progress)

- `geometry.py`: joint layout, inverse kinematics and forward kinematics (Newton's method).
- `protocol.py`: the byte protocol to the Raspberry Pi Pico (version 2), with no serial port inside, so it is tested directly against the firmware's own code.
- `pico_sim.py`: a simulated Pico that speaks the same bytes, with switchable faults (a stalled leg, slipping steps, a reboot), for tests, dry runs and working without the hardware.
- `link.py`: the serial connection with a reader thread and a protocol version check.
- `encoders.py`: encoder counts to leg lengths, the home reference, and recovering it after a Pico reboot.
- `firmware/`: MicroPython for the Pico: step pulses for six motors, six AS5600 encoders behind an I2C multiplexer with turn counting, and a command timeout that stops the motors if the PC goes quiet.

---

## Theory

The library implements the Moving Frame Method. The angular velocity recursion behind $[D]$ is standard in the method. The adjoint-based formulation, with $\Psi$, $\mathrm{Ad}$, $\mathrm{ad}$ and $T$, and the general forms of $[B]$ and $[\dot B]$ built from it, are the author's own contributions.

Every part of the library is checked against independent references: Lagrange's equations, known answers (pendulum, two-link arm, pendulum period, a damped joint's exponential decay, a pendulum's holding torque), and round trips between forward and inverse dynamics.

---

## Installation

Developed and tested on Windows, with conda (for example [Miniforge](https://github.com/conda-forge/miniforge)):

```bat
conda create -n occ -c conda-forge python=3.12 pythonocc-core pyqt pyqtwebengine python-symengine sympy numpy pytest pyqtgraph pyserial
conda activate occ
```

**KaTeX** (for the Matrices tab): download a release from the [KaTeX GitHub page](https://github.com/KaTeX/KaTeX/releases) and put the `katex` folder (with `katex.min.js`, `katex.min.css` and `fonts/`) next to `kmatic_cfg.py`.

---

## Running

```bat
conda activate occ
python kmatic_cfg.py
python kmatic_sim.py
```

Both take a file to open at startup: a STEP file for the configurator, a `.kin` project for the simulator.

```bat
python kmatic_cfg.py C:/path/to/model.stp
python kmatic_sim.py C:/path/to/project.kin
```

### Tests

From the repository folder:

```bat
pytest
```

This runs the MFM library's tests, the engine's, and the Stewart package's (one configuration in `pytest.ini` covers all of them).

---

## File formats

### Project files (`.kin`)

A zip file containing:

- `model.step`: the STEP model, exactly as it was loaded
- `project.json`: bodies (by their position in the STEP file), names, parents, ground, densities, frame orientations, massless frames, motion links with limits, and gravity

The STEP is embedded so that a project always matches its geometry. To change the CAD model, set the project up again from the new STEP file.

### Kinematics export (`.json`)

Everything in SI units, with all values at the rest pose (q = 0):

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

Massless frames have `"mass": null` and `"inertia": null`.

### Encoder calibration (`encoder_cal.json`)

Per leg: `sign` (+1 if the counts rise as the leg extends), `mm_per_rev` (leg travel per motor turn), `home_raw` (the shaft angle, 0 to 4095, at home) and `enc_index` (which encoder in the Pico's frame belongs to the leg).

### Pico protocol (version 2)

Every message keeps the top bit of its first byte clear and sets it on every byte after, so either side can find the next message after a lost byte.

| Direction | Message | Bytes |
| --- | --- | --- |
| PC → Pico | command byte + six 21-bit words, 7 bits per byte | 19 |
| | `0x10` ON, `0x11` OFF, `0x12` MOTOR, `0x14` READ, `0x15` DIAG | |
| | MOTOR word: bit 20 on, bit 19 direction, bits 0–18 rate (steps/s) | |
| Pico → PC | ON reply: `0x01` + protocol version | 2 |
| | OFF reply: `0x02` | 1 |
| | encoder frame: `0x20`, six counts, session id, status, checksum | 24 |
| | diagnostics frame: `0x21`, per-leg magnet status, gain and errors, channels, checksum | 28 |

The PC refuses to drive a Pico that reports a different protocol version. Copy `stewart/firmware/` to the Pico after any change to the protocol.

---

## MFM Library

| Module | Contents |
| --- | --- |
| `lie.py` | `skew`, `make_E`, `inv_E`, `Ad`, `ad`, `transmute`, `vee`, ... |
| `joints.py` | Relative transforms $E(q)$ and $\{\Psi\}$ for revolute and prismatic joints |
| `chain.py` | `Frame`, `Chain`: E, Ad, twists, B and Ḃ |
| `dynamics.py` | `Dynamics`: M, D, M\*, N\* |
| `numeric.py` | `NumericModel`: M\*, N\* and gravity forces at a state; forward and inverse dynamics |
| `forces.py` | Force elements: `JointDamping`, `Servo` |
| `loader.py` | `load_kinematics(path)`, `chain_from_dict(data)` |
| `simulate.py` | `Simulator`: numeric RK4 with hard stops at joint limits |

### Conventions

- Each frame sits at its body's centre of mass.
- Twists in column form are ordered $\{\Omega\} = \{v;\ \omega\}$, linear part first.
- $E$ maps child-frame coordinates to parent-frame coordinates.

### Example

```python
import numpy as np
from MFM.loader import load_kinematics
from MFM.dynamics import Dynamics
from MFM.numeric import NumericModel

chain, gravity = load_kinematics("my_robot.json")
dyn = Dynamics(chain)

print(dyn.B.shape)       # (6 x bodies with mass, number of coordinates)
print(dyn.M_star)        # symbolic in q1, q2, ...
print(dyn.N_star)        # symbolic in q1, ... and qd1, ...

model = NumericModel(dyn, gravity)
n = len(dyn.q)
M, N, F = model.evaluate(np.zeros(n), np.zeros(n))
tau = model.inverse_dynamics(np.zeros(n), np.zeros(n), np.zeros(n))   # holding torques
```

---

## Roadmap

The end goal is a physics sandbox around configurable mechanisms: open chains, Stewart platforms, payloads and free bodies with contact. Trajectories are verified in it, then exported to real controllers, which can also run the model live.

- **Stewart platform app**: one controller for every motion source (timeline, SpaceMouse, waves), tested against the simulated Pico; a Qt app with a live 3D digital twin of the platform.
- **Simulator**: panels for bodies, initial conditions, joint elements (friction, motors) and forces; dragging bodies with the mouse; full-history plots with CSV export; a playback slider.
- **Sandbox physics**: free bodies, ground contact with friction, collision detection and contact impulses, constraints for closed loops and grasping, the Stewart platform and a rope in the simulator.
- **Control**: trajectory generation verified against the full dynamics, export to control systems (including C code generated from the symbolic model), and live model-based control from encoder feedback.

---

## License

To be decided.