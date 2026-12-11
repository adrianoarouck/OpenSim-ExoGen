# OpenSim-ExoGen

Generator of human + exoskeleton models for OpenSim and MuJoCo, focused on the exoskeleton's parameters.

*Leia em português: [README.pt-BR.md](README.pt-BR.md)*

## exo_builder — configurable exoskeleton for OpenSim and MuJoCo models

Adds an exoskeleton (direct joint actuation) around a human model from a YAML file
(OpenSim `.osim`, or MuJoCo MJCF with the same human and the same exo; see
[MuJoCo backend](#mujoco-backend)), models the human–exo interface (cuffs, pelvic belt, foot binding,
ground contact) and computes the interaction forces.

## Layout

```
exo_builder/        package (config, layout, IR, CLI); see "Architecture" below
  opensim_backend/  OpenSim adapter, emitter, analysis and exo kinematics fit
  mujoco_backend/   MuJoCo human (converted skeleton), MJCF emitter, analysis and fit
  presets/          ready-made exos in YAML
  viewer/           web viewer
examples/           moco_track_exo.py (MocoTrack with an exo)
tests/              pytest
models/             subject_walk_contact.osim (base human model) + Geometry/ (.vtp meshes)
  mujoco/           the same human converted for MuJoCo (.skeleton.json + human-only .xml)
data/walking/       gait data: MARKERS (.trc), MOCAP-IK (.mot), FORCE-MOT, SETUP-ID, SO-results
legacy/             scripts, models, setups and outputs of the old workflow (see legacy/README.md)
```

### Architecture

The generator is split so that each simulator only needs its own adapter, emitter
and analysis (OpenSim and MuJoCo today):

```
human model --backend human adapter--> HumanSnapshot --landmarks.py--> Landmarks
config + Landmarks --layout.py + interaction.py--> ExoIR (ir.py)
ExoIR --backend emitter--> simulator model (opensim_backend/emitter.py -> .osim,
                                           mujoco_backend/emitter.py -> MJCF)
```

`ir.py`, `landmarks.py`, `layout.py`, `interaction.py`, `config.py`, `geometry.py`
and `analysis.py` (common load format, summaries, plots) do not import OpenSim
(`tests/test_ir.py` checks this). The IR is a list of bodies, frames, shapes,
joints, coordinate forces, bushings, welds and contacts in the human model's
ground frame and body frames, in SI units. `opensim_backend/` holds everything
that talks to OpenSim; the old module paths (`exo_builder.analysis`,
`exo_builder.kinematics`, `exo_builder.human`, ...) still work. The viewer talks to
a `Session` interface (`viewer/session.py`, with the JSON contract of the page);
`viewer/opensim_session.py` and `viewer/mujoco_session.py` implement it and
`--backend` chooses one at startup. `import exo_builder` works without OpenSim (then
only the MuJoCo backend is available).

## Installation

### Requirements

| Package | Needed for | Tested with |
|---|---|---|
| Python | everything | 3.11 (Windows, conda) and 3.13 (Linux) |
| [OpenSim](https://opensim.stanford.edu/) Python bindings (`opensim`, includes Moco) | the OpenSim backend and its viewer, Moco, `convert-human`, `.osim` export, the tests | 4.6; the API contract tests also pass on 4.5 |
| numpy | everything | 2.5.3 |
| scipy | `fit` (exo kinematics, `scipy.optimize`) | 1.18.1 |
| PyYAML | reading/writing exo configs | 6.0.3 |
| matplotlib | `forces --plot` only | 3.11.2 |
| pytest | running the tests | 9.2.0 |
| [MuJoCo](https://mujoco.org/) (`mujoco`, optional) | the MuJoCo backend and its viewer, `.xml` export (`pip install -e ".[mujoco]"`) | 4.1.0; also checked on 3.7.0 (minimum) |

**Which simulator do you need?** Either one is enough to build exos and see them in the
viewer:

| You install | You can use |
|---|---|
| OpenSim | everything except the MuJoCo backend: `.osim` models, `fit`, `forces`, viewer, Moco, tests |
| OpenSim + MuJoCo (recommended) | everything, including exporting MJCF from the OpenSim viewer and converting your own human model for MuJoCo |
| MuJoCo only | the MuJoCo backend on the bundled (already converted) human: `build --backend mujoco`, `forces MODEL.xml`, `viewer --backend mujoco`, `.xml` export. Not: `.osim` models, `fit`, Moco, `convert-human`, the tests (they compare with OpenSim) |

The "tested with" versions are the ones of the last full test run (135 tests, Linux,
Python 3.13, `opensim` 4.6 wheel from PyPI, `mujoco` 4.1.0). On Windows the project is developed in a
conda environment with OpenSim 4.6 and Python 3.11. The package declares
`requires-python >= 3.9` and no upper bounds; OpenSim 4.6 is the reference version.

The viewer needs no extra Python package (it uses the standard library HTTP server).
The browser page loads [three.js](https://threejs.org/) 0.160.0 from the jsdelivr CDN,
so the browser needs internet access.

### Recommended environment: conda

OpenSim's Python bindings are distributed on the `opensim-org` conda channel. This is
the setup the project is developed with:

```bash
conda create -n opensim46 python=3.11
conda activate opensim46
conda install -c opensim-org opensim=4.6

git clone https://github.com/adrianoarouck/OpenSim-ExoGen.git
cd OpenSim-ExoGen
pip install -e ".[test]"                        # exo_builder + scipy, pyyaml, matplotlib, pytest
```

`pip install -e .` installs the package in editable mode and adds the `exo-builder`
command (same as `python -m exo_builder`). Installing is optional: every command below
also works from the project root without it, as long as the dependencies are present.

Add MuJoCo to the same environment (optional, see the table above; `mujoco` comes
from PyPI, also inside conda):

```bash
pip install -e ".[test,mujoco]"
```

Check the installation:

```bash
python -c "import exo_builder, opensim; print(opensim.GetVersionAndDate())"
python -c "import exo_builder, mujoco; print(mujoco.__version__)"     # if you added MuJoCo
python -m pytest            # ~1-2 min; the MuJoCo tests are skipped without mujoco
```

On Windows, if another OpenSim install is on the system `PATH` or Moco fails to find
Ipopt, read [Environment issues](#environment-issues).

### Alternative: pip only (Linux)

There is also an `opensim` 4.6 wheel on PyPI. It is what the automated test runs use,
on Linux x86_64 (Moco included):

```bash
python -m venv .venv && source .venv/bin/activate
pip install opensim==4.6
pip install -e ".[test,mujoco]"                 # drop ",mujoco" if you do not need MuJoCo
```

### Alternative: MuJoCo only (any OS)

MuJoCo has wheels on PyPI for Windows, macOS and Linux, so this works without conda:

```bash
python -m venv .venv
source .venv/bin/activate                      # Windows: .venv\Scripts\activate
git clone https://github.com/adrianoarouck/OpenSim-ExoGen.git
cd OpenSim-ExoGen
pip install -e ".[mujoco]"
python -m exo_builder build full_bilateral --backend mujoco -o subject_full_exo.xml
```

What works this way is in the table above. A command that needs OpenSim stops with a
message saying so (and what to use instead).

### Golden rule

> The first import of any script must be `import exo_builder`.
> On Windows with OpenSim 4.6 it works around three DLL conflicts that crash the
> process or Moco (see [Environment issues](#environment-issues)).

## Usage

Run the commands below from the project root (the default paths point to `models/`
and `data/`). `python -m exo_builder` and `exo-builder` are the same command. The
OpenSim workflow comes first; [MuJoCo quick start](#mujoco-quick-start) has the MuJoCo one.

### Command line

```bash
python -m exo_builder presets                                    # list bundled presets
python -m exo_builder build hip_bilateral --model models/subject_walk_contact.osim -o subject_hip_exo.osim
python -m exo_builder fit subject_hip_exo.osim data/walking/MOCAP-IK/walking1.mot -o walking1_exo.mot
python -m exo_builder forces subject_hip_exo.osim walking1_exo.mot -o walking1_cuffs.sto --plot cuffs.png
```

| Command | What it does | Options |
|---|---|---|
| `presets` | lists the presets in `exo_builder/presets/` | |
| `build CONFIG --model HUMAN.osim -o OUT.osim` | adds the exo described by `CONFIG` (preset name or YAML path) to the human model | `--name` model name, `--info FILE.json` build info (couplings, warnings) |
| `fit MODEL.osim MOTION.mot -o OUT.mot` | exo coordinates for a human motion (IK result), see [Exo kinematics](#exo-kinematics-from-human-kinematics) | `--step N` use every N-th frame |
| `forces MODEL.osim MOTION.mot -o OUT.sto` | cuff/belt/binding loads along a motion that has human **and** exo coordinates (e.g. from `fit`) | `--plot FILE.png`, `--no-speeds` ignore damping |
| `build CONFIG --backend mujoco -o OUT.xml` | the same exo on the MuJoCo human, as MJCF | `--model SKELETON.json` (default: the bundled converted model), `--name`, `--info` |
| `forces MODEL.xml MOTION.mot -o OUT.sto` | MuJoCo: fits the exo to each frame of a **human** motion, then the loads, with damping from finite-difference speeds like the OpenSim one | `--no-speeds` (elastic only), `--step N` (speeds over the used frames: 1 matches OpenSim best), `--plot` |
| `convert-human HUMAN.osim -o OUT.skeleton.json` | one-time conversion of a human `.osim` for the MuJoCo backend (needs OpenSim; also writes a human-only `.xml`) | |

A typical workflow: copy a preset (or
[full_bilateral.yaml](exo_builder/presets/full_bilateral.yaml), the commented
template), edit it (see [Describing an exo](#describing-an-exo-yaml)) or tune it in the
viewer, then `build` → `fit` → `forces`, or use the `.osim` in OpenSim
(ID/SO/Moco).

### Python

```python
import exo_builder                       # first!
import opensim as osim
model, info = exo_builder.build_exo("models/subject_walk_contact.osim", "my_exo.yaml")
model.printToXML("human_with_exo.osim")
print(info["couplings"], info["warnings"])
```

`build_exo` accepts a human model (path or `osim.Model`) and a preset name, a YAML
path or a dict. The other building blocks are
`exo_builder.kinematics.fit_exo_to_motion` and
`exo_builder.analysis.coupling_loads` / `coupling_loads_over_motion`. The MuJoCo
equivalent (`exo_builder.build_mjcf`) is in [MuJoCo backend](#mujoco-backend).

### MuJoCo quick start

```bash
# 1. the exo on the MuJoCo human, as MJCF (+ the resolved config, subject_full_exo.exo.yaml)
python -m exo_builder build full_bilateral --backend mujoco -o subject_full_exo.xml
# 2. look at it in MuJoCo's own viewer (on macOS: mjpython -m mujoco.viewer ...)
python -m mujoco.viewer --mjcf=subject_full_exo.xml
# 3. coupling loads along a human motion (the exo is fitted to each frame)
python -m exo_builder forces subject_full_exo.xml data/walking/MOCAP-IK/walking1.mot -o walking1_cuffs.sto --plot cuffs.png
# 4. or edit the exo interactively, computed by MuJoCo, and export .xml from the page
python -m exo_builder.viewer --backend mujoco --config full_bilateral
```

What the `.xml` holds, for using it in your own MuJoCo code:

* **Units and axes**: SI, Z up (OpenSim is Y up). Bodies, joints and coordinates keep
  their OpenSim names and values, so `data.joint("knee_angle_r").qpos` is the OpenSim
  knee angle; each OpenSim joint is a site with the same name.
* **Keyframe `default`**: the human's default pose (standing) with the exo fitted, every
  coupling at zero load. Start from it (`mujoco.mj_resetDataKeyframe(model, data, 0)`).
  As in the `.osim`, that pose has `pelvis_ty` = 0.93 m, which puts the feet 9 cm into
  the floor: before simulating with foot contact, raise `pelvis_ty` to about 1.023 m
  (feet on the floor, the value the viewer uses).
* **Actuators**: one motor per actuated exo DOF, `tau_exo_<dof>_<side>`, with
  `ctrlrange` [-1, 1] and `gear` = the DOF's `max_torque` (control 1 = full torque); the
  human only has the pelvis residual actuators of the `.osim` (`tau_pelvis_*`). No
  muscles: in a free simulation the human, with no controller, collapses, as an
  unactuated OpenSim model would. MuJoCo's viewer starts the simulation running: pause
  it (space) and load the keyframe to inspect the model at rest.
* **Couplings**: each cuff, belt or binding is a body `<coupling>_bushing` (e.g.
  `thigh_cuff_r_bushing`) whose 6 joints are the bushing deflection; their passive
  force is the cuff load. `exo_builder.mujoco_backend.analysis.coupling_loads` turns
  it into the same table as OpenSim (AP / axial / ML, in the cuff frame).
* **Look**: the MJCF draws the bones as simple capsules (the `.vtp` meshes are not in
  it; the web viewer shows them). Exo parts are visual only (no collisions).

Your own human model: convert its `.osim` once, on a machine with OpenSim, and pass
the skeleton to `build` / the viewer (the bundled model is already converted):

```bash
python -m exo_builder convert-human my_subject.osim -o models/mujoco/my_subject.skeleton.json
python -m exo_builder build full_bilateral --backend mujoco --model models/mujoco/my_subject.skeleton.json -o my_subject_exo.xml
python -m exo_builder.viewer --backend mujoco --model models/mujoco/my_subject.skeleton.json
```

### Viewer

```bash
python -m exo_builder.viewer --model models/subject_walk_contact.osim --config full_bilateral
python -m exo_builder.viewer --backend mujoco --config full_bilateral   # same page, MuJoCo model
```

Opens `http://127.0.0.1:8765/` in the browser. Options: `--backend opensim|mujoco`
(chosen at startup; restart the viewer to switch), `--model`, `--port`,
`--no-browser`. See [Viewer](#viewer-1).

### Moco example

```bash
python examples/moco_track_exo.py --preset hip_bilateral --t0 0.5 --t1 0.8
```

Options: `--preset` (name or YAML), `--model`, `--motion` (human IK `.mot`, default
`data/walking/MOCAP-IK/walking1.mot`), `--t0/--t1` (time window, s), `--mesh` (mesh
interval, s, default 0.05), `--max-iter` (Ipopt, default 500), `--out` (default
`results/moco_exo`). See [Moco](#moco).

## Describing an exo (YAML)

Every file is merged over the defaults in `exo_builder/config.py::DEFAULTS`, so you
only write what changes. The fully commented template is
[exo_builder/presets/full_bilateral.yaml](exo_builder/presets/full_bilateral.yaml).
Angles in degrees, SI elsewhere; `{s}` becomes `r`/`l`.

| Preset | What it is |
|---|---|
| `full_bilateral` | belt + hip (actuated flexion, passive adduction/rotation) + knee + ankle, both sides |
| `full_plate_contact` | same, but the foot plate carries the ground contact |
| `hip_bilateral` | belt + thighs, only hip flexion actuated |
| `hip_knee_left` | left side only, hip + knee |
| `knee_right` | right knee without belt (the thigh shell "floats", held only by its cuffs) |
| `ankle_bilateral` | shank shell + foot plate, no belt |

Editing examples:

```yaml
name: my_exo
sides: [r]                                  # unilateral
segments:
  foot: {enabled: false}                    # removes the foot (and the ankle joint)
  thigh:
    mass: 1.2
    cuffs:                                  # as many cuffs as you want
      - {name: thigh_prox, along_segment: 0.3, width: 0.06}     # 0 = hip, 1 = knee; width in m
      - name: thigh_dist
        along_segment: 0.8
        model: nonlinear
        stiffness_cubic: {anteroposterior: 2.0e+6}               # N/m³
joints:
  knee:
    misalignment: [0.0, 0.02, 0.0]          # exo axis 2 cm above the anatomical knee
    dofs:
      flexion: {max_torque: 60, limits: soft}
overrides:
  l: {segments: {thigh: {mass: 1.4}}}       # different value on the left side only
```

Chain rules: `pelvis → thigh → shank → foot`. Joints exist between consecutive
enabled segments (hip, knee, ankle). A segment whose parent is disabled becomes a
**floating root** (6-DOF joint to ground) held to the human only by its cuffs.
DOFs: `enabled` (otherwise locked), `actuated` (creates `tau_exo_*`, a
`CoordinateActuator` with `optimal_force = max_torque`),
`passive_stiffness/passive_damping` (torsional spring/damper at the joint),
`limits: clamp | soft | none`. The default axis (`axis: human`) is the one of the
matching human coordinate, so a positive exo angle equals a positive human angle.

### Human size

`human.size` scales the human model before the exo is fitted to it, so the bars,
cuff radii and joint centres follow:

```yaml
human:
  size: {height: 1.87, hip_width: 0.387, mass: 110.7}   # empty / null = as the model is
```

Every body is scaled along its Y axis (along the segment) by height / model height
and along X and Z (girth) by hip_width / model hip width; the foot length follows the
height. Segment masses keep their distribution and add up to `mass`. The model's own
stature is estimated from its hip height (hip = 0.530 × stature, Drillis & Contini as
given by Winter); its hip width is the distance between the hip centres plus the two
thigh radii. The viewer has 5% / 50% / 95% buttons: men of the US Army ANSUR II survey
(2012), stature 1.648 / 1.755 / 1.870 m, hip breadth 0.308 / 0.344 / 0.387 m, mass
64.4 / 84.6 / 110.7 kg. Each value is the percentile of that dimension alone, so
together they describe a small-and-light, a median and a tall-and-heavy subject, not
exact people.

## Human–exo interface

Each coupling is a pair of frames that coincide at the default pose (zero preload),
one on the human (`<name>_human`) and one on the exo (`<name>_exo`), linked by:

* `linear` → 6-DOF `BushingForce`; `nonlinear` → `ExpressionBasedBushingForce`
  (`F = k·d + cubic·d³`, or custom expressions in `delta_x..z`/`theta_x..z`);
* `weld` → `WeldConstraint` (rigid belt or foot).

Cuff frame directions (same for cuffs, the belt `attach` and the foot `binding`):

| Key | Axis | Positive direction |
|---|---|---|
| `anteroposterior` | X | forward |
| `longitudinal` | Y | along the segment, towards the proximal joint (up) |
| `mediolateral` | Z | to the right of the body |

Coupling parameters (per direction):

| Key | Unit | Meaning |
|---|---|---|
| `stiffness_translational` | N/m | stiffness against the exo sliding relative to the limb |
| `stiffness_rotational` | N·m/rad | stiffness against the exo rotating relative to the limb (about each axis) |
| `damping_translational` | N·s/m | damping of the relative velocity |
| `damping_rotational` | N·m·s/rad | damping of the relative angular velocity |
| `stiffness_cubic` | N/m³ | `nonlinear` only: F = k·d + k3·d³ |

Cuff: `along_segment` (0–1: 0 = proximal joint, 1 = distal joint), `width` (m),
`radius` (m or `auto`), `offset` (m, in the three directions). Every key, with its
unit and description, is in `PARAM_DOCS` (`exo_builder/config.py`), which also
drives the "?" tooltips of the viewer. Files using the old short names (`at`,
`ap/axial/ml`, `translational`, `cubic`, joint `stiffness/damping`) are migrated
automatically when loaded.

Default anteroposterior values: thigh k = 3283 N/m, b = 367 N·s/m; shank
k = 5645 N/m, b = 418 N·s/m
([doi:10.1007/s11071-022-07876-8](https://doi.org/10.1007/s11071-022-07876-8)).
The others (longitudinal, mediolateral, rotational, belt, foot binding) are
engineering estimates — tune them.

Foot (`segments.foot.mode`): `weld` (legacy), `bushing` (strap; only the human
touches the floor) or `plate_contact` (the human contact spheres push on a
half-space on top of the plate, and the plate gets its own spheres against the
floor, with the same parameters).

### Cuff models

`model` chooses how each cuff is modelled (set it in `cuff_defaults` or per cuff).
The tissue stiffness/damping keys above are used by `linear`, `nonlinear`, `ring`
and `sliding`; each model has its own block for the rest. Each option of the
viewer's `model` menu shows the same explanation and references.

| `model` | What it is | OpenSim elements | Sources |
|---|---|---|---|
| `linear` (default) | Kelvin-Voigt: 6-DOF spring ∥ damper between a limb point and an exo point; strap, skin and muscle lumped together | `BushingForce` | [1] calibrated in OpenSim, [2] default sagittal k/b, [3] best compromise of 32 models, [4] measured 6×6 stiffness |
| `nonlinear` | linear + cubic stiffening per direction (`F = k·d + k3·d³`) or custom expressions | `ExpressionBasedBushingForce` | [3] spring terms up to 3rd order |
| `ring` | two bodies in series: a ring body (the cuff's mass) held to the exo by a stiff **strap** spring-damper and to the limb by the **tissue** spring-damper; with damping it behaves like a standard linear solid (relaxation) | body `exo_<cuff>_ring` on a 6-DOF joint from the limb, bushings `<cuff>` (tissue) + `<cuff>_strap` | [5] straps as rigid bodies with soft links, [2] band + tissue springs |
| `sliding` | the ring slides along the limb axis and twists about it against smooth Coulomb friction (µ·N·tanh(v/v_t)); the tissue spring-damper links the ring to a **fixed point of the exo**, so the force point stays on the exo and moves along the leg | ring on a `CustomJoint` (`<cuff>_slide`, `<cuff>_twist`), `ExpressionBasedCoordinateForce` friction, bushing `<cuff>` | [6] Coulomb friction at the interface (µ = 0.5), [7] ~10 mm cuff slippage measured |
| `contact` | unilateral: rows of pads (spheres on the exo) press on planes tangent to the skin with compression-only Hertz contact, Hunt-Crossley damping and friction. The cuff can only push, so the strap acts by pulling the shell against the limb; `preload_force` is how tight the strap is; pads lift off, slide and tilt on their own; the shell side (`shell_arc`, centred on the bar) and the strap side have their own stiffness | `SmoothSphereHalfSpaceForce` `<cuff>_pad<row>_<k>` | [5] contact nodes with normal + Coulomb forces, [8] discretised straps with nonlinear contact, friction and strap tension, [6] unilateral normal force, [9] Hunt-Crossley |

Notes:

* The `ring` series combination and the `sliding` slide/twist joint are
  compositions of the elements above, not a model calibrated as a whole in one
  paper. Default values of the strap, friction and pads are engineering
  estimates; the pads are tuned so that, for small motions, a `contact` cuff is
  about as stiff as the default `linear` thigh cuff (~3.3 kN/m anteroposterior).
* `sliding` uses smooth friction: under a constant axial load below µ·N the cuff
  still creeps slowly (no true stick). Smaller `transition_velocity` creeps less
  but integrates more slowly.
* Cost: `ring` and `sliding` add 6 and 2 coordinates per cuff, and a light ring
  between stiff springs is a fast mode (smaller integrator steps). `contact` adds
  `rows × pads_around` contact forces per cuff (16 by default). In the tests, a
  1 s forward simulation of `knee_right` takes ~1.5 s with `linear`, ~17 s with
  `ring` and ~8 s with `contact`.
* `contact` has no axial or twist stiffness, only friction, so the limb can slide
  inside the cuff and loads differ from `linear` (e.g. `full_bilateral`, hip 30°,
  knee 60°: shank cuff ~77 N instead of ~115 N).
* `weld` is not accepted for cuffs (a rigid cuff locks the limb to the exo); the
  belt and the foot binding offer `linear`, `nonlinear` and `weld`.

References:

1. Serrancolí G, Falisse A, Dembia C, et al. Subject-exoskeleton contact model calibration leads to accurate interaction force predictions. *IEEE Trans Neural Syst Rehabil Eng.* 2019;27(8):1597-1605.
2. Yan Y, Chen Z, Huang C, Guo Q. Modelling and analysis of coupling dynamics of swinging a lower limb exoskeleton. *Nonlinear Dyn.* 2023;111. [doi:10.1007/s11071-022-07876-8](https://doi.org/10.1007/s11071-022-07876-8)
3. Sun M, Bačěk T, Kulić D, McGinley J, Oetomo D, Tan Y. Modelling physical human-robot interface with different users, cuffs, and strapping pressures: a case study. *ICORR* 2023. [doi:10.1109/ICORR58425.2023.10304754](https://doi.org/10.1109/ICORR58425.2023.10304754)
4. Guitteny S, Lafon Y, Bonnet V, Aissaoui R, Dumas R. Dynamic estimation of soft tissue stiffness for use in modeling socket, orthosis or exoskeleton interfaces with lower limb segments. *J Biomech.* 2022;134:110987. [doi:10.1016/j.jbiomech.2022.110987](https://doi.org/10.1016/j.jbiomech.2022.110987)
5. Zhang L, Liu Y, Wang R, Smith C, Gutierrez-Farewik EM. Modeling and simulation of a human knee exoskeleton's assistive strategies and interaction. *Front Neurorobot.* 2021;15:620928. [doi:10.3389/fnbot.2021.620928](https://doi.org/10.3389/fnbot.2021.620928)
6. Chander DS, Cavatorta MP. Modelling friction at the mechanical interface between the human and the exoskeleton. *Int J Human Factors Model Simul.* 2019;7(2):119-136. [doi:10.1504/IJHFMS.2019.105434](https://doi.org/10.1504/IJHFMS.2019.105434)
7. Akiyama Y, et al. Measurement of contact behavior including slippage of cuff when using wearable physical assistant robot. *IEEE Trans Neural Syst Rehabil Eng.* 2016;24(7):784-793. [doi:10.1109/TNSRE.2015.2464719](https://doi.org/10.1109/TNSRE.2015.2464719)
8. Pascoletti G, Di Natali C, Caldwell DG, Sposito M, Bianconi F, Zanetti EM. The exoskeleton-human body system: a multibody model for fitting design analyses. *Int J Interact Des Manuf.* 2025. [doi:10.1007/s12008-025-02376-6](https://doi.org/10.1007/s12008-025-02376-6)
9. Hunt KH, Crossley FRE. Coefficient of restitution interpreted as damping in vibroimpact. *J Appl Mech.* 1975;42(2):440-445.

### Interaction forces

How the force arises (`linear` model; the others are described in
[Cuff models](#cuff-models)): each coupling links a point on the limb to a point on the
exo, coincident at the reference pose. When the exo moves or rotates relative to
the limb, the spring-damper produces **F = −K·displacement − B·velocity** (and a
moment **M = −Kr·θ − Br·ω**), expressed in the cuff directions. It acts at the
cuff centre: on the human in one direction and on the exo in the opposite one
(action and reaction).

`analysis.coupling_loads(model, state)` and `coupling_loads_over_motion(model, mot)`
return, for each coupling, what the exo applies **on the human**, in the cuff
frame: `F_ap` (anteroposterior), `F_axial` (longitudinal), `F_ml` (mediolateral),
`M_ap`, `M_axial` (twist about the limb), `M_ml`, `F_lat` (+ lateral for that
side), `F_radial` (√(F_ap²+F_ml²), perpendicular to the limb) and `F_total`, in N
and N·m. For `ring` it is the tissue bushing; for `sliding`, the tissue bushing in
the frame of the ring (which slides and twists); for `contact`, the sum of the pad
forces about the cuff centre.

### Exo kinematics from human kinematics

`kinematics.fit_exo_to_motion` solves, frame by frame, the exo coordinates that
minimise the elastic energy of the couplings with the human held fixed (the pose
of a massless, unactuated exo). It writes a complete `.mot` (human + exo) for
ID/SO, a Moco initial guess or force analysis. Replaces
`legacy/scripts/IK_setup_virtual_marker.py`. Friction is not an energy, so the fit
assumes the cuffs do not slip: `sliding` cuffs keep their slide/twist values, and
`contact` pads get only a weak tangential term that keeps them from drifting
(their normal energy follows the OpenSim force law; cubic terms of `nonlinear`
couplings enter the energy too).

## Moco

[examples/moco_track_exo.py](examples/moco_track_exo.py) builds the exo, fits its
kinematics, runs `MocoTrack` (muscles removed, reserves on human coordinates only)
and computes the cuff loads along the solution. Tested: `hip_bilateral`,
0.5–0.8 s, 0.05 s mesh → *Optimal Solution Found* in ~60 s. With `ring`, `sliding`
or `contact` cuffs the same problem does not converge yet (500 Ipopt iterations reached).

Note on `legacy/scripts/exampleMocoTrack.py`: it removes the exo actuators with a
fixed index (`remove(qt)`, which removes the wrong item) and then calls
`track.setModel(modelProcessor)` with the original processor, discarding the
modified model.

## Viewer

`python -m exo_builder.viewer --model models/subject_walk_contact.osim --config full_bilateral`
opens `http://127.0.0.1:8765/`: 3D on the left; on the right, the **Exo** tab (a
form generated from the config: any new YAML key shows up by itself; the model
rebuilds on every edit), **Pose** (sliders for the human coordinates, exo fitted
automatically), **Motion** (loads a `.mot`, fits and animates it, with a plot per
coupling) and **Forces** (table). Ready-made poses in the Pose tab: standing,
sitting, squat, half squat and step-up; with "feet on the floor" the pelvis height
is adjusted so the lowest foot contact touches the floor. Every field shows its
unit and a "?" with an explanation. A "Human size" box at the top sets stature, hip
width and mass (with 5% / 50% / 95% presets), and each coupling only shows the
parameters of the model selected for it (e.g. `stiffness_cubic` with `nonlinear`,
`ring`, `sliding`; the pads with `contact`). Force arrows have their tip at the cuff centre
(where the force acts), are drawn on top of the meshes and labelled in N; you can
show the resultant or the components in the cuff axes, and switch between the
force on the human and the reaction on the exo. It saves YAML and exports the model
(next to it, the resolved config as `.exo.yaml`). Three.js is loaded from jsdelivr
(the browser needs internet access). The **Theme** button switches between auto
(follows the system), light and dark; the choice is remembered by the browser.

**Simulator (`--backend`).** The viewer builds, poses and analyses the model with one
simulator, chosen when it starts; to switch, stop it and start it again with the
other `--backend`. The page is the same for both.

* `opensim` (default): builds on a muscle-free copy of the `--model` `.osim`.
* `mujoco`: builds the MJCF on the converted human (`--model` may be a skeleton JSON,
  or an `.osim` that has a converted copy in `<its folder>/mujoco/`, or any `.osim` when
  OpenSim is installed to convert it; default: the bundled model). Needs `mujoco`,
  not OpenSim. Poses, autofit, feet on the floor, forces and motions give the same
  numbers as OpenSim (named poses within 0.05 N; motions converge to the OpenSim
  loads as the step gets smaller, as both use finite-difference speeds for the
  damping). The Exo tab only offers what the MuJoCo backend models (no `sliding` /
  `contact` cuffs, no `plate_contact` foot); a preset that uses them is reported and
  not built.

**Export.** A format menu next to Export: OpenSim `.osim` (built on the original model,
with muscles; needs OpenSim) or MuJoCo `.xml` (MJCF; needs `mujoco`, and OpenSim too
when the viewer runs on OpenSim, to convert the human). Both backends write the same
file for the same config. The `mujoco` section of the Exo tab holds the MuJoCo
settings (`timestep`, `integrator`, `bushing_body_mass`, `bushing_armature`,
`weld_solref`, `weld_solimp`, `foot_contact_solref`, `foot_contact_solimp`, see
[MuJoCo backend](#mujoco-backend)); it is shown when an MJCF can be exported.

## MuJoCo backend

The same configs build the same exo on the same human in MuJoCo (MJCF, Z up). The
program generates the model and checks it against OpenSim; simulating it is up to
you (load the `.xml` in your own MuJoCo code, start from the keyframe `default`).
Commands and what the `.xml` holds: [MuJoCo quick start](#mujoco-quick-start). From
Python:

```python
import exo_builder
import mujoco
from exo_builder.mujoco_backend import analysis
b = exo_builder.build_mjcf(None, "full_bilateral")   # None = bundled converted human
b.save("subject_full_exo.xml")                       # b.model: compiled MjModel, b.info as in OpenSim
data = mujoco.MjData(b.model)
analysis.set_pose(b.model, data, {"hip_flexion_r": 1.0, "knee_angle_r": 1.2})  # OpenSim names, rad / m
analysis.ExoFitter(b.model).fit(data)                # same energy fit as the OpenSim one
loads = analysis.coupling_loads(b.model, data)       # same keys/frames as the OpenSim analysis
```

**Human.** `convert-human` reads the `.osim` once (OpenSim needed only for this step)
and writes `models/mujoco/subject_walk_contact.skeleton.json`: bodies (mass, centre of
mass, inertia), joints, coordinates, contact spheres, floor, markers, coordinate
actuators and the visual meshes (`.vtp` files and their frames, drawn by the viewer;
the MJCF itself shows simple bone capsules). Muscles are dropped (see below). `human.size` is applied in MuJoCo with
OpenSim's `Model.scale` rules (same factors, inertia scaling and mass
distribution), so a scaled MuJoCo human matches the scaled OpenSim one. Bodies keep
their OpenSim names and frames; each OpenSim joint is a site with the same name
(`human.joints` in the config refers to them); coordinates keep their names and
units, so `qpos` of `knee_angle_r` is the OpenSim value. Functions of a coordinate
(walker knee, patella) are joints tied to it by a quartic joint equality (fit error
< 1e-5 for the knee; ~1.5° for the patella orientation, which carries no exo).

**Exo.** Element mapping:

| IR | MJCF |
|---|---|
| exo body, frame, shape | body (explicit inertia), site, visual geom (no collision) |
| custom joint / 6-DOF root | slides along the parent-frame axes, then hinges in axis order (= OpenSim `CustomJoint`) |
| actuator | motor, `gear` = max torque, `ctrlrange` [-1, 1] |
| passive spring/damper | joint stiffness / springref / damping |
| soft limit | fixed tendon with a dead-band spring outside the range (no 2° smoothing, no out-of-range damping) |
| bushing (cuff, belt, binding) | **link body** on the human frame with 3 slides + 3 hinges (X-Y-Z), each with the bushing stiffness (cubic term via the joint stiffness polynomial) and damping, welded to the exo frame. The joint values are exactly OpenSim's bushing deflection, so the forces are the same |
| ring cuff | the ring body's own 6 joints are the tissue bushing; the strap is a link body |
| weld | site weld equality |

Not in v1 (refused with a clear message): `sliding` and `contact` cuffs, the
`plate_contact` foot, custom bushing `expressions`. Use OpenSim for these.

**MuJoCo-only settings** (`mujoco:` in the config, ignored by OpenSim; see the
tooltips in `config.PARAM_DOCS`): `timestep` (0.5 ms), `integrator`
(`implicitfast`), `bushing_body_mass` (0.1 kg: the link body is a slice of the exo
part it is welded to, so the exo mass, centre of mass and inertia do not change),
`bushing_armature` (1e-4 kg·m² on the link hinges, keeps stiff damped straps
stable), `weld_solref` / `weld_solimp` (nearly rigid welds: errors of micrometres),
`foot_contact_solref` / `foot_contact_solimp` (foot contacts, below).

**Contacts.** In MuJoCo a contact comes from geometry: every pair of geoms allowed to
collide (`contype` / `conaffinity`) makes a soft constraint whose force follows
`solref` / `solimp` (time constant, damping ratio, impedance), with one friction
coefficient. In the MJCF only the human's foot contact spheres (heel, metatarsals,
hallux: the same spheres, radii and places as OpenSim) collide, and only with the
floor plane; spheres among themselves, the bone capsules and every exo part are
visual only, so the exo touches neither the human nor the floor (it is held by the
couplings alone). Friction is OpenSim's static coefficient (0.8, also set on the floor,
since MuJoCo uses the larger of the pair). The OpenSim law
(`SmoothSphereHalfSpaceForce`: Hertz stiffness 1e6, Hunt-Crossley dissipation 2 s/m,
dynamic and viscous friction) **cannot be carried over 1:1**: MuJoCo's contact
stiffness is per unit effective mass, not a force law. The spheres therefore use
MuJoCo's own defaults, written in the config as `mujoco.foot_contact_solref` [0.02, 1]
and `foot_contact_solimp` [0.9, 0.95, 0.001]: a loaded sphere sinks about 0.4 mm
whatever its load, against 2 to 25 mm (load-dependent) in OpenSim, so MuJoCo feet are
much stiffer. Nothing this program computes depends on it (poses, fits and coupling
loads are static); it matters only if you simulate walking with foot contact in
MuJoCo, where you should tune these two values for your use.

**What the MuJoCo backend does not have (yet)** compared with OpenSim:

| Missing in MuJoCo | Now | Possible route |
|---|---|---|
| `sliding` and `contact` cuffs, `plate_contact` foot, custom bushing `expressions` | refused with a message listing each item; hidden in the MuJoCo viewer | `sliding`: slide joint along the bone + twist hinge with `frictionloss` (native Coulomb friction); `contact` / `plate_contact`: real geometry (pads against limb capsules, plate box against the floor) |
| Muscles | MJCF has the skeleton and coordinate actuators only | MyoConverter on a Linux machine (see below) |
| Foot contact law | MuJoCo soft contacts with default parameters, much stiffer than OpenSim (see Contacts) | calibrate `foot_contact_solref` / `solimp` against OpenSim walking |
| Moco example | OpenSim only | no direct-collocation equivalent in MuJoCo |
| `fit` command | `.osim` only (MuJoCo's `forces` and viewer fit internally) | write the MuJoCo fit to a `.mot` if needed |
| Soft limits of the exo joints | dead-band spring, no 2° smoothing and no out-of-range damping | tendon damping |
| Patella | follows the knee through a quartic fit, ~1.5° off (carries no exo) | higher-order fit |
| Forward dynamics | checked only with the human locked (hanging exo settles, ±1–2%); walking with contact and forward simulation not validated (plan levels 6–7) | validation against OpenSim forward runs |

**Validation** (`tests/test_mujoco.py`, skipped without `mujoco`):

* the converted human gives the same exo layout (IR) as OpenSim (< 1e-4), also
  for the scaled presets; body poses match OpenSim along random poses (< 0.2 mm,
  < 0.05° except the patella);
* cuff, belt and binding loads at the viewer's named poses (standing, sitting,
  squat, half squat, step up) match OpenSim for the 5/50/95% presets and the
  linear, nonlinear and ring models, with the same exo pose and with each
  simulator's own fit (within 1% or 0.5 N);
* loads along `walking1.mot` match the OpenSim `fit` + `forces` pipeline: elastic only
  (`--no-speeds`) within 1% or 0.5 N, and with damping (the default of both; damping
  adds up to 87 N here) within 2.2 N of a 151 N peak at full frame rate (both use
  finite-difference speeds, so the gap grows with `--step`);
* foot contacts: only the foot spheres and the floor collide, with the configured
  `solref` / `solimp` and OpenSim's friction;
* the MJCF itself: with the human locked, the hanging exo settles with the
  couplings carrying its weight (±1%) and welds within 0.1 mm; a dynamic settle
  ends at the static fit (±2%).

**Muscles** are not converted yet. The planned route is MyoConverter (muscle
paths and parameters optimised against OpenSim). Its pinned environment (Python
3.10, OpenSim 4.4.1, MuJoCo 2.3.7) is not available in the automated test
environment, and with current versions its first step loops on the foot weld
joints of `subject_walk_contact.osim`; it has to be run on a Linux machine with its
own conda environment, then merged into the MJCF (bodies and frames already match).

## Tests

```bash
python -m pytest
```

The tests need OpenSim (most of them, and every MuJoCo test, compare with it); the
MuJoCo tests are skipped when `mujoco` is not installed. Includes OpenSim API contracts (undocumented behaviours the package relies on;
they pass on 4.5 and 4.6), building every preset with zero preload, physical
responses (misalignment, nonlinear cuff, foot modes) and a dynamic test: with the
human locked, the hanging exo settles and the total coupling force equals the exo
weight (±3%). `test_ir.py` runs the layout in a process where OpenSim cannot be
imported and checks the IR and its OpenSim emission; `test_viewer_session.py`
exercises both viewer sessions without a browser (the MuJoCo one against the OpenSim
one: scene, named poses, motion loads, exports). `test_mujoco.py` checks the MuJoCo
backend against OpenSim (see [MuJoCo backend](#mujoco-backend)).

## Environment issues

Observed on Windows with the conda `opensim46` environment (`import exo_builder`
handles all three):

1. `opensim` ships its own `libblas.dll`/`liblapack.dll`; if numpy is imported
   first, Simbody binds to MKL's same-named DLLs and `assemble()` dies with an
   access violation.
2. Another OpenSim install on the system PATH (here `C:\OpenSim 4.5\bin`, which
   also received the CoinHSL DLLs) makes the 4.6 CasADi load the 4.5 Ipopt plugin
   → *Plugin 'ipopt' is not found* (WIN32 error 127). Fix: `CASADIPATH`.
3. conda's MKL uses a `libiomp5md.dll` that is an llvm-openmp shim (forwarding to
   `libomp.dll`, found in that 4.5 folder); OpenSim 4.6's Ipopt/MUMPS need Intel's
   OpenMP → WIN32 error 182. Fix: `MKL_THREADING_LAYER=SEQUENTIAL` before
   `import opensim`.

Permanent cleanup (optional): remove the other OpenSim install from the system
PATH. HSL can still be used by pointing to its folder explicitly.

## OpenSim API pitfalls (verified)

* Adding any component invalidates the System → `opensim_backend/human.py` snapshots the pose first.
* `safeDownCast(obj.clone())` leaves a dangling pointer → the interpreter aborts.
* Duplicate coordinate names are accepted silently (the legacy `q_rz`/`q_ry` bug) → the builder checks.
* `BushingForce.getRecordValues`: force/torque on the frame1 and frame2 bodies, in ground, torque about the **body origin**.
* `ExpressionBasedBushingForce.getRecordValues`: same layout, but the torque is about the **frame origins** (frame1 / frame2). Until this version the analysis shifted it as if it were about the body origin, so the cuff moments of `nonlinear` couplings were off by r × F.
* `FreeJoint`: speeds ≠ coordinate derivatives and Moco rejects it → roots use a 6-DOF `CustomJoint`.
* `CustomJoint` coordinates only exist after `model.addJoint`.

## Limitations / next steps

* The exo knee is a pin; the human *walker knee* couples rotation/adduction →
  incompatibility forces (~100 N mediolateral at the shank cuff during gait) with
  the full exo. It is the physics of the model, but extra passive DOFs or other
  stiffnesses are worth studying.
* Non-sagittal, belt and binding stiffness/damping values are estimates.
* The default pose of the human model penetrates the floor; simulating with
  `plate_contact` needs to start from an equilibrium pose.
