"""Command line interface.

OpenSim:
    python -m exo_builder presets
    python -m exo_builder build hip_bilateral --model models/subject_walk_contact.osim -o subject_hip_exo.osim
    python -m exo_builder fit subject_hip_exo.osim data/walking/MOCAP-IK/walking1.mot -o walking1_exo.mot
    python -m exo_builder forces subject_hip_exo.osim walking1_exo.mot -o walking1_cuffs.sto --plot cuffs.png
    python -m exo_builder.viewer --model models/subject_walk_contact.osim --config hip_bilateral
MuJoCo:
    python -m exo_builder build hip_bilateral --backend mujoco -o subject_hip_exo.xml
    python -m exo_builder forces subject_hip_exo.xml data/walking/MOCAP-IK/walking1.mot -o walking1_cuffs.sto
    python -m exo_builder convert-human models/subject_walk_contact.osim -o models/mujoco/subject_walk_contact.skeleton.json
"""
import argparse
import json
from pathlib import Path

from . import config
from .analysis import plot_loads, summarize, write_sto


def _print_build(out, info, extra=""):
    print(f"wrote {out}{extra}")
    print(f"  exo mass {info['exo_mass']:.2f} kg | bodies {len(info['bodies'])} | "
          f"coordinates {len(info['coordinates'])} | actuators {info['actuators']}")
    print(f"  couplings: {[c['name'] for c in info['couplings']]}")
    for w in info["warnings"]:
        print("  WARNING:", w)


def _build(args):
    cfg = config.load_config(args.config)
    out = Path(args.out)
    if args.backend == "mujoco":
        from .mujoco_backend.builder import build_mjcf
        if args.name:
            cfg["name"] = args.name
        b = build_mjcf(args.model, cfg)
        b.save(out)
        config.save_config(cfg, out.with_suffix(".exo.yaml"))
        _print_build(out, b.info, f" (+ {out.with_suffix('.exo.yaml').name}, resolved config)")
        info = b.info
    else:
        from .builder import build_exo
        if not args.model:
            raise SystemExit("build --backend opensim needs --model <human .osim>")
        model, info = build_exo(args.model, args.config)
        if args.name:
            model.setName(args.name)
        model.printToXML(str(out))
        config.save_config(cfg, out.with_suffix(".exo.yaml"))
        _print_build(out, info, f" (+ {out.with_suffix('.exo.yaml').name}, resolved config)")
    if args.info:
        Path(args.info).write_text(json.dumps(info, indent=2))


def _convert(args):
    from .opensim_backend.skeleton import write_skeleton
    desc = write_skeleton(args.model, args.out)
    print(f"wrote {args.out}: {len(desc['bodies'])} bodies, {len(desc['coordinates'])} coordinates, "
          f"{len(desc['coupled_coordinates'])} coupled; dropped: {desc['dropped']}")
    try:
        from .mujoco_backend.human import human_mjcf
    except ImportError:
        print("  (mujoco not installed: no human-only MJCF written)")
        return
    xml = Path(args.out).with_name(Path(args.out).name.replace(".skeleton.json", "") + ".xml") \
        if args.out.endswith(".skeleton.json") else Path(args.out).with_suffix(".xml")
    xml.write_text(human_mjcf(desc))
    print(f"wrote {xml} (human alone, for viewing / your own simulations)")


def _fit(args):
    import opensim as osim
    from . import kinematics
    model = osim.Model(args.model)
    model.initSystem()
    _, _, energy = kinematics.fit_exo_to_motion(model, args.motion, args.out, step=args.step, progress=True)
    print(f"wrote {args.out}; coupling energy max {energy.max():.3g} J, mean {energy.mean():.3g} J")


def _forces(args):
    if args.model.lower().endswith(".xml"):  # MuJoCo: fit the exo to each frame, then the loads
        from .mujoco_backend.analysis import loads_over_motion
        from .mujoco_backend.builder import load_model
        time, loads = loads_over_motion(load_model(args.model), args.motion, step=args.step,
                                        speeds=not args.no_speeds)
        write_sto(time, loads, args.out)
    else:
        import opensim as osim
        from .opensim_backend import analysis
        model = osim.Model(args.model)
        model.initSystem()
        time, loads = analysis.coupling_loads_over_motion(model, args.motion, speeds=not args.no_speeds)
        analysis.write_loads(time, loads, args.out)
    print(f"wrote {args.out}")
    for name, d in summarize(loads).items():
        print(f"  {name:18s} peak |F_ap| {d['F_ap']['peak']:7.1f} N  |F_ml| {d['F_ml']['peak']:7.1f} N  "
              f"|F_axial| {d['F_axial']['peak']:7.1f} N  |M_axial| {d['M_axial']['peak']:6.2f} N.m")
    if args.plot:
        plot_loads(time, loads, args.plot)
        print(f"wrote {args.plot}")


def main(argv=None):
    p = argparse.ArgumentParser(prog="exo_builder", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("presets", help="list bundled presets")

    b = sub.add_parser("build", help="add an exo to a human model")
    b.add_argument("config", help="preset name or YAML path")
    b.add_argument("--backend", choices=("opensim", "mujoco"), default="opensim",
                   help="opensim: write a .osim; mujoco: write an MJCF (.xml)")
    b.add_argument("--model", help="human model: .osim (opensim, required) or skeleton JSON (mujoco; "
                                    "default: the bundled converted Rajagopal model)")
    b.add_argument("-o", "--out", required=True, help="output .osim or .xml")
    b.add_argument("--name", help="model name inside the .osim")
    b.add_argument("--info", help="write build info JSON here")

    f = sub.add_parser("fit", help="exo coordinates from a human motion (minimum coupling energy)")
    f.add_argument("model", help=".osim with exo")
    f.add_argument("motion", help="human .mot/.sto (IK result)")
    f.add_argument("-o", "--out", required=True, help="output .mot with human + exo coordinates")
    f.add_argument("--step", type=int, default=1, help="use every N-th frame")

    c = sub.add_parser("convert-human", help="one-time conversion of a human .osim for the MuJoCo backend "
                                             "(needs OpenSim; muscles are dropped)")
    c.add_argument("model", help="human .osim")
    c.add_argument("-o", "--out", required=True, help="output skeleton JSON")

    fo = sub.add_parser("forces", help="cuff/belt/binding loads along a motion")
    fo.add_argument("model", help=".osim or MuJoCo .xml with exo")
    fo.add_argument("motion", help=".osim: .mot/.sto with human AND exo coordinates (e.g. from 'fit'); "
                                   ".xml: human motion, the exo is fitted to each frame (damping from "
                                   "finite-difference speeds of the used frames, as for .osim)")
    fo.add_argument("-o", "--out", required=True, help="output .sto")
    fo.add_argument("--plot", help="also save a PNG plot")
    fo.add_argument("--no-speeds", action="store_true", help="ignore damping (no finite-difference speeds): elastic loads only")
    fo.add_argument("--step", type=int, default=1, help="MuJoCo: use every N-th frame (the damping speeds are taken over these "
                                                              "frames: 1 matches OpenSim best)")

    args = p.parse_args(argv)
    try:
        if args.cmd == "presets":
            for name in config.list_presets():
                print(name)
        elif args.cmd == "build":
            _build(args)
        elif args.cmd == "convert-human":
            _convert(args)
        elif args.cmd == "fit":
            _fit(args)
        elif args.cmd == "forces":
            _forces(args)
    except ModuleNotFoundError as e:
        if e.name not in MISSING_SIMULATOR:
            raise
        raise SystemExit(f"exo_builder {args.cmd}: {MISSING_SIMULATOR[e.name]}") from None


# A clear message instead of a traceback when the simulator a command needs is not installed
MISSING_SIMULATOR = {
    "opensim": "this needs OpenSim, which is not installed (see README > Installation). With MuJoCo "
               "only, use 'build CONFIG --backend mujoco -o OUT.xml' and 'forces OUT.xml MOTION.mot'.",
    "mujoco": "this needs MuJoCo, which is not installed: pip install mujoco "
              "(or pip install -e \".[mujoco]\" in the project folder).",
}


if __name__ == "__main__":
    main()
