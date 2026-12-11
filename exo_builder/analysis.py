"""Human-exo interaction loads: common format, summaries and plots (no simulator imports).

Every backend reports, for each coupling (cuff, belt, foot binding), the
force/moment the exo applies ON THE HUMAN, expressed in the human-side coupling
frame at its origin:

    F_ap  (+ anterior)   F_axial (+ proximal / up)   F_ml (+ right)
    M_ap, M_axial, M_ml  (about the coupling centre)
    F_lat (+ lateral for that side), F_radial = sqrt(F_ap^2 + F_ml^2), F_total = |F|

The OpenSim implementation (coupling_loads, coupling_loads_over_motion,
read_coordinates, iterate_states, write_loads, ...) is in
opensim_backend/analysis.py and is still importable from here.
"""
import numpy as np

LOAD_KEYS = ("F_ap", "F_axial", "F_ml", "M_ap", "M_axial", "M_ml", "F_lat", "F_radial", "F_total")
_OPENSIM = ("BUSHING_TYPES", "coupling_parts", "find_couplings", "coupling_loads", "read_coordinates",
            "iterate_states", "coupling_loads_over_motion", "loads_to_table", "write_loads")


def __getattr__(name):  # backwards compatible: exo_builder.analysis.coupling_loads etc.
    if name in _OPENSIM:
        from .opensim_backend import analysis
        return getattr(analysis, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def side_sign(name):
    """+1 for right-side couplings, -1 for left ones (names end in _l)."""
    return -1.0 if name.endswith("_l") else 1.0


def summarize(loads):
    """Peak / RMS per coupling and component."""
    return {n: {k: {"peak": float(np.max(np.abs(v))), "rms": float(np.sqrt(np.mean(v ** 2)))}
                for k, v in d.items()} for n, d in loads.items()}


def plot_loads(time, loads, path=None, components=("F_ap", "F_ml", "F_axial", "M_axial")):
    import matplotlib
    if path:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(len(components), 1, sharex=True, figsize=(9, 2.2 * len(components)))
    for ax, comp in zip(np.atleast_1d(axes), components):
        for n, d in loads.items():
            ax.plot(time, d[comp], label=n)
        ax.set_ylabel(comp + (" [N.m]" if comp.startswith("M") else " [N]"))
        ax.grid(alpha=0.3)
    np.atleast_1d(axes)[0].legend(fontsize=7, ncol=3)
    np.atleast_1d(axes)[-1].set_xlabel("time [s]")
    fig.tight_layout()
    if path:
        fig.savefig(path, dpi=130)
        plt.close(fig)
    return fig


def write_sto(time, loads, path, name="coupling_loads"):
    """Loads dict -> OpenSim .sto text file (columns '<coupling>/<component>'), without OpenSim."""
    labels = [f"{n}/{k}" for n in loads for k in LOAD_KEYS]
    mat = np.column_stack([time] + [loads[n][k] for n in loads for k in LOAD_KEYS])
    with open(path, "w") as fh:
        fh.write(f"{name}\nversion=1\nnRows={mat.shape[0]}\nnColumns={mat.shape[1]}\ninDegrees=no\nendheader\n")
        fh.write("\t".join(["time"] + labels) + "\n")
        for row in mat:
            fh.write("\t".join(f"{v:.10g}" for v in row) + "\n")
