"""Common screen typography and palette. Imported only by --plot."""
from pathlib import Path
import matplotlib as mpl

mpl.use("Agg")
from matplotlib import font_manager, pyplot as plt

INK, BLUE, TEAL, RED, VIOLET, GRAY = (
    "#172f43", "#195c9c", "#007667", "#b74219", "#754799", "#50667a")
OUT = Path(__file__).resolve().parents[1] / "figures"


def setup(grid=True):
    fonts = {f.name for f in font_manager.fontManager.ttflist}
    choices = ("Microsoft YaHei", "Noto Sans CJK SC", "Source Han Sans SC",
               "PingFang SC", "SimHei")
    family = next((name for name in choices if name in fonts), None)
    if not family:
        raise RuntimeError("Install a Chinese font, e.g. Noto Sans CJK SC")
    print("Figure font:", family)
    mpl.rcdefaults()
    mpl.rcParams.update({
        "font.family": [family, "DejaVu Sans"], "mathtext.fontset": "stix",
        "font.size": 12, "text.color": INK, "axes.labelcolor": INK,
        "axes.titlelocation": "left", "axes.titlesize": 13,
        "axes.titleweight": "bold", "axes.titlepad": 10,
        "axes.spines.top": False, "axes.spines.right": False,
        "axes.unicode_minus": False, "axes.edgecolor": "#92a6b5",
        "xtick.color": INK, "ytick.color": INK, "axes.axisbelow": True,
        "xtick.labelsize": 11, "ytick.labelsize": 11, "axes.grid": grid,
        "grid.color": "#dde6ed", "grid.linewidth": .75,
        "lines.linewidth": 2, "legend.frameon": False, "legend.fontsize": 11,
        "legend.columnspacing": 1.1, "legend.handlelength": 2.3,
        "legend.handletextpad": .55, "legend.labelspacing": .35,
        "figure.constrained_layout.h_pad": .08, "figure.constrained_layout.w_pad": .09,
    })
    OUT.mkdir(exist_ok=True)
    return plt


def export(fig, stem):
    fig.savefig(OUT / (stem + ".png"), dpi=160, facecolor="white",
                bbox_inches="tight", pad_inches=.14)
    plt.close(fig)
