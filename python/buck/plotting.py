"""Shared figure style."""

import matplotlib.pyplot as plt

# Ordered, colorblind-checked categorical palette; assign in this order.
SERIES = ("#257de0", "#f47230", "#00b894", "#f2a600")
INK, MUTED, LIGHT = "#191919", "#666666", "#b6d5f8"


def use_style():
    plt.rcParams.update({
        "figure.dpi": 100, "savefig.dpi": 160, "font.size": 10,
        "axes.titlesize": 11, "axes.titlelocation": "left", "axes.labelcolor": MUTED,
        "axes.edgecolor": "#cccccc", "axes.spines.top": False, "axes.spines.right": False,
        "axes.grid": True, "axes.axisbelow": True, "grid.color": "#e6e6e6",
        "grid.linewidth": 0.7, "text.color": INK, "xtick.color": MUTED,
        "ytick.color": MUTED, "lines.linewidth": 2, "legend.frameon": False,
        "legend.fontsize": 9,
    })


def save(fig, path):
    fig.tight_layout()
    # Omitting the version stamp keeps regenerated files identical.
    fig.savefig(path, metadata={"Software": None})
    plt.close(fig)
