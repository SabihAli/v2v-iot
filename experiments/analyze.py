"""Turn results/<exp>/runs.csv into figures and a markdown summary.

    python -m experiments.analyze
"""
from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

RESULTS = Path(__file__).resolve().parent.parent / "results"
MODES = ["none", "local", "v2v", "oracle"]
STYLE = {   # colour-blind-safe, one consistent colour per mode across every figure
    "none": dict(color="#9e9e9e", ls=":", marker="x", label="No assistance"),
    "local": dict(color="#d55e00", ls="-", marker="o", label="Local sensing only"),
    "v2v": dict(color="#0072b2", ls="-", marker="s", label="Local + V2V"),
    "oracle": dict(color="#009e73", ls="--", marker="", label="Perfect information"),
}
LABELS = {
    "scenario.setback": "Building setback from junction (m)  — larger = better visibility",
    "channel.loss": "Packet loss probability",
    "channel.delay": "V2V latency (s)",
    "channel.rate_hz": "Broadcast rate (Hz), 50 % loss",
    "scenario.headway": "Platoon time headway (s)",
    "policy.response_delay": "Safety-system response delay (s)",
}
METRICS = [("collided", "Collision rate (share of trials)"),
           ("lead_time", "Warning lead time (s)"),
           ("response_time", "Braking response time (s)")]


def wilson(k: int, n: int, z: float = 1.96):
    if n == 0:
        return np.nan, np.nan
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return c - h, c + h


def plot_exp(df: pd.DataFrame, name: str) -> Path:
    param = df["param"].iloc[0]
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.2))
    for ax, (metric, title) in zip(axes, METRICS):
        for mode in MODES:
            d = df[df["mode"] == mode]
            if d.empty or (metric != "collided" and mode == "none"):
                continue
            g = d.groupby("value")[metric]
            x, y = g.mean().index.values, g.mean().values
            ax.plot(x, y, lw=2, ms=5, **STYLE[mode])
            if metric == "collided":
                ci = np.array([wilson(int(s.sum()), int(s.count())) for _, s in g])
                ax.fill_between(x, ci[:, 0], ci[:, 1], color=STYLE[mode]["color"], alpha=0.12, lw=0)
            else:
                se = g.sem().values
                ax.fill_between(x, y - 1.96 * se, y + 1.96 * se, color=STYLE[mode]["color"], alpha=0.12, lw=0)
        ax.set_title(title, fontsize=11, loc="left")
        ax.set_xlabel(LABELS.get(param, param), fontsize=9)
        ax.grid(alpha=0.25)
        ax.spines[["top", "right"]].set_visible(False)
        if metric == "collided":
            ax.set_ylim(-0.03, 1.03)
    axes[0].legend(frameon=False, fontsize=9)
    fig.suptitle(f"Experiment: {name}", x=0.01, ha="left", fontsize=13, weight="bold")
    fig.tight_layout()
    out = RESULTS / name / f"{name}.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def table(df: pd.DataFrame) -> str:
    agg = df.groupby(["value", "mode"]).agg(
        collided=("collided", "mean"), lead=("lead_time", "mean"), resp=("response_time", "mean"),
        gap=("min_gap", "mean"), false=("false_warning_rate", "mean"), pdr=("pdr", "mean"),
        aoi=("mean_aoi_v2v", "mean")).reset_index()
    pivot = agg.pivot(index="value", columns="mode", values="collided")
    pivot = pivot[[m for m in MODES if m in pivot]]
    lines = ["| value | " + " | ".join(pivot.columns) + " |", "|---" * (len(pivot.columns) + 1) + "|"]
    for v, row in pivot.iterrows():
        lines.append(f"| {v} | " + " | ".join(f"{x:.2f}" for x in row.values) + " |")
    v2v = agg[agg["mode"] == "v2v"].set_index("value")
    loc = agg[agg["mode"] == "local"].set_index("value")
    lines += ["", "| value | lead local | lead v2v | resp local | resp v2v | false-warn v2v | PDR | mean AoI (s) |",
              "|---|---|---|---|---|---|---|---|"]
    for v in v2v.index:
        lines.append(f"| {v} | {loc.at[v, 'lead']:.2f} | {v2v.at[v, 'lead']:.2f} | {loc.at[v, 'resp']:.2f} | "
                     f"{v2v.at[v, 'resp']:.2f} | {v2v.at[v, 'false']:.2f} | {v2v.at[v, 'pdr']:.2f} | "
                     f"{v2v.at[v, 'aoi']:.3f} |")
    return "\n".join(lines)


def main() -> None:
    parts = ["# Results summary", "",
             "Collision rate = share of trials with at least one collision. "
             "Lead time = true time-to-collision when the first warning fired. "
             "Response time = first safety braking at the wheels minus oracle hazard onset.", ""]
    for csv in sorted(RESULTS.glob("*/runs.csv")):
        df = pd.read_csv(csv)
        if "error" in df:
            df = df[df["error"].isna()]
        name = csv.parent.name
        png = plot_exp(df, name)
        parts += [f"## {name} — sweep `{df['param'].iloc[0]}`", "", f"![{name}]({png.relative_to(RESULTS).as_posix()})",
                  "", "Collision rate by mode:", "", table(df), ""]
        print("wrote", png)
    (RESULTS / "summary.md").write_text("\n".join(parts), encoding="utf-8")
    print("wrote", RESULTS / "summary.md")


if __name__ == "__main__":
    main()
