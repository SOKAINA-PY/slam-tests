#!/usr/bin/env python3
"""Rassemble les metrics.json de results/*/ en un tableau comparatif (Markdown + CSV + graphique)."""
import csv
import json
import os
import sys

ORDER = ["odometry_only", "slam_toolbox", "cartographer", "rtabmap_scan", "rtabmap", "orbslam3"]
COLUMNS = [
    ("algorithm", "Algorithme", "{}"),
    ("ate_rmse_m", "ATE RMSE (m)", "{:.3f}"),
    ("ate_max_m", "ATE max (m)", "{:.3f}"),
    ("final_error_m", "Erreur finale (m)", "{:.3f}"),
    ("ate_rmse_percent_of_path", "ATE (% trajet)", "{:.2f}"),
    ("cpu_mean_percent_of_one_core", "CPU moy. (% d'un coeur)", "{:.1f}"),
    ("cpu_peak_percent_of_one_core", "CPU pic (%)", "{:.1f}"),
    ("ram_peak_mb", "RAM pic (Mo)", "{:.0f}"),
]


def load(root):
    rows = []
    for name in ORDER:
        p = os.path.join(root, name, "metrics.json")
        if os.path.exists(p):
            with open(p) as f:
                rows.append((name, json.load(f)))
    return rows


def fmt(value, pattern):
    return "n/a" if value is None else pattern.format(value)


def main():
    root = sys.argv[1] if len(sys.argv) > 1 else "/work/results"
    rows = load(root)
    if not rows:
        raise SystemExit(f"Aucun metrics.json trouvé dans {root}/*/")

    header = [c[1] for c in COLUMNS]
    table = [[fmt(m.get(k), pat) for k, _, pat in COLUMNS] for _, m in rows]

    with open(os.path.join(root, "comparison.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(table)

    md = ["| " + " | ".join(header) + " |", "|" + "|".join("---" for _ in header) + "|"]
    md += ["| " + " | ".join(r) + " |" for r in table]
    bag = rows[0][1].get("bag", "?")
    text = "\n".join(md) + f"\n\nBag utilisé : {bag}. ATE = erreur de position après alignement rotation+translation sur la vérité terrain.\n"
    with open(os.path.join(root, "comparison.md"), "w") as f:
        f.write(text)
    print(text)

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib absent : pas de graphique.")
        return
    names = [m["algorithm"].split(" (")[0] for _, m in rows]
    ate = [m["ate_rmse_m"] for _, m in rows]
    cpu = [m.get("cpu_mean_percent_of_one_core") or 0 for _, m in rows]
    fig, axes = plt.subplots(1, 2, figsize=(10, 4))
    axes[0].bar(names, ate, color="#4477aa")
    axes[0].set_ylabel("ATE RMSE (m)")
    axes[0].set_title("Erreur de trajectoire (plus petit = mieux)")
    axes[1].bar(names, cpu, color="#ee7733")
    axes[1].set_ylabel("CPU moyen (% d'un coeur)")
    axes[1].set_title("Charge CPU (0 = non mesurée)")
    for ax in axes:
        ax.tick_params(axis="x", rotation=20)
        ax.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(root, "comparison.png"), dpi=150)
    print("Graphique : comparison.png")


if __name__ == "__main__":
    main()
