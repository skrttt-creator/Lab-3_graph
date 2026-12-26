import csv
import os
from collections import defaultdict
import matplotlib.pyplot as plt

CSV_PATH = os.path.join("data", "benchmarks.csv")
OUT_DIR = "data"

TOPOLOGIES = ["Grid", "RandomGeometric", "Clustered"]
TOPO_TITLES = {
    "Grid": "Городская сетка (Grid)",
    "RandomGeometric": "Случайный геометрический граф",
    "Clustered": "Кластерная сеть (Clustered)",
}

ALGO_STYLES = {
    "Dijkstra": {"color": "#1f77b4", "marker": "o", "label": "Дейкстра"},
    "A*": {"color": "#2ca02c", "marker": "s", "label": "A*"},
    "Widest Path": {"color": "#ff7f0e", "marker": "^", "label": "Макс. пропускная сп."},
    "Bellman-Ford": {"color": "#d62728", "marker": "D", "label": "Беллман-Форд"},
}


def load_data(path):
    data = defaultdict(lambda: defaultdict(list))
    with open(path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            topo = row["topology"]
            algo = row["algorithm"]
            data[topo][algo].append({
                "vertices": int(row["vertices"]),
                "edges": int(row["edges"]),
                "time_ms": float(row["time_ms"]),
                "visited": int(row["visited"]),
                "relaxed": int(row["relaxed"]),
            })
    for topo in data:
        for algo in data[topo]:
            data[topo][algo].sort(key=lambda r: r["vertices"])
    return data


def plot_metric(data, algos, y_key, y_label, title, out_file, log_y=False):
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.8))
    fig.suptitle(title, fontsize=13, fontweight="bold")

    for ax, topo in zip(axes, TOPOLOGIES):
        for algo in algos:
            rows = data.get(topo, {}).get(algo, [])
            if not rows:
                continue
            xs = [r["vertices"] for r in rows]
            ys = [r[y_key] for r in rows]
            style = ALGO_STYLES.get(algo, {})
            ax.plot(
                xs,
                ys,
                marker=style.get("marker", "o"),
                color=style.get("color", None),
                label=style.get("label", algo),
                linewidth=1.8,
                markersize=5,
            )

        ax.set_title(TOPO_TITLES.get(topo, topo), fontsize=10.5)
        ax.set_xlabel("Число вершин (V)")
        ax.set_ylabel(y_label)
        if log_y:
            ax.set_yscale("log")
        ax.grid(True, linestyle="--", alpha=0.4)
        ax.legend(fontsize=8.5)

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    out_path = os.path.join(OUT_DIR, out_file)
    plt.savefig(out_path, dpi=150)
    plt.close(fig)
    print(f"Saved: {out_path}")


def main():
    if not os.path.exists(CSV_PATH):
        print(f"CSV file not found: {CSV_PATH}")
        print("Run `make bench` first.")
        return

    os.makedirs(OUT_DIR, exist_ok=True)
    data = load_data(CSV_PATH)

    plot_metric(
        data,
        ["Bellman-Ford", "Dijkstra", "A*", "Widest Path"],
        "time_ms",
        "Время (мс, лог. шкала)",
        "Сравнение всех алгоритмов по времени выполнения",
        "benchmark_time_all.png",
        log_y=True,
    )

    plot_metric(
        data,
        ["Dijkstra", "A*", "Widest Path"],
        "time_ms",
        "Время (мс)",
        "Сравнение быстрых алгоритмов (Дейкстра, A*, макс. пропускная способность)",
        "benchmark_fast_algos.png",
        log_y=False,
    )

    plot_metric(
        data,
        ["Dijkstra", "A*"],
        "visited",
        "Просмотренные вершины",
        "Число просмотренных вершин: Дейкстра против A*",
        "benchmark_visited.png",
        log_y=False,
    )


if __name__ == "__main__":
    main()
