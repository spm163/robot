#!/usr/bin/env python3
import argparse
import csv
from pathlib import Path

try:
    import matplotlib.pyplot as plt
except Exception as exc:
    raise SystemExit(
        "Failed to import matplotlib.\n"
        "This is usually caused by NumPy 2.x being incompatible with the system matplotlib.\n"
        f"Original error: {exc}\n\n"
        "Recommended fix 1:\n"
        "  python3 -m pip install \"numpy<2\" --break-system-packages\n\n"
        "Recommended fix 2:\n"
        "  python3 -m venv ~/ros_plot_env\n"
        "  source ~/ros_plot_env/bin/activate\n"
        "  pip install \"numpy<2\" matplotlib pandas\n"
        "  python3 ~/robot1/wall_climbing_robot_ws/src/wall_climbing_robot_sim/scripts/plot_results.py\n"
    ) from exc


def load_csv(path: Path) -> dict[str, list[float]]:
    if not path.exists():
        raise FileNotFoundError(f"Missing file: {path}")

    with path.open("r", encoding="utf-8") as file:
        reader = csv.DictReader(file)
        rows = list(reader)

    if reader.fieldnames is None:
        return {}

    data: dict[str, list[float]] = {field: [] for field in reader.fieldnames}
    for row in rows:
        for field in reader.fieldnames:
            value = row.get(field, "")
            if value is None or value == "":
                continue
            data[field].append(float(value))
    return data


def main() -> None:
    script_dir = Path(__file__).resolve().parent

    parser = argparse.ArgumentParser(description="Plot path tracking results.")
    parser.add_argument(
        "--data-dir",
        type=Path,
        default=(script_dir.parent / "data").resolve(),
        help="Directory containing planned_path.csv, actual_path.csv and error.csv",
    )
    parser.add_argument(
        "--results-dir",
        type=Path,
        default=(script_dir.parent / "results").resolve(),
        help="Directory for output figures",
    )
    args = parser.parse_args()

    data_dir: Path = args.data_dir
    results_dir: Path = args.results_dir
    results_dir.mkdir(parents=True, exist_ok=True)

    planned = load_csv(data_dir / "planned_path.csv")
    actual = load_csv(data_dir / "actual_path.csv")
    error = load_csv(data_dir / "error.csv")

    plt.figure(figsize=(8, 6))
    if planned.get("x") and planned.get("y"):
        plt.plot(planned["x"], planned["y"], color="green", linewidth=2.0, label="Planned Path")
    if actual.get("x") and actual.get("y"):
        plt.plot(actual["x"], actual["y"], color="red", linewidth=1.8, label="Actual Trajectory")

    plate_x = [-4.0, 4.0, 4.0, -4.0, -4.0]
    plate_y = [-2.5, -2.5, 2.5, 2.5, -2.5]
    plt.plot(
        plate_x,
        plate_y,
        color="dimgray",
        linewidth=1.4,
        linestyle="--",
        label="Plate Boundary",
    )

    obstacle = plt.Circle((1.5, 0.0), 0.45, color="gray", alpha=0.8, label="Obstacle")
    safety_circle = plt.Circle(
        (1.5, 0.0),
        1.25,
        color="red",
        fill=False,
        linestyle="--",
        linewidth=1.5,
        alpha=0.8,
        label="Safety Circle",
    )
    plt.gca().add_patch(obstacle)
    plt.gca().add_patch(safety_circle)
    plt.axis("equal")
    plt.grid(True, linestyle="--", alpha=0.4)
    plt.xlabel("X [m]")
    plt.ylabel("Y [m]")
    plt.title("Planned Path vs Actual Trajectory")
    plt.legend()
    plt.tight_layout()
    plt.savefig(results_dir / "path_compare.png", dpi=200)
    plt.close()

    plt.figure(figsize=(8, 4.5))
    if error.get("time") and error.get("error"):
        plt.plot(error["time"], error["error"], color="tab:blue", linewidth=1.8)
    plt.grid(True, linestyle="--", alpha=0.4)
    plt.xlabel("Time [s]")
    plt.ylabel("Error [m]")
    plt.title("Position Tracking Error")
    plt.tight_layout()
    plt.savefig(results_dir / "position_error.png", dpi=200)
    plt.close()

    print(f"Saved: {results_dir / 'path_compare.png'}")
    print(f"Saved: {results_dir / 'position_error.png'}")


if __name__ == "__main__":
    main()
