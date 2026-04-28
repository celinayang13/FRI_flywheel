from __future__ import annotations

import csv
from pathlib import Path


def _load_csv(path: Path) -> dict[str, list]:
    columns: dict[str, list] = {}
    with path.open(encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            for key, val in row.items():
                columns.setdefault(key, [])
                try:
                    columns[key].append(float(val))
                except (ValueError, TypeError):
                    columns[key].append(val)
    return columns


def plot_run(csv_path: Path, output_path: Path | None = None) -> Path:
    import matplotlib.pyplot as plt

    data = _load_csv(csv_path)
    t = data["monotonic_s"]
    command = data.get("command", [""])[0]

    fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    fig.suptitle(csv_path.name, fontsize=10)

    # RPM
    ax = axes[0]
    ax.plot(t, data["target_rpm"], label="target", linestyle="--", color="gray")
    ax.plot(t, data["measured_rpm"], label="measured", color="tab:blue")
    if command == "spin":
        ax.plot(t, data["commanded_rpm"], label="commanded", linestyle=":", color="tab:orange")
    ax.set_ylabel("RPM")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)

    # Error
    ax = axes[1]
    ax.plot(t, data["controller_error"], color="tab:red")
    ax.axhline(0, color="black", linewidth=0.5)
    ax.set_ylabel("Error (RPM)")
    ax.grid(True, alpha=0.3)

    # Duty / PWM
    ax = axes[2]
    ax.plot(t, data["duty"], color="tab:green")
    ax.axhline(0, color="black", linewidth=0.5)
    ax.set_ylabel("Duty (PWM)")
    ax.set_xlabel("Time (s)")
    ax.grid(True, alpha=0.3)

    fig.tight_layout()

    if output_path is None:
        output_path = csv_path.with_suffix(".png")
    fig.savefig(output_path, dpi=150)
    plt.close(fig)
    return output_path


def plot_response(csv_path: Path, output_path: Path | None = None) -> Path:
    import matplotlib.pyplot as plt

    data = _load_csv(csv_path)
    t = data["monotonic_s"]

    fig, ax = plt.subplots(figsize=(10, 4))
    fig.suptitle(csv_path.name, fontsize=10)

    ax.plot(t, data["target_rpm"], label="target", linestyle="--", color="gray")
    ax.plot(t, data["measured_rpm"], label="measured", color="tab:blue", linewidth=1.2)
    ax.fill_between(t, data["target_rpm"], data["measured_rpm"], alpha=0.15, color="tab:blue")
    ax.axhline(0, color="black", linewidth=0.5)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("RPM")
    ax.legend(fontsize=9)
    ax.grid(True, alpha=0.3)

    fig.tight_layout()

    if output_path is None:
        output_path = csv_path.with_stem(csv_path.stem + "_response").with_suffix(".png")
    fig.savefig(output_path, dpi=150)
    plt.close(fig)
    return output_path
