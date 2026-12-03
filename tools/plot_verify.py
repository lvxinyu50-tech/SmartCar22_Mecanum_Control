"""从无头实验 CSV 绘图。绘图依赖装在临时专用 venv，不改系统 Python。"""
import csv
from pathlib import Path
import subprocess
import sys
import tempfile
import venv

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "outputs"


def load_plotter():
    try:
        import matplotlib
    except ModuleNotFoundError:
        env = Path(tempfile.gettempdir()) / "smartcar22-control-plot"
        binary = "Scripts/python.exe" if sys.platform == "win32" else "bin/python"
        python = env / binary
        if Path(sys.prefix).resolve() == env.resolve():
            raise
        if not python.exists():
            venv.create(env, with_pip=True)
        probe = subprocess.run([python, "-c", "import matplotlib"],
                               capture_output=True)
        if probe.returncode:
            subprocess.run([python, "-m", "pip", "install", "matplotlib>=3.6,<4"],
                           check=True)
        sys.exit(subprocess.call([python, Path(__file__).resolve()]))
    matplotlib.use("Agg")
    from matplotlib import pyplot
    return pyplot


def read_rows(name):
    with (OUTPUT / name).open(newline="", encoding="utf-8") as source:
        return list(csv.DictReader(source))


def column(rows, name):
    return [float(row[name]) for row in rows]


def main():
    plt = load_plotter()
    step = read_rows("step.csv")
    square = read_rows("square.csv")
    route = [row for row in square if row["phase"] in ("square", "settle")]
    plt.rcParams.update({"font.size": 10, "axes.spines.top": False,
                         "axes.spines.right": False})
    fig, axes = plt.subplots(3, 2, figsize=(11, 8), layout="constrained")
    grid = axes[0, 0].get_subplotspec().get_gridspec()
    axes[0, 0].remove()
    axes[0, 1].remove()
    step_panel = fig.add_subplot(grid[0, :])
    step_panel.plot(column(step, "time_s"), column(step, "fl_meas"),
                    color="#087870", label="Encoder")
    step_panel.step(column(step, "time_s"), column(step, "fl_ref"), where="post",
                    color="#b45225", linestyle="--", label="Reference")
    step_panel.set(title="FL wheel | direct step, 0 to 18 rad/s",
                   xlabel="Time (s)", ylabel="Wheel rate (rad/s)", xlim=(0, 1))
    step_panel.legend()
    step_panel.grid(alpha=0.23)
    for wheel, panel in zip(("fl", "fr", "rl", "rr"), axes[1:].flat):
        panel.plot(column(route, "time_s"), column(route, wheel + "_meas"),
                   color="#087870", label="Encoder")
        panel.plot(column(route, "time_s"), column(route, wheel + "_ref"),
                   color="#b45225", linestyle="--", linewidth=1, label="Reference")
        panel.set(title=f"{wheel.upper()} | square tracking", xlabel="Time (s)",
                  ylabel="Wheel rate (rad/s)")
        panel.grid(alpha=0.23)
    fig.savefig(OUTPUT / "pid_step_response.png", dpi=155)
    plt.close(fig)

    fig, (path, yaw) = plt.subplots(1, 2, figsize=(12, 5), layout="constrained")
    # 车左为负的屏幕横轴，车头在图上方；图例说明物理坐标。
    path.plot([0, 0, 0.6, 0.6, 0], [0, 0.6, 0.6, 0, 0],
              color="#282828", linestyle=":", label="Requested")
    path.plot([-value for value in column(route, "y_odom_m")],
              column(route, "x_odom_m"), color="#ba6b25", label="Odometry")
    path.plot([-value for value in column(route, "y_true_m")],
              column(route, "x_true_m"), color="#087870", label="Plant truth")
    path.scatter(-float(route[-1]["y_true_m"]), float(route[-1]["x_true_m"]),
                 color="black", marker="x", label="Resting endpoint", zorder=4)
    path.set(aspect="equal", xlabel="Right = -Y (m)", ylabel="Forward = X (m)",
             title="0.60 m square | top view")
    path.legend(loc="center")
    path.grid(alpha=0.23)
    yaw.plot(column(square, "time_s"), column(square, "yaw_true_deg"),
             label="Plant truth", color="#087870")
    yaw.plot(column(square, "time_s"), column(square, "yaw_imu_deg"),
             label="IMU estimate", color="#ba6b25", linestyle="--")
    stop_time = next(float(row["time_s"]) for row in square
                     if row["phase"] == "estop")
    yaw.axvline(stop_time, color="#545775", linestyle=":", label="Moving ESTOP")
    yaw.set(title="Heading error | square, then moving ESTOP",
            xlabel="Time (s)", ylabel="Yaw from 0° (deg)")
    yaw.legend()
    yaw.grid(alpha=0.23)
    fig.savefig(OUTPUT / "square_path_verify.png", dpi=155)
    plt.close(fig)
    print("Saved outputs/pid_step_response.png and outputs/square_path_verify.png")


if __name__ == "__main__":
    main()
