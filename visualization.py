import os

import matplotlib.pyplot as plt


class UAVVisualizer:
    """Visualization system for UAV trajectories and conflicts"""

    def __init__(self):
        self.fig = None
        self.ax = None

    def create_2d_plot(self, primary_path, other_drones, conflicts, title):
        """Create 2D trajectory plot"""
        fig, ax = plt.subplots(figsize=(12, 8))

        # Plot primary mission
        if primary_path:
            x_coords = [wp["x"] for wp in primary_path]
            y_coords = [wp["y"] for wp in primary_path]
            ax.plot(
                x_coords,
                y_coords,
                "bo-",
                linewidth=3,
                markersize=8,
                label="Primary Mission",
                alpha=0.8,
            )
            ax.scatter(
                x_coords[0], y_coords[0], color="green", s=150, marker="^", label="Start", zorder=5
            )
            ax.scatter(
                x_coords[-1], y_coords[-1], color="red", s=150, marker="s", label="End", zorder=5
            )

        # Plot other drones
        colors = ["orange", "purple", "brown", "pink", "gray", "olive"]
        for i, drone_path in enumerate(other_drones):
            if drone_path:
                x_coords = [wp["x"] for wp in drone_path]
                y_coords = [wp["y"] for wp in drone_path]
                color = colors[i % len(colors)]
                ax.plot(
                    x_coords,
                    y_coords,
                    color=color,
                    linestyle="--",
                    linewidth=2,
                    marker="o",
                    markersize=4,
                    label=f"Drone {i}",
                    alpha=0.7,
                )

        # Highlight conflicts
        for conflict in conflicts:
            x, y = conflict["location"][0], conflict["location"][1]
            circle = plt.Circle((x, y), 5, color="red", fill=False, linewidth=2, alpha=0.7)
            ax.add_patch(circle)
            ax.scatter(x, y, color="red", s=100, marker="X", alpha=0.8, zorder=10)

        ax.set_xlabel("X Position (m)")
        ax.set_ylabel("Y Position (m)")
        ax.set_title(title)
        ax.legend(bbox_to_anchor=(1.05, 1), loc="upper left")
        ax.grid(True, alpha=0.3)
        ax.set_aspect("equal")

        return fig, ax

    def create_3d_plot(self, primary_path, other_drones, conflicts, title):
        """Create 3D trajectory plot"""
        fig = plt.figure(figsize=(14, 10))
        ax = fig.add_subplot(111, projection="3d")

        # Plot primary mission
        if primary_path:
            x_coords = [wp["x"] for wp in primary_path]
            y_coords = [wp["y"] for wp in primary_path]
            z_coords = [wp.get("z", 0) for wp in primary_path]
            ax.plot(
                x_coords,
                y_coords,
                z_coords,
                "bo-",
                linewidth=3,
                markersize=8,
                label="Primary Mission",
            )
            ax.scatter(
                x_coords[0],
                y_coords[0],
                z_coords[0],
                color="green",
                s=150,
                marker="^",
                label="Start",
            )
            ax.scatter(
                x_coords[-1],
                y_coords[-1],
                z_coords[-1],
                color="red",
                s=150,
                marker="s",
                label="End",
            )

        # Plot other drones
        colors = ["orange", "purple", "brown", "pink", "gray", "olive"]
        for i, drone_path in enumerate(other_drones):
            if drone_path:
                x_coords = [wp["x"] for wp in drone_path]
                y_coords = [wp["y"] for wp in drone_path]
                z_coords = [wp.get("z", 0) for wp in drone_path]
                color = colors[i % len(colors)]
                ax.plot(
                    x_coords,
                    y_coords,
                    z_coords,
                    color=color,
                    linestyle="--",
                    linewidth=2,
                    marker="o",
                    markersize=4,
                    label=f"Drone {i}",
                )

        # Highlight conflicts
        for conflict in conflicts:
            x, y, z = conflict["location"]
            ax.scatter(x, y, z, color="red", s=200, marker="X", alpha=0.8)

        ax.set_xlabel("X Position (m)")
        ax.set_ylabel("Y Position (m)")
        ax.set_zlabel("Z Position (m)")
        ax.set_title(title)
        ax.legend()

        return fig, ax

    def create_time_analysis(self, primary_path, other_drones, conflicts):
        """Create time-based analysis plots"""
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10))

        # Time vs Position plot
        if primary_path:
            times = [wp["time"] for wp in primary_path]
            x_coords = [wp["x"] for wp in primary_path]
            y_coords = [wp["y"] for wp in primary_path]

            ax1.plot(times, x_coords, "b-", label="Primary X", linewidth=2)
            ax1.plot(times, y_coords, "b--", label="Primary Y", linewidth=2)

        colors = ["orange", "purple", "brown"]
        for i, drone_path in enumerate(other_drones[:3]):
            if drone_path:
                times = [wp["time"] for wp in drone_path]
                x_coords = [wp["x"] for wp in drone_path]
                color = colors[i % len(colors)]
                ax1.plot(
                    times, x_coords, color=color, linestyle="-", alpha=0.7, label=f"Drone {i} X"
                )

        ax1.set_xlabel("Time (s)")
        ax1.set_ylabel("Position (m)")
        ax1.set_title("Position vs Time")
        ax1.legend()
        ax1.grid(True, alpha=0.3)

        # Conflict timeline
        if conflicts:
            conflict_times = [c["time"] for c in conflicts]
            conflict_drones = [c["conflict_with"] for c in conflicts]

            for i, (time, drone) in enumerate(zip(conflict_times, conflict_drones)):
                ax2.scatter(time, i, color="red", s=100, alpha=0.7)
                ax2.text(time, i, f"{drone}", fontsize=8, ha="center", va="bottom")

        ax2.set_xlabel("Time (s)")
        ax2.set_ylabel("Conflict Index")
        ax2.set_title("Conflict Timeline")
        ax2.grid(True, alpha=0.3)

        return fig


def create_visualization(primary_path, other_drones, conflicts, scenario_name):
    """Main visualization function"""
    visualizer = UAVVisualizer()

    # Create output directory
    os.makedirs("visualizations", exist_ok=True)

    # 2D Plot
    visualizer.create_2d_plot(primary_path, other_drones, conflicts, f"{scenario_name} - 2D View")
    plt.tight_layout()
    plt.savefig(
        f"visualizations/{scenario_name.replace(' ', '_').lower()}_2d.png",
        dpi=300,
        bbox_inches="tight",
    )
    plt.close()

    # 3D Plot
    visualizer.create_3d_plot(primary_path, other_drones, conflicts, f"{scenario_name} - 3D View")
    plt.tight_layout()
    plt.savefig(
        f"visualizations/{scenario_name.replace(' ', '_').lower()}_3d.png",
        dpi=300,
        bbox_inches="tight",
    )
    plt.close()

    # Time analysis
    visualizer.create_time_analysis(primary_path, other_drones, conflicts)
    plt.tight_layout()
    plt.savefig(
        f"visualizations/{scenario_name.replace(' ', '_').lower()}_time.png",
        dpi=300,
        bbox_inches="tight",
    )
    plt.close()

    print("✅ Visualizations saved in 'visualizations/' directory")
