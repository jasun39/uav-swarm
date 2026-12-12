"""Pure helpers for starting PX4 SITL instances (no ROS dependency)."""


def spawn_positions_enu(n: int, spacing: float) -> list[tuple[float, float]]:
    """Spawn grid: a line along x_enu; element k-1 belongs to instance k."""
    return [(float(k * spacing), 0.0) for k in range(n)]


def px4_env(instance: int, pose_enu: tuple[float, float], base_env: dict[str, str],
            model: str = "gz_x500", autostart: int = 4001,
            headless: bool = False) -> dict[str, str]:
    """Environment for one PX4 instance; ``base_env`` is not modified."""
    env = dict(base_env)
    env["PX4_SYS_AUTOSTART"] = str(autostart)
    env["PX4_SIM_MODEL"] = model
    env["PX4_GZ_MODEL_POSE"] = f"{pose_enu[0]},{pose_enu[1]}"
    if headless:
        env["HEADLESS"] = "1"
    return env


def px4_cmd(px4_dir: str, instance: int) -> list[str]:
    """PX4 command line; -d = daemon mode (no interactive pxh shell)."""
    return [f"{px4_dir}/build/px4_sitl_default/bin/px4", "-d", "-i", str(instance)]


def agent_spawn_params(instance: int,
                       positions: list[tuple[float, float]]) -> dict[str, float]:
    """Spawn parameters for the agent; same source as the PX4 pose."""
    x, y = positions[instance - 1]
    return {"spawn_x_enu": float(x), "spawn_y_enu": float(y)}
