#!/usr/bin/env python3
"""
Generates the robot and sidecar compose files for N robots (1–200). Called by start.sh.

Robots: Gazebo (default, N ≤ 16): gazebo-server + one robot-simulation container
per robot. --dummy: each robot runs a namespaced dummy_publisher, no simulator.

local (default): docker-compose.robots.yml and docker-compose.attestation.yml,
  everything on this host.
remote: generated/docker-compose.{robots,attestation}-N{N}-remote{1,2}.yml,
  robots 1..100 on remote1, 101..200 on remote2 (dummy only).

    python3 generate_compose.py --robots 4                          # local, Gazebo
    python3 generate_compose.py --robots 32 --dummy                 # local, dummy
    python3 generate_compose.py --robots 64 --dummy --mode remote   # remote1, dummy
"""
import argparse
import math
import os
import sys

MAX_ROBOTS    = 200
GAZEBO_LIMIT  = 16   # most robots one gazebo-server runs
REMOTE1_LIMIT = 100  # remote mode: robots 1..100 on remote1
REMOTE2_LIMIT = 200  # remote mode: robots 101..200 on remote2

CONTRACT_TO_IMAGE = {
    "AttestationManagerLV": "attestation-sidecar:latest",
    "AttestationManagerV2": "attestation-sidecar:latest",
    "AttestationManagerV3": "attestation-sidecar:latest",
}

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))


# Per-world spawn presets for Gazebo mode (N≤4).
# Chosen to avoid model obstacles and keep robots ≥1m apart.
WORLD_SPAWN_POSITIONS = {
    # turtlebot3_world: 3×3 cylinder grid at ±1.1m spacing (r=0.15m).
    # Corners of a 1m square sit in the four open diagonal gaps.
    "turtlebot3_world": [(1.5, 0.5), (-1.5, 0.5), (-1.5, -0.5), (1.5, -0.5)],
    # swarm_arena: 16×16 walled empty room. Robots spawn at the four inner
    # corners (±2,±2), one per quadrant, for symmetric quadrant-loop missions.
    "swarm_arena": [(2.0, 2.0), (-2.0, 2.0), (-2.0, -2.0), (2.0, -2.0)],
}

# Nav2 occupancy map per world (filename inside turtlebot3_navigation2/map/).
# Worlds not listed here use the default map.yaml (the turtlebot3_world map).
WORLD_MAP = {
    "swarm_arena": "swarm_arena.yaml",
}


def robot_position(i: int, spacing: float = 5.0, world: str = "empty",
                   formation: bool = False, formation_scale: float = 2.0,
                   grid_cols: int = 0, grid_rows: int = 0, grid_spacing: float = 1.0):
    """Return (x, y) spawn position for robot i (1-indexed).

    Formation mode (N≤4): corners of a 2d×2d square — robot1 (+d,+d), robot2 (-d,+d),
    robot3 (-d,-d), robot4 (+d,-d) — matching the slot offsets the formation_agent uses.
    Compact grid mode (4<N≤GAZEBO_LIMIT): ceil(sqrt(N))×ceil(sqrt(N)) centered grid at
    grid_spacing metre intervals — robots spawn stationary, no formation agent runs.
    World preset (N≤4): per-world fixed positions (see WORLD_SPAWN_POSITIONS).
    Default: 10-per-row grid at `spacing` metres — dummy mode.
    """
    if formation:
        d = formation_scale
        corners = [(d, d), (-d, d), (-d, -d), (d, -d)]
        if 1 <= i <= len(corners):
            return corners[i - 1]
    preset = WORLD_SPAWN_POSITIONS.get(world, [])
    if preset and 1 <= i <= len(preset):
        return preset[i - 1]
    if grid_cols > 0:
        col = (i - 1) % grid_cols
        row = (i - 1) // grid_cols
        x = (col - (grid_cols - 1) / 2.0) * grid_spacing
        y = ((grid_rows - 1) / 2.0 - row) * grid_spacing
        return round(x, 3), round(y, 3)
    row_idx = (i - 1) // 10
    col_idx = (i - 1) % 10
    return col_idx * spacing, row_idx * spacing


# ── Robot compose generators ──────────────────────────────────────────────────

def generate_robots_yml_gazebo(n: int, gpu: bool = False, gui: bool = False, world: str = "empty",
                               formation: bool = False, formation_scale: float = 2.0) -> str:
    """gazebo-server + N robot-simulation containers on the ros-net bridge."""
    lines = [
        "# docker-compose.robots.yml",
        f"# AUTO-GENERATED for {n} robot(s) [Gazebo mode] — edit generate_compose.py, not this file.",
        "",
        "services:",
        "  gazebo-server:",
        "    image: gazebo-server",
        "    container_name: gazebo-server",
        "    hostname: gazebo-server",
        "    environment:",
        "      - ROS_DOMAIN_ID=${ROS_DOMAIN_ID}",
        "      - GAZEBO_AUDIO_DEVICE=none",
        "      - GAZEBO_WORLD=${GAZEBO_WORLD:-empty}",
        "    ports:",
        '      - "127.0.0.1:11345:11345"',
        "    tty: true",
        "    stdin_open: true",
        "    networks:",
        "      - ros-net",
    ]
    if gpu:
        lines += [
            "    deploy:",
            "      resources:",
            "        reservations:",
            "          devices:",
            "            - driver: nvidia",
            "              count: 1",
            "              capabilities: [gpu]",
        ]

    # For N>4 use a compact centered grid so robots stand still without a
    # formation agent — intended for Gazebo photo runs.
    grid_cols = grid_rows = 0
    if n > 4:
        grid_cols = math.ceil(math.sqrt(n))
        grid_rows = math.ceil(n / grid_cols)

    nav2_map = WORLD_MAP.get(world, "map.yaml")
    for i in range(1, n + 1):
        x, y = robot_position(i, world=world, formation=formation,
                              formation_scale=formation_scale,
                              grid_cols=grid_cols, grid_rows=grid_rows)
        lines += [
            "",
            f"  robot{i}:",
            f"    image: robot-simulation",
            f"    container_name: robot{i}",
            f"    hostname: robot{i}",
            f"    environment:",
            f"        - ROS_DOMAIN_ID=${{ROS_DOMAIN_ID}}",
            f"        - GAZEBO_MASTER_URI=http://gazebo-server:11345",
            f"        - NAMESPACE=robot{i}",
            f"        - X_POSE={x}",
            f"        - Y_POSE={y}",
            f"        - NAV2_MAP={nav2_map}",
            f"        - ENABLE_NAV2=${{ENABLE_NAV2:-false}}",
            f"        - ENABLE_FORMATION=${{ENABLE_FORMATION:-false}}",
            f"        - FORMATION_SCALE=${{FORMATION_SCALE:-2.0}}",
            f"        - K_ATT=${{K_ATT:-0.8}}",
            f"        - K_FORM=${{K_FORM:-3.0}}",
            f'    command: bash -c "./start_turtlebot.sh"',
            f"    depends_on:",
            f"      - gazebo-server",
            f"    stdin_open: true",
            f"    tty: true",
            f"    networks:",
            f"      - ros-net",
        ]

    if gui:
        gui_lines = [
            "",
            "  gazebo-gui:",
            "    image: gazebo-gui",
            "    container_name: gazebo-gui",
            "    hostname: gazebo-gui",
            "    environment:",
            "      - ROS_DOMAIN_ID=${ROS_DOMAIN_ID}",
            "      - GAZEBO_MASTER_URI=http://gazebo-server:11345",
            # Mount the turtlebot3_gazebo model tree so gzclient can resolve
            # model://turtlebot3_common/meshes/*.dae URIs for robot visuals.
            "      - GAZEBO_MODEL_PATH=/home/ubuntu/turtlebot3_models",
            "    ports:",
            '      - "6080:80"',
            "    security_opt:",
            "      - seccomp:unconfined",
            "    volumes:",
            "      - ./dockerfiles/robot-simulation/src/turtlebot3_simulations/turtlebot3_gazebo/models:/home/ubuntu/turtlebot3_models:ro",
            "    depends_on:",
            "      - gazebo-server",
            "    networks:",
            "      - ros-net",
        ]
        if gpu:
            gui_lines += [
                "    deploy:",
                "      resources:",
                "        reservations:",
                "          devices:",
                "            - driver: nvidia",
                "              count: 1",
                "              capabilities: [gpu]",
            ]
        lines += gui_lines

    lines += [
        "",
        "networks:",
        "  ros-net:",
        "    driver: bridge",
        "    name: ros-net",
    ]

    return "\n".join(lines) + "\n"


def generate_robots_yml_dummy(n: int) -> str:
    """Each robot runs a namespaced ROS2 dummy_publisher.
    Loads the full rclcpp/rmw/FastDDS library stack (realistic memory map for
    attestation) without requiring Gazebo or a DDS discovery server.
    """
    lines = [
        "# docker-compose.robots.yml",
        f"# AUTO-GENERATED for {n} robot(s) [dummy mode] — edit generate_compose.py, not this file.",
        "",
        "services:",
    ]

    for i in range(1, n + 1):
        lines += [
            "",
            f"  robot{i}:",
            f"    image: robot-simulation",
            f"    container_name: robot{i}",
            f"    hostname: robot{i}",
            f"    environment:",
            f"        - NAMESPACE=robot{i}",
            f"        - ENABLE_NAV2=${{ENABLE_NAV2:-false}}",
            f'    command: bash -c "source /opt/ros/humble/setup.bash && source /home/agent/ros2_ws/install/setup.bash && ros2 launch c_example_package dummy_publisher.launch.py namespace:=robot{i}"',
            f"    stdin_open: true",
            f"    tty: true",
        ]

    return "\n".join(lines) + "\n"


def generate_robots_yml(n: int, dummy: bool, gpu: bool = False, gui: bool = False, world: str = "empty",
                        formation: bool = False, formation_scale: float = 2.0) -> str:
    if dummy:
        return generate_robots_yml_dummy(n)
    return generate_robots_yml_gazebo(n, gpu=gpu, gui=gui, world=world,
                                      formation=formation, formation_scale=formation_scale)


def generate_robots_remote_yml(n_start: int, n_end: int) -> str:
    """Remote robots: namespaced ROS2 dummy_publisher (same as local dummy mode)."""
    lines = [
        "# docker-compose.robots-remote.yml",
        f"# AUTO-GENERATED for robots {n_start}–{n_end} on remote host [dummy mode].",
        "# edit generate_compose.py, not this file.",
        "",
        "services:",
    ]

    for i in range(n_start, n_end + 1):
        lines += [
            "",
            f"  robot{i}:",
            f"    image: robot-simulation",
            f"    container_name: robot{i}",
            f"    hostname: robot{i}",
            f"    environment:",
            f"        - NAMESPACE=robot{i}",
            f"        - ENABLE_NAV2=${{ENABLE_NAV2:-false}}",
            f'    command: bash -c "source /opt/ros/humble/setup.bash && source /home/agent/ros2_ws/install/setup.bash && ros2 launch c_example_package dummy_publisher.launch.py namespace:=robot{i}"',
            f"    stdin_open: true",
            f"    tty: true",
        ]

    return "\n".join(lines) + "\n"


# ── Attestation compose generators ───────────────────────────────────────────

def generate_attestation_yml(n: int, start: int = 1, config_dir: str = "./config",
                             sidecar_image: str = "attestation-sidecar:latest",
                             no_cpu_limit: bool = False,
                             attest_gzserver: bool = False) -> str:
    """Sidecars start..n on a single host. Reaches Besu via host-exposed ports."""
    lines = [
        "# docker-compose.attestation.yml",
        f"# AUTO-GENERATED for {n} robot(s) — edit generate_compose.py, not this file.",
        "",
        "services:",
    ]

    for i in range(start, n + 1):
        port = 8000 + i
        pid_target = "gazebo-server" if attest_gzserver else f"robot{i}"
        sidecar_lines = [
            f"  robot{i}-sidecar:",
            f"    container_name: robot{i}-sidecar",
            # A sidecar exits when it cannot reach Besu at startup (e.g. while
            # many containers start at once): Docker starts it again.
            f"    restart: on-failure:5",
            f"    image: {sidecar_image}",
            f"    environment:",
            f"      - CONFIG_PATH=/config/robot{i}.json",
            f"      - ROUNDS=${{ROUNDS}}",
            f"      - AUTO_START=${{AUTO_START}}",
            f"      - WAIT_FOR_TX_CONFIRMATIONS=${{WAIT_FOR_TX_CONFIRMATIONS}}",
            f"      - WAIT_FOR_VERIFICATION_RESULT=${{WAIT_FOR_VERIFICATION_RESULT}}",
            f"      - ATTESTATION_INTERVAL_MS=${{ATTESTATION_INTERVAL_MS}}",
            f"      - ATTESTATION_INTERVAL_MODE=${{ATTESTATION_INTERVAL_MODE}}",
            f"      - ITERQ_THRESHOLD=${{ITERQ_THRESHOLD}}",
            f"      - SALT_MEASUREMENT=${{SALT_MEASUREMENT}}",
            f"      - EVENT_CONFIRMATIONS=${{EVENT_CONFIRMATIONS}}",
            f"      - EVENT_POLL_INTERVAL=${{EVENT_POLL_INTERVAL}}",
            f"      - EVENT_BATCH_SIZE=${{EVENT_BATCH_SIZE}}",
            f"      - LOG_LEVEL=${{LOG_LEVEL}}",
            f"      - ENABLE_LIBS_HASH=${{ENABLE_LIBS_HASH}}",
            f"      - SELF_INTEGRITY_ENABLED=${{SELF_INTEGRITY_ENABLED}}",
            f"      - FORCE_VERDICT=${{FORCE_VERDICT_ROBOT{i}:-}}",  # experiment only: valid or invalid
            f"    ports:",
            f'      - "127.0.0.1:{port}:8000"',
            f"    volumes:",
            f"      - {config_dir}/robot{i}.json:/config/robot{i}.json",
            f"      - /var/run/docker.sock:/var/run/docker.sock",
            f"      - ./checkpoints/robot{i}-sidecar:/checkpoints",
            f'    pid: "container:{pid_target}"',
            f"    cap_add:",
            f"      - SYS_PTRACE",
        ]
        if not no_cpu_limit:
            sidecar_lines += [
                f"    deploy:",
                f"      resources:",
                f"        limits:",
                f"          cpus: '${{CPU_LIMIT}}'",
            ]
        sidecar_lines += [
            f"    extra_hosts:",
            f'      - "host.docker.internal:host-gateway"',
            f"",
        ]
        lines += sidecar_lines

    return "\n".join(lines) + "\n"


def generate_attestation_remote_yml(n_start: int, n_end: int, config_dir: str = "./config-dummy",
                                    blockchain_host: str = "",
                                    sidecar_image: str = "attestation-sidecar:latest",
                                    no_cpu_limit: bool = False) -> str:
    """Sidecars n_start..n_end on remote host.
    blockchain_host is local machine's IP reachable from the remote host; it is injected
    as the resolution target for host.docker.internal so the same config JSON works
    on both local and remote sidecars.
    """
    lines = [
        "# docker-compose.attestation-remote.yml",
        f"# AUTO-GENERATED for sidecars {n_start}–{n_end} on remote host.",
        "# edit generate_compose.py, not this file.",
        "",
        "services:",
    ]

    for i in range(n_start, n_end + 1):
        port = 8000 + i
        lines += [
            f"  robot{i}-sidecar:",
            f"    container_name: robot{i}-sidecar",
            # A sidecar exits when it cannot reach Besu at startup (e.g. while
            # many containers start at once): Docker starts it again.
            f"    restart: on-failure:5",
            f"    image: {sidecar_image}",
            f"    environment:",
            f"      - CONFIG_PATH=/config/robot{i}.json",
            f"      - ROUNDS=${{ROUNDS}}",
            f"      - AUTO_START=${{AUTO_START}}",
            f"      - WAIT_FOR_TX_CONFIRMATIONS=${{WAIT_FOR_TX_CONFIRMATIONS}}",
            f"      - WAIT_FOR_VERIFICATION_RESULT=${{WAIT_FOR_VERIFICATION_RESULT}}",
            f"      - ATTESTATION_INTERVAL_MS=${{ATTESTATION_INTERVAL_MS}}",
            f"      - ATTESTATION_INTERVAL_MODE=${{ATTESTATION_INTERVAL_MODE}}",
            f"      - ITERQ_THRESHOLD=${{ITERQ_THRESHOLD}}",
            f"      - SALT_MEASUREMENT=${{SALT_MEASUREMENT}}",
            f"      - EVENT_CONFIRMATIONS=${{EVENT_CONFIRMATIONS}}",
            f"      - EVENT_POLL_INTERVAL=${{EVENT_POLL_INTERVAL}}",
            f"      - EVENT_BATCH_SIZE=${{EVENT_BATCH_SIZE}}",
            f"      - LOG_LEVEL=${{LOG_LEVEL}}",
            f"      - ENABLE_LIBS_HASH=${{ENABLE_LIBS_HASH}}",
            f"      - SELF_INTEGRITY_ENABLED=${{SELF_INTEGRITY_ENABLED}}",
            f"      - FORCE_VERDICT=${{FORCE_VERDICT_ROBOT{i}:-}}",  # experiment only: valid or invalid
            f"    ports:",
            f'      - "0.0.0.0:{port}:8000"',
            f"    volumes:",
            f"      - {config_dir}/robot{i}.json:/config/robot{i}.json",
            f"      - /var/run/docker.sock:/var/run/docker.sock",
            f"      - ./checkpoints/robot{i}-sidecar:/checkpoints",
            f'    pid: "container:robot{i}"',
            f"    cap_add:",
            f"      - SYS_PTRACE",
        ]
        if not no_cpu_limit:
            lines += [
                f"    deploy:",
                f"      resources:",
                f"        limits:",
                f"          cpus: '${{CPU_LIMIT}}'",
            ]
        if blockchain_host:
            lines += [
                f"    extra_hosts:",
                f'      - "host.docker.internal:{blockchain_host}"',
            ]
        lines.append("")

    return "\n".join(lines) + "\n"


# ── Entry point ───────────────────────────────────────────────────────────────

if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description=f"Generate docker-compose files for N robots (1–{MAX_ROBOTS})"
    )
    parser.add_argument(
        "--robots", type=int, required=True,
        help=f"Number of robots (1–{MAX_ROBOTS}; at most {GAZEBO_LIMIT} with Gazebo).",
    )
    parser.add_argument(
        "--dummy", action="store_true", default=False,
        help="Robots run a dummy_publisher instead of the Gazebo simulation.",
    )
    parser.add_argument(
        "--blockchain-host", default="",
        help="Local machine IP reachable from remote hosts (injected as host.docker.internal "
             "so remote sidecars can reach the Besu validators on d-mutra).",
    )
    parser.add_argument(
        "--mode", choices=["local", "remote"], default="local",
        help="local (default): everything on this host. "
             "remote: robots and sidecars on the remote hosts.",
    )
    parser.add_argument(
        "--contract", default="AttestationManagerLV",
        choices=list(CONTRACT_TO_IMAGE.keys()),
        help="Smart contract in use — determines which sidecar image is written into compose files "
             "(default: AttestationManagerLV).",
    )
    parser.add_argument(
        "--no-cpu-limit", action="store_true", default=False,
        help="Omit the deploy.resources.limits.cpus block from sidecar services (uncapped).",
    )
    parser.add_argument(
        "--attest-gzserver", action="store_true", default=False,
        help="Test-only local Gazebo mode: make robot1 sidecar attach to gazebo-server PID namespace.",
    )
    parser.add_argument(
        "--gpu", action="store_true", default=False,
        help="Add NVIDIA GPU reservation to the gazebo-server container (Gazebo mode only, N≤4).",
    )
    parser.add_argument(
        "--gui", "--vnc", dest="gui", action="store_true", default=False,
        help="Add a gazebo-gui container (Gazebo client in a web VNC desktop, port 6080) "
             "on ros-net (Gazebo mode only). --vnc is the old name.",
    )
    parser.add_argument(
        "--world", default="empty",
        help="Gazebo world name — selects world-aware spawn positions (Gazebo mode only, N≤4).",
    )
    parser.add_argument(
        "--formation", action="store_true", default=False,
        help="Formation experiment (Gazebo mode only, N≤4): spawn robots at the "
             "square corners (±d,±d) and set ENABLE_FORMATION=true default.",
    )
    parser.add_argument(
        "--formation-scale", type=float, default=2.0,
        help="Formation half-diagonal d (m) — square-corner spawn distance (default 2.0).",
    )
    args = parser.parse_args()

    if not 1 <= args.robots <= MAX_ROBOTS:
        print(f"❌ --robots must be between 1 and {MAX_ROBOTS} (got {args.robots})")
        sys.exit(1)

    if not args.dummy and args.robots > GAZEBO_LIMIT:
        print(f"❌ Gazebo runs at most {GAZEBO_LIMIT} robots: use --dummy for more")
        sys.exit(1)

    if args.attest_gzserver and (args.mode != "local" or args.robots != 4 or args.dummy):
        print("❌ --attest-gzserver is only valid for local Gazebo mode with --robots 4")
        sys.exit(1)

    for flag in ("gpu", "gui", "formation", "attest_gzserver"):
        if args.dummy and getattr(args, flag):
            print(f"❌ --{flag.replace('_', '-')} needs Gazebo: not valid with --dummy")
            sys.exit(1)
    if args.dummy and args.world != "empty":
        print("❌ --world needs Gazebo: not valid with --dummy")
        sys.exit(1)

    n = args.robots
    sidecar_image = CONTRACT_TO_IMAGE[args.contract]
    no_cpu_limit  = args.no_cpu_limit
    gpu           = args.gpu
    gui           = args.gui
    world         = args.world
    formation     = args.formation
    formation_scale = args.formation_scale
    dummy         = args.dummy
    robot_mode    = "dummy" if dummy else "Gazebo"
    cfg_dir       = "./config-dummy" if dummy else "./config"

    if args.mode == "remote":
        # ── REMOTE MODE: all robots on remote host(s) ─────────────────────────
        gen_dir = os.path.join(SCRIPT_DIR, "generated")
        os.makedirs(gen_dir, exist_ok=True)

        # Remote1: robots 1..min(n, REMOTE1_LIMIT)
        r1_end = min(n, REMOTE1_LIMIT)

        robots_r1_path = os.path.join(gen_dir, f"docker-compose.robots-N{n}-remote1.yml")
        with open(robots_r1_path, "w") as f:
            if dummy:
                f.write(generate_robots_remote_yml(1, r1_end))
            else:
                f.write(generate_robots_yml_gazebo(n, gpu=gpu, gui=gui, world=world))
        print(f"✅ {robots_r1_path}  (robots 1–{r1_end}, {robot_mode} mode)")

        attest_r1_path = os.path.join(gen_dir, f"docker-compose.attestation-N{n}-remote1.yml")
        with open(attest_r1_path, "w") as f:
            f.write(generate_attestation_remote_yml(1, r1_end, config_dir=cfg_dir,
                                                    blockchain_host=args.blockchain_host,
                                                    sidecar_image=sidecar_image,
                                                    no_cpu_limit=no_cpu_limit))
        print(f"✅ {attest_r1_path}  (sidecars 1–{r1_end}, image: {sidecar_image})")

        # Remote2: robots REMOTE1_LIMIT+1..min(n, REMOTE2_LIMIT) (only when N > REMOTE1_LIMIT)
        if n > REMOTE1_LIMIT:
            r2_end = min(n, REMOTE2_LIMIT)

            robots_r2_path = os.path.join(gen_dir, f"docker-compose.robots-N{n}-remote2.yml")
            with open(robots_r2_path, "w") as f:
                f.write(generate_robots_remote_yml(REMOTE1_LIMIT + 1, r2_end))
            print(f"✅ {robots_r2_path}  (robots {REMOTE1_LIMIT + 1}–{r2_end}, dummy mode)")

            attest_r2_path = os.path.join(gen_dir, f"docker-compose.attestation-N{n}-remote2.yml")
            with open(attest_r2_path, "w") as f:
                f.write(generate_attestation_remote_yml(REMOTE1_LIMIT + 1, r2_end,
                                                        config_dir=cfg_dir,
                                                        blockchain_host=args.blockchain_host,
                                                        sidecar_image=sidecar_image,
                                                        no_cpu_limit=no_cpu_limit))
            print(f"✅ {attest_r2_path}  (sidecars {REMOTE1_LIMIT + 1}–{r2_end}, image: {sidecar_image})")

    else:
        # ── LOCAL MODE: everything on d-mutra ─────────────────────────────────
        robots_path      = os.path.join(SCRIPT_DIR, "docker-compose.robots.yml")
        attestation_path = os.path.join(SCRIPT_DIR, "docker-compose.attestation.yml")

        with open(robots_path, "w") as f:
            f.write(generate_robots_yml(n, dummy, gpu=gpu, gui=gui, world=world,
                                        formation=formation, formation_scale=formation_scale))
        print(f"✅ {robots_path}  ({n} robots, {robot_mode} mode"
              + (f", formation d={formation_scale}" if formation else "") + ")")

        with open(attestation_path, "w") as f:
            f.write(generate_attestation_yml(n, config_dir=cfg_dir, sidecar_image=sidecar_image,
                                             no_cpu_limit=no_cpu_limit,
                                             attest_gzserver=args.attest_gzserver))
        print(f"✅ {attestation_path}  ({n} sidecars, image: {sidecar_image}, ports 8001–{8000 + n})")
