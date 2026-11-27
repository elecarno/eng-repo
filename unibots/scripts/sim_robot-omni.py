import math
import time
from pathlib import Path
import mujoco
import mujoco.viewer
from pynput import keyboard

MODEL_PATH = Path("../unibot_mujoco/scene.xml")

# Fake 2D chassis motion toggle (True = direct 2D velocity on chassis + wheel visuals)
FAKE_OMNI_2D = True

# Chassis 2D speeds when FAKE_OMNI_2D = True (m/s and rad/s)
CHASSIS_LINEAR_SPEED = 0.4   # Arrow keys: Up/Down (forward/back), Left/Right (strafe left/right)
CHASSIS_YAW_SPEED = 1.5      # Q/E: yaw left/right

# Wheel visual speed scaling (rad/s)
LINEAR_SPEED = 10.0          # Arrow keys: Up/Down (forward/back), Left/Right (strafe left/right)
YAW_SPEED = 8.0              # Q/E: rotate left/right
SMOOTHING = 0.25             # 0..1 per step; higher = snappier, lower = smoother

# Flip signs (-1.0 or +1.0) if any axis feels reversed
FORWARD_SIGN = 1.0
STRAFE_SIGN = 1.0
YAW_SIGN = 1.0

# Sign convention for your wheel joints (+1.0 right side, -1.0 left side)
WHEEL_SIGNS = {
    "wheel-fr": 1.0,
    "wheel-fl": -1.0,
    "wheel-br": 1.0,
    "wheel-bl": -1.0,
}

# Mecanum inverse kinematics (body frame: +vx forward, +vy left, +wz yaw CCW)
L_YAW = 0.5

# Collector sequence string format: "[collector_num]:[angle_deg]:[time_ms], ..."
COLLECTOR_SEQUENCE_STR = "1:-270:300, 2:-180:200, 2:180:150, 1:270:225"

# State for keypresses & collector sequencer
apply_y_boost = False
active_sequence: list[dict] = []


def parse_rotation_string(seq_str: str) -> list[dict]:
    """Parses '1:-270:300, 2:-180:200' into step dicts for collector-1 and collector-2."""
    steps = []
    for part in seq_str.split(","):
        part = part.strip()
        if not part:
            continue
        tokens = part.split(":")
        if len(tokens) == 3:
            collector_idx = int(tokens[0].strip())
            target_deg = float(tokens[1].strip())
            duration_ms = float(tokens[2].strip())
            steps.append({
                "collector": collector_idx,
                "target_deg": target_deg,
                "duration_s": duration_ms / 1000.0,
            })
    return steps


def compute_wheel_velocities(vx: float, vy: float, wz: float) -> dict[str, float]:
    raw = {
        "wheel-fl": vx - vy - L_YAW * wz,
        "wheel-fr": vx + vy + L_YAW * wz,
        "wheel-bl": vx + vy - L_YAW * wz,
        "wheel-br": vx - vy + L_YAW * wz,
    }
    max_mag = max(abs(v) for v in raw.values())
    scale = 1.0 / max_mag if max_mag > 1.0 else 1.0
    return {
        name: val * scale * WHEEL_SIGNS[name]
        for name, val in raw.items()
    }


def quat_to_yaw(quat) -> float:
    """Extract yaw angle (rotation around world Z) from MuJoCo [w, x, y, z] quaternion."""
    w, x, y, z = quat
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def apply_fake_omni_2d(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    freejoint_id: int,
    vx_fwd: float,
    vy_left: float,
    wz: float,
    pivot_xy: tuple[float, float] | None = None,
) -> None:
    """Apply body-frame forward (-Y) and left (+X) linear velocities plus yaw rate."""
    qvel_adr = model.jnt_dofadr[freejoint_id]
    qpos_adr = model.jnt_qposadr[freejoint_id]

    x, y = float(data.qpos[qpos_adr + 0]), float(data.qpos[qpos_adr + 1])
    quat = data.qpos[qpos_adr + 3 : qpos_adr + 7]
    yaw = quat_to_yaw(quat)
    c, s = math.cos(yaw), math.sin(yaw)

    # Robot body frame: +X is left, -Y is forward
    dx_body = vy_left
    dy_body = -vx_fwd

    # Rotate body (dx_body, dy_body) into world XY
    vx_world = c * dx_body - s * dy_body
    vy_world = s * dx_body + c * dy_body

    # Optional: orbit around a specific world (px, py) pivot if provided
    if pivot_xy is not None:
        px, py = pivot_xy
        vx_world += -wz * (y - py)
        vy_world += wz * (x - px)

    data.qvel[qvel_adr + 0] = vx_world
    data.qvel[qvel_adr + 1] = vy_world
    data.qvel[qvel_adr + 3] = 0.0
    data.qvel[qvel_adr + 4] = 0.0
    data.qvel[qvel_adr + 5] = wz


def disable_mesh_collisions(model: mujoco.MjModel, mesh_name: str) -> int:
    """Disable collisions on all geoms using `mesh_name`. Returns count updated."""
    mesh_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MESH, mesh_name)
    if mesh_id < 0:
        raise ValueError(f"Mesh '{mesh_name}' not found in model.")

    updated = 0
    for geom_id in range(model.ngeom):
        if model.geom_type[geom_id] == mujoco.mjtGeom.mjGEOM_MESH and model.geom_dataid[geom_id] == mesh_id:
            if model.geom_contype[geom_id] != 0 or model.geom_conaffinity[geom_id] != 0:
                model.geom_contype[geom_id] = 0
                model.geom_conaffinity[geom_id] = 0
                updated += 1
    return updated


def main() -> None:
    global apply_y_boost, active_sequence

    if not MODEL_PATH.exists():
        raise FileNotFoundError(
            f"Could not find {MODEL_PATH.resolve()}. Check MODEL_PATH relative to your working directory."
        )

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    disable_mesh_collisions(model, "chassis")
    disable_mesh_collisions(model, "collector_2_backing")
    data = mujoco.MjData(model)

    wheel_names = ["wheel-fl", "wheel-fr", "wheel-bl", "wheel-br"]
    actuator_ids = {}
    for name in wheel_names:
        aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
        if aid < 0:
            raise ValueError(f"Actuator '{name}' not found in {MODEL_PATH}.")
        actuator_ids[name] = aid

    collector_act_ids = {}
    for idx in (1, 2):
        cname = f"collector-{idx}"
        cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, cname)
        if cid >= 0:
            collector_act_ids[idx] = cid
        else:
            print(f"Warning: Actuator '{cname}' not found in {MODEL_PATH}.")

    freejoint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "body_freejoint")
    if freejoint_id < 0:
        raise ValueError("Joint 'body_freejoint' not found in model.")
    body_dof_adr = model.jnt_dofadr[freejoint_id]

    held_keys: set[object] = set()

    def normalize_key(key: object) -> object:
        if isinstance(key, keyboard.KeyCode) and key.char is not None:
            return key.char.lower()
        return key

    def on_press(key: object) -> None:
        global apply_y_boost, active_sequence
        norm = normalize_key(key)
        held_keys.add(norm)
        if norm == "y":
            apply_y_boost = True
            print("Key 'y' pressed: Nudging chassis angular velocity.")
        elif norm == "r":
            print(f"Key 'r' pressed: Starting collector sequence -> {COLLECTOR_SEQUENCE_STR}")
            active_sequence = parse_rotation_string(COLLECTOR_SEQUENCE_STR)

    def on_release(key: object) -> None:
        held_keys.discard(normalize_key(key))

    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()

    current_ctrl = {name: 0.0 for name in wheel_names}

    current_step = None
    step_start_time = 0.0
    start_angle = 0.0
    target_angle_rad = 0.0

    print("Controls (hold to move, release to stop):")
    print("  Up / Down    : Forward (-Y) / Backward (+Y)")
    print("  Left / Right : Strafe Left (+X) / Strafe Right (-X)")
    print("  Q / E        : Turn Left / Right")
    print("  R            : Run collector-1 / collector-2 sequence")
    print("  Y            : Nudge chassis yaw rate")
    print("  Close viewer window or press Ctrl+C to exit.")

    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            while viewer.is_running():
                step_start = time.perf_counter()

                if apply_y_boost:
                    data.qvel[body_dof_adr + 5] += -3.0
                    apply_y_boost = False

                forward = FORWARD_SIGN * (
                    (1.0 if keyboard.Key.up in held_keys else 0.0)
                    - (1.0 if keyboard.Key.down in held_keys else 0.0)
                )
                strafe = STRAFE_SIGN * (
                    (1.0 if keyboard.Key.left in held_keys else 0.0)
                    - (1.0 if keyboard.Key.right in held_keys else 0.0)
                )
                yaw = YAW_SIGN * (
                    (1.0 if "q" in held_keys else 0.0)
                    - (1.0 if "e" in held_keys else 0.0)
                )

                target_vel = compute_wheel_velocities(
                    vx=forward * LINEAR_SPEED,
                    vy=strafe * LINEAR_SPEED,
                    wz=yaw * YAW_SPEED,
                )

                for name, aid in actuator_ids.items():
                    current_ctrl[name] += SMOOTHING * (target_vel[name] - current_ctrl[name])
                    lo, hi = model.actuator_ctrlrange[aid]
                    val = current_ctrl[name]
                    if model.actuator_ctrllimited[aid]:
                        val = max(lo, min(hi, val))
                    data.ctrl[aid] = val

                if FAKE_OMNI_2D:
                    apply_fake_omni_2d(
                        model=model,
                        data=data,
                        freejoint_id=freejoint_id,
                        vx_fwd=forward * CHASSIS_LINEAR_SPEED,
                        vy_left=strafe * CHASSIS_LINEAR_SPEED,
                        wz=yaw * CHASSIS_YAW_SPEED,
                    )

                # Collector sequence logic for 'collector-1' and 'collector-2'
                if not current_step and active_sequence:
                    next_step = active_sequence.pop(0)
                    act_id = collector_act_ids.get(next_step["collector"], -1)
                    if act_id != -1:
                        joint_id = model.actuator_trnid[act_id, 0]
                        qpos_adr = model.jnt_qposadr[joint_id]
                        start_angle = float(data.qpos[qpos_adr])
                        raw_target = start_angle + math.radians(next_step["target_deg"])
                        if model.jnt_limited[joint_id]:
                            j_lo, j_hi = model.jnt_range[joint_id]
                            raw_target = max(j_lo, min(j_hi, raw_target))
                        target_angle_rad = raw_target
                        step_start_time = data.time
                        current_step = {
                            "act_id": act_id,
                            "qpos_adr": qpos_adr,
                            "duration_s": next_step["duration_s"],
                        }
                    else:
                        print(f"Warning: Actuator 'collector-{next_step['collector']}' not found!")

                if current_step:
                    act_id = current_step["act_id"]
                    qpos_adr = current_step["qpos_adr"]
                    duration = current_step["duration_s"]
                    elapsed = data.time - step_start_time

                    if duration > 0 and elapsed < duration:
                        progress = elapsed / duration
                        cmd = start_angle + (target_angle_rad - start_angle) * progress
                    else:
                        cmd = target_angle_rad
                        if abs(data.qpos[qpos_adr] - target_angle_rad) < math.radians(2):
                            current_step = None

                    if model.actuator_ctrllimited[act_id]:
                        c_lo, c_hi = model.actuator_ctrlrange[act_id]
                        cmd = max(c_lo, min(c_hi, cmd))
                    data.ctrl[act_id] = cmd

                mujoco.mj_step(model, data)
                viewer.sync()

                elapsed = time.perf_counter() - step_start
                sleep_for = model.opt.timestep - elapsed
                if sleep_for > 0:
                    time.sleep(sleep_for)
    finally:
        listener.stop()


if __name__ == "__main__":
    main()