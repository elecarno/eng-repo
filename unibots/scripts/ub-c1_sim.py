import math
import time
from pathlib import Path
import mujoco
import mujoco.viewer
import numpy as np
from pynput import keyboard

MODEL_PATH = Path("../ub-c1_mujoco/scene.xml")

# Fake 2D chassis motion toggle (True = direct 2D velocity on chassis)
FAKE_OMNI_2D = True

# Chassis 2D speeds when FAKE_OMNI_2D = True (m/s and rad/s)
CHASSIS_LINEAR_SPEED = 0.4   # Arrow keys: Up/Down (-Y / +Y), Left/Right (strafe)
CHASSIS_YAW_SPEED = 1.5      # Q/E: yaw left/right

# Collector RPM toggle (R key)
COLLECTOR_RPM = 60.0
TOGGLE_COOLDOWN_S = 0.20

# Compound stability / anti-tunneling tuning (no XML edits)
MIN_COMPOUND_MASS = 0.08
MAX_COMPOUND_LIN_VEL = 4.0
MAX_COMPOUND_ANG_VEL = 25.0
MAX_STEP_TIMESTEP = 0.002
MIN_SOLVER_ITERATIONS = 80

# Flip signs (-1.0 or +1.0) if any axis feels reversed
FORWARD_SIGN = 1.0
STRAFE_SIGN = 1.0
YAW_SIGN = 1.0

# State for keypresses & collector toggle
collector_enabled = False
last_toggle_time = 0.0
apply_y_boost = False


def rpm_to_rad_s(rpm: float) -> float:
    return rpm * 2.0 * math.pi / 60.0


def quat_to_yaw(quat) -> float:
    """Extract yaw angle (rotation around world Z) from MuJoCo [w, x, y, z] quaternion."""
    w, x, y, z = quat
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def disable_geom_collision(model: mujoco.MjModel, name: str) -> int:
    """Disable collision on geoms matching `name` (by geom name, or by mesh name)."""
    updated = 0

    geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)
    if geom_id >= 0:
        model.geom_contype[geom_id] = 0
        model.geom_conaffinity[geom_id] = 0
        updated += 1

    mesh_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MESH, name)
    if mesh_id >= 0:
        for gid in range(model.ngeom):
            if (
                model.geom_type[gid] == mujoco.mjtGeom.mjGEOM_MESH
                and model.geom_dataid[gid] == mesh_id
                and (model.geom_contype[gid] != 0 or model.geom_conaffinity[gid] != 0)
            ):
                model.geom_contype[gid] = 0
                model.geom_conaffinity[gid] = 0
                updated += 1

    return updated


def stabilize_compounds(model: mujoco.MjModel) -> None:
    """Reduce mesh-contact explosions on light compound_* items (using MuJoCo plane floor)."""
    model.opt.timestep = min(model.opt.timestep, MAX_STEP_TIMESTEP)
    model.opt.iterations = max(model.opt.iterations, MIN_SOLVER_ITERATIONS)

    mass_updated = 0
    for body_id in range(model.nbody):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
        if name.startswith("compound_") and model.body_mass[body_id] < MIN_COMPOUND_MASS:
            scale = MIN_COMPOUND_MASS / max(float(model.body_mass[body_id]), 1e-6)
            model.body_mass[body_id] = MIN_COMPOUND_MASS
            model.body_inertia[body_id] *= scale
            mass_updated += 1

    if mass_updated:
        mujoco.mj_setConst(model, mujoco.MjData(model))


def clamp_compound_velocities(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Clamp extreme linear/angular velocities on free-jointed compound_* bodies."""
    for body_id in range(model.nbody):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
        if not name.startswith("compound_"):
            continue
        jnt_id = model.body_jntadr[body_id]
        if jnt_id < 0 or model.jnt_type[jnt_id] != mujoco.mjtJoint.mjJNT_FREE:
            continue
        dof = model.jnt_dofadr[jnt_id]

        v = data.qvel[dof : dof + 3]
        speed = float(np.linalg.norm(v))
        if speed > MAX_COMPOUND_LIN_VEL:
            v *= MAX_COMPOUND_LIN_VEL / speed

        w = data.qvel[dof + 3 : dof + 6]
        w_speed = float(np.linalg.norm(w))
        if w_speed > MAX_COMPOUND_ANG_VEL:
            w *= MAX_COMPOUND_ANG_VEL / w_speed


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

    vx_world = c * dx_body - s * dy_body
    vy_world = s * dx_body + c * dy_body

    if pivot_xy is not None:
        px, py = pivot_xy
        vx_world += -wz * (y - py)
        vy_world += wz * (x - px)

    data.qvel[qvel_adr + 0] = vx_world
    data.qvel[qvel_adr + 1] = vy_world
    data.qvel[qvel_adr + 3] = 0.0
    data.qvel[qvel_adr + 4] = 0.0
    data.qvel[qvel_adr + 5] = wz


def main() -> None:
    global collector_enabled, last_toggle_time, apply_y_boost

    if not MODEL_PATH.exists():
        raise FileNotFoundError(
            f"Could not find {MODEL_PATH.resolve()}. Check MODEL_PATH relative to your working directory."
        )

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    disabled = disable_geom_collision(model, "chassis")
    print(f"Disabled collision on {disabled} 'chassis' geom(s).")
    stabilize_compounds(model)
    data = mujoco.MjData(model)

    # Pin arena if exported with a freejoint
    arena_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "arena_freejoint")
    arena_init_qpos = None
    arena_dof_adr = -1
    if arena_jnt_id >= 0:
        qpos_adr = model.jnt_qposadr[arena_jnt_id]
        arena_dof_adr = model.jnt_dofadr[arena_jnt_id]
        arena_init_qpos = data.qpos[qpos_adr : qpos_adr + 7].copy()

    # Robot chassis freejoint (matches robot_2.xml, with fallbacks)
    freejoint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "ub_c1_body_freejoint")
    if freejoint_id < 0:
        freejoint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "body_freejoint")
    if freejoint_id < 0:
        raise ValueError("Could not find 'ub_c1_body_freejoint' or 'body_freejoint' in model.")
    body_dof_adr = model.jnt_dofadr[freejoint_id]

    # Collector velocity actuator (matches robot_2.xml, with fallback)
    collector_act_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "collector")
    if collector_act_id < 0:
        collector_act_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "ub_c1_collector")
    if collector_act_id < 0:
        print("Warning: Collector actuator not found in model.")

    held_keys: set[object] = set()

    def normalize_key(key: object) -> object:
        if isinstance(key, keyboard.KeyCode) and key.char is not None:
            return key.char.lower()
        return key

    def on_press(key: object) -> None:
        global collector_enabled, last_toggle_time, apply_y_boost
        norm = normalize_key(key)
        held_keys.add(norm)
        if norm == "y":
            apply_y_boost = True
            print("Key 'y' pressed: Nudging chassis angular velocity.")
        elif norm == "r":
            now = time.monotonic()
            if now - last_toggle_time >= TOGGLE_COOLDOWN_S:
                last_toggle_time = now
                collector_enabled = not collector_enabled
                state = "ON" if collector_enabled else "OFF"
                print(f"Key 'r' pressed: Collector {state} ({COLLECTOR_RPM} RPM)")

    def on_release(key: object) -> None:
        held_keys.discard(normalize_key(key))

    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()

    print("Controls (hold to move, release to stop):")
    print("  Up / Down    : Forward (-Y) / Backward (+Y)")
    print("  Left / Right : Strafe Left / Right")
    print("  Q / E        : Turn Left / Right")
    print(f"  R            : Toggle collector ({COLLECTOR_RPM} RPM)")
    print("  Y            : Nudge chassis yaw rate")
    print("  Close viewer window or press Ctrl+C to exit.")

    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            while viewer.is_running():
                step_start = time.perf_counter()

                if arena_jnt_id >= 0 and arena_init_qpos is not None:
                    qpos_adr = model.jnt_qposadr[arena_jnt_id]
                    data.qpos[qpos_adr : qpos_adr + 7] = arena_init_qpos
                    data.qvel[arena_dof_adr : arena_dof_adr + 6] = 0.0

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

                if FAKE_OMNI_2D:
                    apply_fake_omni_2d(
                        model=model,
                        data=data,
                        freejoint_id=freejoint_id,
                        vx_fwd=forward * CHASSIS_LINEAR_SPEED,
                        vy_left=strafe * CHASSIS_LINEAR_SPEED,
                        wz=yaw * CHASSIS_YAW_SPEED,
                    )

                if collector_act_id >= 0:
                    target_rad_s = rpm_to_rad_s(COLLECTOR_RPM) if collector_enabled else 0.0
                    lo, hi = model.actuator_ctrlrange[collector_act_id]
                    if model.actuator_ctrllimited[collector_act_id]:
                        target_rad_s = max(lo, min(hi, target_rad_s))
                    data.ctrl[collector_act_id] = target_rad_s

                mujoco.mj_step(model, data)
                clamp_compound_velocities(model, data)
                viewer.sync()

                elapsed = time.perf_counter() - step_start
                sleep_for = model.opt.timestep - elapsed
                if sleep_for > 0:
                    time.sleep(sleep_for)
    finally:
        listener.stop()


if __name__ == "__main__":
    main()