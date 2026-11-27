import time
from pathlib import Path
import mujoco
import mujoco.viewer
from pynput import keyboard

MODEL_PATH = Path("../unibot_mujoco/scene.xml")

# Teleop speed scaling (rad/s)
LINEAR_SPEED = 100.0   # Arrow keys: Up/Down (forward/back), Left/Right (strafe left/right)
YAW_SPEED = 8.0       # Q/E: rotate left/right
SMOOTHING = 0.25      # 0..1 per step; higher = snappier, lower = smoother

# Sign convention for your wheel joints (+1.0 right side, -1.0 left side)
WHEEL_SIGNS = {
    "wheel-fr": 1.0,
    "wheel-fl": -1.0,
    "wheel-br": 1.0,
    "wheel-bl": -1.0,
}

# Mecanum inverse kinematics (body frame: +vx forward, +vy left, +wz yaw CCW)
L_YAW = 0.5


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


def main() -> None:
    if not MODEL_PATH.exists():
        raise FileNotFoundError(
            f"Could not find {MODEL_PATH.resolve()}. Check MODEL_PATH relative to your working directory."
        )

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)

    wheel_names = ["wheel-fl", "wheel-fr", "wheel-bl", "wheel-br"]
    actuator_ids = {}
    for name in wheel_names:
        aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
        if aid < 0:
            raise ValueError(f"Actuator '{name}' not found in {MODEL_PATH}.")
        actuator_ids[name] = aid

    held_keys: set[object] = set()

    def normalize_key(key: object) -> object:
        if isinstance(key, keyboard.KeyCode) and key.char is not None:
            return key.char.lower()
        return key

    def on_press(key: object) -> None:
        held_keys.add(normalize_key(key))

    def on_release(key: object) -> None:
        held_keys.discard(normalize_key(key))

    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()

    current_ctrl = {name: 0.0 for name in wheel_names}

    print("Controls (hold to move, release to stop):")
    print("  Up / Down    : Forward / Backward")
    print("  Left / Right : Strafe Left / Right")
    print("  Q / E        : Turn Left / Right")
    print("  Close viewer window or press Ctrl+C to exit.")

    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            while viewer.is_running():
                step_start = time.perf_counter()

                forward = (1.0 if keyboard.Key.up in held_keys else 0.0) - (
                    1.0 if keyboard.Key.down in held_keys else 0.0
                )
                strafe = (1.0 if keyboard.Key.left in held_keys else 0.0) - (
                    1.0 if keyboard.Key.right in held_keys else 0.0
                )
                yaw = (1.0 if "q" in held_keys else 0.0) - (
                    1.0 if "e" in held_keys else 0.0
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