import math
import threading
import time
import serial
from pynput import keyboard

SERIAL_PORT = "COM5"          # Change to your port, e.g., "/dev/ttyUSB0"
BAUD_RATE = 115200
SEND_INTERVAL = 0.05          # 20 Hz update rate to avoid flooding the serial buffer
STEP_DEG = 5.0                # Degrees per tick while key is held (angle mode)
STEP_POS = 0.05               # Ground position step per tick (IK mode, same units as h)

TURRET_HEIGHT_H = 0.945         # Height h above ground plane (same units as x, y)
USE_IK_CONTROL = True         # True: control via (x, y) with IK; False: direct X/Y angles

MIN_X, MAX_X = -180.0, 180.0
MIN_Y, MAX_Y = -45.0, 45.0    # theta_2 negative downwards (0 = horizontal, -90 = straight down)

x_angle = 0.0
y_angle = 0.0
target_x = 1.0                # Initial ground X position
target_y = 0.0                # Initial ground Y position

pressed_keys = set()
lock = threading.Lock()
running = True


def clamp(val, lo, hi):
    return max(lo, min(hi, val))


def ik_from_xy(x, y, h):
    """
    Compute (theta1_deg, theta2_deg) for ground target (x, y) at turret height h > 0.
    - theta1_deg in (-180, 180]
    - theta2_deg <= 0 negative downwards (0 deg = horizontal, -90 deg = straight down)
    """
    if h <= 0.0:
        raise ValueError("TURRET_HEIGHT_H (h) must be greater than 0.")

    theta1_rad = math.atan2(y, x)
    horiz_dist = math.hypot(x, y)
    # Negative downwards because theta_2 is negative below horizontal
    theta2_rad = -math.atan2(h, horiz_dist)

    return math.degrees(theta1_rad), math.degrees(theta2_rad)


def _extract_char(key):
    try:
        if key.char is not None:
            return key.char.lower()
    except AttributeError:
        pass
    return None


def on_press(key):
    global running
    ch = _extract_char(key)
    if ch in ("a", "d", "w", "s", "j", "l", "i", "k", "r"):
        with lock:
            pressed_keys.add(ch)
        return

    if key == keyboard.Key.esc:
        with lock:
            running = False
        return False


def on_release(key):
    ch = _extract_char(key)
    if ch is not None:
        with lock:
            pressed_keys.discard(ch)


def send_angles(ser, t1_deg, t2_deg):
    t1_clamped = clamp(t1_deg, MIN_X, MAX_X)
    t2_clamped = clamp(t2_deg, MIN_Y, MAX_Y)
    cmd = f"{t1_clamped:.2f},{t2_clamped:.2f}\n"
    ser.write(cmd.encode("utf-8"))
    return t1_clamped, t2_clamped


def main():
    global x_angle, y_angle, target_x, target_y, running

    print(f"Connecting to {SERIAL_PORT} at {BAUD_RATE} baud...")
    with serial.Serial(SERIAL_PORT, baudrate=BAUD_RATE, timeout=1) as ser:
        time.sleep(2.0)  # Wait for Arduino reset after port open
        print("Ready.")
        print("  IK Ground Mode (J/L = X, I/K = Y, R = Reset to (1.0, 0.0))")
        print("  Direct Angle Mode (A/D = Motor X, W/S = Motor Y)")
        print("  ESC = Quit")

        listener = keyboard.Listener(on_press=on_press, on_release=on_release)
        listener.start()

        try:
            while True:
                with lock:
                    if not running:
                        break
                    keys_snapshot = set(pressed_keys)

                if "r" in keys_snapshot:
                    target_x, target_y = 1.0, 0.0
                    t1, t2 = ik_from_xy(target_x, target_y, TURRET_HEIGHT_H)
                    x_angle, y_angle = send_angles(ser, t1, t2)
                    print(
                        f"\rPos: ({target_x:6.2f}, {target_y:6.2f}) -> "
                        f"X: {x_angle:6.2f} deg | Y: {y_angle:6.2f} deg",
                        end="",
                        flush=True,
                    )
                    time.sleep(SEND_INTERVAL)
                    continue

                if USE_IK_CONTROL:
                    dx_pos = (1.0 if "l" in keys_snapshot else 0.0) - (1.0 if "j" in keys_snapshot else 0.0)
                    dy_pos = (1.0 if "i" in keys_snapshot else 0.0) - (1.0 if "k" in keys_snapshot else 0.0)

                    if dx_pos != 0.0 or dy_pos != 0.0:
                        target_x += dx_pos * STEP_POS
                        target_y += dy_pos * STEP_POS
                        t1, t2 = ik_from_xy(target_x, target_y, TURRET_HEIGHT_H)
                        x_angle, y_angle = send_angles(ser, t1, t2)
                        print(
                            f"\rPos: ({target_x:6.2f}, {target_y:6.2f}) -> "
                            f"X: {x_angle:6.2f} deg | Y: {y_angle:6.2f} deg",
                            end="",
                            flush=True,
                        )
                else:
                    dx = (1.0 if "d" in keys_snapshot else 0.0) - (1.0 if "a" in keys_snapshot else 0.0)
                    dy = (1.0 if "w" in keys_snapshot else 0.0) - (1.0 if "s" in keys_snapshot else 0.0)

                    if dx != 0.0 or dy != 0.0:
                        x_angle, y_angle = send_angles(ser, x_angle + dx * STEP_DEG, y_angle + dy * STEP_DEG)
                        print(
                            f"\rTarget -> X: {x_angle:6.2f} deg | Y: {y_angle:6.2f} deg",
                            end="",
                            flush=True,
                        )

                time.sleep(SEND_INTERVAL)
        except KeyboardInterrupt:
            with lock:
                running = False
        finally:
            listener.stop()
            print("\nExiting.")


if __name__ == "__main__":
    main()