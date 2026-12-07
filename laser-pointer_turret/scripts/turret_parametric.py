import math
import time
import serial

SERIAL_PORT = "COM5"          # Change to your port, e.g., "/dev/ttyUSB0"
BAUD_RATE = 115200
SEND_INTERVAL = 0.05          # 20 Hz update rate (0.05 s per step)
DURATION = None               # Seconds to run; set to None to run until Ctrl+C

TURRET_HEIGHT_H = 1.0         # Height h above ground plane (same units as x, y)
MIN_X, MAX_X = -180.0, 180.0
MIN_Y, MAX_Y = -45.0, 45.0    # theta_2 negative downwards (0 = horizontal, -90 = straight down)

HOME_X = 0.0                  # Home angle for X (theta_1, deg)
HOME_Y = 0.0                  # Home angle for Y (theta_2, deg)
HOME_RETURN_DURATION = 1.0    # Seconds to glide back to home on exit (0.0 for instant)


def clamp(val, lo, hi):
    return max(lo, min(hi, val))


def x_of_t(t: float) -> float:
    """Parametric equation for ground X position as a function of time t (seconds)."""
    return 1.5 + 0.25 * math.cos(6 * t)


def y_of_t(t: float) -> float:
    """Parametric equation for ground Y position as a function of time t (seconds)."""
    return -0.5 + 0.25 * math.sin(6 * t)


def ik_from_xy(x: float, y: float, h: float):
    """
    Compute (theta1_deg, theta2_deg) for ground target (x, y) at turret height h > 0.
    - theta1_deg in (-180, 180]
    - theta2_deg <= 0 negative downwards (0 deg = horizontal, -90 deg = straight down)
    """
    if h <= 0.0:
        raise ValueError("TURRET_HEIGHT_H (h) must be greater than 0.")

    theta1_rad = math.atan2(y, x)
    horiz_dist = math.hypot(x, y)
    theta2_rad = -math.atan2(h, horiz_dist)

    return math.degrees(theta1_rad), math.degrees(theta2_rad)


def send_angles(ser: serial.Serial, x_deg: float, y_deg: float):
    x_clamped = clamp(x_deg, MIN_X, MAX_X)
    y_clamped = clamp(y_deg, MIN_Y, MAX_Y)
    cmd = f"{x_clamped:.2f},{y_clamped:.2f}\n"
    ser.write(cmd.encode("utf-8"))
    return x_clamped, y_clamped


def return_to_home(ser: serial.Serial, start_x: float, start_y: float):
    target_x = clamp(HOME_X, MIN_X, MAX_X)
    target_y = clamp(HOME_Y, MIN_Y, MAX_Y)

    print(f"\nReturning to home ({target_x:.2f}, {target_y:.2f} deg)...")

    if HOME_RETURN_DURATION <= 0.0:
        send_angles(ser, target_x, target_y)
        return

    move_start = time.monotonic()
    while True:
        elapsed = time.monotonic() - move_start
        alpha = min(1.0, elapsed / HOME_RETURN_DURATION)
        # Smooth ease-in-out interpolation
        smooth_alpha = 0.5 * (1.0 - math.cos(math.pi * alpha))

        cur_x = start_x + smooth_alpha * (target_x - start_x)
        cur_y = start_y + smooth_alpha * (target_y - start_y)
        send_angles(ser, cur_x, cur_y)

        if alpha >= 1.0:
            break
        time.sleep(SEND_INTERVAL)

    time.sleep(0.1)  # Brief pause so final serial command flushes cleanly


def main():
    print(f"Connecting to {SERIAL_PORT} at {BAUD_RATE} baud...")
    with serial.Serial(SERIAL_PORT, baudrate=BAUD_RATE, timeout=1) as ser:
        time.sleep(2.0)  # Wait for Arduino reset after port open
        print("Running parametric trajectory. Press Ctrl+C to stop.")

        last_x = clamp(HOME_X, MIN_X, MAX_X)
        last_y = clamp(HOME_Y, MIN_Y, MAX_Y)
        start_time = time.monotonic()

        try:
            while True:
                t = time.monotonic() - start_time
                if DURATION is not None and t > DURATION:
                    break

                px = x_of_t(t)
                py = y_of_t(t)

                t1_deg, t2_deg = ik_from_xy(px, py, TURRET_HEIGHT_H)
                last_x, last_y = send_angles(ser, t1_deg, t2_deg)

                print(
                    f"\rt={t:6.2f}s | Pos: ({px:6.2f}, {py:6.2f}) -> "
                    f"X: {last_x:6.2f} deg | Y: {last_y:6.2f} deg",
                    end="",
                    flush=True,
                )

                time.sleep(SEND_INTERVAL)
        except KeyboardInterrupt:
            print("\nStopped by user.")
        finally:
            if ser.is_open:
                try:
                    return_to_home(ser, last_x, last_y)
                except serial.SerialException as exc:
                    print(f"\nFailed to send home command: {exc}")
            print("Exiting.")


if __name__ == "__main__":
    main()