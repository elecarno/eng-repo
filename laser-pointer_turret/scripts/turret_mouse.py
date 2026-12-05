import threading
import time
import tkinter as tk
import serial
from pynput import keyboard, mouse

SERIAL_PORT = "COM5"          # Change to your port, e.g., "/dev/ttyUSB0"
BAUD_RATE = 115200
SEND_INTERVAL = 0.05          # 20 Hz update rate (0.02s = 50 Hz if you want faster tracking)
DEADBAND_DEG = 0.25           # Minimum angle change before sending a new serial command

SENSITIVITY_X = 1.0           # 1.0 = full screen span; <1.0 = finer/smaller range; >1.0 = faster/wider
SENSITIVITY_Y = 0.75           # Independent sensitivity for Y axis

MIN_X, MAX_X = -180.0, 180.0
MIN_Y, MAX_Y = -45.0, 45.0

INVERT_X = False
INVERT_Y = True               # True maps top of screen (y=0) to +MAX_Y and bottom to MIN_Y

lock = threading.Lock()
mouse_x = 0.0
mouse_y = 0.0
tracking_enabled = True
running = True


def clamp(val, lo, hi):
    return max(lo, min(hi, val))


def get_primary_screen_size():
    root = tk.Tk()
    root.withdraw()
    width = root.winfo_screenwidth()
    height = root.winfo_screenheight()
    root.destroy()
    return max(1, width), max(1, height)


def map_axis_with_sensitivity(val, size, out_min, out_max, invert=False, sensitivity=1.0):
    if size <= 1:
        return 0.5 * (out_min + out_max)

    # Normalized position from -1.0 (left/top) to +1.0 (right/bottom) around screen center
    norm = ((val / (size - 1)) * 2.0) - 1.0
    if invert:
        norm = -norm

    scaled = clamp(norm * sensitivity, -1.0, 1.0)
    center = 0.5 * (out_min + out_max)
    half_span = 0.5 * (out_max - out_min)
    return clamp(center + scaled * half_span, out_min, out_max)


def on_move(x, y):
    global mouse_x, mouse_y
    with lock:
        mouse_x = float(x)
        mouse_y = float(y)


def on_press(key):
    global tracking_enabled, running

    if key == keyboard.Key.space:
        with lock:
            tracking_enabled = not tracking_enabled
            state = "ACTIVE" if tracking_enabled else "PAUSED"
        print(f"\nTracking {state}")
        return

    if key == keyboard.Key.esc:
        with lock:
            running = False
        return False


def main():
    global running

    screen_w, screen_h = get_primary_screen_size()
    print(
        f"Detected primary screen: {screen_w}x{screen_h} | "
        f"Sens X: {SENSITIVITY_X:.2f}, Sens Y: {SENSITIVITY_Y:.2f}"
    )
    print(f"Connecting to {SERIAL_PORT} at {BAUD_RATE} baud...")

    last_x_angle = None
    last_y_angle = None

    with serial.Serial(SERIAL_PORT, baudrate=BAUD_RATE, timeout=1) as ser:
        time.sleep(2.0)  # Wait for Arduino reset after port open
        print("Ready. Move mouse to aim | SPACE = Pause/Resume | ESC = Quit")

        mouse_listener = mouse.Listener(on_move=on_move)
        key_listener = keyboard.Listener(on_press=on_press)
        mouse_listener.start()
        key_listener.start()

        try:
            while True:
                with lock:
                    if not running:
                        break
                    mx, my = mouse_x, mouse_y
                    enabled = tracking_enabled

                if enabled:
                    x_angle = map_axis_with_sensitivity(
                        mx, screen_w, MIN_X, MAX_X, invert=INVERT_X, sensitivity=SENSITIVITY_X
                    )
                    y_angle = map_axis_with_sensitivity(
                        my, screen_h, MIN_Y, MAX_Y, invert=INVERT_Y, sensitivity=SENSITIVITY_Y
                    )

                    moved_enough = (
                        last_x_angle is None
                        or last_y_angle is None
                        or abs(x_angle - last_x_angle) >= DEADBAND_DEG
                        or abs(y_angle - last_y_angle) >= DEADBAND_DEG
                    )

                    if moved_enough:
                        cmd = f"{x_angle:.2f},{y_angle:.2f}\n"
                        ser.write(cmd.encode("utf-8"))
                        last_x_angle = x_angle
                        last_y_angle = y_angle
                        print(
                            f"\rMouse ({int(mx):4d}, {int(my):4d}) -> X: {x_angle:7.2f} deg | Y: {y_angle:6.2f} deg",
                            end="",
                            flush=True,
                        )

                time.sleep(SEND_INTERVAL)
        except KeyboardInterrupt:
            with lock:
                running = False
        finally:
            mouse_listener.stop()
            key_listener.stop()
            print("\nExiting.")


if __name__ == "__main__":
    main()