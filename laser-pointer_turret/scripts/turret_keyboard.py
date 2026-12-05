import threading
import time
import serial
from pynput import keyboard

SERIAL_PORT = "COM5"          # Change to your port, e.g., "/dev/ttyUSB0"
BAUD_RATE = 115200
SEND_INTERVAL = 0.05          # 20 Hz update rate to avoid flooding the serial buffer
STEP_DEG = 5.0                # Degrees per tick while key is held

MIN_X, MAX_X = -180.0, 180.0
MIN_Y, MAX_Y = -45.0, 45.0

x_angle = 0.0
y_angle = 0.0
pressed_keys = set()
lock = threading.Lock()
running = True


def clamp(val, lo, hi):
    return max(lo, min(hi, val))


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
    if ch in ("a", "d", "w", "s"):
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


def main():
    global x_angle, y_angle, running

    print(f"Connecting to {SERIAL_PORT} at {BAUD_RATE} baud...")
    with serial.Serial(SERIAL_PORT, baudrate=BAUD_RATE, timeout=1) as ser:
        time.sleep(2.0)  # Wait for Arduino reset after port open
        print("Ready. Controls: A/D = Motor X, W/S = Motor Y, ESC = Quit")

        listener = keyboard.Listener(on_press=on_press, on_release=on_release)
        listener.start()

        try:
            while True:
                with lock:
                    if not running:
                        break
                    dx = (1.0 if "d" in pressed_keys else 0.0) - (1.0 if "a" in pressed_keys else 0.0)
                    dy = (1.0 if "w" in pressed_keys else 0.0) - (1.0 if "s" in pressed_keys else 0.0)

                if dx != 0.0 or dy != 0.0:
                    x_angle = clamp(x_angle + dx * STEP_DEG, MIN_X, MAX_X)
                    y_angle = clamp(y_angle + dy * STEP_DEG, MIN_Y, MAX_Y)
                    cmd = f"{x_angle:.2f},{y_angle:.2f}\n"
                    ser.write(cmd.encode("utf-8"))
                    print(f"\rTarget -> X: {x_angle:6.2f} deg | Y: {y_angle:6.2f} deg", end="", flush=True)

                time.sleep(SEND_INTERVAL)
        except KeyboardInterrupt:
            with lock:
                running = False
        finally:
            listener.stop()
            print("\nExiting.")


if __name__ == "__main__":
    main()