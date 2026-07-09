"""Raspberry Pi companion-computer software (all in one module).

Combines the MAVLink link, camera trigger, QR scanner, and payload-drop servo
from the design report (Sections 16-18). Runs on the drone's Pi 4B with a
Pixhawk on /dev/serial0, the Pi camera, and an MG995 servo on GPIO 18.

The Pi-only libraries (pymavlink, picamera2, pyzbar, RPi.GPIO) are imported
lazily so the rest of the repo still imports on a laptop.

Run the full mission loop:  python -m src.companion
"""

from __future__ import annotations

import time
from contextlib import contextmanager

PORT, BAUD = "/dev/serial0", 57600
HOVER_THRESHOLD = 0.1          # m/s, report's abs(vx),abs(vy) < 0.1 test
SERVO_PIN = 18
NEUTRAL_DUTY, RELEASE_DUTY = 7.5, 12.5   # servo duty cycles (hold / release)


# --- Pixhawk link ----------------------------------------------------------

class PixhawkLink:
    """Single MAVLink connection to the flight controller."""

    def __init__(self, port: str = PORT, baud: int = BAUD):
        from pymavlink import mavutil  # Pi only
        self.master = mavutil.mavlink_connection(port, baud=baud)

    def wait_ready(self):
        self.master.wait_heartbeat()
        print(f"Connected to Pixhawk (system {self.master.target_system})")

    def velocity(self):
        """Latest (vx, vy, vz) from LOCAL_POSITION_NED, or None."""
        msg = self.master.recv_match(type="LOCAL_POSITION_NED", blocking=True)
        return (msg.vx, msg.vy, msg.vz) if msg else None

    def is_hovering(self, threshold: float = HOVER_THRESHOLD) -> bool:
        v = self.velocity()
        return bool(v) and abs(v[0]) < threshold and abs(v[1]) < threshold

    def send_statustext(self, text: str, severity: int = 6):
        """Relay a message (e.g. decoded QR) to the ground station."""
        self.master.mav.statustext_send(severity, text.encode()[:50])

    def __enter__(self):
        self.wait_ready()
        return self

    def __exit__(self, *exc):
        self.master.close()


# --- Camera + QR -----------------------------------------------------------

def start_camera_on_hover(link: PixhawkLink, settle: float = 2.0):
    """Start the Pi camera once horizontal velocity nears zero. Returns camera."""
    from picamera2 import Picamera2  # Pi only
    cam = Picamera2()
    cam.configure(cam.create_preview_configuration())
    while not link.is_hovering():
        pass
    print("Hover detected. Activating Pi camera.")
    cam.start()
    time.sleep(settle)
    return cam


def scan_and_relay(link: PixhawkLink, cam, timeout: float = 30.0):
    """Grab frames until a QR decodes, relay it via MAVLink. Returns payload/None."""
    from pyzbar.pyzbar import decode  # Pi only
    deadline = time.time() + timeout
    while time.time() < deadline:
        results = decode(cam.capture_array())
        if results:
            payload = results[0].data.decode()
            print(f"QR decoded: {payload!r}")
            link.send_statustext(f"QR:{payload}")
            return payload
        time.sleep(0.5)
    print("No QR code found before timeout.")
    return None


# --- Payload drop ----------------------------------------------------------

@contextmanager
def _servo_pwm(pin: int = SERVO_PIN):
    import RPi.GPIO as GPIO  # Pi only
    GPIO.setmode(GPIO.BCM)
    GPIO.setup(pin, GPIO.OUT)
    servo = GPIO.PWM(pin, 50)   # 50 Hz PWM
    servo.start(NEUTRAL_DUTY)
    try:
        yield servo
    finally:
        servo.stop()
        GPIO.cleanup()


def release_payload(hold: float = 1.0):
    """Open the gripper to drop the payload, then reset to neutral."""
    with _servo_pwm() as servo:
        print("Releasing payload")
        servo.ChangeDutyCycle(RELEASE_DUTY)
        time.sleep(hold)
        servo.ChangeDutyCycle(NEUTRAL_DUTY)
        time.sleep(0.5)
    print("Payload released, servo reset.")


# --- Mission loop ----------------------------------------------------------

def run_delivery(qr_timeout: float = 30.0) -> bool:
    """Hover -> scan QR -> relay -> drop. Returns True if payload dropped."""
    with PixhawkLink() as link:
        print("Waiting for the drone to reach the drop zone and hover...")
        cam = start_camera_on_hover(link)
        try:
            if scan_and_relay(link, cam, qr_timeout) is None:
                print("Aborting drop: no valid QR code.")
                return False
            time.sleep(1.0)
            release_payload()
            link.send_statustext("PAYLOAD DROPPED")
            print("Delivery complete. Handing back to RTL.")
            return True
        finally:
            cam.stop()


if __name__ == "__main__":
    raise SystemExit(0 if run_delivery() else 1)
