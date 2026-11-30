import time

KECEPATAN_KIRIM = 10
MODE_GUIDED = "GUIDED"


class Pixhawk:
    def __init__(self, port, baud=115200):
        self.port = port
        self.baud = baud
        self.yaw = 0.0
        self.mode = "MANUAL"
        self.armed = False
        self._conn = None

        try:
            from pymavlink import mavutil
            self._conn = mavutil.mavlink_connection(port, baud=baud)
            self._conn.wait_heartbeat(timeout=5)
        except Exception as e:
            print(f"[INFO] Mode simulasi Pixhawk aktif pada {port} ({e})")

    def tunggu(self, kondisi, timeout=10):
        batas = time.time() + timeout
        while time.time() < batas:
            self.perbarui()
            if kondisi():
                return True
            time.sleep(0.1)
        return False

    def perbarui(self):
        if self._conn is not None:
            msg = self._conn.recv_match(blocking=False)
            if msg and msg.get_type() == "ATTITUDE":
                self.yaw = msg.yaw
        else:
            self.yaw = 0.0

    def kirim_heartbeat(self):
        if self._conn is not None:
            from pymavlink import mavutil
            self._conn.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_SURFACE_BOAT,
                mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                0, 0, 0
            )

    def atur_mode(self, mode):
        if self._conn is not None:
            self._conn.set_mode(mode)
        self.mode = mode

    def arm(self):
        if self._conn is not None:
            self._conn.arducopter_arm()
        self.armed = True

    def gerak(self, gas, yaw=0.0):
        if self._conn is not None:
            pwm_throttle = int(1500 + (gas * 400))
            pwm_steering = int(1500 + (yaw * 400))
            self._conn.mav.rc_channels_override_send(
                self._conn.target_system,
                self._conn.target_component,
                pwm_steering, 0, pwm_throttle, 0, 0, 0, 0, 0
            )

    def berhenti(self):
        self.gerak(0.0, 0.0)
        if self._conn is not None:
            self._conn.arducopter_disarm()
        self.armed = False
