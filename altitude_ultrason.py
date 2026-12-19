import time, math, statistics
from collections import deque
from gpiozero import DistanceSensor
from pymavlink import mavutil

# ---------- Paramètres ----------
TARGET   = 0.75     # m
LIMIT_HI = 0.95     # m : au-dessus, descente forcée (limite = 1 m)
K        = 1.0      # gain : vitesse (m/s) par mètre d'erreur
V_MAX    = 0.4      # m/s : vitesse verticale max
MIN_CM, MAX_CM = 10, 200
PERIOD   = 0.066    # ~15 Hz (cadence max du HC-SR04)

sensor = DistanceSensor(echo=24, trigger=23, max_distance=2.0, queue_len=1)
master = mavutil.mavlink_connection('/dev/ttyACM0', baud=115200)
master.wait_heartbeat()

# Les flux SR0_* sont à zéro : on demande ATTITUDE nous-mêmes
master.mav.request_data_stream_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_EXTRA1, 10, 1)

def read_yaw(timeout=5):
    m = master.recv_match(type='ATTITUDE', blocking=True, timeout=timeout)
    return m.yaw if m else None

def send_thrust(thrust, yaw):
    q = [math.cos(yaw/2), 0, 0, math.sin(yaw/2)]   # roll = pitch = 0
    master.mav.set_attitude_target_send(
        0, master.target_system, master.target_component,
        0b00000111, q, 0, 0, 0, thrust)

def send_distance(cm, t0):
    master.mav.distance_sensor_send(
        int((time.time() - t0) * 1000), MIN_CM, MAX_CM, cm,
        mavutil.mavlink.MAV_DISTANCE_SENSOR_ULTRASOUND, 0,
        mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_270, 0)

# ---------- Départ ----------
yaw = read_yaw()
if yaw is None:
    raise SystemExit("Pas d'ATTITUDE reçu : abandon (sécurité)")

t_boot = time.time()
buf = deque(maxlen=5)
invalid_since = None

master.set_mode('GUIDED_NOGPS')
master.arducopter_arm()
master.motors_armed_wait()

try:
    while True:
        t = time.time()

        # 1) Mesure filtrée (médiane) -> Pixhawk
        buf.append(sensor.distance * 100)
        cm = int(statistics.median(buf))
        valid = MIN_CM <= cm < MAX_CM - 1
        send_distance(cm if valid else MAX_CM + 1, t_boot)

        # 2) Régulation d'altitude
        if not valid:
            invalid_since = invalid_since or t
            # capteur perdu > 0.5 s : descente douce
            v = -0.2 if t - invalid_since > 0.5 else 0.0
        else:
            invalid_since = None
            alt = cm / 100
            if alt > LIMIT_HI:
                v = -0.3                              # trop haut
            else:
                v = max(-V_MAX, min(V_MAX, K * (TARGET - alt)))

        send_thrust(0.5 + v / 2, yaw)
        time.sleep(max(0, PERIOD - (time.time() - t)))

except KeyboardInterrupt:
    master.set_mode('LAND')
