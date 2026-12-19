TARGET_ALT = 0.75
MIN_ALT, MAX_ALT = 0.55, 0.95   # marges de sécurité dans [0.5 ; 1.0]
CLIMB_THRUST = 0.62             # montée douce (>0.5 = monte)
SLOW_ZONE = 0.20                # on ralentit 20 cm avant la cible
TOL, HOLD_TIME = 0.05, 1.0      # ±5 cm pendant 1 s = "stabilisé"

phase, stable_since = "CLIMB", None
yaw, prev_err, prev_t = 0.0, 0.0, time.time()

try:
    while True:
        t0 = time.time()
        y = get_yaw()
        yaw = y if y is not None else yaw
        alt = sensor.distance

        if alt >= 1.9:                          # mesure invalide
            send_thrust(0.45, yaw)              # descente douce
        elif alt > MAX_ALT:                     # trop haut : on redescend
            send_thrust(0.35, yaw)
        else:
            err = TARGET_ALT - alt
            dt = max(t0 - prev_t, 1e-3)

            if phase == "CLIMB":
                if err > SLOW_ZONE:
                    send_thrust(CLIMB_THRUST, yaw)      # montée franche
                else:
                    phase = "HOLD"                      # on passe au PID
            if phase == "HOLD":
                corr = KP*err + KD*(err - prev_err)/dt
                corr = max(-MAX_CORR, min(MAX_CORR, corr))
                send_thrust(0.5 + corr, yaw)

                # Stabilisation atteinte ?
                if abs(err) < TOL:
                    stable_since = stable_since or t0
                    if t0 - stable_since >= HOLD_TIME:
                        pass   # ✅ altitude verrouillée : lance ici la suite (navigation)
                else:
                    stable_since = None
            prev_err, prev_t = err, t0

        time.sleep(max(0, 1/RATE_HZ - (time.time() - t0)))
except KeyboardInterrupt:
    master.set_mode('LAND')
