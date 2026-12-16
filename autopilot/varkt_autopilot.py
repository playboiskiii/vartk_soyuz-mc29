import csv
import math
import time
import krpc

TARGET_A = 115000
TARGET_INCL = 51.66
TURN_START_ALT_GRAVT = 1500
TURN_END_ALT_GRAVT = 48000
LES_JETTISON_ALT = 52000
FAIRING_ALTITUDE = 68000
MAX_PRESSURE_LIMIT = 28000  # паскалей

connection = krpc.connect(name='Soyuz_MS29_Autopilot')
# connection = krpc.connect(
#     name='Soyuz_MS29_Autopilot',
#     address='192.168.1.45',
#     rpc_port=50000,
#     stream_port=50001
# )
vessel = connection.space_center.active_vessel

mass = connection.add_stream(getattr, vessel, 'mass')
uni_time = connection.add_stream(getattr, connection.space_center, 'ut')
mission_time = connection.add_stream(getattr, vessel, 'met')
altitude = connection.add_stream(getattr, vessel.flight(), 'mean_altitude')
speed = connection.add_stream(getattr, vessel.flight(vessel.orbit.body.reference_frame), 'speed')
apocenter = connection.add_stream(getattr, vessel.orbit, 'apoapsis_altitude')
pericenter = connection.add_stream(getattr, vessel.orbit, 'periapsis_altitude')
inclination = connection.add_stream(getattr, vessel.orbit, 'inclination')
rb_pressure = connection.add_stream(getattr, vessel.flight(), 'dynamic_pressure')  # давление воздуха на корпус в Па
g_force = connection.add_stream(getattr, vessel.flight(), 'g_force')

log_file = open('soyuz_ms29_telemetry.csv', mode='w', newline='', encoding='utf-8')
csv_writer = csv.writer(log_file)
csv_writer.writerow(['Time_s', 'Altitude_m', 'Speed_ms', 'Apoapsis_m', 'DynamicPressure_Pa', 'G_Force', 'Mass_kg'])


def calculate_launch_azimuth(target_inc_deg):
    inc = math.radians(target_inc_deg)
    orbit_v = 2290.0
    rotation_v = 174.94
    vx = orbit_v * math.sin(inc) - rotation_v
    vy = orbit_v * math.cos(inc)
    return math.degrees(math.atan2(vx, vy))


def check_autostage():
    for engine in vessel.parts.engines:
        if engine.active and not engine.has_fuel:
            if 'LiquidFuel' in engine.propellant_names:
                print(f"[Time+{mission_time():.1f}с] выработка топлива! отделение ступени!")
                vessel.control.throttle = 0.2
                time.sleep(0.3)
                vessel.control.activate_next_stage()
                time.sleep(0.8)
                vessel.control.throttle = 1.0
                break


launch_azimuth = calculate_launch_azimuth(TARGET_INCL)

print(f"Расчетный азимут пуска {launch_azimuth:.2f}°")
vessel.control.sas = False  # игровой стабилизатор отключён
vessel.control.rcs = False  # маневровые движки
vessel.control.throttle = 1.0

vessel.auto_pilot.stopping_time = (0.8, 0.8, 0.8)
vessel.auto_pilot.deceleration_time = (1.5, 1.5, 1.5)
vessel.auto_pilot.target_roll = float('nan')
vessel.auto_pilot.engaged = True
vessel.auto_pilot.target_pitch_and_heading(90, launch_azimuth)

print('зажигание двигателей')
vessel.control.activate_next_stage()
time.sleep(1.5)
print('поехали')
vessel.control.activate_next_stage()

turn_angle = 0.0
les_jettisoned = False
fairing_deployed = False
last_log_time = 0.0

while apocenter() < TARGET_A:
    current_altitude = altitude()
    current_mission_time = mission_time()

    if current_mission_time - last_log_time >= 0.5:
        csv_writer.writerow([
            round(current_mission_time, 1), round(current_altitude, 1), round(speed(), 1),
            round(apocenter(), 1), round(rb_pressure(), 1), round(g_force(), 2), round(mass(), 1)
        ])
        log_file.flush()
        last_log_time = current_mission_time

    check_autostage()

    if rb_pressure() > MAX_PRESSURE_LIMIT:
        vessel.control.throttle = 0.75
    else:
        vessel.control.throttle = 1.0

    if TURN_START_ALT_GRAVT < current_altitude < TURN_END_ALT_GRAVT:
        frac = (current_altitude - TURN_START_ALT_GRAVT) / (TURN_END_ALT_GRAVT - TURN_START_ALT_GRAVT)
        new_turn_angle = (frac ** 1.3) * 90.0
        if abs(new_turn_angle - turn_angle) > 0.5:
            turn_angle = new_turn_angle
            vessel.auto_pilot.target_pitch_and_heading(90 - turn_angle, launch_azimuth)

    if current_altitude > LES_JETTISON_ALT and not les_jettisoned:
        print(f"[T+{current_mission_time:.1f}с] сброс САС")
        vessel.control.toggle_action_group(3)
        les_jettisoned = True

    if current_altitude > FAIRING_ALTITUDE and not fairing_deployed:
        print(f"[T+{current_mission_time:.1f}с] сброс головного обтекателя")
        vessel.control.toggle_action_group(1)
        fairing_deployed = True

    time.sleep(0.05)

vessel.control.throttle = 0.0
vessel.control.rcs = True

while altitude() < 70500:
    current_altitude = altitude()
    current_mission_time = mission_time()
    if current_mission_time - last_log_time >= 0.5:
        csv_writer.writerow([
            round(current_mission_time, 1), round(current_altitude, 1), round(speed(), 1),
            round(apocenter(), 1), round(rb_pressure(), 1), round(g_force(), 2), round(mass(), 1)
        ])
        log_file.flush()
        last_log_time = current_mission_time

    if current_altitude > LES_JETTISON_ALT and not les_jettisoned:
        print(f"[T+{current_mission_time:.1f}с] сброс САС")
        vessel.control.toggle_action_group(3)
        les_jettisoned = True

    if current_altitude > FAIRING_ALTITUDE and not fairing_deployed:
        print(f"[T+{current_mission_time:.1f}с] сброс головного обтекателя")
        vessel.control.toggle_action_group(1)
        fairing_deployed = True

    time.sleep(0.05)

vessel.control.rcs = False

while vessel.control.current_stage > 4:
    print(f"переход к следующей ступени,текущая: {vessel.control.current_stage}")
    vessel.control.activate_next_stage()
    time.sleep(1.5)


mu = vessel.orbit.body.gravitational_parameter
r = vessel.orbit.apoapsis
a1 = vessel.orbit.semi_major_axis  # большая полуось текущей орбиты
v1 = math.sqrt(mu * ((2.0 / r) - (1.0 / a1)))  # скорость в апоцентре по формуле vis-viva
v2 = math.sqrt(mu / r)
delta_V = v2 - v1

node = vessel.control.add_node(uni_time() + vessel.orbit.time_to_apoapsis, prograde=delta_V)
F = vessel.available_thrust
Isp = vessel.specific_impulse * 9.81
m0 = vessel.mass
m1 = m0 / math.exp(delta_V / Isp)  # конечная масса после выработки топлива по обратной ф-ле Циолковского
burn_time = (m0 - m1) / (F / Isp)


vessel.auto_pilot.reference_frame = node.reference_frame
vessel.auto_pilot.target_direction = (0, 1, 0)
time.sleep(8.0)

burn_uni_time = uni_time() + vessel.orbit.time_to_apoapsis - (burn_time / 2)
connection.space_center.warp_to(burn_uni_time - 5.0)

while uni_time() < burn_uni_time:
    current_mission_time = mission_time()
    if current_mission_time - last_log_time >= 0.5:
        csv_writer.writerow([
        round(mission_time(), 1), round(altitude(), 1), round(speed(), 1),
        round(apocenter(), 1), round(rb_pressure(), 1), round(g_force(), 2), round(mass(), 1)
    ])
        log_file.flush()
        last_log_time = current_mission_time
    time.sleep(0.05)

vessel.control.throttle = 1.0
burn_start = uni_time()
while uni_time() - burn_start < max(0, burn_time - 0.15):
    current_mission_time = mission_time()
    if current_mission_time - last_log_time >= 0.5:
        csv_writer.writerow([
        round(mission_time(), 1), round(altitude(), 1), round(speed(), 1),
        round(apocenter(), 1), round(rb_pressure(), 1), round(g_force(), 2), round(mass(), 1)
    ])
        log_file.flush()
        last_log_time = current_mission_time
    time.sleep(0.05)

vessel.control.throttle = 0.05

try:
    remaining_burn = connection.add_stream(node.remaining_burn_vector, node.reference_frame)
    while remaining_burn()[1] > 0.3:
        time.sleep(0.02)
    vessel.control.throttle = 0.0
    node.remove()
except Exception:
    vessel.control.throttle = 0.0


time.sleep(1.0)
vessel.control.activate_next_stage()
time.sleep(0.5)
csv_writer.writerow([
    round(mission_time(), 1), round(altitude(), 1), round(speed(), 1),
    round(apocenter(), 1), round(rb_pressure(), 1), round(g_force(), 2), round(mass(), 1)
])
log_file.flush()

time.sleep(5.0)
vessel.control.toggle_action_group(2)

vessel.auto_pilot.engaged = False
vessel.control.sas = True
log_file.close()

print("\n выведение на орбиту завершено:)")


input('press Enter to exit')
