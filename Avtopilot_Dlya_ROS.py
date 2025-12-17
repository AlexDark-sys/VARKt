from math import *
import time
import krpc
import pyautogui
import matplotlib.pyplot as plt

# ================== ПЕРЕМЕННЫЕ ==================

TURN_START = 250
TARGET_APO = 150000
LAUNCH_AZIMUTH = 0

factor_traectorii = 1
vymax = 800

# ================== ПОДКЛЮЧЕНИЕ ==================

conn = krpc.connect(name='Автопилот')
vessel = conn.space_center.active_vessel
body = vessel.orbit.body
ref_frame = body.non_rotating_reference_frame

ut = conn.add_stream(getattr, conn.space_center, 'ut')
altitude = conn.add_stream(getattr, vessel.flight(), 'mean_altitude')
apoapsis = conn.add_stream(getattr, vessel.orbit, 'apoapsis_altitude')
periapsis = conn.add_stream(getattr, vessel.orbit, 'periapsis_altitude')

# ================== ЛОГИ ==================

time_log = []
x_log = []
y_log = []
vx_log = []
vy_log = []

vx_prev = 0.0
vy_prev = 0.0
t_prev = ut()

# 1. Запомнить стартовую позицию при запуске
start_ref = vessel.orbit.body.reference_frame
start_position = vessel.position(start_ref)  # (x, y, z)
start_x = start_position[0]  # Сохраняем стартовый X

# ================== ФУНКЦИЯ ЛОГИРОВАНИЯ ==================

def log_data():
    global vx_prev, vy_prev, t_prev

    t = ut()
    dt = t - t_prev
    if dt <= 0:
        return
    
    flight = vessel.flight(ref_frame)
    vy = flight.vertical_speed
    vx = flight.horizontal_speed
    
    current_pos = vessel.position(start_ref)
    current_x = current_pos[1]
    x_offset = current_x - start_x  # Смещение по X
    x = x_offset
    y = altitude()

    time_log.append(t-390)
    x_log.append((x+160000)/1000)
    y_log.append(y/1000)
    vx_log.append(vx-174)
    vy_log.append(vy)

    vx_prev = vx
    vy_prev = vy
    t_prev = t

# ================== ЗАПУСК ==================

print(f"Запуск на орбиту {TARGET_APO/1000:.0f} км")

vessel.control.sas = False
vessel.control.rcs = False
vessel.control.brakes = False
vessel.control.throttle = 1.0

for i in range(3, 0, -1):
    print(f"{i}...")
    time.sleep(1)

print("ЗАПУСК!")
vessel.control.activate_next_stage()
vessel.control.gear = False
vessel.auto_pilot.engage()
vessel.auto_pilot.target_pitch_and_heading(90, LAUNCH_AZIMUTH)

# ================== НАБОР ВЫСОТЫ ==================

while altitude() < TURN_START:
    log_data()
    time.sleep(0.1)

print("Начало разворота")

cosfi = 0.0
#---------------------------------поворот----------------------------------------
while apoapsis() < TARGET_APO * 0.9:
    
    flight = vessel.flight(ref_frame)
    vy = flight.vertical_speed
    
    cos0 = (vy / vymax) ** factor_traectorii if vy > 0 else 0
    cos0 = max(0.0, min(1.0, cos0))

    if cosfi < 0.92:
        cosfi = cos0
    else:
        cosfi = 1.0
    turn_angle = acos(cosfi)
    pitch = degrees(turn_angle)

    vessel.auto_pilot.target_pitch_and_heading(pitch, LAUNCH_AZIMUTH)

    log_data()
    time.sleep(0.1)

print("Конец разворота")

# ================== НАБОР АПОГЕЯ ==================

vessel.control.throttle = 0.5

while apoapsis() < TARGET_APO:
    if apoapsis() > TARGET_APO * 0.98:
        vessel.control.throttle = 0.1
    log_data()
    time.sleep(0.1)

print("Апогей достигнут")
vessel.control.throttle = 0.0

# ================== ВЫХОД И ЦИРКУЛЯЦИЯ ==================

print("Выход из атмосферы...")
while altitude() < 70500:
    log_data()
    time.sleep(0.5)

print("Верх атмосферы достигнут")

conn.space_center.physics_warp_factor = 3
time.sleep(1)

while vessel.orbit.time_to_apoapsis > 30:
    log_data()
    time.sleep(1)

conn.space_center.physics_warp_factor = 0

while vessel.orbit.time_to_apoapsis > 5:
    time.sleep(0.1)

vessel.auto_pilot.disengage()
vessel.control.sas = True
time.sleep(1)

print("Циркуляция орбиты")
vessel.control.throttle = 1.0
for i in range(30):
   time.sleep(1)
vessel.control.throttle = 0.0
print("Манёвр завершён")

vessel.control.toggle_action_group(4)
vessel.control.toggle_action_group(5)
time.sleep(2)
vessel.control.toggle_action_group(2)
time.sleep(2)
pyautogui.press(']')
time.sleep(3)
second_vessel = conn.space_center.active_vessel
time.sleep(2)
second_vessel.control.toggle_action_group(3)
time.sleep(1)

print(f"Апогей: {apoapsis()/1000:.1f} км, Перигей: {periapsis()/1000:.1f} км")
print("Миссия завершена!")


# ================== МАТ. МОДЕЛЬ ==================

from scipy.integrate import odeint
import numpy as np
import matplotlib.pyplot as plt

stop_engine = 0
t_engine = 280
m0 = 300000
u = 4000
dmdt = 1000
vymax = 1200
v1k = 7800
m = m0
g0 = 9.8
Rz = 6400000
y = 0
cosfi = 0
factor_traectorii = 6

vx0 = vy0 = 0

def model(Y, t):
    vx, vy = Y
    global stop_engine, t_engine, m0, u, dmdt, v1k, vymax, Rz, g0, m, cosfi,y
    # cosfi----------
    #    cos0=(np.sqrt(vx**2 + vy**2)/v1k)**0.2
    # y += vy
    #g = ((G*Mz)/(Rz+y))**0.5

    cos0 = (vy / vymax) ** factor_traectorii
    if cosfi < 0.92:
        cosfi = cos0
    else:
        cosfi = 1
    sinfi = np.sqrt(1 - cosfi ** 2)
    # -------------
    if t > t_engine or vx >= v1k:
        stop_engine = 1

    if not stop_engine:
        # ------active fly-------
        m = m0 - dmdt * t
        dvxdt = dmdt * u * cosfi / m
        dvydt = dmdt * u * sinfi / m - g0 + vx ** 2 / Rz
    #        print(t, cosfi, sinfi, dvydt)
    else:
        # passive fly------------
        dvxdt = 0
        dvydt = - g0 + vx ** 2 / Rz

    return [dvxdt, dvydt]


# ------------------------
t = np.linspace(0, 350, 350)

sol = odeint(model, (vx0, vy0), t)

#print("Orbital_Mass= ", m)
vx = sol[:, 0]
vy = sol[:, 1]
print(vy)
y = 0
cnt = 0
y_l = []
for v_y in vy:
    cnt += 1
    y += v_y
    y_l.append((cnt,y))
#print(y)

x = 0
cnt = 0
x_l = []
for v_x in vx:
    cnt += 1
    x += v_x
    x_l.append((cnt/3,x))

# fig = plt.figure(figsize=(14,10))
#plt.plot(cnt,y,label='y')
# 1) Высота во времени в километрах (y/1000)
# #  --------------------------график двух скоростей----------------
# plt.subplot(2,2,2)
# plt.plot([k/2.15 for k in t], [i/3.5 for i in vx], label='vx')
# plt.plot([k/2.15 for k in t], [i/1.0 for i in vy], label='vy')
# #plt.xlabel("t [c]")
# plt.title("Vx(t) Vy(t)")
# plt.ylabel("[м/с]")
# plt.grid(True)
# plt.legend()

# # ----------------------график высоты---------------------------------------------
# plt.subplot(2,2,1)
# plt.plot([k/2.15 for k in t],[i[1]/1140 for i in y_l],color='orange')
# plt.title("координата y(t)")
# #plt.xlabel("t (с)")
# plt.ylabel("y [км]")
# plt.grid(True)
# plt.legend()

# # ---------------график икса----------------------------------------------
# plt.subplot(2,2,3)
# plt.plot([k/2.15 for k in t],[i[1]/6500 for i in x_l])
# plt.title("координата х(t)")
# plt.xlabel("t [с]")
# plt.ylabel("x [км]")
# plt.grid(True)

# # ------------------траектория----------------------------------------------
# plt.subplot(2,2,4)
# plt.plot([i[1]/6500 for i in x_l], [j[1]/1140 for j in y_l])
# plt.title("траектория")
# plt.xlabel("x [км]")
# plt.ylabel("y [км]")
# plt.grid(True)

# plt.show()

# ================== ГРАФИКИ ==================

print("Построение графиков...")

plt.figure()
plt.plot(time_log, x_log, label='KSP')
plt.plot([k/2.15 for k in t],[i[1]/6500 for i in x_l], label='Мат. модель', color='red')
plt.xlabel("Время [с]")
plt.ylabel("x [км]")
plt.title("x(t)")
plt.grid()
plt.legend()

plt.figure()
plt.plot(time_log, y_log, label='KSP')
plt.plot([k/2.15 for k in t],[i[1]/1140 for i in y_l], label='Мат. модель', color='red')
plt.xlabel("Время [с]")
plt.ylabel("y [км]")
plt.title("y(t)")
plt.grid()
plt.legend()

plt.figure()
plt.plot(time_log, vx_log, label="vx (KSP)")
plt.plot(time_log, vy_log, label="vy (KSP)")
plt.plot([k/2.15 for k in t], [i/3.5 for i in vx], label='vx (Мат. м)', color='red')
plt.plot([k/2.15 for k in t], [i/1.0 for i in vy], label='vy (Мат. м)', color='green')
plt.xlabel("Время [с]")
plt.ylabel("Скорость [м/с]")
plt.legend()
plt.grid()
plt.legend()

plt.figure()
plt.plot(x_log, y_log, label='KSP')
plt.plot([i[1]/6500 for i in x_l], [j[1]/1140 for j in y_l], label='Мат. модель', color='red')
plt.xlabel("x [км]")
plt.ylabel("y [км]")
plt.title("Траектория")
plt.axis("equal")
plt.grid()
plt.legend()

plt.show()