from scipy.integrate import odeint
import numpy as np
import matplotlib.pyplot as plt

stop_engine = 0
t_engine = 280
m0 = 300000
u = 4000
dmdt = 1000
vymax = 1200
vk = 7800
m = m0
g0 = 9.8
Rz = 6400000
y = 0
cosfi = 0
factor_traectorii = 6

vx0 = vy0 = 0

def model(Y, t):
    vx, vy = Y
    global stop_engine, t_engine, m0, u, dmdt, vk, vymax, Rz, g0, m, cosfi,y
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
    if t > t_engine or vx >= vk:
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

fig = plt.figure(figsize=(14,10))
#plt.plot(cnt,y,label='y')
# 1) Высота во времени в километрах (y/1000)
#  --------------------------график двух скоростей----------------
plt.subplot(2,2,2)
plt.plot([k/2.15 for k in t], [i/3.5 for i in vx], label='vx')
plt.plot([k/2.15 for k in t], [i/1.0 for i in vy], label='vy')
#plt.xlabel("t [c]")
plt.title("Vx(t) Vy(t)")
plt.ylabel("[м/с]")
plt.grid(True)
plt.legend()

# ----------------------график высоты---------------------------------------------
plt.subplot(2,2,1)
plt.plot([k/2.15 for k in t],[i[1]/1140 for i in y_l],color='orange')
plt.title("координата y(t)")
#plt.xlabel("t (с)")
plt.ylabel("y [км]")
plt.grid(True)
plt.legend()

# ---------------график икса----------------------------------------------
plt.subplot(2,2,3)
plt.plot([k/2.15 for k in t],[i[1]/6500 for i in x_l])
plt.title("координата х(t)")
plt.xlabel("t [с]")
plt.ylabel("x [км]")
plt.grid(True)

# ------------------траектория----------------------------------------------
plt.subplot(2,2,4)
plt.plot([i[1]/6500 for i in x_l], [j[1]/1140 for j in y_l])
plt.title("траектория")
plt.xlabel("x [км]")
plt.ylabel("y [км]")
plt.grid(True)

plt.show()