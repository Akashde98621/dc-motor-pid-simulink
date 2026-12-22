"""Independent numerical check (SciPy); not a Simulink execution."""
from pathlib import Path
import csv
import numpy as np
from scipy.integrate import solve_ivp
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent / "results" / "reference"
OUT.mkdir(parents=True, exist_ok=True)
T = np.arange(8001) * .001
R = 25 * (T >= .5)
LOAD = .2 * (T >= 4)
KP, KI, KD, N, KAW, LIMIT = 3, 8, .08, 80, 10, 24

def simulate(pid):
    def dynamics(t, x):
        i, w, z, f = x
        e = 25 * (t >= .5) - w
        raw = KP * e + (z - KD*N*(w-f) if pid else 0)
        u = np.clip(raw, -LIMIT, LIMIT)
        return [(u-2*i-.1*w)/.05, (.1*i-.02*w-.2*(t>=4))/.02,
                KI*e+KAW*(u-raw) if pid else 0, N*(w-f)]
    sol = solve_ivp(dynamics, (0, 8), np.zeros(4), t_eval=T,
                    rtol=1e-8, atol=1e-9, max_step=.003)
    assert sol.success
    i, w, z, f = sol.y
    u = np.clip(KP*(R-w) + (z-KD*N*(w-f) if pid else 0), -LIMIT, LIMIT)
    return w, i, u

def metrics(name, response):
    w, i, u = response
    window = (T >= .5) & (T < 4)
    t = T[window]
    bad = np.flatnonzero(abs(w[window]-25) > .5)
    settle = 0 if not bad.size else (None if bad[-1] == len(t)-1 else t[bad[-1]+1]-.5)
    return [name, np.trapezoid(abs(R-w), T), settle,
            max(0, 100*(max(w[window])-25)/25),
            np.mean(abs(25-w[(T>=3.9)&(T<4)])), np.mean(abs(25-w[T>=7.9])),
            max(abs(u)), max(abs(i))]

p, pid = simulate(False), simulate(True)
rows = [metrics("P", p), metrics("PID", pid)]
head = ["Controller","IAE_rad","SettlingTime_s","Overshoot_pct","PreLoadError_rad_s","FinalError_rad_s","PeakVoltage_V","PeakCurrent_A"]
with (OUT/"metrics.csv").open("w",newline="") as f:
    writer=csv.writer(f); writer.writerow(head); writer.writerows(rows)
np.savetxt(OUT/"response.csv",np.column_stack([T,R,LOAD,p[0],pid[0],p[1],pid[1],p[2],pid[2]]),
           delimiter=",", header="t_s,reference_rad_s,load_Nm,P_speed_rad_s,PID_speed_rad_s,P_current_A,PID_current_A,P_voltage_V,PID_voltage_V", comments="", fmt="%.7g")
den=np.convolve([.05*.02,2*.02+.05*.02,2*.02+.1*.1],[1,N,0])
poles=np.roots(den+[0,0,.1*(KP+KD*N),.1*(KP*N+KI),.1*KI*N])
assert np.all(poles.real<0)
assert rows[1][5]<.1 and rows[1][1]<rows[0][1] and rows[1][3]<5
assert np.max(np.abs(pid[2]))<=LIMIT+1e-8
plt.style.use("seaborn-v0_8-whitegrid")
fig, axes=plt.subplots(3,1,figsize=(10,7.5),sharex=True,layout="constrained")
for ax in axes:
    ax.axvline(4,color="#64748b",ls=":",lw=1)
    ax.spines[["top","right"]].set_visible(False)
axes[0].plot(T,R,"--",color="#334155",label="Reference")
for ax, a, b, label in zip(axes,p[0:1]+p[2:3]+p[1:2],pid[0:1]+pid[2:3]+pid[1:2],["Speed (rad/s)","Armature voltage (V)","Armature current (A)"]):
    ax.plot(T,a,color="#ea580c",label="P baseline",lw=1.5)
    ax.plot(T,b,color="#047857",label="PID + anti-windup",lw=1.8)
    ax.set_ylabel(label)
axes[0].legend(loc="lower right",ncols=3,fontsize=9)
axes[0].annotate("Load torque applied",xy=(4,24),xytext=(4.35,12),arrowprops={"arrowstyle":"->","color":"#64748b"},fontsize=9)
axes[1].axhline(24,color="#64748b",ls="--",lw=.8); axes[1].axhline(-24,color="#64748b",ls="--",lw=.8)
axes[-1].set_xlabel("Time (s)")
fig.suptitle("DC motor | Speed tracking and disturbance rejection",fontsize=17,fontweight="bold",x=.02,ha="left")
fig.savefig(OUT/"response.png",dpi=170)
print("Unsaturated PID poles:",poles)
print("PASS", rows)
