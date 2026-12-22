# DC Motor Speed Control with PID and Anti-Windup

**MATLAB · Simulink · Classical control · Electric drives**

A simulation of an armature-controlled DC motor with a 24 V actuator limit. The same plant is controlled by a proportional-only baseline and a filtered PID with back-calculation anti-windup. A shaft-load disturbance tests disturbance rejection after the initial speed step.

![Independent reference response](results/reference/response.png)

> The included plots and metrics were generated independently using SciPy from the same modeled equations. The MATLAB/Simulink files are supplied as executable source and have not yet been run in MATLAB. Generate the editable model and confirm these values on your installation before presenting them as MATLAB results.

## Results

| Metric | P only | PID |
|---|---:|---:|
| Integral absolute error, 0–8 s (rad) | 36.48 | 8.22 |
| Settling time, 2% (s) | Not settled | 0.861 |
| Overshoot before disturbance (%) | 0 | 0.31 |
| Mean absolute error, last 0.1 s (rad/s) | 4.714 | <0.001 |
| Peak applied voltage (V) | 24 | 24 |
| Peak armature current (A) | 11.70 | 11.70 |

About **77.5% lower integral absolute error** with PID in this particular comparison. Voltage is limited, not current; the idealized motor may draw high startup current.

## Run in MATLAB

Requirements: MATLAB and Simulink (R2020b or newer recommended; not version-tested). No Simscape or Control System Toolbox is needed for this project.

1. Extract this repository and set MATLAB Current Folder to this directory.
2. In the Command Window:

   ```matlab
   run_motor
   open_system('dc_motor_pid')
   ```

3. The script creates `models/dc_motor_pid.slx`, simulates both controllers, checks performance, and saves the actual MATLAB results into `results/matlab/` as plots, editable FIG, and CSV files.
4. To only generate the model: `build_motor_model`. To simulate the opened model interactively, press **Run** in Simulink and open either speed scope.

The builder recreates the named model, overwriting the previous generated SLX. Save manually edited variants under a different model name first.

## System architecture

```mermaid
flowchart LR
    R[25 rad/s reference] --> E((Error))
    E --> P[Proportional]
    E --> I[Integral and anti-windup]
    P --> S((Sum))
    I --> S
    S --> SAT[24 V saturation]
    SAT --> MOTOR[DC motor]
    LOAD[Load torque] --> MOTOR
    MOTOR -->|Speed| E
    MOTOR --> D[Filtered derivative]
    D -->|Subtract| S
    SAT --> AW[Applied minus raw voltage]
    S --> AW
    AW --> I
```

## Mathematical model

State: armature current i (A) and shaft speed ω (rad/s).

```math
L\dot i=V-Ri-K_e\omega
```
```math
J\dot\omega=K_t i-b\omega-T_L
```

With zero disturbance, the motor transfer function is

```math
\frac{\Omega(s)}{V(s)}=\frac{K_t}{(Ls+R)(Js+b)+K_tK_e}
```

| Parameter | Value |
|---|---:|
| Resistance R | 2 Ω |
| Inductance L | 0.05 H |
| Inertia J | 0.02 kg·m² |
| Viscous friction b | 0.02 N·m·s/rad |
| Torque constant Kt | 0.1 N·m/A |
| Back-EMF constant Ke | 0.1 V·s/rad |
| Voltage range | −24 to +24 V |

The values are illustrative engineering assumptions, not a specific motor datasheet.

### Controller

The proportional baseline uses Kp = 3 V/(rad/s), the same proportional gain as PID. The PID gains were selected by numerical trial and checked for nominal unsaturated stability:

- Kp = 3, Ki = 8, Kd = 0.08
- Derivative filter pole N = 80 s⁻¹
- Back-calculation coefficient Kaw = 10 s⁻¹

Let e = r − ω, z be the integral contribution (V), and f be a filtered speed estimate.

```math
\dot f=N(\omega-f),\quad u^*=K_pe+z-K_dN(\omega-f)
```
```math
u=\operatorname{sat}_{[-24,24]}(u^*),\quad \dot z=K_i e+K_{aw}(u-u^*)
```

Derivative acts on measurement to avoid derivative kick from the reference step. Back-calculation reduces integrator windup when requested voltage exceeds the available voltage.

The nominal linear unsaturated closed-loop poles are approximately −56.53 ± j12.54 and −3.97 ± j1.82. This confirms local linear stability; it is not a global nonlinear stability proof.

## Test case and acceptance criteria

- Start from rest; reference changes to 25 rad/s at 0.5 s.
- Apply a 0.2 N·m opposing torque at 4 s.
- Simulate 8 s with fixed-step RK4, step 1 ms.
- PID overshoot <5%, final error <0.1 rad/s, IAE lower than baseline, applied voltage within limits.

Settling time is measured from the reference step to sustained ±2% tracking before the load disturbance; an unmet criterion is shown as blank/NaN. IAE is the time integral of absolute speed error. Both are experiment-specific.

## Files

```
motor_parameters.m      Physical assumptions and gains
build_motor_model.m     Programmatic editable Simulink model
run_motor.m             Simulation, metrics, assertions and plots
verify_reference.py     Independent numerical verification
results/reference/      Reference plot, response CSV, metrics CSV
docs/interview.md       Explanation and suggested experiments
requirements.txt        Optional Python verification dependencies
```

### Optional independent check

```bash
python -m pip install -r requirements.txt
python verify_reference.py
```

## Limitations

Ideal linear motor, no driver switching, encoder noise, thermal variation, current limit, or measurement delay. PID gains are not claimed to be globally optimal. The P baseline is deliberately simple and shares Kp with PID; this does not establish superiority over every tuned controller. No physical hardware experiment was performed.
