# Interview preparation — DC motor PID

## A 45-second explanation
A DC motor's electrical circuit and mechanical shaft dynamics are coupled by back EMF and electromagnetic torque. I modeled current and speed as two states. I compared a proportional controller with a filtered PID using equal proportional gain and a bounded 24 V input. The PID includes derivative on measured speed and back-calculation against integrator windup. I evaluate tracking, settling time, current, and recovery when opposing load torque changes. For the reference numerical case, IAE fell about 77.5% and overshoot was 0.31%. I would reproduce these results in Simulink before reporting them as MATLAB results.

## Questions to be able to answer
1. **Why do we need feedback?** Unknown torque disturbs speed; feedback adjusts applied voltage based on measured speed.
2. **Why does P-only have offset?** At steady state it needs nonzero error to generate the voltage required against friction, back EMF and load.
3. **Why does integral eliminate offset?** The integral contribution can provide steady voltage even when speed error tends to zero, if enough voltage is available.
4. **What is derivative kick?** A reference step creates a large derivative of error. Differentiate measured speed instead and filter high-frequency noise.
5. **What is integral windup?** Accumulation of error despite actuator saturation. Back-calculation feeds the difference between applied and requested voltage to unwind the integrator.
6. **What are the two plant states?** Current and speed.
7. **Can we always recover 25 rad/s?** No. The motor requires voltage/current within actuator and motor limits.
8. **Why is the linear stability check not enough?** Saturation changes the closed-loop dynamics; test realistic input ranges and uncertainty.

## Suggested hands-on tests before posting
- Run run_motor in MATLAB and compare the generated CSV to the reference CSV.
- Temporarily set Kaw to zero and compare recovery from saturation.
- Change load torque to 0.3 N·m; verify final error and voltage headroom.
- Sweep J from 0.016 to 0.024 kg·m² with fixed gains; document how response changes.
- Capture your own Simulink model screenshot and add it to the README.
- Restore nominal parameters and regenerate the baseline results.

## Resume bullet (after personally reproducing the model)
- Designed a DC motor speed-control system in MATLAB/Simulink using filtered PID, actuator saturation and anti-windup; evaluated tracking error, settling time and load-torque rejection against proportional feedback.

If locally confirmed, add the measured IAE improvement and overshoot. Do not claim hardware implementation.
