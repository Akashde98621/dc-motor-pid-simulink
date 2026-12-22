function p = motor_parameters()
% SI units; illustrative armature-controlled permanent-magnet DC motor.
p.R = 2; p.L = 0.05; p.J = 0.02; p.b = 0.02;
p.Kt = 0.1; p.Ke = 0.1; p.Vmax = 24;
p.Kp = 3; p.Ki = 8; p.Kd = 0.08; p.N = 80; p.Kaw = 10;
p.baselineKp = 3;
p.reference = 25; p.referenceTime = 0.5;
p.loadTorque = 0.2; p.loadTime = 4;
p.T = 8; p.dt = 0.001;
% x=[armature current; shaft speed], u=[voltage; load torque].
p.A = [-p.R/p.L, -p.Ke/p.L; p.Kt/p.J, -p.b/p.J];
p.B = [1/p.L, 0; 0, -1/p.J];
p.C = [0, 1; 1, 0]; p.D = zeros(2);
end
