function metrics = run_motor()
% Build, simulate, measure, and export actual MATLAB/Simulink results.
p=motor_parameters();
root=fileparts(mfilename('fullpath'));
outdir=fullfile(root,'results','matlab');
if ~exist(outdir,'dir'), mkdir(outdir); end
model=build_motor_model();
out=sim(model);
t=(0:p.dt:p.T)';
r=p.reference*double(t>=p.referenceTime);
loadTorque=p.loadTorque*double(t>=p.loadTime);
wp=series('P_speed'); wc=series('PID_speed');
ip=series('P_current'); ic=series('PID_current');
up=series('P_voltage'); uc=series('PID_voltage');
metrics=table(["P";"PID"],'VariableNames',{'Controller'});
metrics.IAE_rad=[trapz(t,abs(r-wp));trapz(t,abs(r-wc))];
metrics.SettlingTime_s=[settle(wp);settle(wc)];
metrics.Overshoot_pct=[overshoot(wp);overshoot(wc)];
pre=t>=3.9 & t<4; post=t>=7.9;
metrics.PreLoadError_rad_s=[mean(abs(r(pre)-wp(pre)));mean(abs(r(pre)-wc(pre)))];
metrics.FinalError_rad_s=[mean(abs(r(post)-wp(post)));mean(abs(r(post)-wc(post)))];
metrics.PeakVoltage_V=[max(abs(up));max(abs(uc))];
metrics.PeakCurrent_A=[max(abs(ip));max(abs(ic))];
disp(metrics);
writetable(metrics,fullfile(outdir,'metrics.csv'));
writetable(table(t,r,loadTorque,wp,wc,ip,ic,up,uc),fullfile(outdir,'response.csv'));
% Linear unsaturated PID characteristic: [plant denominator*(s+N)*s]
% plus Kt*(Kp*s*(s+N)+Ki*(s+N)+Kd*N*s^2).
den=[p.L*p.J, p.R*p.J+p.L*p.b, p.R*p.b+p.Ke*p.Kt];
poly=conv(den,[1 p.N 0])+[0 0 p.Kt*(p.Kp+p.Kd*p.N) p.Kt*(p.Kp*p.N+p.Ki) p.Kt*p.Ki*p.N];
poles=roots(poly); disp('Unsaturated PID poles:'); disp(poles);
assert(all(real(poles)<0),'Nominal linear loop is not stable');
assert(max(abs(uc))<=p.Vmax+1e-6,'Voltage limit violated');
assert(metrics.FinalError_rad_s(2)<0.1,'PID tracking criterion failed');
assert(metrics.IAE_rad(2)<metrics.IAE_rad(1),'PID should improve IAE');
assert(metrics.Overshoot_pct(2)<5,'PID overshoot criterion failed');
f=figure('Color','w','Name','DC motor speed control','Position',[100 100 1000 750]);
subplot(3,1,1); plot(t,r,'k--',t,wp,t,wc,'LineWidth',1.3); grid on; ylabel('Speed (rad/s)'); legend('Reference','P','PID','Location','southeast'); xline(p.loadTime,':','Load applied'); title('Speed tracking and load rejection');
subplot(3,1,2); plot(t,up,t,uc,'LineWidth',1.3); yline(p.Vmax,'k:'); yline(-p.Vmax,'k:'); grid on; ylabel('Voltage (V)'); legend('P','PID');
subplot(3,1,3); plot(t,ip,t,ic,'LineWidth',1.3); grid on; ylabel('Current (A)'); xlabel('Time (s)'); legend('P','PID');
set(f, 'Color', 'white');

ax = findall(f, 'Type', 'axes');

for k = 1:numel(ax)
    set(ax(k), ...
        'Color', 'white', ...
        'XColor', 'black', ...
        'YColor', 'black', ...
        'GridColor', [0.4 0.4 0.4], ...
        'GridAlpha', 0.2, ...
        'FontSize', 12, ...
        'LineWidth', 1);
end

set(findall(f, 'Type', 'text'), ...
    'Color', 'black');

set(findall(f, 'Type', 'line'), ...
    'LineWidth', 2);

set(findall(f, 'Type', 'legend'), ...
    'Color', 'white', ...
    'TextColor', 'black', ...
    'FontSize', 11);
saveas(f,fullfile(outdir,'response.png')); savefig(f,fullfile(outdir,'response.fig'));
fprintf('PASS: motor validation. Outputs: %s\n',outdir);
    function y=series(name)
        s=out.get(name); y=interp1(s.Time(:),squeeze(s.Data),t,'linear','extrap'); y=y(:);
    end
    function value=settle(y)
        idx=find(t>=p.referenceTime & t<p.loadTime);
        bad=find(abs(y(idx)-p.reference)>0.02*p.reference,1,'last');
        if isempty(bad), value=0;
        elseif bad==numel(idx), value=NaN;
        else, value=t(idx(bad+1))-p.referenceTime; end
    end
    function value=overshoot(y)
        idx=t>=p.referenceTime & t<p.loadTime;
        value=max(0,100*(max(y(idx))-p.reference)/p.reference);
    end
end
