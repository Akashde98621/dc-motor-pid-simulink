function model = build_motor_model()
% Creates an editable SLX using standard Simulink blocks.
p = motor_parameters();
root = fileparts(mfilename('fullpath'));
folder = fullfile(root,'models');
if ~exist(folder,'dir'), mkdir(folder); end
model = 'dc_motor_pid';
load_system('simulink');
if bdIsLoaded(model), close_system(model,0); end
new_system(model);
set_param(model,'SolverType','Fixed-step','Solver','ode4', ...
    'FixedStep',num2str(p.dt),'StopTime',num2str(p.T), ...
    'ReturnWorkspaceOutputs','on');
b('Sources/Step','Reference',[20 35 65 65], ...
    'Time',num2str(p.referenceTime),'Before','0','After',num2str(p.reference));
b('Sources/Step','Load torque',[20 105 65 135], ...
    'Time',num2str(p.loadTime),'Before','0','After',num2str(p.loadTorque));
% Separate branches with identical plant, reference and load.
branch('P',200,false);
branch('PID',590,true);
save_system(model,fullfile(folder,[model '.slx']));
fprintf('Saved %s\n',fullfile(folder,[model '.slx']));

    function branch(tag,y,isPID)
        % Controller uses derivative on measurement; integrator state is
        % voltage contribution and has back-calculation anti-windup.
        n = @(s) [tag '_' s];
        b('Math Operations/Sum',n('Error'),[125 y 150 y+40],'Inputs','+-');
        kp=p.baselineKp; if isPID, kp=p.Kp; end
        b('Math Operations/Gain',n('Kp'),[200 y 255 y+35],'Gain',num2str(kp));
        w('Reference/1',[n('Error') '/1']);
        w([n('Error') '/1'],[n('Kp') '/1']);
        source = n('Kp');
        if isPID
            b('Math Operations/Gain',n('Ki'),[200 y+75 255 y+105],'Gain',num2str(p.Ki));
            b('Math Operations/Sum',n('Integrator_input'),[325 y+80 350 y+120],'Inputs','++');
            b('Continuous/Integrator',n('Integral'),[400 y+80 435 y+115]);
            b('Continuous/Transfer Fcn',n('Filtered_D'),[200 y+155 310 y+190], ...
                'Numerator',mat2str([p.Kd*p.N 0]),'Denominator',mat2str([1 p.N]));
            b('Math Operations/Sum',n('Raw_voltage'),[485 y 515 y+75],'Inputs','++-');
            b('Math Operations/Sum',n('Saturation_error'),[665 y+100 690 y+140],'Inputs','+-');
            b('Math Operations/Gain',n('Kaw'),[565 y+110 615 y+140],'Gain',num2str(p.Kaw));
            w([n('Error') '/1'],[n('Ki') '/1']);
            w([n('Ki') '/1'],[n('Integrator_input') '/1']);
            w([n('Kaw') '/1'],[n('Integrator_input') '/2']);
            w([n('Integrator_input') '/1'],[n('Integral') '/1']);
            w([n('Kp') '/1'],[n('Raw_voltage') '/1']);
            w([n('Integral') '/1'],[n('Raw_voltage') '/2']);
            w([n('Filtered_D') '/1'],[n('Raw_voltage') '/3']);
            source = n('Raw_voltage');
        end
        b('Discontinuities/Saturation',n('Voltage_limit'),[570 y 625 y+45], ...
            'UpperLimit',num2str(p.Vmax),'LowerLimit',num2str(-p.Vmax));
        b('Signal Routing/Mux',n('Plant_inputs'),[740 y 748 y+65],'Inputs','2');
        b('Continuous/State-Space',n('Motor'),[800 y 915 y+65], ...
            'A',mat2str(p.A),'B',mat2str(p.B),'C',mat2str(p.C),'D',mat2str(p.D),'X0','[0;0]');
        b('Signal Routing/Demux',n('Outputs'),[965 y 970 y+65],'Outputs','2');
        w([source '/1'],[n('Voltage_limit') '/1']);
        w([n('Voltage_limit') '/1'],[n('Plant_inputs') '/1']);
        w('Load torque/1',[n('Plant_inputs') '/2']);
        w([n('Plant_inputs') '/1'],[n('Motor') '/1']);
        w([n('Motor') '/1'],[n('Outputs') '/1']);
        w([n('Outputs') '/1'],[n('Error') '/2']);
        if isPID
            w([n('Outputs') '/1'],[n('Filtered_D') '/1']);
            w([n('Voltage_limit') '/1'],[n('Saturation_error') '/1']);
            w([source '/1'],[n('Saturation_error') '/2']);
            w([n('Saturation_error') '/1'],[n('Kaw') '/1']);
        end
        log_signal(n('speed'),[n('Outputs') '/1'],[1060 y 1150 y+30]);
        log_signal(n('current'),[n('Outputs') '/2'],[1060 y+45 1150 y+75]);
        log_signal(n('voltage'),[n('Voltage_limit') '/1'],[1060 y+90 1150 y+120]);
        b('Sinks/Scope',n('Speed_scope'),[1060 y+145 1100 y+180]);
        w([n('Outputs') '/1'],[n('Speed_scope') '/1']);
    end
    function b(lib,name,pos,varargin)
        add_block(['simulink/' lib],[model '/' name],'Position',pos,varargin{:});
    end
    function w(src,dst)
        add_line(model,src,dst,'autorouting','on');
    end
    function log_signal(name,src,pos)
        b('Sinks/To Workspace',name,pos,'VariableName',name,'SaveFormat','Timeseries');
        w(src,[name '/1']);
    end
end
