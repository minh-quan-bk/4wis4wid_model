%% build_4WIS4WID_model.m
% Generates the complete Simulink model "Lee_4WIS4WID.slx" for
% Lee & Li (J. Eng. 2014): kinematic controller + SMC dynamic controller
% + 4WIS4WID dynamic plant + disturbance, ready to run.
%
% Files that must be in the same folder (Current Folder):
%   init_4WIS4WID.m  robotModel.m  KinematicControlLaw.m  PlantODE.m
%   DynamicController.m  DynamicControllerSMC.m  DynamicControllerPI.m
%   Disturbance.m  (run_all_cases.m for the figures)
%
% Usage:   build_4WIS4WID_model          % builds, saves, test-runs straight_b
% Then:    run_all_cases                 % runs all paper cases, plots Figs. 4-8
% Single case:  sim_case = 'rose'; init_4WIS4WID; out = sim('Lee_4WIS4WID');

model = 'Lee_4WIS4WID_straight_b';

%% 0. Parameters must exist before the MATLAB Function blocks compile
if ~exist('sim_case', 'var'), sim_case = 'straight_b'; end
init_4WIS4WID;

%% 1. Fresh, empty model
if bdIsLoaded(model), close_system(model, 0); end
if exist([model '.slx'], 'file'), delete([model '.slx']); end
new_system(model);
open_system(model);

set_param(model, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'ode4', ...
    'FixedStep', 'dt', ...
    'StopTime', 'T_sim', ...
    'ReturnWorkspaceOutputs', 'on', ...
    'ReturnWorkspaceOutputsName', 'out');

%% 2. Blocks  (position = [left top right bottom])
lib.fw   = 'simulink/Sources/From Workspace';
lib.mf   = 'simulink/User-Defined Functions/MATLAB Function';
lib.int  = 'simulink/Continuous/Integrator';
lib.sum  = 'simulink/Math Operations/Sum';
lib.gain = 'simulink/Math Operations/Gain';
lib.tw   = 'simulink/Sinks/To Workspace';
lib.clk  = 'simulink/Sources/Clock';
lib.term = 'simulink/Sinks/Terminator';

B = @(name) [model '/' name];

% --- Reference trajectory
add_block(lib.fw, B('qd'),      'VariableName', 'qd_ts',      'Position', [ 40  60 140  90]);
add_block(lib.fw, B('qd_dot'),  'VariableName', 'qd_dot_ts',  'Position', [ 40 130 140 160]);
add_block(lib.fw, B('qd_ddot'), 'VariableName', 'qd_ddot_ts', 'Position', [ 40 200 140 230]);
for nm = {'qd', 'qd_dot', 'qd_ddot'}
    set_param(B(nm{1}), 'SampleTime', '0', 'Interpolate', 'on', ...
        'OutputAfterFinalValue', 'Holding final value');
end

% --- Kinematic controller (R_theta + Eqs. 18-20, 28)
add_block(lib.mf, B('Kinematic Controller'), 'Position', [260 40 420 300]);

% --- Velocity error, its integral, filtered derivative of nu_c
add_block(lib.sum,  B('e = nu_c - nu'), 'Inputs', '+-', 'Position', [520 330 550 360]);
add_block(lib.int,  B('int e'), 'InitialCondition', 'zeros(8,1)', 'Position', [600 400 640 440]);

add_block(lib.sum,  B('filt sum'), 'Inputs', '+-', 'Position', [520 150 550 180]);
add_block(lib.gain, B('Gain invTf'), 'Gain', '1/Tf_d', 'Position', [590 145 650 185]);
add_block(lib.int,  B('filt int'), 'InitialConditionSource', 'external', ...
          'Position', [600 230 640 270]);

% --- Dynamic controller (SMC Eq. 39, or PI when p.use_PI = true)
add_block(lib.mf, B('Dynamic Controller'), 'Position', [760 140 920 400]);

% --- Disturbance d(t)
add_block(lib.clk, B('Clock'), 'Position', [760 470 790 500]);
add_block(lib.mf,  B('Disturbance d(t)'), 'Position', [830 460 940 510]);

% --- Robot plant (Eq. 12 and Eq. 6) + state integrators
add_block(lib.mf,  B('Robot Plant'), 'Position', [1020 180 1180 400]);
add_block(lib.int, B('nu'), 'InitialCondition', 'nu0', 'Position', [1250 200 1290 240]);
add_block(lib.int, B('q'),  'InitialCondition', 'q0',  'Position', [1250 330 1290 370]);

% --- Logging
add_block(lib.tw, B('qe_log'),  'VariableName', 'qe_log',  'Position', [500  40 580  70]);
add_block(lib.tw, B('tau_log'), 'VariableName', 'tau_log', 'Position', [1020 440 1100 470]);
add_block(lib.tw, B('q_log'),   'VariableName', 'q_log',   'Position', [1360 335 1440 365]);
add_block(lib.tw, B('nu_log'),  'VariableName', 'nu_log',  'Position', [1360 205 1440 235]);
add_block(lib.tw, B('nuc_log'), 'VariableName', 'nuc_log', 'Position', [500  90 580 120]);
add_block(lib.tw, B('qtilde_log'), 'VariableName', 'qtilde_log', 'Position', [440 480 520 510]);
for nm = {'qe_log', 'tau_log', 'q_log', 'nu_log', 'nuc_log', 'qtilde_log'}
    set_param(B(nm{1}), 'SaveFormat', 'Timeseries');
end
add_block(lib.term, B('S_term'), 'Position', [960 330 980 350]);

%% 3. MATLAB Function block code
%  (p is a Parameter = struct p in the base workspace, always LAST argument)
J = @(c) strjoin(c(:).', newline);

kinCode = J({
    'function [nu_c, qe, q_tilde] = fcn(qd, qd_dot, qd_ddot, q, nu, p)'
    '% World-frame error q_tilde = qd - q, theta error wrapped to [-pi, pi]'
    'q_tilde = qd - q(1:3);'
    'q_tilde(3) = mod(q_tilde(3) + pi, 2*pi) - pi;'
    '% Robot-frame error, Eq. (14): qe = R(theta)*q_tilde'
    'th = q(3);'
    'R = [cos(th) sin(th) 0; -sin(th) cos(th) 0; 0 0 1];'
    'qe = R*q_tilde;'
    '% Kinematic control law, Eqs. (18)-(20), (28)'
    'nu_c = KinematicControlLaw(qe, qd_dot, qd_ddot, q, nu, p);'
    });

dynCode = J({
    'function [tau, S] = fcn(e, e_int, nu_c_dot, nu, q, p)'
    '% Sliding-mode controller Eq. (39), or PI (Sec. 4.3) if p.use_PI'
    '[tau, S] = DynamicController(e, e_int, nu_c_dot, nu, q, p);'
    });

distCode = J({
    'function D = fcn(t, p)'
    '% d(t) = 5 sin(10 t) * p.Dvec   (Section 4.2)'
    'D = Disturbance(t, p);'
    });

plantCode = J({
    'function [nu_dot, q_dot] = fcn(tau, D, nu, q, p)'
    '% nu_dot = -A nu + B tau + d  (Eq. 12),  q_dot = J nu  (Eq. 6)'
    '[nu_dot, q_dot] = PlantODE(tau, D, nu, q, p);'
    });

setMFcn(B('Kinematic Controller'), kinCode, ...
    {'qd','[3 1]'; 'qd_dot','[3 1]'; 'qd_ddot','[3 1]'; 'q','[11 1]'; ...
     'nu','[8 1]'; 'nu_c','[8 1]'; 'qe','[3 1]'; 'q_tilde','[3 1]'});
setMFcn(B('Dynamic Controller'), dynCode, ...
    {'e','[8 1]'; 'e_int','[8 1]'; 'nu_c_dot','[8 1]'; 'nu','[8 1]'; ...
     'q','[11 1]'; 'tau','[8 1]'; 'S','[8 1]'});
setMFcn(B('Disturbance d(t)'), distCode, {'t','[1 1]'; 'D','[8 1]'});
setMFcn(B('Robot Plant'), plantCode, ...
    {'tau','[8 1]'; 'D','[8 1]'; 'nu','[8 1]'; 'q','[11 1]'; ...
     'nu_dot','[8 1]'; 'q_dot','[11 1]'});

%% 4. Wiring
% trajectory -> kinematic controller
ln(model, 'qd/1',      'Kinematic Controller/1', 'qd');
ln(model, 'qd_dot/1',  'Kinematic Controller/2', 'qd_dot');
ln(model, 'qd_ddot/1', 'Kinematic Controller/3', 'qd_ddot');
ln(model, 'q/1',       'Kinematic Controller/4', 'q');
ln(model, 'nu/1',      'Kinematic Controller/5', 'nu');
ln(model, 'Kinematic Controller/2', 'qe_log/1', 'qe');
ln(model, 'Kinematic Controller/3', 'qtilde_log/1', 'q_tilde');

% nu_c -> error, integral, filtered derivative
ln(model, 'Kinematic Controller/1', 'e = nu_c - nu/1', 'nu_c');
ln(model, 'Kinematic Controller/1', 'nuc_log/1', '');
ln(model, 'nu/1',                   'e = nu_c - nu/2', '');
ln(model, 'e = nu_c - nu/1',        'int e/1', 'e');

ln(model, 'Kinematic Controller/1', 'filt sum/1', '');
ln(model, 'filt int/1',             'filt sum/2', '');
ln(model, 'filt sum/1',             'Gain invTf/1', '');
ln(model, 'Gain invTf/1',               'filt int/1', 'nu_c_dot');
ln(model, 'Kinematic Controller/1', 'filt int/2', '');   % IC = nu_c(0)

% dynamic controller
ln(model, 'e = nu_c - nu/1', 'Dynamic Controller/1', '');
ln(model, 'int e/1',         'Dynamic Controller/2', 'e_int');
ln(model, 'Gain invTf/1',        'Dynamic Controller/3', '');
ln(model, 'nu/1',            'Dynamic Controller/4', '');
ln(model, 'q/1',             'Dynamic Controller/5', '');
ln(model, 'Dynamic Controller/2', 'S_term/1', 'S');

% disturbance and plant
ln(model, 'Clock/1',            'Disturbance d(t)/1', 't');
ln(model, 'Dynamic Controller/1', 'Robot Plant/1', 'tau');
ln(model, 'Dynamic Controller/1', 'tau_log/1', '');
ln(model, 'Disturbance d(t)/1', 'Robot Plant/2', 'D');
ln(model, 'nu/1',               'Robot Plant/3', '');
ln(model, 'q/1',                'Robot Plant/4', '');
ln(model, 'Robot Plant/1', 'nu/1', 'nu_dot');
ln(model, 'Robot Plant/2', 'q/1',  'q_dot');
ln(model, 'nu/1', 'nu_log/1', '');
ln(model, 'q/1',  'q_log/1',  '');

%% 5. Annotation, save, compile check, test run
try
note = Simulink.Annotation([model '/note']);
note.Text = sprintf(['Lee & Li 2014 - 4WIS4WID tracking control\n' ...
    'Select case: sim_case = ''straight_a..d'' | ''circle'' | ''rose'' | ''circle_pi''\n' ...
    'then run init_4WIS4WID and press Run (or run_all_cases for all figures)']);
note.Position = [40 560 600 620];
catch
end

save_system(model);
fprintf('Model %s.slx created.\n', model);
init_4WIS4WID;      % adds the q_tilde / qd logging blocks to the new model

try
    set_param(model, 'SimulationCommand', 'update');
    fprintf('Diagram update OK.\n');
    out = sim(model);
    qe = squeeze(out.qe_log.Data);
    if size(qe, 1) ~= numel(out.qe_log.Time), qe = qe.'; end
    figure('Name', ['Test run: ' sim_case]);
    plot(out.qe_log.Time, qe); grid on
    xlabel('Time (s)'); legend('x_e', 'y_e', '\theta_e');
    title(['Tracking error, case ' strrep(sim_case, '_', '\_')]);
    fprintf('Test run OK, final |qe| = [%.4f %.4f %.4f]\n', abs(qe(end, :)));
catch err
    fprintf(2, 'Build finished but compile/simulation failed:\n%s\n', err.message);
end

%% ================= local functions =================
function ln(model, src, dst, name)
    h = add_line(model, src, dst, 'autorouting', 'on');
    if ~isempty(name), set_param(h, 'Name', name); end
end

function setMFcn(blk, code, sizes)
    % Write the code of a MATLAB Function block, make p a Parameter,
    % and fix the port sizes.
    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
    ch.Script = code;
    pd = ch.find('-isa', 'Stateflow.Data', 'Name', 'p');
    if isempty(pd)
        warning('In "%s" set argument p to Scope = Parameter manually.', blk);
    else
        pd.Scope = 'Parameter';
    end
    for k = 1:size(sizes, 1)
        d = ch.find('-isa', 'Stateflow.Data', 'Name', sizes{k, 1});
        if ~isempty(d), d.Props.Array.Size = sizes{k, 2}; end
    end
end