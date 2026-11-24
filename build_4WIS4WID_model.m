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

model = 'Lee_4WIS4WID';

%% 0. Parameters must exist before the MATLAB Function blocks compile
if ~exist('sim_case', 'var'), sim_case = 'square'; end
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

%% 2. Blocks, grouped into one subsystem per stage of the control loop
%  (position = [left top right bottom]; logging sinks live inside the
%  subsystem whose signal they log, they still return into `out`)
%
%   Reference Trajectory -> Kinematic Controller -> Velocity Error
%       -> Dynamic Controller -> Robot  (nu, q fed back)
lib.fw   = 'simulink/Sources/From Workspace';
lib.mf   = 'simulink/User-Defined Functions/MATLAB Function';
lib.int  = 'simulink/Continuous/Integrator';
lib.sum  = 'simulink/Math Operations/Sum';
lib.gain = 'simulink/Math Operations/Gain';
lib.tw   = 'simulink/Sinks/To Workspace';
lib.clk  = 'simulink/Sources/Clock';
lib.term = 'simulink/Sinks/Terminator';

% --- Top level: the five stages
sREF = addSub(model, 'Reference Trajectory', [ 40  90 190 250], {}, ...
              {'qd', 'qd_dot', 'qd_ddot'});
sKIN = addSub(model, 'Kinematic Controller', [290  60 450 320], ...
              {'qd', 'qd_dot', 'qd_ddot', 'q', 'nu'}, {'nu_c'});
sVE  = addSub(model, 'Velocity Error',       [550 130 700 250], ...
              {'nu_c', 'nu'}, {'e', 'e_int', 'nu_c_dot'});
sDYN = addSub(model, 'Dynamic Controller',   [800  60 960 320], ...
              {'e', 'e_int', 'nu_c_dot', 'nu', 'q'}, {'tau'});
sROB = addSub(model, 'Robot',                [1060 130 1210 250], ...
              {'tau'}, {'nu', 'q'});

B = @(sys, name) [sys '/' name];

% --- Reference Trajectory: From Workspace qd, qd_dot, qd_ddot
add_block(lib.fw, B(sREF, 'qd_ts'),      'VariableName', 'qd_ts',      'Position', [ 40  30 140  60]);
add_block(lib.fw, B(sREF, 'qd_dot_ts'),  'VariableName', 'qd_dot_ts',  'Position', [ 40 100 140 130]);
add_block(lib.fw, B(sREF, 'qd_ddot_ts'), 'VariableName', 'qd_ddot_ts', 'Position', [ 40 170 140 200]);
for nm = {'qd_ts', 'qd_dot_ts', 'qd_ddot_ts'}
    set_param(B(sREF, nm{1}), 'SampleTime', '0', 'Interpolate', 'on', ...
        'OutputAfterFinalValue', 'Holding final value');
end
add_block(lib.tw, B(sREF, 'qd_log'), 'VariableName', 'qd_log', 'Position', [250 230 330 260]);

% --- Kinematic Controller: R_theta + Eqs. 18-20, 28
add_block(lib.mf, B(sKIN, 'Kinematic Control Law'), 'Position', [150 30 310 310]);
add_block(lib.tw, B(sKIN, 'nuc_log'),    'VariableName', 'nuc_log',    'Position', [430 110 510 140]);
add_block(lib.tw, B(sKIN, 'qe_log'),     'VariableName', 'qe_log',     'Position', [430 170 510 200]);
add_block(lib.tw, B(sKIN, 'qtilde_log'), 'VariableName', 'qtilde_log', 'Position', [430 250 510 280]);

% --- Velocity Error: e = nu_c - nu, its integral, filtered derivative of nu_c
add_block(lib.sum,  B(sVE, 'e = nu_c - nu'), 'Inputs', '+-', 'Position', [150 230 180 260]);
add_block(lib.int,  B(sVE, 'int e'), 'InitialCondition', 'zeros(8,1)', 'Position', [250 300 290 340]);
add_block(lib.sum,  B(sVE, 'filt sum'), 'Inputs', '+-', 'Position', [150 40 180 70]);
add_block(lib.gain, B(sVE, 'Gain invTf'), 'Gain', '1/Tf_d', 'Position', [230 35 290 75]);
add_block(lib.int,  B(sVE, 'filt int'), 'InitialConditionSource', 'external', ...
          'Position', [230 120 270 160]);

% --- Dynamic Controller: SMC Eq. 39, or PI when p.use_PI = true
add_block(lib.mf,   B(sDYN, 'SMC or PI'), 'Position', [150 30 310 310]);
add_block(lib.tw,   B(sDYN, 'tau_log'), 'VariableName', 'tau_log', 'Position', [430 110 510 140]);
add_block(lib.term, B(sDYN, 'S_term'), 'Position', [380 230 400 250]);

% --- Robot: disturbance d(t), plant (Eq. 12 and Eq. 6), state integrators
add_block(lib.clk, B(sROB, 'Clock'), 'Position', [ 30 130  60 160]);
add_block(lib.mf,  B(sROB, 'Disturbance d(t)'), 'Position', [100 120 210 170]);
add_block(lib.mf,  B(sROB, 'Robot Plant'), 'Position', [280 30 440 270]);
add_block(lib.int, B(sROB, 'int nu'), 'InitialCondition', 'nu0', 'Position', [510  50 550  90]);
add_block(lib.int, B(sROB, 'int q'),  'InitialCondition', 'q0',  'Position', [510 200 550 240]);
add_block(lib.tw,  B(sROB, 'nu_log'), 'VariableName', 'nu_log', 'Position', [700 110 780 140]);
add_block(lib.tw,  B(sROB, 'q_log'),  'VariableName', 'q_log',  'Position', [700 260 780 290]);

for blk = {B(sREF,'qd_log'), B(sKIN,'nuc_log'), B(sKIN,'qe_log'), ...
           B(sKIN,'qtilde_log'), B(sDYN,'tau_log'), B(sROB,'nu_log'), B(sROB,'q_log')}
    set_param(blk{1}, 'SaveFormat', 'Timeseries');
end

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

setMFcn(B(sKIN, 'Kinematic Control Law'), kinCode, ...
    {'qd','[3 1]'; 'qd_dot','[3 1]'; 'qd_ddot','[3 1]'; 'q','[11 1]'; ...
     'nu','[8 1]'; 'nu_c','[8 1]'; 'qe','[3 1]'; 'q_tilde','[3 1]'});
setMFcn(B(sDYN, 'SMC or PI'), dynCode, ...
    {'e','[8 1]'; 'e_int','[8 1]'; 'nu_c_dot','[8 1]'; 'nu','[8 1]'; ...
     'q','[11 1]'; 'tau','[8 1]'; 'S','[8 1]'});
setMFcn(B(sROB, 'Disturbance d(t)'), distCode, {'t','[1 1]'; 'D','[8 1]'});
setMFcn(B(sROB, 'Robot Plant'), plantCode, ...
    {'tau','[8 1]'; 'D','[8 1]'; 'nu','[8 1]'; 'q','[11 1]'; ...
     'nu_dot','[8 1]'; 'q_dot','[11 1]'});

%% 4. Wiring
% --- Top level
ln(model, 'Reference Trajectory/1', 'Kinematic Controller/1', 'qd');
ln(model, 'Reference Trajectory/2', 'Kinematic Controller/2', 'qd_dot');
ln(model, 'Reference Trajectory/3', 'Kinematic Controller/3', 'qd_ddot');
ln(model, 'Kinematic Controller/1', 'Velocity Error/1',       'nu_c');
ln(model, 'Velocity Error/1',       'Dynamic Controller/1',   'e');
ln(model, 'Velocity Error/2',       'Dynamic Controller/2',   'e_int');
ln(model, 'Velocity Error/3',       'Dynamic Controller/3',   'nu_c_dot');
ln(model, 'Dynamic Controller/1',   'Robot/1',                'tau');
% feedback of the robot states
ln(model, 'Robot/1', 'Kinematic Controller/5', 'nu');
ln(model, 'Robot/1', 'Velocity Error/2',       '');
ln(model, 'Robot/1', 'Dynamic Controller/4',   '');
ln(model, 'Robot/2', 'Kinematic Controller/4', 'q');
ln(model, 'Robot/2', 'Dynamic Controller/5',   '');

% --- Reference Trajectory
ln(sREF, 'qd_ts/1',      'qd/1',      '');
ln(sREF, 'qd_dot_ts/1',  'qd_dot/1',  '');
ln(sREF, 'qd_ddot_ts/1', 'qd_ddot/1', '');
ln(sREF, 'qd_ts/1',      'qd_log/1',  '');

% --- Kinematic Controller
kinIn = {'qd', 'qd_dot', 'qd_ddot', 'q', 'nu'};
for k = 1:5
    ln(sKIN, [kinIn{k} '/1'], sprintf('Kinematic Control Law/%d', k), '');
end
ln(sKIN, 'Kinematic Control Law/1', 'nu_c/1',       'nu_c');
ln(sKIN, 'Kinematic Control Law/1', 'nuc_log/1',    '');
ln(sKIN, 'Kinematic Control Law/2', 'qe_log/1',     'qe');
ln(sKIN, 'Kinematic Control Law/3', 'qtilde_log/1', 'q_tilde');

% --- Velocity Error
ln(sVE, 'nu_c/1',          'e = nu_c - nu/1', '');
ln(sVE, 'nu/1',            'e = nu_c - nu/2', '');
ln(sVE, 'e = nu_c - nu/1', 'int e/1',         'e');
ln(sVE, 'e = nu_c - nu/1', 'e/1',             '');
ln(sVE, 'int e/1',         'e_int/1',         'e_int');
ln(sVE, 'nu_c/1',          'filt sum/1',      '');
ln(sVE, 'filt int/1',      'filt sum/2',      '');
ln(sVE, 'filt sum/1',      'Gain invTf/1',    '');
ln(sVE, 'Gain invTf/1',    'filt int/1',      'nu_c_dot');
ln(sVE, 'Gain invTf/1',    'nu_c_dot/1',      '');
ln(sVE, 'nu_c/1',          'filt int/2',      '');   % IC = nu_c(0)

% --- Dynamic Controller
dynIn = {'e', 'e_int', 'nu_c_dot', 'nu', 'q'};
for k = 1:5
    ln(sDYN, [dynIn{k} '/1'], sprintf('SMC or PI/%d', k), '');
end
ln(sDYN, 'SMC or PI/1', 'tau/1',     'tau');
ln(sDYN, 'SMC or PI/1', 'tau_log/1', '');
ln(sDYN, 'SMC or PI/2', 'S_term/1',  'S');

% --- Robot
ln(sROB, 'Clock/1',            'Disturbance d(t)/1', 't');
ln(sROB, 'tau/1',              'Robot Plant/1',      '');
ln(sROB, 'Disturbance d(t)/1', 'Robot Plant/2',      'D');
ln(sROB, 'int nu/1',           'Robot Plant/3',      '');
ln(sROB, 'int q/1',            'Robot Plant/4',      '');
ln(sROB, 'Robot Plant/1',      'int nu/1',           'nu_dot');
ln(sROB, 'Robot Plant/2',      'int q/1',            'q_dot');
ln(sROB, 'int nu/1',           'nu/1',               'nu');
ln(sROB, 'int q/1',            'q/1',                'q');
ln(sROB, 'int nu/1',           'nu_log/1',           '');
ln(sROB, 'int q/1',            'q_log/1',            '');

%% 5. Annotation, save, compile check, test run
try
note = Simulink.Annotation([model '/note']);
note.Text = sprintf(['Lee & Li 2014 - 4WIS4WID tracking control\n' ...
    'Select case: sim_case = ''straight_a..d'' | ''circle'' | ''rose'' | ''circle_pi''\n' ...
    '  or ''square'' | ''zigzag'' | ''warehouse'' | ''warehouse_crab'' | ''racing''\n' ...
    'then run init_4WIS4WID and press Run (or run_all_cases for all figures)']);
note.Position = [40 380 640 450];
catch
end

save_system(model);
fprintf('Model %s.slx created.\n', model);
init_4WIS4WID;      % ensureLogging is a no-op on this grouped model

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
function S = addSub(sys, name, pos, ins, outs)
    % Empty subsystem with named Inports / Outports (port order = list order)
    S = [sys '/' name];
    add_block('simulink/Ports & Subsystems/Subsystem', S, 'Position', pos);
    Simulink.SubSystem.deleteContents(S);
    for k = 1:numel(ins)
        y = 40 + 60*(k-1);
        add_block('simulink/Sources/In1', [S '/' ins{k}], ...
            'Port', num2str(k), 'Position', [20 y 50 y+14]);
    end
    for k = 1:numel(outs)
        y = 40 + 60*(k-1);
        add_block('simulink/Sinks/Out1', [S '/' outs{k}], ...
            'Port', num2str(k), 'Position', [620 y 650 y+14]);
    end
end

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