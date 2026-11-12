%% init_4WIS4WID.m  –  Lee & Li (J. Eng. 2014) reproduction, corrected
clear params

%% System Physical Parameters (Table 1)
params.a  = 0.2;   params.b  = 0.25;  params.r  = 0.05;
params.mb = 26;    params.mw = 1;
params.Iz = 1.5;   params.Iw = 0.003; params.Id = 0.005;

params.m = params.mb + 4*params.mw;
params.I = params.Iz + 4*params.mw*(params.a^2 + params.b^2);

% Wheel positions in body frame (Assumption 1)
params.xr = [ params.a, -params.a, -params.a,  params.a];
params.yr = [ params.b,  params.b, -params.b, -params.b];

% Inertia matrix M of Eq. (10)
params.M11 = diag([params.m, params.m, params.I, ...
                   params.Iw*ones(1,4), params.Id*ones(1,4)]);

%% Controller parameters (Table 2)
params.kx = 4;  params.ky = 4;  params.kth = 3;
params.kdelta = 5*ones(4,1);
params.lambda = 5*eye(8);
params.K      = 10*eye(8);
params.eps    = 0.05;

%% Actuator limits (Table 1)
params.tw_max = 5;   params.td_max = 1;

%% Solver / derivative filter
dt   = 1e-3;          % fixed step (use ode4, Fixed-step = dt)
Tf_d = 0.01;          % time constant of filtered derivative s/(Tf_d*s+1) for nu_c_dot

%% ================= SELECT THE SIMULATION =================
%   'straight_a' 'straight_b' 'straight_c' 'straight_d'   -> Fig. 4/5, 10 s
%   'circle'   -> Fig. 6 (and Fig. 8 with the PI controller), 15 s
%   'circle_pi'-> Fig. 8 (circle with the PI dynamic controller), 15 s
%   'rose'     -> Fig. 7, 15 s
% (run_all_cases.m sets sim_case before calling this file)
if ~exist('sim_case', 'var') || isempty(sim_case)
    sim_case = 'straight_b';
end
% ==========================================================

q0  = zeros(11,1);
nu0 = zeros(8,1);
params.Dvec   = zeros(8,1);
params.use_PI = false;          % false = SMC (Eq. 39), true = PI (Sec. 4.3)

switch lower(sim_case)
    case 'straight_a', path_type = 'straight'; T_sim = 10; q0(1:3) = [ 0;  0; 0];
    case 'straight_b', path_type = 'straight'; T_sim = 10; q0(1:3) = [-1;  0; pi];
    case 'straight_c', path_type = 'straight'; T_sim = 10; q0(1:3) = [-1; -1; -pi/2];
    case 'straight_d', path_type = 'straight'; T_sim = 10; q0(1:3) = [ 1;  2; 0];
    case 'circle'
        path_type = 'circle'; T_sim = 15;
        q0(1:3) = [2; 2; 0];                     % paper: (2, 2, 0)  (was -pi/4)
        params.Dvec = [1 1 1 1 1 1 1 1]';
    case 'circle_pi'
        path_type = 'circle'; T_sim = 15;
        q0(1:3) = [2; 2; 0];
        params.Dvec = [1 1 1 1 1 1 1 1]';
        params.use_PI = true;
    case 'rose'
        path_type = 'rose';   T_sim = 15;
        q0(1:3) = [2; 1; pi/2];                  % paper: (2, 1, 90 deg)
        params.Dvec = [1 2 2 1 1 2 2 1]';
end
p = params;

%% Reference trajectory (pre-computed, From Workspace blocks)
t_vec = (0:dt:T_sim)';
N = numel(t_vec);  t = t_vec;

switch path_type
    case 'straight'                                   % Section 4.1
        Xd = t;            Yd = t;
        Xd_dot = ones(N,1);  Yd_dot = ones(N,1);
        Xd_ddot = zeros(N,1); Yd_ddot = zeros(N,1);
        thd_ddot = zeros(N,1);
    case 'circle'                                     % Section 4.2 Case I
        Xd = 3*cos(0.5*t);        Yd = 3*sin(0.5*t);
        Xd_dot = -1.5*sin(0.5*t); Yd_dot = 1.5*cos(0.5*t);
        Xd_ddot = -0.75*cos(0.5*t); Yd_ddot = -0.75*sin(0.5*t);
        thd_ddot = zeros(N,1);
    case 'rose'                                       % Section 4.2 Case II
        Xd = 2*sin(1.2*t) + 2*cos(0.6*t);
        Yd = 2*sin(0.6*t) + 2*cos(1.2*t);
        Xd_dot  =  2.4*cos(1.2*t) - 1.2*sin(0.6*t);
        Yd_dot  =  1.2*cos(0.6*t) - 2.4*sin(1.2*t);
        Xd_ddot = -2.88*sin(1.2*t) - 0.72*cos(0.6*t);
        Yd_ddot = -0.72*sin(0.6*t) - 2.88*cos(1.2*t);
        Xd_3 = -3.456*cos(1.2*t) + 0.432*sin(0.6*t);
        Yd_3 = -0.432*cos(0.6*t) + 3.456*sin(1.2*t);
        v2  = Xd_dot.^2 + Yd_dot.^2;
        num = Xd_dot.*Yd_ddot - Yd_dot.*Xd_ddot;
        thd_ddot = ((Xd_dot.*Yd_3 - Yd_dot.*Xd_3).*v2 ...
                    - num.*2.*(Xd_dot.*Xd_ddot + Yd_dot.*Yd_ddot)) ./ v2.^2;
end

% theta_d = atan2(Yd_dot, Xd_dot), UNWRAPPED so the From Workspace
% interpolation never sees a +pi -> -pi jump (R_theta wraps theta_e anyway)
thd     = unwrap(atan2(Yd_dot, Xd_dot));
thd_dot = (Xd_dot.*Yd_ddot - Yd_dot.*Xd_ddot) ./ (Xd_dot.^2 + Yd_dot.^2);

mk = @(M) timeseries(permute(M', [1 3 2]), t_vec);   % 3x1xN
qd_ts      = mk([Xd,      Yd,      thd     ]);
qd_dot_ts  = mk([Xd_dot,  Yd_dot,  thd_dot ]);
qd_ddot_ts = mk([Xd_ddot, Yd_ddot, thd_ddot]);

%% Initial errors at t = 0 (for verification against the simulation logs)
%   qd0      : desired pose at t = 0
%   q_tilde0 : world-frame error  q_tilde = qd - q          (paper Fig. 4 style)
%   qe0      : robot-frame error  qe = R(theta)*q_tilde     (Eq. 14, used by the controller)
qd0 = [Xd(1); Yd(1); thd(1)];

q_tilde0    = qd0 - q0(1:3);
q_tilde0(3) = mod(q_tilde0(3) + pi, 2*pi) - pi;      % theta error in [-pi, pi]

th0 = q0(3);
R0  = [ cos(th0), sin(th0), 0;
       -sin(th0), cos(th0), 0;
        0,        0,        1];
qe0 = R0 * q_tilde0;

fprintf('\n===== Case %s  (T_sim = %g s) =====\n', sim_case, T_sim);
fprintf('q0       = [%7.3f %7.3f %7.3f]   (theta = %6.1f deg)\n', q0(1:3),  rad2deg(q0(3)));
fprintf('qd(0)    = [%7.3f %7.3f %7.3f]   (theta = %6.1f deg)\n', qd0,      rad2deg(qd0(3)));
fprintf('q_tilde0 = [%7.3f %7.3f %7.3f]   world frame, qd - q\n', q_tilde0);
fprintf('qe0      = [%7.3f %7.3f %7.3f]   robot frame, R(theta)*q_tilde (Eq. 14)\n', qe0);
fprintf('Simulation logs: out.qtilde_log (q_tilde), out.qd_log (qd), out.qe_log (qe)\n\n');

%% Make sure the model logs q_tilde and qd
%   Adds (only if missing) to Lee_4WIS4WID.slx:
%     - third output q_tilde on the Kinematic Controller -> To Workspace "qtilde_log"
%     - qd From Workspace output                          -> To Workspace "qd_log"
%   Safe to run every time: it does nothing when the blocks already exist.
model_name = 'Lee_4WIS4WID';
if exist([model_name '.slx'], 'file')
    ensureLogging(model_name);
end

%% ================= local functions =================
function ensureLogging(model)
    load_system(model);
    if ~strcmp(get_param(model, 'SimulationStatus'), 'stopped')
        return                      % never edit the model while it is running
    end
    changed = false;
    kin = [model '/Kinematic Controller'];

    % ---- 1. q_tilde output on the Kinematic Controller
    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', kin);
    if isempty(ch.find('-isa', 'Stateflow.Data', 'Name', 'q_tilde'))
        ch.Script = strjoin({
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
            }.', newline);
        ch.find('-isa', 'Stateflow.Data', 'Name', 'p').Scope = 'Parameter';
        ch.find('-isa', 'Stateflow.Data', 'Name', 'q_tilde').Props.Array.Size = '[3 1]';
        changed = true;
    end

    % ---- 2. To Workspace for q_tilde
    if isempty(find_system(model, 'SearchDepth', 1, 'Name', 'qtilde_log'))
        add_block('simulink/Sinks/To Workspace', [model '/qtilde_log'], ...
            'VariableName', 'qtilde_log', 'SaveFormat', 'Timeseries', ...
            'Position', [500 140 580 170]);
        h = add_line(model, 'Kinematic Controller/3', 'qtilde_log/1', 'autorouting', 'on');
        set_param(h, 'Name', 'q_tilde');
        changed = true;
    end

    % ---- 3. To Workspace for qd
    if isempty(find_system(model, 'SearchDepth', 1, 'Name', 'qd_log'))
        add_block('simulink/Sinks/To Workspace', [model '/qd_log'], ...
            'VariableName', 'qd_log', 'SaveFormat', 'Timeseries', ...
            'Position', [170 0 250 30]);
        add_line(model, 'qd/1', 'qd_log/1', 'autorouting', 'on');
        changed = true;
    end

    if changed
        save_system(model);
        fprintf('Logging blocks added to %s.slx: out.qtilde_log, out.qd_log\n', model);
    end
end