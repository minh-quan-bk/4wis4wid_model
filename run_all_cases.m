%% run_all_cases.m – run every simulation of Lee & Li 2014 and plot Figs. 4-8
% Requirements in the model (see the guide):
%   * Configuration: Stop time = T_sim, Fixed-step ode4, step = dt
%   * To Workspace blocks (Save format = Timeseries):
%       qe_log  <- output of R_theta (3x1)
%       q_log   <- plant output q (11x1)
%       tau_log <- dynamic controller output tau (8x1)
clear; clc; close all
model = 'Lee_4WIS4WID';          % <-- change to your .slx file name (no extension)
load_system(model);

run_paper = true;                % Figs. 4-8 of the paper
run_extra = true;                % square, zig-zag, warehouse, racing (pathTrajectory.m)

paper_cases = {'straight_a','straight_b','straight_c','straight_d', ...
               'circle','rose','circle_pi'};
extra_cases = {'square','zigzag','warehouse','warehouse_crab','racing'};
cases = {};
if run_paper, cases = [cases, paper_cases]; end
if run_extra, cases = [cases, extra_cases]; end
R = struct();
for k = 1:numel(cases)
    sim_case = cases{k};
    init_4WIS4WID;                       % uses sim_case set above
    out = sim(model);
    R.(sim_case) = collect(out, Xd, Yd, scene_obstacles);
    fprintf('  done: final |qe| = [%.4f %.4f %.4f]\n', abs(R.(sim_case).qe(end,:)));
end
save('results_4WIS4WID.mat', 'R');

if run_extra, plot_extra(R, extra_cases); end
if ~run_paper, return; end

%% Fig. 4 – straight line, four initial positions
st = {'straight_a','straight_b','straight_c','straight_d'};
lbl = {'a(0,0,0)','b(-1,0,180)','c(-1,-1,-90)','d(1,2,0)'};
figure('Name','Fig. 4');
subplot(2,2,1); hold on; grid on; axis equal
plot(R.straight_a.xd, R.straight_a.yd, 'k--');
for k = 1:4, plot(R.(st{k}).q(:,1), R.(st{k}).q(:,2)); end
xlabel('X(m)'); ylabel('Y(m)'); legend(['desired path', lbl], 'Location','best');
ttl = {'x_e (m)','y_e (m)','\theta_e (rad)'};
for j = 1:3
    subplot(2,2,j+1); hold on; grid on
    for k = 1:4, plot(R.(st{k}).t, R.(st{k}).qe(:,j)); end
    xlabel('Time(s)'); ylabel(ttl{j}); legend(lbl);
end

%% Fig. 5 – steering angle and rolling torque, initial position d
figure('Name','Fig. 5');
subplot(1,2,1); plot(R.straight_d.t, R.straight_d.q(:,8:11)); grid on
xlabel('Time(s)'); ylabel('Angles(rad)'); legend('Wheel 1','Wheel 2','Wheel 3','Wheel 4');
subplot(1,2,2); plot(R.straight_d.tt, R.straight_d.tau(:,1:4)); grid on
xlabel('Time(s)'); ylabel('Torque(Nm)'); ylim([-5.5 5.5]);

%% Figs. 6, 7, 8
plot_case(R.circle,    'Fig. 6 – circle, SMC');
plot_case(R.rose,      'Fig. 7 – rose, SMC');
plot_case(R.circle_pi, 'Fig. 8 – circle, PI');

%% ---------------- local functions ----------------
function S = collect(out, Xd, Yd, obstacles)
    [S.t,  S.qe]  = tsdata(out.qe_log);
    [~,    S.q]   = tsdata(out.q_log);
    [S.tt, S.tau] = tsdata(out.tau_log);
    S.xd = Xd;  S.yd = Yd;
    S.obs = obstacles;
end

function plot_extra(R, names)
    % one detailed figure per scenario + an overview with RMS errors
    for k = 1:numel(names)
        plot_case(R.(names{k}), ['Scenario – ' strrep(names{k}, '_', ' ')]);
    end
    figure('Name', 'Extra scenarios – overview');
    n = numel(names);
    fprintf('\n%-16s %10s %10s %10s %12s\n', 'scenario', 'RMS x_e', 'RMS y_e', ...
            'RMS th_e', 'max |pos e|');
    for k = 1:n
        S = R.(names{k});
        subplot(2, ceil(n/2), k); hold on; grid on; axis equal
        draw_obstacles(S.obs);
        plot(S.xd, S.yd, 'b', S.q(:,1), S.q(:,2), 'g');
        title(strrep(names{k}, '_', ' ')); xlabel('X(m)'); ylabel('Y(m)');
        % statistics after the initial transient (t > 3 s)
        i  = S.t > 3;
        e  = S.qe(i, :);
        fprintf('%-16s %10.4f %10.4f %10.4f %12.4f\n', names{k}, ...
            sqrt(mean(e.^2)), max(hypot(e(:,1), e(:,2))));
    end
    legend('desired path', 'real path', 'Location', 'best');
end

function draw_obstacles(obs)
    for j = 1:size(obs, 1)
        rectangle('Position', obs(j,:), 'FaceColor', [0.85 0.85 0.85], ...
                  'EdgeColor', [0.5 0.5 0.5]);
    end
end

function [t, X] = tsdata(ts)
    % returns N x k regardless of how Simulink stored the vector signal
    t = ts.Time;
    X = squeeze(ts.Data);
    if size(X,1) ~= numel(t), X = X.'; end
end

function plot_case(S, name)
    figure('Name', name);
    subplot(3,2,1); hold on
    if isfield(S, 'obs'), draw_obstacles(S.obs); end
    plot(S.xd, S.yd, 'b', S.q(:,1), S.q(:,2), 'g'); axis equal; grid on
    xlabel('X(m)'); ylabel('Y(m)'); legend('desired path','real path');
    subplot(3,2,3); plot(S.t, S.qe(:,1)); grid on; xlabel('Time(s)'); ylabel('x_e (m)');
    subplot(3,2,5); plot(S.t, S.qe(:,2)); grid on; xlabel('Time(s)'); ylabel('y_e (m)');
    subplot(3,2,2); plot(S.t, S.qe(:,3)); grid on; xlabel('Time(s)'); ylabel('\theta_e (rad)');
    subplot(3,2,4); plot(S.t, S.q(:,8:11)); grid on; xlabel('Time(s)'); ylabel('Angles(rad)');
    legend('Wheel 1','Wheel 2','Wheel 3','Wheel 4');
    subplot(3,2,6); plot(S.tt, S.tau(:,1:4)); grid on; xlabel('Time(s)'); ylabel('Torque(Nm)');
    ylim([-5.5 5.5]);
end
