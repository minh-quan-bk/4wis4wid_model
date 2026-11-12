function [nu_dot, q_dot] = PlantODE(tau, D, nu, q, p)
%PLANTODE  4WIS4WID robot dynamics, Eq. (12):  nu_dot = -A*nu + B*tau + d
%                                   kinematics, Eq. (6):  q_dot  = J*nu
%   tau : 8x1 torques [tau_w1..4; tau_d1..4] FROM THE DYNAMIC CONTROLLER
%   D   : 8x1 lumped disturbance d(t) (Section 4.2)
%   nu, q : outputs of the two Integrator blocks (states)
%
%   FIX: the old line "nu = tau;" has been removed. It replaced the real
%   velocity state by the command, which turned the plant into a pure
%   kinematic integrator and made A, B, D and the SMC meaningless.

    [J, ~, A, B] = robotModel(q, nu, p);

    % Actuator limits (Table 1) – applied here as well, so the plant can
    % never receive more torque than the motors can give.
    tau(1:4) = min(max(tau(1:4), -p.tw_max), p.tw_max);
    tau(5:8) = min(max(tau(5:8), -p.td_max), p.td_max);

    nu_dot = -A*nu + B*tau + D;
    q_dot  =  J*nu;
end
