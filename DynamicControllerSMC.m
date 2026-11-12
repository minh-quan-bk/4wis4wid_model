function [tau, S] = DynamicControllerSMC(e, e_int, nu_c_dot, nu, q, p)
%DYNAMICCONTROLLERSMC  Sliding-mode dynamic controller, Eqs. (31)-(39).
%   e        : 8x1 velocity error  e = nu_c - nu                (Eq. 31)
%   e_int    : 8x1 integral of e   (Integrator block, IC = 0)
%   nu_c_dot : 8x1 derivative of nu_c (filtered derivative block)
%   nu, q    : plant states
%
%   S   = e + lambda*int(e)                                      (Eq. 32)
%   tau = B^-1 (nu_c_dot + A*nu + lambda*e + K*Sat(S, eps))      (Eq. 39)
%
%   Sat(s) = sign(s) if |s|>eps, s/eps if |s|<=eps
%   (the paper prints "|s_i| <= 0", which is a typo for eps).

    [~, ~, A, B] = robotModel(q, nu, p);

    S   = e + p.lambda*e_int;
    sat = min(max(S/p.eps, -1), 1);

    tau = B \ (nu_c_dot + A*nu + p.lambda*e + p.K*sat);

    % Torque limits, Table 1 (|tau_w| <= 5 Nm, |tau_delta| <= 1 Nm)
    tau(1:4) = min(max(tau(1:4), -p.tw_max), p.tw_max);
    tau(5:8) = min(max(tau(5:8), -p.td_max), p.td_max);
end
