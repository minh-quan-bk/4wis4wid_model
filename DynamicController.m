function [tau, S] = DynamicController(e, e_int, nu_c_dot, nu, q, p)
%DYNAMICCONTROLLER  Wrapper used inside the Simulink MATLAB Function block.
%   p.use_PI = false -> sliding-mode controller, Eq. (39)
%   p.use_PI = true  -> PI comparison controller, Section 4.3 / Fig. 8
    if p.use_PI
        tau = DynamicControllerPI(e, e_int, p);
        S   = e + p.lambda*e_int;          % only logged, not used by PI
    else
        [tau, S] = DynamicControllerSMC(e, e_int, nu_c_dot, nu, q, p);
    end
end
