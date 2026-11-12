function [J, Jdot, A, B, Mbar, Nbar] = robotModel(q, nu, p)
%ROBOTMODEL  Shared kinematic/dynamic matrices of the 4WIS4WID robot
%   (Lee & Li 2014, Eqs. 6, 10, 11, 12). Used by BOTH the plant and the
%   SMC controller so the two are guaranteed to be consistent.
%
%   J    : 11x8 kinematic Jacobian, q_dot = J*nu            (Eq. 6)
%   Jdot : analytic time derivative of J (no finite difference)
%   A    = Mbar \ Vbar,  B = Mbar \ Nbar                     (Eq. 12)
%
%   Note: Nbar is computed numerically as J'*N. The closed-form Nbar_ij
%   printed in the paper contains typos, do not copy them.

    theta = q(3);
    delta = q(8:11);
    xr = p.xr(:);  yr = p.yr(:);
    rho2 = xr.^2 + yr.^2;

    c = cos(delta + theta);
    s = sin(delta + theta);
    W = (-yr.*cos(delta) + xr.*sin(delta)) ./ (4*rho2);      % Eq. (4)
    T = ( xr.*sin(delta) - yr.*cos(delta)) / p.r;            % Eq. (10)

    J = zeros(11, 8);
    J(1, 1:4)    = c' / 4;
    J(2, 1:4)    = s' / 4;
    J(3, 1:4)    = W';
    J(4:7, 1:4)  = eye(4) / p.r;
    J(8:11, 5:8) = eye(4);

    N = zeros(11, 8);
    N(1, 1:4)    = c' / p.r;
    N(2, 1:4)    = s' / p.r;
    N(3, 1:4)    = T';
    N(4:7, 1:4)  = eye(4);
    N(8:11, 5:8) = eye(4);

    % Analytic J_dot: d/dt cos(delta_i+theta) = -s_i*(delta_dot_i + theta_dot)
    theta_dot = J(3, :) * nu;
    ddot  = nu(5:8);
    Wdot  = (yr.*sin(delta) + xr.*cos(delta)) .* ddot ./ (4*rho2);
    Jdot = zeros(11, 8);
    Jdot(1, 1:4) = (-s .* (ddot + theta_dot))' / 4;
    Jdot(2, 1:4) = ( c .* (ddot + theta_dot))' / 4;
    Jdot(3, 1:4) = Wdot';

    Mbar = J' * p.M11 * J;          % Eq. (11)
    Vbar = J' * p.M11 * Jdot;
    Nbar = J' * N;

    A = Mbar \ Vbar;
    B = Mbar \ Nbar;
end
