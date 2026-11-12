function nu_c = KinematicControlLaw(qe, qd_dot, qd_ddot, q, nu, p)
%KINEMATICCONTROLLAW  Eqs. (18), (19), (20), (28) of Lee & Li 2014.
%   qe      : 3x1 tracking error in body frame (output of R_theta)
%   qd_dot  : 3x1 [Xd_dot; Yd_dot; thd_dot]
%   qd_ddot : 3x1 [Xd_ddot; Yd_ddot; thd_ddot]   (NEW input, for Eq. 28)
%   q, nu   : plant states (NEW input nu, for Eq. 28 feed-forward)
%   nu_c    : 8x1 [v_1c..v_4c; delta_dot_1..4 command]
%
%   Changes vs. your version
%   1. Eq. (28) feed-forward term delta_dot_ic is now included
%      (delta_dot_i = delta_dot_ic + k_delta*delta_ie). It is computed
%      analytically: d/dt atan2(b,a) = (a*b_dot - b*a_dot)/(a^2+b^2).
%   2. Steering limit (-pi, pi) of Table 1 is respected: of the two
%      admissible targets {alpha, alpha -/+ pi} (both in [-pi, pi]) the
%      one closest to the ACTUAL wheel angle is chosen (= Eq. 20 logic),
%      and delta_ie is a plain difference, NOT wrapped. So a wheel never
%      jumps across the +/-pi cut and delta must NOT be wrapped in the
%      plant (remove WrapStates on delta).

    theta = q(3);
    delta = q(8:11);

    % desired velocity in the body frame:  [v_xd; v_yd] = R(theta)*[Xd_dot; Yd_dot]
    v_xd =  qd_dot(1)*cos(theta) + qd_dot(2)*sin(theta);
    v_yd = -qd_dot(1)*sin(theta) + qd_dot(2)*cos(theta);
    w_d  =  qd_dot(3);

    % actual body velocities (Eq. 4)
    J = robotModel(q, nu, p);
    theta_dot = J(3, :) * nu;
    v_x = sum(nu(1:4) .* cos(delta)) / 4;
    v_y = sum(nu(1:4) .* sin(delta)) / 4;

    % time derivatives needed for the feed-forward of Eq. (28)
    v_xd_dot =  qd_ddot(1)*cos(theta) + qd_ddot(2)*sin(theta) + theta_dot*v_yd;
    v_yd_dot = -qd_ddot(1)*sin(theta) + qd_ddot(2)*cos(theta) - theta_dot*v_xd;
    xe_dot   =  theta_dot*qe(2) + v_xd - v_x;        % Eq. (15)
    ye_dot   = -theta_dot*qe(1) + v_yd - v_y;
    the_dot  =  w_d - theta_dot;

    vc = zeros(4, 1);
    delta_dot_c = zeros(4, 1);

    for i = 1:4
        xi = p.xr(i);  yi = p.yr(i);

        % a_i, b_i of Eqs. (18)-(19)  (v_id cos(delta_id) = v_xd - y_i*w_d, etc.)
        ai = v_xd - yi*w_d + p.kx*qe(1) - p.kth*yi*qe(3);
        bi = v_yd + xi*w_d + p.ky*qe(2) + p.kth*xi*qe(3);
        ai_dot = v_xd_dot - yi*qd_ddot(3) + p.kx*xe_dot - p.kth*yi*the_dot;
        bi_dot = v_yd_dot + xi*qd_ddot(3) + p.ky*ye_dot + p.kth*xi*the_dot;

        alpha = atan2(bi, ai);                  % in (-pi, pi]
        if alpha > 0
            alpha_rev = alpha - pi;             % also in [-pi, pi]
        else
            alpha_rev = alpha + pi;
        end

        % Eq. (20): forward (z1=+1) or reverse (z1=-1), whichever needs
        % less steering from the actual angle, without crossing +/-pi
        if abs(alpha - delta(i)) <= abs(alpha_rev - delta(i))
            z1 = 1;   delta_ic = alpha;
        else
            z1 = -1;  delta_ic = alpha_rev;
        end

        n2 = max(ai^2 + bi^2, 1e-6);            % guard against a=b=0
        vc(i) = z1 * sqrt(n2);                  % Eq. (18)

        delta_ic_dot = (ai*bi_dot - bi*ai_dot) / n2;
        delta_ie     = delta_ic - delta(i);     % plain difference, no wrap
        delta_dot_c(i) = delta_ic_dot + p.kdelta(i)*delta_ie;   % Eq. (28)
    end

    nu_c = [vc; delta_dot_c];
end
