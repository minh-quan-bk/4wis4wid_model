function tau = DynamicControllerPI(e, e_int, p)
%DYNAMICCONTROLLERPI  Comparison controller of Section 4.3 (Fig. 8):
%   tau = Kp*e + Ki*int(e),  Kp = diag(5,5,5,5,2,2,2,2), Ki = 0.5*I
    Kp = diag([5 5 5 5 2 2 2 2]);
    Ki = 0.5*eye(8);
    tau = Kp*e + Ki*e_int;
    tau(1:4) = min(max(tau(1:4), -p.tw_max), p.tw_max);
    tau(5:8) = min(max(tau(5:8), -p.td_max), p.td_max);
end
