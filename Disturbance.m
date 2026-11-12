function D = Disturbance(t, p)
%DISTURBANCE  d(t) of Section 4.2:  D(t) = 5*sin(10t) * p.Dvec
%   p.Dvec = zeros(8,1) for the straight line (no disturbance in Sec. 4.1)
    D = 5*sin(10*t) * p.Dvec(:);
end
