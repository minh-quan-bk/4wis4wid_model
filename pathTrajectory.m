function traj = pathTrajectory(spec, dt)
%PATHTRAJECTORY  Smooth, time-parametrised reference built from waypoints.
%
%   traj = pathTrajectory(spec, dt)
%
%   Used by init_4WIS4WID.m for the 'square', 'zigzag', 'warehouse',
%   'warehouse_crab' and 'racing' scenarios. Pipeline:
%
%     1. waypoints -> circular fillet of radius R at every vertex
%     2. dense path (1 cm) -> curvature kappa(s)
%     3. speed profile v(s) = min(v_max, sqrt(a_lat/|kappa|)), limited by a_lon
%        with a forward / backward pass (racing-line style)
%     4. time law s(t) from ds/dt = v(s)
%     5. Gaussian smoothing in time (std sigma). Derivatives are obtained by
%        convolving with the derivatives of the kernel, so Xd, Yd and their
%        1st..3rd derivatives are smooth AND mutually consistent. Hence
%        theta_d, theta_d_dot and theta_d_ddot (needed by the Eq. 28
%        feed-forward in KinematicControlLaw) have no jumps at corners or at
%        the line/arc curvature steps.
%
%   spec fields (defaults in brackets)
%     .waypoints      K x 2 vertices [m]
%     .closed         true -> loop, last vertex joins the first      [false]
%     .corner_radius  scalar or K-vector, fillet radius per vertex [m] [0.3]
%                     (shrunk automatically if the segments are too short)
%     .v_max          top speed [m/s]                                  [1]
%     .a_lat          max lateral acceleration v^2*|kappa| [m/s^2]     [1]
%     .a_lon          max tangential acceleration / braking [m/s^2]    [1]
%     .v_min          speed floor, keeps theta_d well defined [m/s]    [0.2]
%     .v_end          speed at start / end of an open path [m/s]       [0.3]
%     .laps           number of laps of a closed path                  [1]
%     .sigma          smoothing time constant [s]                      [0.15]
%     .heading        'tangent' -> theta_d = direction of motion, or a
%                     number -> constant theta_d [rad] (crab motion,
%                     uses the independent steering of the 4WIS robot) ['tangent']
%     .corner_stop    true -> a vertex with corner_radius = 0 is a SHARP
%                     corner: stop exactly on the vertex and turn the body
%                     there (stop-and-turn, uses the 4WIS steering)    [true]
%     .dwell          standstill time on a sharp vertex [s]            [0.8]
%     .turn_overlap   the body rotation starts this long before the stop
%                     and ends this long after it [s]                  [0.8]
%
%   Sharp corners (corner_radius = 0, corner_stop = true)
%     The path keeps the exact vertex: the speed profile brakes to v = 0 on
%     the vertex (limited by a_lon), the robot stands still for .dwell, then
%     accelerates along the next leg. With heading 'tangent' the body heading
%     does a smooth (quintic) rotation through the corner angle over
%     [arrival - turn_overlap, departure + turn_overlap]. Because the
%     rotation overlaps the braking/acceleration, v and theta_d_dot are never
%     zero together, so every wheel always has a well-defined velocity
%     direction and the steering command of Eqs. (18)-(20) never becomes
%     singular. The heading is then not tangent near the vertex (decoupled
%     heading, fine for a 4WIS robot).
%
%   traj fields (column vectors on t = (0:dt:T)')
%     t, T, X, Y, Xd, Yd, Xdd, Ydd, th, th_dot, th_ddot, v, path (dense
%     unsmoothed geometry, M x 2), lap_time, length

    spec = withDefaults(spec);

    %% 1-2. Geometry
    W = spec.waypoints;
    K = size(W, 1);
    R = spec.corner_radius(:);
    if isscalar(R), R = R*ones(K, 1); end
    ds = 0.01;
    P  = filletPath(W, R, spec.closed);
    [P, L] = resample(P, ds, spec.closed);
    M = size(P, 1);
    kappa = curvature(P, ds, spec.closed);

    % Sharp (stop-and-turn) vertices: snap the nearest dense sample onto the
    % vertex and ignore the curvature spike there (the robot stops anyway).
    stopIdx = [];
    if spec.corner_stop
        for i = 1:K
            if (~spec.closed && (i == 1 || i == K)) || R(i) > 0, continue, end
            Wp = W(mod(i-2, K)+1, :);   Wn = W(mod(i, K)+1, :);
            d1 = W(i,:) - Wp;           d2 = Wn - W(i,:);
            phi = atan2(d1(1)*d2(2) - d1(2)*d2(1), dot(d1, d2));
            if abs(phi) < deg2rad(1), continue, end
            [~, j] = min(sum((P - W(i,:)).^2, 2));
            P(j, :) = W(i, :);
            stopIdx(end+1) = j; %#ok<AGROW>
        end
        stopIdx = sort(stopIdx(:));
        for j = stopIdx'
            nb = j + (-5:5);
            if spec.closed, nb = mod(nb-1, M) + 1; else, nb = nb(nb >= 1 & nb <= M); end
            kappa(nb) = 0;
        end
        if ~isempty(stopIdx) && isnumeric(spec.heading)
            warning('pathTrajectory:crabStop', ['Sharp corner with a constant ' ...
                'heading: the wheels must re-steer at standstill with zero yaw ' ...
                'rate (singular steering command). Use heading ''tangent''.']);
        end
    end

    %% 3. Speed profile
    vlim = min(spec.v_max, sqrt(spec.a_lat ./ max(abs(kappa), 1e-9)));
    vlim = max(vlim, spec.v_min);
    vlim(stopIdx) = 0;                        % full stop on sharp vertices
    if spec.closed
        % three copies -> periodic steady-state profile in the middle copy
        v3 = accelLimit(repmat(vlim, 3, 1), spec.a_lon, ds);
        v  = v3(M+1:2*M);
    else
        vlim(1)   = min(vlim(1),   spec.v_end);
        vlim(end) = min(vlim(end), spec.v_end);
        v = accelLimit(vlim, spec.a_lon, ds);
    end

    %% 4. Time law along one lap / the whole open path
    s = (0:M-1)'*ds;
    if spec.closed
        % include the closing segment back to the first point
        s_l = [s; L];   v_l = [v; v(1)];  P_l = [P; P(1, :)];
    else
        s_l = s;  v_l = v;  P_l = P;
    end
    tk = [0; cumsum(2*diff(s_l) ./ (v_l(1:end-1) + v_l(2:end)))];

    % Dwell on sharp vertices: duplicate the vertex sample, the copy is
    % reached spec.dwell later. (A closed path whose first waypoint is a
    % sharp vertex dwells at the end of the lap, on the closing sample.)
    ins = stopIdx;
    if spec.closed, ins(ins == 1) = numel(tk); end
    ins = sort(ins);
    if spec.dwell <= 0                        % no standstill: arrival = departure
        t_arr = tk(ins);  t_dep = t_arr;  ins = [];
    end
    n0  = numel(tk);
    rep = ones(n0, 1);  rep(ins) = 2;
    o   = repelem((1:n0)', rep);              % original index of each entry
    dup = [false; diff(o) == 0];              % second copy = departure
    add = zeros(n0, 1);  add(ins) = spec.dwell;
    cadd = cumsum(add);
    tk  = tk(o) + cadd(o) - add(o) .* ~dup;
    P_l = P_l(o, :);   v_l = v_l(o);
    if spec.dwell > 0
        t_dep = tk(dup);                      % departure times
        t_arr = tk([dup(2:end); false]);      % arrival times
    end
    Tl = tk(end);

    if spec.closed
        T = spec.laps * Tl;
    else
        T = Tl;
    end
    T = round(T/dt)*dt;
    t = (0:dt:T)';
    N = numel(t);

    %% 5. Gaussian smoothing in time
    nk  = max(1, round(4*spec.sigma/dt));
    tau = (-nk:nk)'*dt;
    sg  = spec.sigma;
    g   = exp(-tau.^2/(2*sg^2));  g = g/sum(g);       % sum(g) = 1 (includes dt)
    % Derivative kernels with moments fixed on the TRUNCATED grid, so they are
    % exact on polynomials (sum g2 = 0, sum tau^2 g2 = 2, ...). Otherwise the
    % absolute position (~10 m) leaks into Xdd / X3 through the truncation.
    m2 = sum(tau.^2.*g);  m4 = sum(tau.^4.*g);  m6 = sum(tau.^6.*g);
    g1 = tau.*g / (-m2);                              % sum tau*g1   = -1
    a2 = 2/(m4 - m2^2);
    g2 = a2*(tau.^2 - m2).*g;                         % sum g2 = 0, sum tau^2*g2 = 2
    c3 = -6/(m6 - m4^2/m2);
    g3 = c3*(tau.^3 - (m4/m2)*tau).*g;                % sum tau*g3 = 0, sum tau^3*g3 = -6

    tt   = (-nk:N-1+nk)'*dt;                          % padded raw time grid
    Praw = positionAt(tt, tk, P_l, Tl, spec.closed, v_l);

    cv = @(x, k) conv(x, k, 'valid');
    X   = cv(Praw(:,1), g);   Y   = cv(Praw(:,2), g);
    Xd  = cv(Praw(:,1), g1);  Yd  = cv(Praw(:,2), g1);
    Xdd = cv(Praw(:,1), g2);  Ydd = cv(Praw(:,2), g2);
    X3  = cv(Praw(:,1), g3);  Y3  = cv(Praw(:,2), g3);

    %% Heading reference
    v2 = Xd.^2 + Yd.^2;
    if (ischar(spec.heading) || isstring(spec.heading)) && ~isempty(t_dep)
        % Tangent heading with stop-and-turn corners: build the raw heading
        % on the padded time grid, then smooth it with the same kernels.
        hraw = stopTurnHeading(tt, tk, P_l, Tl, spec, t_arr, t_dep);
        th      = cv(hraw, g);
        th_dot  = cv(hraw, g1);
        th_ddot = cv(hraw, g2);
    elseif ischar(spec.heading) || isstring(spec.heading)
        th  = unwrap(atan2(Yd, Xd));
        num = Xd.*Ydd - Yd.*Xdd;
        th_dot  = num ./ v2;
        th_ddot = ((Xd.*Y3 - Yd.*X3).*v2 - num.*2.*(Xd.*Xdd + Yd.*Ydd)) ./ v2.^2;
    else
        th      = spec.heading*ones(N, 1);
        th_dot  = zeros(N, 1);
        th_ddot = zeros(N, 1);
    end

    traj = struct('t', t, 'T', T, 'X', X, 'Y', Y, 'Xd', Xd, 'Yd', Yd, ...
        'Xdd', Xdd, 'Ydd', Ydd, 'th', th, 'th_dot', th_dot, ...
        'th_ddot', th_ddot, 'v', sqrt(v2), 'path', P_l, ...
        'lap_time', Tl, 'length', s_l(end));
end

%% ======================= local functions =======================
function spec = withDefaults(spec)
    d = struct('closed', false, 'corner_radius', 0.3, 'v_max', 1, ...
        'a_lat', 1, 'a_lon', 1, 'v_min', 0.2, 'v_end', 0.3, 'laps', 1, ...
        'sigma', 0.15, 'heading', 'tangent', 'corner_stop', true, ...
        'dwell', 0.8, 'turn_overlap', 0.8);
    f = fieldnames(d);
    for k = 1:numel(f)
        if ~isfield(spec, f{k}) || isempty(spec.(f{k}))
            spec.(f{k}) = d.(f{k});
        end
    end
end

function h = stopTurnHeading(tq, tk, P, Tl, spec, t_arr, t_dep)
% Raw heading: direction of the path segment being travelled (unwrapped),
% replaced by a quintic rotation around every sharp vertex.
    if spec.closed
        Pe = [P; P(2, :)];
    else
        Pe = [P; 2*P(end, :) - P(end-1, :)];
    end
    d  = diff(Pe);
    a  = atan2(d(:,2), d(:,1));
    a(sqrt(sum(d.^2, 2)) < 1e-9) = NaN;       % dwell (zero-length) segments
    a  = fillmissing(a, 'previous');
    a  = unwrap(a);                           % heading leaving sample k
    if spec.closed
        Th = a(end) - a(1);                   % total turning of one lap
        hf = @(t) interp1(tk, a, t - floor(t/Tl)*Tl, 'linear') + floor(t/Tl)*Th;
        laps = -1:ceil(tq(end)/Tl);
    else
        hf = @(t) interp1(tk, a, min(max(t, 0), Tl), 'linear');
        laps = 0;
    end
    h = hf(tq);
    for m = laps
        for k = 1:numel(t_dep)
            t1 = t_arr(k) + m*Tl - spec.turn_overlap;
            t2 = t_dep(k) + m*Tl + spec.turn_overlap;
            in = tq >= t1 & tq <= t2;
            if ~any(in), continue, end
            h1 = hf(t1);  h2 = hf(t2);
            u  = (tq(in) - t1) / (t2 - t1);
            h(in) = h1 + (h2 - h1) * (10*u.^3 - 15*u.^4 + 6*u.^5);
        end
    end
end

function P = filletPath(W, R, closed)
% Replace every vertex by a circular arc of radius R(i) tangent to both
% adjacent segments. End vertices of an open path are kept as they are.
    K = size(W, 1);
    pts = cell(K, 1);
    for i = 1:K
        if ~closed && (i == 1 || i == K)
            pts{i} = W(i, :);
            continue
        end
        Wp = W(mod(i-2, K)+1, :);   Wn = W(mod(i, K)+1, :);
        L1 = norm(W(i,:) - Wp);     L2 = norm(Wn - W(i,:));
        d1 = (W(i,:) - Wp)/L1;      d2 = (Wn - W(i,:))/L2;
        phi = atan2(d1(1)*d2(2) - d1(2)*d2(1), dot(d1, d2));   % signed turn
        if abs(phi) < 1e-6 || R(i) <= 0
            pts{i} = W(i, :);
            continue
        end
        tdist = R(i)*tan(abs(phi)/2);
        tmax  = 0.5*min(L1, L2);
        if tdist > tmax                         % segments too short: shrink R
            tdist = tmax;
        end
        Ri = tdist/tan(abs(phi)/2);
        E  = W(i,:) - d1*tdist;                 % arc entry point
        C  = E + sign(phi)*Ri*[-d1(2), d1(1)];  % centre, on the inside
        a0 = atan2(E(2)-C(2), E(1)-C(1));
        n  = max(3, ceil(Ri*abs(phi)/0.005));
        a  = a0 + linspace(0, phi, n)';
        pts{i} = C + Ri*[cos(a), sin(a)];
    end
    P = vertcat(pts{:});
end

function [Q, L] = resample(P, ds, closed)
% Uniform arc-length resampling (spacing ds). For a closed path the last
% sample stops one step before returning to the first one.
    if closed, P = [P; P(1,:)]; end
    seg  = sqrt(sum(diff(P).^2, 2));
    keep = [true; seg > 1e-9];
    P = P(keep, :);
    s = [0; cumsum(sqrt(sum(diff(P).^2, 2)))];
    L = s(end);
    if closed
        M  = round(L/ds);
        sq = (0:M-1)'*(L/M);
    else
        M  = round(L/ds) + 1;
        sq = linspace(0, L, M)';
    end
    Q = interp1(s, P, sq, 'linear');
end

function kappa = curvature(P, ds, closed)
% Signed curvature from the turning of the dense polyline, lightly averaged
% over +-5 cm to remove resampling noise.
    if closed
        Pe = [P(end,:); P; P(1,:)];
    else
        Pe = [2*P(1,:) - P(2,:); P; 2*P(end,:) - P(end-1,:)];
    end
    h = unwrap(atan2(diff(Pe(:,2)), diff(Pe(:,1))));
    kappa = diff(h)/ds;
    w = 11;
    if closed
        kappa = cconvAvg(kappa, w);
    else
        kappa = movmean(kappa, w);
    end
end

function y = cconvAvg(x, w)
    h = floor(w/2);
    xe = [x(end-h+1:end); x; x(1:h)];
    y = movmean(xe, w);
    y = y(h+1:end-h);
end

function v = accelLimit(vlim, a, ds)
% Forward (acceleration) and backward (braking) passes.
    v = vlim;
    for k = 2:numel(v)
        v(k) = min(v(k), sqrt(v(k-1)^2 + 2*a*ds));
    end
    for k = numel(v)-1:-1:1
        v(k) = min(v(k), sqrt(v(k+1)^2 + 2*a*ds));
    end
end

function Pt = positionAt(tq, tk, P, Tl, closed, v)
% Position on the path at times tq. Closed: periodic in Tl.
% Open: straight-line extrapolation along the end tangents outside [0, Tl].
    if closed
        tm = mod(tq, Tl);
        Pt = interp1(tk, P, tm, 'linear');
    else
        Pt = interp1(tk, P, min(max(tq, 0), Tl), 'linear');
        d0 = P(2,:) - P(1,:);           d0 = d0/norm(d0);
        d1 = P(end,:) - P(end-1,:);     d1 = d1/norm(d1);
        b = tq < 0;   Pt(b,:) = P(1,:)   + (tq(b)*v(1))       * d0;
        a = tq > Tl;  Pt(a,:) = P(end,:) + ((tq(a)-Tl)*v(end)) * d1;
    end
end
