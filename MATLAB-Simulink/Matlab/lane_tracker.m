function [cmd, cs_new, done, info] = lane_tracker(pose, ls, cs, c)
% LANE_TRACKER  Follow y_ref(x) from lane_ref and stop at c.x_stop.
%   pose = [X; Y; theta]  (from the plant, or from /odom in Option 2)
%   cs   = [I_err; prev_err; prev_vcmd]  memory through a Unit Delay
%   cmd  = [v_cmd; w_cmd]  -> plant input, or /cmd_vel linear.x / angular.z
%   info = [e_y; y_ref; heading_err]  for scopes
X = pose(1); Y = pose(2); th = pose(3);
dt = c.dt_ctrl;
cs_new = cs;

% ---- speed: ramp up, cruise, brake to stop at x_stop
togo  = c.x_stop - X;
v_des = min([c.v_ref, sqrt(2*c.a_dec*max(togo,0)), c.k_stop*max(togo,0)]);
v_cmd = min(v_des, cs(3) + c.a_acc*dt);
done  = double(togo < c.stop_tol);
if done > 0.5, v_cmd = 0; end
cs_new(3) = v_cmd;

% ---- lateral control
[yr, dyr, d2yr] = lane_ref(X, ls, c);
kap   = d2yr/(1 + dyr^2)^1.5;         % path curvature
e_y   = Y - yr;                         % cross-track error (+ = left of ref)
th_r  = atan(dyr);                      % path heading
e_th  = atan2(sin(th_r - th), cos(th_r - th));

if c.mode == 1                          % ---- pure pursuit
    xl = X + c.Ld;
    [yl, ~, ~] = lane_ref(xl, ls, c);
    alpha = atan2(yl - Y, xl - X) - th;
    alpha = atan2(sin(alpha), cos(alpha));
    Lact  = hypot(xl - X, yl - Y);
    w_cmd = 2*v_cmd*sin(alpha)/Lact;
else                                    % ---- cascaded lateral -> heading PID
    th_des = th_r - atan(c.k_y*e_y);
    e_h    = atan2(sin(th_des - th), cos(th_des - th));
    I      = cs(1) + e_h*dt;
    I      = min(max(I, -0.5), 0.5);    % anti-windup clamp
    D      = (e_h - cs(2))/dt;
    w_cmd  = v_cmd*kap + c.Kp*e_h + c.Ki*I + c.Kd*D;   % feedforward + PID
    cs_new(1) = I;  cs_new(2) = e_h;
    if v_cmd < 1e-3, w_cmd = 0; end
end
w_cmd = min(max(w_cmd, -c.w_max), c.w_max);

cmd  = [v_cmd; w_cmd];
info = [e_y; yr; e_th];
end
