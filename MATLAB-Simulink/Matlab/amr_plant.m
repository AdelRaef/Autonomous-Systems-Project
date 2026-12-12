function [dz, tau] = amr_plant(z, cmd, p)
% AMR_PLANT  Dynamic model of the skid-steer AMR + wheel-speed PI loops.
% Same model as robot_plant.m from before, with one change: the traction
% force per side uses p.n_drive (1 = rear-wheel drive, 2 = 4WD).
%   z   = [X; Y; theta; v; w; intL; intR]
%   cmd = [v_cmd; w_cmd]   (this is exactly a geometry_msgs/Twist)
%   dz  = dz/dt,  tau = [tauL; tauR] per driven wheel [N m]

th = z(3); v = z(4); w = z(5);

% inverse kinematics: (v, w) -> wheel speed references [rad/s]
wL_ref = (cmd(1) - cmd(2)*p.B/2)/p.r;
wR_ref = (cmd(1) + cmd(2)*p.B/2)/p.r;
wL = (v - w*p.B/2)/p.r;
wR = (v + w*p.B/2)/p.r;

% wheel PI with saturation and anti-windup
eL = wL_ref - wL;   eR = wR_ref - wR;
tL_raw = p.Kp_w*eL + p.Ki_w*z(6);
tR_raw = p.Kp_w*eR + p.Ki_w*z(7);
tauL = min(max(tL_raw, -p.tau_max), p.tau_max);
tauR = min(max(tR_raw, -p.tau_max), p.tau_max);
dIL = eL*(tauL == tL_raw);
dIR = eR*(tauR == tR_raw);

% rigid-body dynamics
FL = p.n_drive*tauL/p.r;
FR = p.n_drive*tauR/p.r;
Mr = p.mu_lat*p.m*p.g*(p.a/2)*tanh(w/0.05);   % skid turning resistance
v_dot = (FL + FR - p.bv*v)/p.m;
w_dot = ((FR - FL)*p.B/2 - p.bw*w - Mr)/p.Iz;

dz  = [v*cos(th); v*sin(th); w; v_dot; w_dot; dIL; dIR];
tau = [tauL; tauR];
end
