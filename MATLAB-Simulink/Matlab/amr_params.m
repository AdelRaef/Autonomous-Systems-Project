function [p, c] = amr_params()
% AMR_PARAMS  Parameters for the MCT443s AMR (Task 1 lane following,
% Task 2 obstacle avoidance with lane switching).
% Extends robot_params.m from the earlier 4-wheel robot model.
% All numeric, so the structs can be passed into MATLAB Function blocks.
%
% Track frame (same as ROS REP-103): x along the track, y to the LEFT.
%   Right-lane centre y = 0, left-lane centre y = +0.40.
%   Tape centre lines: Task 1 -> y = -0.20, +0.20
%                      Task 2 -> y = -0.20, +0.20 (middle), +0.60

%% ---------------- Robot (plant) ----------------
% Values from the SolidWorks model (Chassis3 export) unless marked.
% Reference point for the pose [X Y theta] = middle of the REAR AXLE.
p.r       = 0.034;   % wheel radius [m]            (CAD: tread dia 68.1 mm)
p.B       = 0.2085;  % track width, wheel centre-to-centre [m] (CAD)
p.a       = 0.2905;  % rear axle -> caster ball [m] (CAD)
p.m       = 1.698;   % mass [kg]                    (CAD mass properties)
p.x_cg    = 0.112;   % COM ahead of rear axle [m]   (CAD)
p.Iz      = 0.0238 + p.m*p.x_cg^2;  % yaw inertia about rear axle [kg m^2]
p.g       = 9.81;
p.bv      = 0.5;     % linear viscous friction      (tune)
p.bw      = 0.05;    % rotational viscous friction  (tune)
p.mu_lat  = 0.02;    % ball caster: almost no skid resistance when turning
p.tau_max = 0.6;     % max torque per driven wheel [N m] (CHECK JGA25-371 datasheet)
p.w_max_wheel = 250*2*pi/60;   % motor no-load speed 250 rpm -> 26.2 rad/s
p.n_drive = 1;       % driven wheels per side (rear-wheel drive)
p.Kp_w    = 0.05;    % wheel-speed PI (inner loop)
p.Ki_w    = 0.8;
p.wheel_w = 0.027;   % tyre width [m]               (CAD)
p.L_body  = 0.373;   % body length [m]              (CAD base plate)
p.W_body  = 0.250;   % body width [m]               (CAD base plate)
p.x_front = 0.3205;  % rear axle -> front face [m]  (CAD)
p.x_rear  = 0.0525;  % rear axle -> rear face [m]   (CAD)

%% ---------------- Track / obstacles ----------------
c.task      = 2;       % 1 = lane following, 2 = obstacle avoidance
c.lane_w    = 0.40;    % lane width, tape centre to tape centre [m]
c.tape_w    = 0.019;   % electrical tape width [m]
c.track_len = 10;      % [m]
c.y_right   = 0;       % right-lane centre
c.y_left    = 0.40;    % left-lane centre
c.obs       = [4 0;    % [x of near face, y centre] obstacle 1 (right lane)
               8 0.40];%                            obstacle 2 (left lane)
c.obs_size  = [0.30 0.30];   % [depth along x, width along y] of a box [m]

%% ---------------- Obstacle sensor (front ultrasonic) ----------------
c.us_max   = 2.0;          % max range [m]
c.us_fov   = deg2rad(15);  % full beam angle
c.d_thresh = 1.5;          % switch lane when range < d_thresh [m]

%% ---------------- Lane-change reference ----------------
c.Lc = 1.2;            % length of one lane change along x [m] (quintic)

%% ---------------- Controller ----------------
c.mode    = 1;         % 1 = pure pursuit, 2 = cascaded lateral/heading PID
c.v_ref   = 0.4;       % cruise speed [m/s]
c.a_acc   = 0.5;       % accel limit [m/s^2]
c.a_dec   = 0.3;       % decel for stopping [m/s^2]
c.k_stop  = 1.5;
c.x_stop  = c.track_len + 0.3;   % stop point (robot fully past 10 m)
c.stop_tol= 0.01;
c.w_max   = 2.0;       % yaw-rate limit [rad/s]
c.Ld      = 0.25;      % pure pursuit lookahead [m]
c.k_y     = 2.5;       % PID mode: lateral error -> heading correction [1/m]
c.Kp      = 6.0;       % PID mode: heading PID (+ curvature feedforward)
c.Ki      = 0.2;
c.Kd      = 0.1;

%% ---------------- Simulation ----------------
c.dt      = 1e-3;      % plant step [s]
c.dt_ctrl = 0.02;      % controller step [s] (50 Hz)
c.T_end   = 60;
c.pose0   = [0; c.y_right; 0];
c.z0      = [c.pose0; 0; 0; 0; 0];    % [X Y th v w intL intR]
c.ls0     = [c.y_right; c.y_right; -100; 0];   % lane-logic memory
c.cs0     = [0; 0; 0];                         % tracker memory
end
