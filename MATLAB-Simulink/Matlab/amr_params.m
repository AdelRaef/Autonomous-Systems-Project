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
% Same course as Gazebo (amr_gazebo/worlds/task2.sdf): 0.18 m cubes,
% 0.22 m tall, CENTRED at x = 4 m and x = 8 m -> near faces at 3.91 / 7.91.
c.obs       = [3.91 0;    % [x of near face, y centre] obstacle 1 (right lane)
               7.91 0.40];%                            obstacle 2 (left lane)
c.obs_size  = [0.18 0.18];   % [depth along x, width along y] of a box [m]
c.obs_h     = 0.22;          % box height [m]
c.x0        = 0.2;     % start: rear axle at x = 0.2 m (Gazebo spawn_x)

% ---- Demo modes: prove the car SENSES the boxes (Task 2 only) ----
% 0 = real course, 1 = boxes moved to x = 5.5 / 8.5,
% 2 = boxes at RANDOM positions (new every run),
% 3 = sensor switched OFF -> the car drives straight through the first box
c.demo      = 0;
c.sensor_on = 1;
switch c.demo
    case 1
        c.obs(:,1) = [5.5; 8.5];
    case 2
        rng('shuffle');                            % different every run and session
        c.obs(:,1) = [3 + 2*rand; 7 + 1.5*rand];   % box 1: 3-5 m, box 2: 7-8.5 m
    case 3
        c.sensor_on = 0;
end
if c.demo > 0 && c.task == 2
    onoff = {'OFF', 'ON'};
    fprintf('DEMO %d: boxes at x = %.2f m and %.2f m, sensor %s\n', ...
        c.demo, c.obs(1,1), c.obs(2,1), onoff{c.sensor_on + 1});
end

%% ---------------- Visualisation (Simscape Brick Solids) ----------------
% Task-2-only items (obstacles, left tape) hide themselves in Task 1.
% Use these names in the Brick Solid dialogs: Graphic > Visual Properties.
c.task2_visible = double(c.task == 2);   % 1 in Task 2, 0 in Task 1
c.obs_color     = [1 0.5 0];             % orange  [R G B], 0..1
c.obs_opacity   = c.task2_visible;       % 0 = invisible, 1 = solid
c.tape_color    = [0 0 0];               % black
c.tape2_opacity = c.task2_visible;       % third tape (y = +0.6) only in Task 2

%% ---------------- Obstacle sensor (front VL53L0X ToF, as in Gazebo) ----------------
c.us_max   = 2.0;          % max range [m]
c.us_fov   = deg2rad(25);  % full beam angle (Gazebo ray fan -12.5..+12.5 deg)
c.tof_x    = 0.325;        % sensor ahead of the rear axle [m] (tof_link)
c.tof_rate = 10;           % sensor update rate [Hz] (Gazebo update_rate)
c.tof_external = 0;        % 0 = virtual ToF (range_sensor), 1 = Gazebo /scan
c.d_thresh = 1.10;         % switch lane when range <= d_thresh [m] (switch_distance)

%% ---------------- Lane-change reference ----------------
c.Lc = 1.2;            % legacy controller only (mission_step sizes each change itself)

%% ---------------- Controller ----------------
% Gazebo mission controller settings: Simulation/ros_integration/
% driving_settings_real_car.yaml.  Used by mission_step.m.
g.cruise_speed            = 0.77;   % m/s
g.acceleration            = 0.75;   % m/s^2
g.deceleration            = 0.90;
g.correction_speed        = 0.28;
g.lane_error_slow         = 0.03;   % normalised camera error
g.lane_error_full_slow    = 0.22;
g.heading_slow            = 0.025;  % rad
g.heading_full_slow       = 0.185;
g.turn_rate_slow          = 0.08;   % rad/s
g.turn_rate_full_slow     = 0.43;
g.obstacle_slow_distance  = 1.43;   % m
g.switch_distance         = c.d_thresh;
g.obstacle_approach_speed = 0.30;
g.lane_change_speed       = 0.65;
g.recenter_speed          = 0.26;
g.close_obstacle_distance = 0.45;
g.close_obstacle_speed    = 0.06;
g.emergency_stop_distance = 0.20;
g.finish_slow_distance    = 0.30;
g.finish_speed            = 0.40;
g.finish_control_distance = 0.955;
g.finish_deceleration     = 0.75;
g.lane_change_lookahead   = 0.26;
g.lane_change_steering_gain = 4.8;
g.lane_change_yaw_limit   = 1.50;
g.motor_rpm_limit         = 220;    % per wheel
g.goal_x                  = 10.055; % rear axle stop point: rear edge clears 10 m
c.g = g;

% Legacy controller (lane_logic + lane_tracker), kept for comparison
c.mode    = 1;         % 1 = pure pursuit, 2 = cascaded lateral/heading PID
c.v_ref   = g.cruise_speed;        % cruise speed [m/s]
c.a_acc   = g.acceleration;        % accel limit [m/s^2]
c.a_dec   = g.finish_deceleration; % decel for stopping [m/s^2]
c.k_stop  = 1.5;
c.x_stop  = g.goal_x;              % stop point (same as Gazebo)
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
c.T_end   = 60;        % safety limit for sim_mission / gazebo_drive
% Simscape stop time (model StopTime = c.T_stop): robot stops at ~14 s / ~16.5 s
if c.task == 1, c.T_stop = 15; else, c.T_stop = 16.5; end
c.pose0   = [c.x0; c.y_right; 0];
c.z0      = [c.pose0; 0; 0; 0; 0];    % [X Y th v w intL intR]
% mission_step memory (fed back through Unit Delays in Simulink):
% ms = [lane_y; next_y; change_x; change_y; change_len; mode; detect; clear;
%       armed; rearm_x; switches; recenter_x]
% mode: 0 cruise, 1 lane change, 2 recenter, 3 finish, 4 finished, 5 blocked
c.ls0     = [c.y_right; c.y_right; 0; 0; 0; 0; 0; 0; 1; 0; 0; 0];
% speed/sensor memory: [prev_v_ref; prev_theta; tof_range; tof_timer; started]
c.cs0     = [0; 0; inf; 0; 0];
c.ls0_legacy = [c.y_right; c.y_right; -100; 0];
c.cs0_legacy = [0; 0; 0];
end
