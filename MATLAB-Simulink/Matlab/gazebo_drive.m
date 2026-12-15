function R = gazebo_drive(task)
% GAZEBO_DRIVE  Drive the Gazebo AMR with the MATLAB controller over ROS 2.
%
%   R = gazebo_drive(1)   % Task 1: lane following
%   R = gazebo_drive(2)   % Task 2: obstacle avoidance with lane switching
%
% Uses mission_step, the same controller as the Simscape model (a port of
% the team's Python mission_controller.py with driving_settings_real_car.yaml):
%   /odom (nav_msgs/Odometry)       -> pose [X; Y; theta] (odom_to_pose)
%   /scan (sensor_msgs/LaserScan)   -> front distance d   (scan_front)
%   [v; w] from mission_step        -> /cmd_vel (geometry_msgs/Twist)
%
% Before running (on Ubuntu / WSL):
%   ros2 launch amr_gazebo simulation.launch.py task:=<1|2> model:=cad
%   then press Play in Gazebo.
% Do NOT run mission_controller.py / mission_panel.py at the same time:
% only one node may publish /cmd_vel.
%
% Frames: Gazebo's DiffDrive odometry starts at (0,0) at the spawn pose.
% The launch file spawns the rear axle at x = 0.2 m on the right-lane
% centre, so the MATLAB track frame (x along track, right-lane centre y = 0)
% is X = x_odom + 0.2, Y = y_odom for both tasks.

if nargin < 1, task = 2; end
setenv('ROS_DOMAIN_ID', '0');          % must match ROS_DOMAIN_ID on Ubuntu

[p, c] = amr_params;
c.task   = task;
c.tof_external = 1;                    % range comes from Gazebo's /scan
g        = c.g;
lastScanStamp = [];
spawn_x  = c.x0;                       % simulation.launch.py spawn_x = 0.2
x_tof_to_front = 0.0;                  % tof_link is on the front face

node    = ros2node('/matlab_amr_controller');
odomSub = ros2subscriber(node, '/odom', 'nav_msgs/Odometry', ...
                         'History', 'keeplast', 'Depth', 1);
scanSub = ros2subscriber(node, '/scan', 'sensor_msgs/LaserScan', ...
                         'History', 'keeplast', 'Depth', 1);
cmdPub  = ros2publisher(node, '/cmd_vel', 'geometry_msgs/Twist');
cmd     = ros2message(cmdPub);
stopper = onCleanup(@() stop_robot(cmdPub));   % zero /cmd_vel on exit or Ctrl+C

disp('Waiting for /odom from Gazebo (is it playing?) ...')
odom  = receive(odomSub, 15);
t0    = msg_time(odom);
tprev = t0;

ms = c.ls0;  ss = c.cs0;
logd = nan(20000, 7);  k = 0;  mode = 0;
names = {'cruise','lane change','recenter','finish','finished','blocked'};
fprintf('Running Task %d ... (Ctrl+C to abort)\n', task);

while mode < 4                                   % until finished or blocked
    odom = receive(odomSub, 5);                % one control step per odom msg (50 Hz)
    t  = msg_time(odom);
    dt = t - tprev;
    if dt <= 0, continue; end
    tprev     = t;
    c.dt_ctrl = min(max(dt, 0.005), 0.1);       % actual step, in Gazebo sim time

    pos  = odom.pose.pose.position;
    q    = odom.pose.pose.orientation;
    pose = odom_to_pose(pos.x + spawn_x, pos.y, q.x, q.y, q.z, q.w);

    % Real Gazebo ToF instead of the virtual one (c.tof_external = 1):
    % mission_step uses the range held in ss(3), so write the scan there.
    scan = scanSub.LatestMessage;              % ToF updates at 10 Hz
    if ~isempty(scan)
        dr = scan_front(scan.ranges, numel(scan.ranges), scan.angle_min, ...
                        scan.angle_increment, c.us_fov, c.us_max, x_tof_to_front);
        if dr >= c.us_max, dr = inf; end
        if ~isequal(scan.header.stamp, lastScanStamp)   % a new ToF sample
            lastScanStamp = scan.header.stamp;
            ms(7) = (g.emergency_stop_distance < dr && dr <= g.switch_distance)*(ms(7) + 1);
            ms(8) = (dr > 1.5)*(ms(8) + 1);
        end
        ss(3) = dr;
    end

    [u, ms, ss, d, info] = mission_step(pose, ms, ss, p, c);
    mode = info(1);

    cmd.linear.x  = u(1);
    cmd.angular.z = u(2);
    send(cmdPub, cmd);

    k = k + 1;
    logd(k, :) = [t - t0, pose', d, info(2), mode];
    if k > 1 && mode ~= logd(k-1, 7)
        fprintf('  t = %5.2f s  x = %5.2f m  -> %s\n', t - t0, pose(1), names{mode+1});
    end
    if t - t0 > c.T_end
        warning('gazebo_drive:timeout', 'Stopped after %.0f s without finishing.', c.T_end);
        break
    end
end

logd = logd(1:k, :);
fprintf('Finished: x = %.2f m, y = %.3f m, t = %.2f s (sim time)\n', ...
        logd(end,2), logd(end,3), logd(end,1));
R = check_lane(logd(:,1), logd(:,2:4), p, c);
R.log = array2table(logd, 'VariableNames', {'t','X','Y','theta','d','lane_state','mode'});
end

function t = msg_time(msg)
t = double(msg.header.stamp.sec) + 1e-9*double(msg.header.stamp.nanosec);
end

function stop_robot(pub)
% Send an all-zero Twist; harmless if the publisher is already gone.
try
    send(pub, ros2message('geometry_msgs/Twist'));
catch
end
end
