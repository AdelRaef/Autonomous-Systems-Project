%% ROS2_CHECK  Run in MATLAB BEFORE opening the Option 2 Simulink model.
% Confirms MATLAB can see the Gazebo robot's topics over ROS 2.
% Gazebo + your robot must already be running on Ubuntu.

setenv('ROS_DOMAIN_ID', '0');      % must equal ROS_DOMAIN_ID in the Ubuntu terminal
% Optional, only if discovery fails between two machines:
% setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp');

[p, c] = amr_params;               % same params as Option 1
c.us_max   = 2.0;                  % Gazebo ToF ray fan max range (amr_cad.urdf.xacro)
x_lidar_to_front = 0.0;            % tof_link sits on the front face (x = 0.325 m)

disp('--- topics visible from MATLAB ---')
ros2 topic list

node = ros2node('/matlab_check');
odomSub = ros2subscriber(node, '/odom', 'nav_msgs/Odometry');
scanSub = ros2subscriber(node, '/scan', 'sensor_msgs/LaserScan');
odom = receive(odomSub, 5);        % waits up to 5 s
scan = receive(scanSub, 5);
fprintf('odom x = %.3f  y = %.3f\n', odom.pose.pose.position.x, odom.pose.pose.position.y);
fprintf('scan: %d beams, angle_min = %.2f rad\n', numel(scan.ranges), scan.angle_min);
clear odomSub scanSub node
% If both print, open the Option 2 model and press Run.
