function pose = odom_to_pose(px, py, qx, qy, qz, qw)
% ODOM_TO_POSE  nav_msgs/Odometry fields -> pose = [X; Y; theta].
% Wire from a Bus Selector on the /odom ROS 2 Subscribe block:
%   pose.pose.position.x, pose.pose.position.y,
%   pose.pose.orientation.x, .y, .z, .w
yaw  = atan2(2*(qw*qz + qx*qy), 1 - 2*(qy^2 + qz^2));
pose = [px; py; yaw];
end
