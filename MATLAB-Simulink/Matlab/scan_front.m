function d = scan_front(ranges, n, angle_min, angle_inc, fov, rmax, x_off)
% SCAN_FRONT  sensor_msgs/LaserScan -> distance from the robot FRONT FACE
% to the nearest return inside +/- fov/2 of straight ahead.
%   ranges     : the 'ranges' array (fixed max length in Simulink)
%   n          : ranges_SL_Info.CurrentLength (valid entries)
%   angle_min, angle_inc : from the message
%   fov        : full sector angle [rad]  (use c.us_fov)
%   rmax       : value returned when nothing is seen (use c.us_max)
%   x_off      : distance from the LiDAR to the front face [m]
% Output d feeds lane_logic exactly like range_sensor did in Option 1.
% For an ultrasonic published as sensor_msgs/Range you don't need this:
% take msg.range and subtract its own mounting offset instead.
d = rmax;
for i = 1:double(n)
    a = angle_min + (i-1)*angle_inc;
    a = atan2(sin(a), cos(a));
    r = double(ranges(i));
    if abs(a) <= fov/2 && isfinite(r) && r > 0.02
        d = min(d, r*cos(a) - x_off);
    end
end
d = max(d, 0);
end
