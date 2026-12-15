function d = range_sensor(pose, c, p)
% RANGE_SENSOR  Simulated forward ultrasonic: distance from the robot's
% front face to the nearest obstacle inside the beam cone.
% Returns c.us_max when nothing is seen.  pose = [X; Y; theta]
th = pose(3);
xs = pose(1) + c.tof_x*cos(th);          % sensor at the front face
ys = pose(2) + c.tof_x*sin(th);          % (pose is the rear axle)
d  = c.us_max;
if c.task ~= 2, return, end              % Task 1 course has no obstacles
if c.sensor_on < 0.5, return, end        % demo 3: sensor switched off
for k = 1:size(c.obs, 1)
    dx = c.obs(k,1) - xs;
    dy = c.obs(k,2) - ys;
    fx =  cos(th)*dx + sin(th)*dy;      % obstacle in sensor frame
    fy = -sin(th)*dx + cos(th)*dy;
    if fx > 0 && abs(fy) < c.obs_size(2)/2 + fx*tan(c.us_fov/2)
        d = min(d, fx);
    end
end
end
