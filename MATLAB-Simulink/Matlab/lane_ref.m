function [yr, dyr, d2yr] = lane_ref(x, ls, c)
% LANE_REF  Reference lateral position y_ref(x), slope dy/dx, d2y/dx2.
% Quintic smooth step from ls(1) to ls(2) over c.Lc metres starting at ls(3):
%   xi = (x - x_start)/Lc,   s = 10 xi^3 - 15 xi^4 + 6 xi^5
% Zero slope AND zero curvature at both ends -> no yaw-rate jump.
xi  = min(max((x - ls(3))/c.Lc, 0), 1);
s   = 10*xi^3 - 15*xi^4 + 6*xi^5;
ds  = (30*xi^2 - 60*xi^3 + 30*xi^4)/c.Lc;
yr  = ls(1) + (ls(2) - ls(1))*s;
dyr = (ls(2) - ls(1))*ds;
d2yr = (ls(2) - ls(1))*(60*xi - 180*xi^2 + 120*xi^3)/c.Lc^2;
end
