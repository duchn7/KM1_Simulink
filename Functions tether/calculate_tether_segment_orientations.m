function R_n_t = calculate_tether_segment_orientations(p1, p2)
% This function calculates the orientation of each tether segment
% and returns the rotation matrix. Orientation is of point p1 pointing to p2.

% Relative vector
dp = p2 - p1;
dx = dp(1);
dy = dp(2);
dz = dp(3);

% Finding elevation and azimuth angle to point to p2 relative to p1.
elevation_angle = asind(-dz/norm(dp));
azimuth_angle   = atan2d(dy,dx);

% Creating the rotation matrix
R_y = [cosd(elevation_angle) 0.0 sind(elevation_angle); ...
        0.0 1.0 0.0; ...
       -sind(elevation_angle) 0.0 cosd(elevation_angle)];

R_z = [cosd(azimuth_angle) -sind(azimuth_angle) 0.0; ...
       sind(azimuth_angle)  cosd(azimuth_angle) 0.0; ...
       0.0 0.0 1.0];

% Creating rotation matrix from tether frame to NED frame
R_n_t = R_z*R_y;

end
