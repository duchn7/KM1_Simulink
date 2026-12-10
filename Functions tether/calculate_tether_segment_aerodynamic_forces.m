function [tether_segment_lift_n, tether_segment_drag_n] = calculate_tether_segment_aerodynamic_forces(tether_segment_positions_n, tether_segment_velocities_n, tether_segment_orientations, tether_segment_lengths, minimum_tether_segment_length, wind_velocity_n, tether_diameter, tether_node_positions_n, kite_position_n)
% The function loops through each tether segment and calculates the angle of attack and sideslip angle,
% and then use lift and drag coefficients from (Hoerner, 1965) to calculate the aerodynamic forces for each segment.
%
% UPDATED: Renamed tether_last_segment_length -> minimum_tether_segment_length for consistency
% with the uniform scalar used across all tether functions. No logic changes.

% Finding total number of segments
total_number_of_segments = size(tether_segment_positions_n, 1);

% Pre-allocation
tether_segment_drag_n = zeros(total_number_of_segments, 3);
tether_segment_lift_n = zeros(total_number_of_segments, 3);

% Calculate air density at nodes (kite, tether nodes, winch), then average for segments.
kite_height         = -kite_position_n(3);
tether_node_heights = -tether_node_positions_n(:,3);
winch_height        = 0;

node_heights = [kite_height; tether_node_heights; winch_height];
node_rho     = calculate_air_density(node_heights);

tether_segment_rho = zeros(total_number_of_segments, 1);
for i = 1:total_number_of_segments
    tether_segment_rho(i) = (node_rho(i) + node_rho(i+1)) / 2;
end

% Looping through each segment
for i = 1:total_number_of_segments
    R_n_t = tether_segment_orientations(:,:,i);
    R_t_n = R_n_t';

    % Relative velocity of segment to wind
    v_segment_relative_n = tether_segment_velocities_n(i,:) - wind_velocity_n;
    v_segment_relative_t = R_t_n*v_segment_relative_n';

    % Angle of attack and sideslip
    alpha = 180 - atan2d(v_segment_relative_t(3), v_segment_relative_t(1));
    beta  = asind(v_segment_relative_t(2)/norm(v_segment_relative_t));

    % Map alpha to [-180, 180] deg
    alpha = mod((alpha + 180.0), 360.0) - 180.0;

    % Drag coefficient (Hoerner, 1965 section 3-11)
    C_D_laminar   = 1.1;
    C_D_crossflow = 1.1;
    blending_factor = sind(beta)^2;
    C_D = (1-blending_factor)*C_D_laminar*(abs(sind(alpha)^3)+0.02) + blending_factor*C_D_crossflow;

    % Lift coefficient
    C_L = abs(1.1*sind(alpha)^2*cosd(alpha));

    % Segment surface area using volume-conserving diameter
    segment_volume   = (tether_diameter/2)^2*pi * minimum_tether_segment_length;
    segment_length   = tether_segment_lengths(i);
    segment_diameter = 2*sqrt(segment_volume/segment_length/pi);
    surface = segment_length*segment_diameter;

    % Drag and lift magnitudes
    rho  = tether_segment_rho(i);
    drag = 0.5*rho*surface*norm(v_segment_relative_t)^2*C_D;
    lift = 0.5*rho*surface*norm(v_segment_relative_t)^2*C_L;

    % Drag vector in NED frame
    drag_vector_n = -drag*v_segment_relative_n/norm(v_segment_relative_n);

    % Lift vector in NED frame
    y_t = [0.0; 1.0; 0.0];
    z_t = [0.0; 0.0; 1.0];

    if norm(cross(y_t, v_segment_relative_t)) < 1e-10
        unit_vector_t = [1.0; 0.0; 0.0];
    else
        unit_vector_t = cross(y_t, v_segment_relative_t)/norm(cross(y_t, v_segment_relative_t));
    end

    if dot(unit_vector_t, z_t) > 0.0
        unit_vector_t = unit_vector_t*cosd(beta);
    else
        unit_vector_t = -unit_vector_t*cosd(beta);
    end

    unit_vector_n = R_n_t*unit_vector_t;
    lift_vector_n = -lift*unit_vector_n*sign(alpha);

    % In case of zero relative wind, there are no aerodynamic forces
    if norm(v_segment_relative_n) < 1e-10
        tether_segment_lift_n(i,:) = [0.0, 0.0, 0.0];
        tether_segment_drag_n(i,:) = [0.0, 0.0, 0.0];
    else
        tether_segment_lift_n(i,:) = lift_vector_n;
        tether_segment_drag_n(i,:) = drag_vector_n;
    end
end

end
