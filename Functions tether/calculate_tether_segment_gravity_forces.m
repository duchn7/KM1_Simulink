function tether_segment_gravity_n = calculate_tether_segment_gravity_forces(minimum_tether_segment_length, tether_segment_positions_n, tether_diameter, tether_density)
% UPDATED: Replaced (tether_last_segment_length, minimum_tether_segment_lengths array) with
% a single scalar minimum_tether_segment_length. All segments (including the last) use the
% same rest length, consistent with the uniform segment assumption tether_length/(N+1).

% Finding total number of segments
total_number_of_segments = size(tether_segment_positions_n, 1);

% Pre-allocation
tether_segment_gravity_n = zeros(total_number_of_segments, 3);

% Acceleration due to gravity
g = 9.81;
tether_cross_sectional_area = pi*(tether_diameter/2.0)^2;

% We need to use the minimum tether segment length, as we can't add mass by stretching;
% the mass remains constant between the two closest nodes.
for i = 1:total_number_of_segments
    tether_segment_volume = tether_cross_sectional_area * minimum_tether_segment_length; % m3
    tether_segment_mass   = tether_segment_volume * tether_density;                      % kg
    tether_segment_gravity_n(i,:) = [0.0, 0.0, tether_segment_mass*g];
end

end
