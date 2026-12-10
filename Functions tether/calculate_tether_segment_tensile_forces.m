function tether_segment_tensile_forces_n = calculate_tether_segment_tensile_forces(winch_position_n, tether_node_positions_n, tether_node_velocities_n, kite_position_n, kite_velocity_n, tether_segment_positions_n, tether_segment_orientations, minimum_tether_segment_length, tether_diameter)
% UPDATED: Removed tether_last_segment_length parameter and minimum_tether_segment_lengths array.
% All segments now use the same scalar minimum_tether_segment_length = tether_length/(N+1).

% Finding total number of nodes and segments
number_of_tether_nodes   = size(tether_node_positions_n, 1);
total_number_of_segments = size(tether_segment_orientations, 3);

% Pre-allocation
tether_segment_tensile_forces_n = zeros(total_number_of_segments, 3);

% Between kite and first tether node
R_n_t = tether_segment_orientations(:,:,1);
tensile_forces_t = calculate_tensile_forces_in_tether_frame(kite_position_n, tether_node_positions_n(1,:), kite_velocity_n, tether_node_velocities_n(1,:), R_n_t, minimum_tether_segment_length, tether_diameter);
tether_segment_tensile_forces_n(1,:) = R_n_t*tensile_forces_t';

% Between the tether nodes
for i = 2:number_of_tether_nodes
    R_n_t = tether_segment_orientations(:,:,i);
    tensile_forces_t = calculate_tensile_forces_in_tether_frame(tether_node_positions_n(i-1,:), tether_node_positions_n(i,:), tether_node_velocities_n(i-1,:), tether_node_velocities_n(i,:), R_n_t, minimum_tether_segment_length, tether_diameter);
    tether_segment_tensile_forces_n(i,:) = R_n_t*tensile_forces_t';
end

% Between last tether node and winch
R_n_t            = tether_segment_orientations(:,:,total_number_of_segments);
winch_velocity_n = [0.0, 0.0, 0.0];
tensile_forces_t = calculate_tensile_forces_in_tether_frame(tether_node_positions_n(number_of_tether_nodes,:), winch_position_n, tether_node_velocities_n(number_of_tether_nodes,:), winch_velocity_n, R_n_t, minimum_tether_segment_length, tether_diameter);
tether_segment_tensile_forces_n(total_number_of_segments,:) = R_n_t*tensile_forces_t';

end
