function [tether_segment_positions_n, tether_segment_velocities_n, tether_segment_orientations, tether_segment_lengths] = calculate_tether_segments_state(tether_node_positions_n, tether_node_velocities_n, winch_position_n, winch_linear_speed, kite_position_n, kite_velocity_n)
% This function calculates the tether segment states based on the nodes.
% Then for each segment it finds the average velocity vector, position vector,
% length and orientation.
%
% UPDATED: winch_linear_speed parameter added. The last segment velocity now uses
% calculate_winch_velocity_vector() instead of a hardcoded zero velocity.

number_of_tether_nodes = size(tether_node_positions_n, 1);

% Total number of nodes are the tether nodes + winch node + kite node
total_number_of_nodes    = number_of_tether_nodes + 2;
total_number_of_segments = total_number_of_nodes - 1;

% Preallocation
tether_segment_positions_n  = zeros(total_number_of_segments, 3);
tether_segment_velocities_n = zeros(total_number_of_segments, 3);
tether_segment_orientations = zeros(3, 3, total_number_of_segments);
tether_segment_lengths      = zeros(total_number_of_segments, 1);

% First segment (between kite and first node)
tether_segment_positions_n(1,:)     = (tether_node_positions_n(1,:) + kite_position_n)/2;
tether_segment_velocities_n(1,:)    = (tether_node_velocities_n(1,:) + kite_velocity_n)/2;
tether_segment_orientations(:,:,1)  = calculate_tether_segment_orientations(kite_position_n, tether_node_positions_n(1,:));
tether_segment_lengths(1)           = norm(kite_position_n - tether_node_positions_n(1,:));

% Middle segments (between all tether nodes)
for i = 2:number_of_tether_nodes
    tether_segment_positions_n(i,:)    = (tether_node_positions_n(i,:)  + tether_node_positions_n(i-1,:) )/2;
    tether_segment_velocities_n(i,:)   = (tether_node_velocities_n(i,:) + tether_node_velocities_n(i-1,:))/2;
    tether_segment_orientations(:,:,i) = calculate_tether_segment_orientations(tether_node_positions_n(i-1,:), tether_node_positions_n(i,:));
    tether_segment_lengths(i)          = norm(tether_node_positions_n(i,:) - tether_node_positions_n(i-1,:));
end

% Last segment (between last tether node and winch)
tether_segment_positions_n(total_number_of_segments,:)    = (tether_node_positions_n(number_of_tether_nodes,:) + winch_position_n)/2;
winch_velocity_n = calculate_winch_velocity_vector(tether_node_positions_n, winch_position_n, winch_linear_speed);
tether_segment_velocities_n(total_number_of_segments,:)   = (tether_node_velocities_n(number_of_tether_nodes,:) + winch_velocity_n)/2;
tether_segment_orientations(:,:,total_number_of_segments) = calculate_tether_segment_orientations(tether_node_positions_n(number_of_tether_nodes,:), winch_position_n);
tether_segment_lengths(total_number_of_segments)          = norm(tether_node_positions_n(number_of_tether_nodes,:) - winch_position_n);

end
