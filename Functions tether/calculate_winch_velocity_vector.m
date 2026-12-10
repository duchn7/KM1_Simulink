function winch_velocity_n = calculate_winch_velocity_vector(tether_node_positions_n, winch_position_n, winch_linear_speed)
% Calculate the winch velocity vector based on reel-out/in speed.
% The velocity direction is along the last tether segment (from winch toward last node).
% winch_linear_speed > 0 means reeling out (paying out tether).
%
% NEW function - not present in original MATLAB unit test.

vector_winch_to_node = tether_node_positions_n(end,:) - winch_position_n;

if norm(vector_winch_to_node) > 1e-3
    winch_velocity_n = winch_linear_speed * vector_winch_to_node / norm(vector_winch_to_node);
else
    winch_velocity_n = [0.0, 0.0, -winch_linear_speed];
end

end
