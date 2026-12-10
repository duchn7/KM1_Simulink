function [kite_tether_force_n, tether_node_forces_n, winch_tether_force_n] = extract_node_forces(node_forces_n, number_of_tether_nodes)
% Extracts the node forces for the winch, kite and tether.

% The kite is the first node
kite_tether_force_n = node_forces_n(1,:);

% The tether nodes are rows 2 to number_of_tether_nodes+1
tether_node_forces_n = node_forces_n(2:number_of_tether_nodes+1,:);

% The winch tether force is the last node
winch_tether_force_n = node_forces_n(end,:);

end
