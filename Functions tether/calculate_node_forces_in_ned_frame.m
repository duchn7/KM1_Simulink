function [node_forces_n, drag_forces_n, lift_forces_n, gravity_forces_n, kite_winch_tensile_forces_n, winch_kite_tensile_forces_n] ...
    = calculate_node_forces_in_ned_frame(tether_segment_positions_n, tether_segment_drag_n, tether_segment_lift_n, tether_segment_gravity_forces_n, tether_segment_tensile_forces_n)
% This function distributes the forces from the tether segments over to the nodes
% through averaging.
%
% The tensile forces need special care, with the following definitions:
% kite_winch_tensile_forces_n - direction from kite to winch onto a node
% winch_kite_tensile_forces_n - direction from winch to kite onto a node

total_number_of_segments = length(tether_segment_positions_n(:,1));
total_number_of_nodes    = total_number_of_segments + 1;

node_forces_n             = zeros(total_number_of_nodes, 3);
drag_forces_n             = zeros(total_number_of_nodes, 3);
lift_forces_n             = zeros(total_number_of_nodes, 3);
gravity_forces_n          = zeros(total_number_of_nodes, 3);
kite_winch_tensile_forces_n = zeros(total_number_of_nodes, 3);
winch_kite_tensile_forces_n = zeros(total_number_of_nodes, 3);

% Kite node
drag_forces_n(1,:)              = tether_segment_drag_n(1,:)/2;
lift_forces_n(1,:)              = tether_segment_lift_n(1,:)/2;
gravity_forces_n(1,:)           = tether_segment_gravity_forces_n(1,:)/2;
kite_winch_tensile_forces_n(1,:) = [0.0, 0.0, 0.0];                        % No tether segment above kite
winch_kite_tensile_forces_n(1,:) = -tether_segment_tensile_forces_n(1,:);   % Segment below kite

node_forces_n(1,:) = drag_forces_n(1,:) + lift_forces_n(1,:) + gravity_forces_n(1,:) + kite_winch_tensile_forces_n(1,:) + winch_kite_tensile_forces_n(1,:);

% Tether nodes
for i = 2:total_number_of_segments
    drag_forces_n(i,:)              = (tether_segment_drag_n(i-1,:)     + tether_segment_drag_n(i,:)    )/2;
    lift_forces_n(i,:)              = (tether_segment_lift_n(i-1,:)     + tether_segment_lift_n(i,:)    )/2;
    gravity_forces_n(i,:)           = (tether_segment_gravity_forces_n(i-1,:) + tether_segment_gravity_forces_n(i,:))/2;
    kite_winch_tensile_forces_n(i,:) =  tether_segment_tensile_forces_n(i-1,:);
    winch_kite_tensile_forces_n(i,:) = -tether_segment_tensile_forces_n(i,:);

    node_forces_n(i,:) = drag_forces_n(i,:) + lift_forces_n(i,:) + gravity_forces_n(i,:) + kite_winch_tensile_forces_n(i,:) + winch_kite_tensile_forces_n(i,:);
end

% Winch node
drag_forces_n(total_number_of_nodes,:)              = tether_segment_drag_n(total_number_of_segments,:)/2;
lift_forces_n(total_number_of_nodes,:)              = tether_segment_lift_n(total_number_of_segments,:)/2;
gravity_forces_n(total_number_of_nodes,:)           = tether_segment_gravity_forces_n(total_number_of_segments,:)/2;
kite_winch_tensile_forces_n(total_number_of_nodes,:) = tether_segment_tensile_forces_n(total_number_of_segments,:);
winch_kite_tensile_forces_n(total_number_of_nodes,:) = [0.0, 0.0, 0.0];

node_forces_n(total_number_of_nodes,:) = drag_forces_n(total_number_of_nodes,:) + lift_forces_n(total_number_of_nodes,:) + gravity_forces_n(total_number_of_nodes,:) + kite_winch_tensile_forces_n(total_number_of_nodes,:) + winch_kite_tensile_forces_n(total_number_of_nodes,:);

end
