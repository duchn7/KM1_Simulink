function f_tensile_t = calculate_tensile_forces_in_tether_frame(p1_n, p2_n, v1_n, v2_n, R_n_t, minimum_segment_length, tether_diameter)
% The tensile forces are calculated in the tether frame.
% Applying spring-damper model.
% p1_n and p2_n are position vectors in the NED frame
% v1_n and v2_n are velocity vectors in the NED frame

% Rotating velocity vectors to tether frame
R_t_n = R_n_t';
v1_t = R_t_n*v1_n';
v2_t = R_t_n*v2_n';

% UPDATED: Cross-sectional area now uses volume-conserving stretched diameter.
% As the segment elongates, its diameter decreases to conserve material volume,
% which reduces stiffness consistently with physical behaviour.
actual_segment_length = norm(p2_n - p1_n);
segment_volume        = (tether_diameter/2.0)^2 * pi * minimum_segment_length;
stretched_diameter    = 2*sqrt(segment_volume / actual_segment_length / pi);

% Calculating the spring constant
% Young modulus (Dyneema Product Data sheet (FibrXL))
young_modulus_dsk_99 = 155e9;    % Pa
elongation_at_break  = 3.5;      % Percentage (unused, for reference)

cross_sectional_area = pi*(stretched_diameter/2.0)^2;
spring_constant = young_modulus_dsk_99*cross_sectional_area/minimum_segment_length;

% UPDATED: Adaptive damping - scales inversely with segment length.
% Shorter segments (near full reel-in) would otherwise produce high-frequency
% oscillations; increasing damping for short segments suppresses this.
base_damper_constant = 4.47;
length_scale_factor  = max(1.0, 10.0 / minimum_segment_length);
damper_constant      = base_damper_constant * length_scale_factor;

% Finding spring damper forces. Using max to disallow pushing of nodes.
f_spring_damper = -spring_constant*max(0.0, norm(p2_n - p1_n) - minimum_segment_length) - damper_constant*(v2_t(1) - v1_t(1));

% Creating the spring damper forces in the tether frame.
% Defined as negative along the x^t axis: if ||p2-p1|| > minimum segment length,
% the force is negative along x^t, mapping onto adjacent nodes to resist elongation.
f_tensile_t = [f_spring_damper, 0.0, 0.0];

end
