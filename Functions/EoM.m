function states_dot = EoM(aircraft_states, F_b, M_b, kite_effective_mass_extra)

%% Preliminaries
% States
u     = aircraft_states(1) ; % body-axis velocity (m/s)
v     = aircraft_states(2) ; % body-axis velocity (m/s)
w     = aircraft_states(3) ; % body-axis velocity (m/s)

p     = aircraft_states(4) ; % roll rate          (rad/s)
q     = aircraft_states(5) ; % pitch rate         (rad/s)
r     = aircraft_states(6) ; % yaw rate           (rad/s)

phi   = aircraft_states(7) ; % roll angle         (rad)
theta = aircraft_states(8) ; % pitch angle        (rad)

s_psi = aircraft_states(9);  % sin(psi)           (rad) - psi is the heading angle in rad
c_psi = aircraft_states(10); % cos(psi)           (rad) - psi is the heading angle in rad

%% Add gravity to the force vector
% Reconstruct the quaternions
psi = atan2(s_psi,c_psi);
q0 = cos(phi/2)*cos(theta/2)*cos(psi/2) + sin(phi/2)*sin(theta/2)*sin(psi/2);
q1 = sin(phi/2)*cos(theta/2)*cos(psi/2) - cos(phi/2)*sin(theta/2)*sin(psi/2);
q2 = cos(phi/2)*sin(theta/2)*cos(psi/2) + sin(phi/2)*cos(theta/2)*sin(psi/2);
q3 = cos(phi/2)*cos(theta/2)*sin(psi/2) - sin(phi/2)*sin(theta/2)*cos(psi/2);

DCM = quat2DCM([q0;q1;q2;q3]);

g   = 9.81;  % Gravity constant
m_kite = 57;
m   = m_kite + kite_effective_mass_extra;    % mass (Kg)
Ixx = 59.64; % moment of inertia about x-axis (Kg.m.m)
Iyy = 25.59; % moment of inertia about y-axis (Kg.m.m)
Izz = 84.37; % moment of inertia about z-axis (Kg.m.m)
Ixz = -0.57; % cross moment of inertia (Kg.m.m)

Weight_NED = [0; 0; m_kite*g];
Weight_b   = DCM*Weight_NED; % from NED to frd
F_b        = F_b + Weight_b;

%% Body-axis velocities
v_b_dot = F_b/m - cross([p;q;r],[u;v;w]);

udot = v_b_dot(1);
vdot = v_b_dot(2);
wdot = v_b_dot(3);

%% Angular rates   
% Direct equations - Avoiding the matrix inversion I^-1
Gamma = Ixx*Izz - Ixz^2;
c1 = ((Iyy-Izz)*Izz - Ixz^2) / Gamma;
c2 = (Ixx - Iyy + Izz)*Ixz / Gamma;
c3 = Izz/Gamma;
c4 = Ixz/Gamma;
c5 = (Izz-Ixx)/Iyy;
c6 = Ixz/Iyy;
c7 = 1/Iyy;
c8 = (Ixx*(Ixx-Iyy) + Ixz^2) / Gamma;
c9 = Ixx/Gamma;

pdot = (c1*r+c2*p)*q + c3*M_b(1) + c4*M_b(3);
qdot =  c5*p*r - c6*(p^2-r^2) + c7*M_b(2);
rdot = (c8*p-c2*r)*q + c4*M_b(1) + c9*M_b(3);

%% Euler angles
phidot    = p + q*tan(theta)*sin(phi) + r*tan(theta)*cos(phi);
thetadot  =     q*cos(phi)            - r*sin(phi)           ;
psidot    =     q/cos(theta)*sin(phi) + r/cos(theta)*cos(phi); 

s_psi_dot =         s_psi + psidot*c_psi - s_psi*(s_psi^2+c_psi^2);
c_psi_dot = -psidot*s_psi +        c_psi - c_psi*(s_psi^2+c_psi^2);

%% Earth-axis velocities
xdot =   u* cos(theta)*c_psi ...
       + v*(sin(phi)*sin(theta)*c_psi-cos(phi)*s_psi) ...
       + w*(cos(phi)*sin(theta)*c_psi+sin(phi)*s_psi);
    
ydot =   u*cos(theta)*s_psi...
       + v*(sin(phi)*sin(theta)*s_psi+cos(phi)*c_psi) ...
       + w*(cos(phi)*sin(theta)*s_psi-sin(phi)*c_psi);
    
hdot =   u*sin(theta) ...
       - v*sin(phi)*cos(theta) ...
       - w*cos(phi)*cos(theta);

%% State derivatives
states_dot = [udot; vdot; wdot; pdot; qdot; rdot; phidot; thetadot; s_psi_dot; c_psi_dot; xdot; ydot; hdot];

end