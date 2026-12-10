function [Fa_b, Ma_b] = aero(del, aircraft_states, aircraft_outputs)
%  The underlying assumption is that this aerodynamic model must be valid 
%  for a cg at 0.25m from leading edge as is the standard configuration

% Extracting physical parameters
c_bar   = 0.431; % m
b       = 7.42;  % m
surface = 2.982; % m^2

h = aircraft_states(13);
rho = calculate_air_density(h); % kg/m^3

% Extracting angular velocity components
p = aircraft_states(4); % rad/s
q = aircraft_states(5); % rad/s
r = aircraft_states(6); % rad/s

alpha = aircraft_outputs(1); % deg
beta  = aircraft_outputs(2); % deg - positive when blown from right
V_a   = aircraft_outputs(3); % m/s

if abs(alpha) > 90
    k = 0.5*rho*surface*0.5;
    Fa_b = -k*V_a*V_a*[cosd(beta)*cosd(alpha); sind(beta); cosd(beta)*sind(alpha)];
    kd = 0.5*rho*surface*V_a*0.3;
    Ma_b = -[kd*b*p; kd*c_bar*q; kd*b*r];
    return
end

alpha = min(max(alpha, -10), 15);
beta  = min(max(beta,  -15), 15);

delta_f = del(1); % flaps in deg
delta_a = del(2); % aileron in deg
delta_e = del(3); % elevator in deg
delta_r = del(4); % rudder in deg

flap     = delta_f;
aileron  = delta_a;
elevator = delta_e;
rudder   = delta_r;

alpha2 = alpha^2;
alpha3 = alpha^3;
alpha4 = alpha^4;
beta_abs = abs(beta);
beta2 = beta^2;
beta3 = beta^3;
alpha_beta = alpha*beta;
flap2 = delta_f^2;
alpha_flap = alpha*delta_f;
alpha2_flap = alpha^2*delta_f;
alpha3_flap = alpha^3*delta_f;
flap_aileron_abs = delta_f*abs(delta_a);
aileron_abs = abs(delta_a);
aileron2 = delta_a^2;
aileron_alpha = delta_a*alpha;
aileron_alpha2 = delta_a*alpha^2;
aileron_alpha3 = delta_a*alpha^3;
elevator2 = delta_e^2;
elevator_alpha = delta_e*alpha;
rudder_beta = delta_r*beta;
rudder_beta2 = delta_r*beta^2;

%% Force calculation
% Curve fitting: y = A*x where A is a matrix of coefficients, while x is vector of
% states and cross terms allowing the calculations of the output y = [C_D_0, C_Y_0, C_L_0]

% Vector of cross-terms
x = [1; alpha; alpha2; alpha3; alpha4; beta; beta_abs; beta2; beta3; alpha_beta; flap; flap2; alpha_flap; alpha2_flap; alpha3_flap; flap_aileron_abs; aileron; aileron2; aileron_abs; aileron_alpha; aileron_alpha2; aileron_alpha3; elevator; elevator2; elevator_alpha; rudder; rudder_beta; rudder_beta2];

Af = [0.060140723114519              0        0.731242284649101  ;
      0.002522363025499  -0.000114407083448   0.098245353054389  ;
      0.000633096909836              0       -0.001172087843517  ;
                 0                   0       -0.000155525989384  ;
                 0                   0        0.000003673362687  ;
                 0       -0.004097380801405             0        ;
     -0.000224091824682              0       -0.000614550894367  ;
      0.000061819395501  -0.000003199214929  -0.000237847677679  ;
                 0                   0                  0        ;
                 0       0.000118247415372              0        ;
      0.002326616033398              0        0.041084815618762  ;
      0.000076542367624              0                  0        ;
                 0                   0       -0.000117456086622  ;
                 0                   0       -0.000129584415794  ;
                 0                   0        0.000002602117206  ;
                 0                   0                  0        ;
                 0                   0                  0        ;
                 0                   0                  0        ;
                 0                   0       -0.006981445469420  ;
                 0                   0                  0        ;
                 0                   0                  0        ;
                 0                   0                  0        ;
      0.000001545451775              0       0.004563921758182   ;
      0.000017189016131              0                  0        ;
                 0                   0                  0        ;
                 0       0.003225382114448              0        ;
                 0                   0                  0        ;
                 0                   0                  0]'      ;

yf = Af*x; % [C_D_0, C_Y_0, C_L_0]

% Aerodynamic damping coefficients
C_Y_p  = -0.05433;
C_L_q  =  8.18191;
C_Y_r  =  0.21502;
                
% Calculate the aerodynamic coefficients - See Stengel, 2022, pp60-61
C_D = yf(1);
C_Y = yf(2) + b/(2*V_a)*(C_Y_p*p + C_Y_r*r);
C_L = yf(3) + c_bar/(2*V_a)*(C_L_q*q);
    
% Calculating forces in wind frame
D = 0.5*rho*surface*V_a^2*C_D;
Y = 0.5*rho*surface*V_a^2*C_Y;
L = 0.5*rho*surface*V_a^2*C_L;

% Convert from wind to body axis
Wind2Body = [cosd(beta)*cosd(alpha), -sind(beta)*cosd(alpha), -sind(alpha); ...
                         sind(beta),              cosd(beta),            0; ...
             cosd(beta)*sind(alpha), -sind(beta)*sind(alpha),  cosd(alpha)];

Fa_b = Wind2Body*[-D; Y; -L];

%% Moment calculation
zero_input_roll_moment = 0;
roll_moment_as_function_of_angle_of_attack = 0;
roll_moment_as_function_of_angle_of_attack2 = 0;
roll_moment_as_function_of_angle_of_attack3 = 0;
roll_moment_as_function_of_angle_of_attack4 = 0;
roll_moment_as_function_of_sideslip = -0.000788952517328;
roll_moment_as_function_of_sideslip_abs = 0;
roll_moment_as_function_of_sideslip2 = 0.000004680727100;
roll_moment_as_function_of_sideslip3 = 0.000000316778457;
roll_moment_as_function_of_angle_of_attack_sideslip = 0;
roll_moment_as_function_of_aileron = -0.005541490333061;
roll_moment_as_function_of_aileron_alpha = 0;
roll_moment_as_function_of_aileron_alpha2 = 0;
roll_moment_as_function_of_aileron_alpha3 = 0;

yaw_moment_as_function_of_aileron = 0.000318079447660;

pitch_moment_as_function_of_flap = 0.001205810996722;
pitch_moment_as_function_of_flap2 = 0.000032572976850;


Am = [zero_input_roll_moment                                     0.011962094587529                 0;
      roll_moment_as_function_of_angle_of_attack                 -0.010259723614798                0;
      roll_moment_as_function_of_angle_of_attack2                -0.000215542230679                0;
      roll_moment_as_function_of_angle_of_attack3                  0                               0;
      roll_moment_as_function_of_angle_of_attack4                  0                               0;
      roll_moment_as_function_of_sideslip                          0                       0.001303408142587;
      roll_moment_as_function_of_sideslip_abs                      0                               0;
      roll_moment_as_function_of_sideslip2                         0                               0;
      roll_moment_as_function_of_sideslip3                         0                               0;
      roll_moment_as_function_of_angle_of_attack_sideslip          0                               0;
                 0                                           pitch_moment_as_function_of_flap      0;
                 0                                           pitch_moment_as_function_of_flap2     0;
                 0                                                 0                               0;
                 0                                                 0                               0;
                 0                                                 0                               0;
                 0                                                 0                               0;
     roll_moment_as_function_of_aileron                            0                  yaw_moment_as_function_of_aileron;
                 0                                            0.000028884716251                    0;
                 0                                           -0.000013246875501                    0;
     roll_moment_as_function_of_aileron_alpha                      0                               0;
     roll_moment_as_function_of_aileron_alpha2                     0                               0;
     roll_moment_as_function_of_aileron_alpha3                     0                               0;
                 0                                           -0.018973755153161                    0;
                 0                                                 0                               0;
                 0                                            0.000010527743305                    0;
       0.000162800776073                                           0                         -0.001137018696165;
      -0.000008413169249                                           0                               0;
      -0.000000883141625                                           0                               0]';
  
% Aerodynamic damping coefficients    
C_l_p  =  -0.63669;
C_n_p  =  -0.18801;
C_m_q  = -18.65100;
C_l_r  =   0.31084;
C_n_r  =  -0.04912;
    
ym = Am*x; % [C_l_0, C_m_0, C_n_0]

C_l = ym(1) + b/(2*V_a)*(C_l_p*p + C_l_r*r);
C_m = ym(2) + c_bar/(2*V_a)*(C_m_q*q);
C_n = ym(3) + b/(2*V_a)*(C_n_p*p + C_n_r*r);

% Calculating moments in body frame
l = 0.5*rho*surface*V_a^2*b*C_l;
m = 0.5*rho*surface*V_a^2*c_bar*C_m;
n = 0.5*rho*surface*V_a^2*b*C_n;

Ma_b = [l; m; n];

end