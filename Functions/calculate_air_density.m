function rho = calculate_air_density(h)
% Compute the air density in kg/m3 using the lapse rate atmosphere model.
% Based on the functions 'atmosisa' and 'atmoslapse' in MATLAB.
% Input: vector of heights (m)

g    = 9.80665;  % acceleration due to gravity (m/s^2)
R    = 287.0531; % characteristic gas constant (J/(kg*K))
L    = 0.0065;   % lapse rate (K/m)
hts  = 11000;    % height of troposphere (m)
htp  = 20000;    % height of tropopause (m)
rho0 = 1.225;    % air density at mean sea level (kg/m^3)
T0   = 288.15;   % absolute temperature at mean sea level (K)
H0   = 0;        % minimum sea level altitude (m)

h(h > htp) = htp;
h(h < H0)  = H0;
hGrThHTS = (h > hts);

h_tmp = h;
h_tmp(hGrThHTS) = hts;

T = T0 - L*h_tmp;

expon = ones(size(h));
expon(hGrThHTS) = exp(g./(R*T(hGrThHTS)).*(hts - h(hGrThHTS)));

theta = T/T0;
rho = rho0*theta.^((g/(L*R))-1.0).*expon;

end
