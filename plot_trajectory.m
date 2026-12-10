scale      = 5; % kite scale
tplot_step = 0.1; % linear interpolation time step for equal spacing of the time vector (sec)
tplot_disp = 5; % plot a kite once every ___ second 

t_plot = (0:tplot_step:tout(end))';
gap = tplot_disp/tplot_step;

state_plot = interp1(tout,state_ol,t_plot);

figure
trajectory3z(state_plot(:,11), state_plot(:,12), -state_plot(:,13), ...
            -state_plot(:,8), state_plot(:,7) , atan2(state_plot(:,9),state_plot(:,10)), ...
            0.48/scale, gap, 'KM1');
set(gca,'Ydir','reverse','Zdir','reverse')
hold on; scatter3(0,0,0,'ko','filled') % winch