% FW SIMULATION PLOTS

% Thomas Stastny
% 2018
% David Rohr
% 2025

%% control signals

figure('color','w','Name','Control setpoints');

subplot(4,1,1); hold on; grid on; box on;
plot(tout,u_out.signals.values(:,1));
ylabel('u_T [~]')
ylim([0 1])
title('throttle setpoint')

subplot(4,1,2); hold on; grid on; box on;
plot(tout,u_out.signals.values(:,2));
ylabel('u_E [~]')
ylim([-1,1])
title('elevator setpoint')

subplot(4,1,3); hold on; grid on; box on;
plot(tout,u_out.signals.values(:,3));
ylabel('u_A [~]')
ylim([-1,1])
title('aileron setpoint')

subplot(4,1,4); hold on; grid on; box on;
plot(tout,u_out.signals.values(:,4));
ylabel('u_R [~]')
ylim([-1,1])
title('rudder setpoint')

xlabel('t [s]')

%% delta

figure('color','w','Name','Actuator states');

subplot(4,1,1); hold on; grid on; box on;
plot(tout,delta_out.signals.values(:,1));
ylabel('u_T [~]')
ylim([0 1])
title('throttle')

subplot(4,1,2); hold on; grid on; box on;
plot(tout,rad2deg(delta_out.signals.values(:,2)));
ylabel('\delta_E [deg]')
ylim([-20,20])
title('elevator deflection angle')

subplot(4,1,3); hold on; grid on; box on;
plot(tout,rad2deg(delta_out.signals.values(:,3)));
plot(tout,rad2deg(delta_out.signals.values(:,4)));
ylabel('\delta_A [deg]')
legend('Right','Left')
ylim([-20,20])
title('aileron deflection angle')

subplot(4,1,4); hold on; grid on; box on;
plot(tout,rad2deg(delta_out.signals.values(:,5)));
ylabel('\delta_R [deg]')
ylim([-20,20])
title('rudder deflection angle')

xlabel('t [s]')


%% u,v,w

figure('color','w','Name','Body-frame velocities (air-mass relative)');

subplot(3,1,1); hold on; grid on; box on;
plot(tout,x_out.signals.values(:,1));
ylabel('u [m/s]')
title('body-x (fwd) airspeed')

subplot(3,1,2); hold on; grid on; box on;
plot(tout,x_out.signals.values(:,2));
ylabel('v [m/s]')
title('body-y (right) airspeed')

subplot(3,1,3); hold on; grid on; box on;
plot(tout,x_out.signals.values(:,3));
ylabel('w [m/s]')
title('body-z (down) airspeed')

xlabel('t [s]')

%% p,q,r

figure('color','w','Name','Angular rate');

subplot(3,1,1); hold on; grid on; box on;
plot(tout,rad2deg(control_ref_out.signals.values(:,1)),'--');
plot(tout,rad2deg(x_out.signals.values(:,4)));
ylabel('p [deg/s]')
title('body-x (fwd) angular rate')

subplot(3,1,2); hold on; grid on; box on;
plot(tout,rad2deg(control_ref_out.signals.values(:,2)),'--');
plot(tout,rad2deg(x_out.signals.values(:,5)));
ylabel('q [deg/s]')
title('body-y (right) angular rate')

subplot(3,1,3); hold on; grid on; box on;
plot(tout,rad2deg(control_ref_out.signals.values(:,3)),'--');
plot(tout,rad2deg(x_out.signals.values(:,6)));
ylabel('r [deg/s]')
title('body-z (down) angular rate')

xlabel('t [s]')

%% phi,theta,psi

figure('color','w','Name','Tait-Bryan (ZYX) attitude');

subplot(3,1,1); hold on; grid on; box on;
plot(tout,rad2deg(control_ref_out.signals.values(:,4)),'--');
plot(tout,rad2deg(x_out.signals.values(:,7)));
ylabel('\phi [deg]')
title('roll angle')

subplot(3,1,2); hold on; grid on; box on;
plot(tout,rad2deg(control_ref_out.signals.values(:,5)),'--');
plot(tout,rad2deg(x_out.signals.values(:,8)));
ylabel('\theta [deg]')
title('pitch angle')

subplot(3,1,3); hold on; grid on; box on;
plot(tout,rad2deg(x_out.signals.values(:,9)));
ylabel('\psi [deg]')
title('yaw angle')

xlabel('t [s]')

%% position

plot_path = 0;

figure('color','w','Name','Global position');

subplot(5,1,1:4); hold on; grid on; box on;

if plot_path
    tt = linspace(0,2*pi,501);
    plot3(path_out.signals.values(1,4)+path_out.signals.values(1,1)*sin(tt), ...
        path_out.signals.values(1,3)+path_out.signals.values(1,1)*cos(tt), ...
        -path_out.signals.values(1,5)*ones(1,length(tt)), ...
        '--');
end
plot3(x_out.signals.values(:,11),x_out.signals.values(:,10),-x_out.signals.values(:,12)); hold on

% plot aircraft
for i=1:200:numel(x_out.signals.values(:,10))
    
    ned = [x_out.signals.values(i,10),x_out.signals.values(i,11),x_out.signals.values(i,12)]';
    ypr = [x_out.signals.values(i,9),x_out.signals.values(i,8),x_out.signals.values(i,7)];
    C_EB = eul2rotm(ypr,'ZYX');

    % size
    b = 15;
    lw = 2;
    
    % wing:
    vrtx = [ned - b/2*C_EB(:,2),ned + b/2*C_EB(:,2)];
    plot3(vrtx(2,:),vrtx(1,:),-vrtx(3,:),'black','LineWidth',lw);
    
    % fuselage
    vrtx = [ned + b/4*C_EB(:,1),ned - 2*b/4*C_EB(:,1)];
    plot3(vrtx(2,:),vrtx(1,:),-vrtx(3,:),'black','LineWidth',lw);

    % tail
    off = b/3*C_EB(:,1);
    vrtx = [ned - off - b/4*C_EB(:,2), ned - off + b/4*C_EB(:,2)];
    plot3(vrtx(2,:),vrtx(1,:),-vrtx(3,:),'black','LineWidth',lw);
    vrtx = [ned - off, ned - off - b/4*C_EB(:,3)];
    plot3(vrtx(2,:),vrtx(1,:),-vrtx(3,:),'black','LineWidth',lw);

end

xlabel('Easting [m]')
ylabel('Northing [m]')
zlabel('Height [m]')

llim = min(x_out.signals.values(:,10:12)) - 20;
ulim = max(x_out.signals.values(:,10:12)) + 20;

xlim([llim(2),ulim(2)]);
ylim([llim(1),ulim(1)]);
zlim([-ulim(3),-llim(3)]);
axis equal
view(70,20)

subplot(5,1,5); hold on; grid on; box on;
if plot_path
    plot(tout([1 end]),-path_out.signals.values(1,5)*ones(1,2),'--');
end
plot(tout,-x_out.signals.values(:,12));
ylabel('Height [m]')
xlabel('t [s]')

