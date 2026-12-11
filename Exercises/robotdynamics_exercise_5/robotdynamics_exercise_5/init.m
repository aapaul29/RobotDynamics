% INITIALIZE FW SIMULATION

% Thomas Stastny
% 2018
% David Rohr
% 2025

clear; clc;

% INITIAL CONDITIONS
% Trim for straight, level, steady flight at u = 13 m/s (Part 2, Task 2):
% alpha = theta = 1.958 deg, w = u*tan(alpha)
% (Part 2, Task 1 used: ic_uvw = [14;0;0], ic_rpy = deg2rad([0;5;0]), ic_u = zeros)
ic_ned = [0;0;-100];
ic_uvw = [13;0;0.444395];
ic_pqr = zeros(3,1);
ic_rpy = [0;0.034171;0];

% CONTROL INPUTS (trims)
ic_u(1) = 0.395174;	% throttle [0,1]
ic_u(2) = 0.023348;	% elevator [-1,1]   --> pitching down(-1), up(1)
ic_u(3) = 0;	% aileron [-1,1]    --> rolling left(-1), right(1)
ic_u(4) = 0;	% rudder [-1,1]     --> yawing left(-1), right(1)

% WIND
wind = [0;0;0];

% GROUND SPEED
ic_vG = angle2dcm(ic_rpy(1),ic_rpy(2),ic_rpy(3),'ZYX')*ic_uvw + wind;

%% run simulation and plot

sim fw_sim;
plotting;