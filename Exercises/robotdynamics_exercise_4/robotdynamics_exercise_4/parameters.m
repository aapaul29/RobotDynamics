function params = parameters()
%% Hexacopter parameters
l = 0.215; %arm length
b = 8.5e-6; %thrust constant
d = 8.04e-5; %drag constant
params.I = diag([0.034 0.034 0.09]); %inertia
params.m = 1.5; %mass
params.g = 9.81; %gravity

%% Simulation Initial conditions
params.Bv_0 = [0; 0; 0]; % initial velocity expressed in body frame
params.rpy_0 = [0; 0; 0]; % initial roll, pitch and yaw angles

%% Allocation Matrix
% TODO: Fill in the allocation matrix such that:
% [u_1, u_2, u_3, u_4]' = A * [omega_{p,1}^{2} ... omega_{p,6}^{2}]'
allocation_matrix = [
    b, b, b, b, b, b; ...
    -b*ls30, -b*l, -b*ls30, b*ls30, b*l, b*ls30; ...
    b*lc30, 0, -b*lc30, -b*lc30, 0, b*lc30; ...
    d, -d, d, -d, d, -d];

params.allocation_matrix = allocation_matrix;

%the pseudo inverse of the allocation matrix
params.pinv_allocation_matrix = pinv(allocation_matrix);


%% Controllers tuning parameters
% TODO: tune attitude controller gains
params.attitude_Kp = zeros(3,1); % P gain for attitude controller
params.attitude_Kd = zeros(3,1); % D gain for attitude controller

% TODO: tune velocity controller gains
params.velocity_Kp = zeros(3,1); % P gain for velocity controller

end