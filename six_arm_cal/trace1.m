%% 机械臂末端X轴往返运动控制（4mm/s，2秒往返）
clear; clc; close all;

%% 1. 机械臂建模（单位：mm）
L1 = Link('d', 90, 'a', 0, 'alpha', pi/2, 'qlim', [-pi pi]);
L2 = Link('d', 0, 'a', 300, 'alpha', 0, 'qlim', [-pi pi]);
L3 = Link('d', 0, 'a', 0, 'alpha', pi/2, 'qlim', [-pi pi]);
L4 = Link('d', 340, 'a', 0, 'alpha', -pi/2, 'qlim', [-pi pi]);
L5 = Link('d', 0, 'a', 0, 'alpha', pi/2, 'qlim', [-pi pi]);
L6 = Link('d', 70, 'a', 0, 'alpha', 0, 'qlim', [-pi pi]);

robot = SerialLink([L1 L2 L3 L4 L5 L6], 'name', '六轴机械臂');

%% 2. 运动参数设置
v = 100;          % 运动速度 (mm/s)
t_total = 4;    % 单程时间 (s)
delta_x = v * t_total; % 单程位移8mm
samples = 100;  % 轨迹点数

%% 3. 生成X轴直线轨迹
% 初始位姿（单位：mm）
q_start = [0, 160, 290, 0, 90, 0] * pi/180;
T_start = robot.fkine(q_start);
start_pos = transl(T_start); % 使用transl函数获取位置

% 往返轨迹时间轴
t = linspace(0, t_total*2, samples);

% X轴位置变化（去程+回程）
x_pos = start_pos(1) * ones(1, samples);
y_pos = start_pos(2) + [linspace(0, delta_x, samples/2), linspace(delta_x, 0, samples/2)];
z_pos = start_pos(3) * ones(1, samples);

%% 4. 逆运动学求解
q_traj = zeros(samples, 6);
for i = 1:samples
    T_des = transl([x_pos(i), y_pos(i), z_pos(i)]) * trotz(0); % 创建目标位姿
    q_traj(i,:) = robot.ikine(T_des, 'q0', q_traj(max(1,i-1),:), 'mask', [1 1 1 0 0 0]);
end

%% 5. 动画演示
figure('Position', [200, 100, 800, 600]);
robot.plot(q_traj, 'trail', 'b', 'view', [35,25]);
title('X轴4mm/s往返运动');

%% 6. 运动验证
% 计算实际速度
xd = [diff(x_pos)./diff(t), 0];
fprintf('=== 运动验证 ===\n');
fprintf('目标速度: %.1f mm/s\n', v);
fprintf('实际最大速度: %.1f mm/s\n', max(abs(xd)));
fprintf('运动距离: %.1f mm\n', max(x_pos)-min(x_pos));