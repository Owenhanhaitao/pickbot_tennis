clear; clc; close all;

%% 系统参数
dt = 0.1;           % 采样时间[s]
N = 10;             % 预测步长
Nc = 5;             % 控制步长
Q = diag([10, 10, 5]);     % 状态权重
R = diag([1, 1]);          % 控制权重
Qf = diag([20, 20, 10]);   % 终端状态权重

%% 生成复杂参考轨迹（样条曲线）
T_total = 20;       % 总时间[s]
t_ref = 0:dt:T_total;

% 定义路径关键点
key_points = [0, 0;
              2, 1;
              4, -1;
              6, 2;
              8, 0;
              10, -2;
              12, 1;
              14, 3;
              16, 0;
              18, -1;
              20, 0];

% 使用样条插值生成平滑路径
x_ref = spline(key_points(:,1), key_points(:,2), t_ref);

% 计算路径导数（速度方向）
dx_ref = gradient(x_ref, dt);
dy_ref = ones(size(dx_ref));  % 假设y方向匀速前进
y_ref = cumtrapz(t_ref, dy_ref) - 5;  % 生成y方向轨迹

% 计算角度参考
theta_ref = atan2(dy_ref, dx_ref);

% 计算参考速度（路径参数化）
path_length = cumsum(sqrt(gradient(x_ref, dt).^2 + gradient(y_ref, dt).^2));
v_ref = gradient(path_length, dt);
omega_ref = gradient(theta_ref, dt);

% 参考轨迹
ref_traj = [x_ref; y_ref; theta_ref; v_ref; omega_ref];

%% 初始状态
x0 = [0; -4; 0];    % [x, y, theta]
u0 = [0; 0];        % [v, omega]

%% MPC跟踪控制
x_history = x0;
u_history = u0;
t_history = 0;
x_current = x0;

for k = 1:length(t_ref)-N
    
    current_time = t_ref(k);
    
    % 获取当前参考轨迹段
    ref_segment = get_reference_trajectory(current_time, dt, N, ref_traj, t_ref);
    
    % 求解MPC优化问题
    u_opt = solve_mpc(x_current, ref_segment, Q, R, Qf, N, Nc, dt);
    
    % 应用控制输入
    u_current = u_opt(:,1);
    
    % 系统仿真（使用真实非线性模型）
    x_next = simulate_vehicle(x_current, u_current, dt);
    
    % 记录数据
    x_current = x_next;
    x_history = [x_history, x_current];
    u_history = [u_history, u_current];
    t_history = [t_history, current_time+dt];
    
    % 实时显示
    if mod(k, 10) == 0
        plot_results(t_history, x_history, ref_traj, t_ref, k);
    end
end

%% 最终结果显示
plot_final_results(t_history, x_history, u_history, ref_traj, t_ref);

%% MPC求解函数
function u_opt = solve_mpc(x_current, ref_segment, Q, R, Qf, N, Nc, dt)
    % 构建优化问题
    options = optimoptions('fmincon', 'Display', 'off', 'Algorithm', 'interior-point');
    
    % 初始猜测（上一时刻的控制序列）
    u0 = zeros(2*Nc, 1);
    
    % 控制约束
    v_max = 2.0; omega_max = 1.0;
    lb = [-v_max*ones(Nc,1); -omega_max*ones(Nc,1)];
    ub = [v_max*ones(Nc,1); omega_max*ones(Nc,1)];
    
    % 求解优化问题
    u_opt_vec = fmincon(@(u) cost_function(u, x_current, ref_segment, Q, R, Qf, N, Nc, dt), ...
                        u0, [], [], [], [], lb, ub, [], options);
    
    % 重构控制序列
    u_opt = reshape(u_opt_vec, 2, Nc);
end

%% 代价函数
function J = cost_function(u_vec, x_current, ref_segment, Q, R, Qf, N, Nc, dt)
    % 重构控制序列
    U = reshape(u_vec, 2, Nc);
    
    % 初始化
    x_pred = x_current;
    J = 0;
    
    for i = 1:N
        % 获取当前参考状态
        x_ref = ref_segment(1:3, i);
        u_ref = ref_segment(4:5, i);
        
        if i <= Nc
            % 应用优化控制
            u_current = U(:, i);
        else
            % 超出控制时域，使用参考控制
            u_current = u_ref;
        end
        
        % 线性化系统
        [A, B, O] = linearize_system(x_ref, u_ref);
        
        % 离散化
        Ad = eye(3) + A * dt;
        Bd = B * dt;
        Od = O * dt;
        
        % 状态预测
        x_pred = Ad * x_pred + Bd * u_current + Od;
        
        % 计算代价
        if i < N
            J = J + (x_pred - x_ref)' * Q * (x_pred - x_ref) + ...
                    (u_current - u_ref)' * R * (u_current - u_ref);
        else
            % 终端代价
            J = J + (x_pred - x_ref)' * Qf * (x_pred - x_ref);
        end
    end
end

%% 系统线性化
function [A, B, O] = linearize_system(x_ref, u_ref)
    theta_ref = x_ref(3);
    v_ref = u_ref(1);
    
    A = [0, 0, -v_ref * sin(theta_ref);
         0, 0,  v_ref * cos(theta_ref);
         0, 0,  0];
     
    B = [cos(theta_ref), 0;
         sin(theta_ref), 0;
         0, 1];
     
    O = -A * x_ref;
end

%% 车辆仿真（真实非线性模型）
function x_next = simulate_vehicle(x_current, u_current, dt)
    theta = x_current(3);
    v = u_current(1);
    omega = u_current(2);
    
    % 非线性动力学
    x_next = x_current + dt * [v * cos(theta);
                               v * sin(theta);
                               omega];
end

%% 获取参考轨迹段
function ref_segment = get_reference_trajectory(current_time, dt, N, ref_traj, t_ref)
    ref_segment = zeros(5, N);
    
    for i = 1:N
        future_time = current_time + (i-1)*dt;
        
        % 找到最近的时间索引
        [~, idx] = min(abs(t_ref - future_time));
        idx = min(idx, size(ref_traj, 2));
        
        ref_segment(:, i) = ref_traj(:, idx);
    end
end

%% 实时结果显示
function plot_results(t_history, x_history, ref_traj, t_ref, k)
    figure(1);
    clf;
    
    % 轨迹跟踪
    subplot(2,2,1);
    plot(ref_traj(1,:), ref_traj(2,:), 'r--', 'LineWidth', 2, 'DisplayName', '参考轨迹');
    hold on;
    plot(x_history(1,:), x_history(2,:), 'b-', 'LineWidth', 1.5, 'DisplayName', '实际轨迹');
    plot(x_history(1,end), x_history(2,end), 'bo', 'MarkerSize', 8, 'MarkerFaceColor', 'b');
    
    % 绘制车辆方向
    theta = x_history(3,end);
    L = 0.5;
    dx = L * cos(theta);
    dy = L * sin(theta);
    quiver(x_history(1,end), x_history(2,end), dx, dy, 'g', 'LineWidth', 2, 'MaxHeadSize', 1);
    
    xlabel('x [m]'); ylabel('y [m]');
    title(sprintf('轨迹跟踪 (t = %.1f s)', t_history(end)));
    legend; axis equal; grid on;
    
    % 状态误差
    subplot(2,2,2);
    current_idx = min(k, length(t_ref));
    error = x_history(:,end) - ref_traj(1:3, current_idx);
    bar([1,2,3], error);
    xlabel('状态'); ylabel('误差');
    title('状态误差');
    set(gca, 'XTickLabel', {'x', 'y', '\theta'});
    grid on;
    
    % 控制输入
    subplot(2,2,3);
    plot(t_history(1:end-1), x_history(4,1:end-1), 'b-', 'LineWidth', 1.5);
    hold on;
    plot(t_ref, ref_traj(4,:), 'r--', 'LineWidth', 1);
    xlabel('时间 [s]'); ylabel('速度 [m/s]');
    title('控制输入 - 速度');
    legend('实际', '参考'); grid on;
    
    subplot(2,2,4);
    plot(t_history(1:end-1), x_history(5,1:end-1), 'b-', 'LineWidth', 1.5);
    hold on;
    plot(t_ref, ref_traj(5,:), 'r--', 'LineWidth', 1);
    xlabel('时间 [s]'); ylabel('角速度 [rad/s]');
    title('控制输入 - 角速度');
    legend('实际', '参考'); grid on;
    
    drawnow;
end

%% 最终结果显示
function plot_final_results(t_history, x_history, u_history, ref_traj, t_ref)
    figure(2);
    
    % 轨迹对比
    subplot(2,3,1);
    plot(ref_traj(1,:), ref_traj(2,:), 'r--', 'LineWidth', 2, 'DisplayName', '参考轨迹');
    hold on;
    plot(x_history(1,:), x_history(2,:), 'b-', 'LineWidth', 1.5, 'DisplayName', '实际轨迹');
    xlabel('x [m]'); ylabel('y [m]');
    title('轨迹跟踪结果');
    legend; axis equal; grid on;
    
    % 位置跟踪
    subplot(2,3,2);
    plot(t_ref, ref_traj(1,:), 'r--', 'LineWidth', 1.5, 'DisplayName', 'x_{ref}');
    hold on;
    plot(t_history, x_history(1,:), 'b-', 'LineWidth', 1, 'DisplayName', 'x');
    plot(t_ref, ref_traj(2,:), 'g--', 'LineWidth', 1.5, 'DisplayName', 'y_{ref}');
    plot(t_history, x_history(2,:), 'm-', 'LineWidth', 1, 'DisplayName', 'y');
    xlabel('时间 [s]'); ylabel('位置 [m]');
    title('位置跟踪'); legend; grid on;
    
    % 角度跟踪
    subplot(2,3,3);
    plot(t_ref, ref_traj(3,:), 'r--', 'LineWidth', 1.5, 'DisplayName', '\theta_{ref}');
    hold on;
    plot(t_history, x_history(3,:), 'b-', 'LineWidth', 1, 'DisplayName', '\theta');
    xlabel('时间 [s]'); ylabel('角度 [rad]');
    title('角度跟踪'); legend; grid on;
    
    % 跟踪误差
    subplot(2,3,4);
    pos_error = vecnorm(x_history(1:2,:) - ref_traj(1:2,1:length(t_history)), 2, 1);
    angle_error = abs(x_history(3,:) - ref_traj(3,1:length(t_history)));
    
    plot(t_history, pos_error, 'b-', 'LineWidth', 1.5, 'DisplayName', '位置误差');
    hold on;
    plot(t_history, angle_error, 'r-', 'LineWidth', 1.5, 'DisplayName', '角度误差');
    xlabel('时间 [s]'); ylabel('误差');
    title('跟踪误差'); legend; grid on;
    
    % 控制输入
    subplot(2,3,5);
    plot(t_history(1:end-1), u_history(1,:), 'b-', 'LineWidth', 1.5, 'DisplayName', '速度');
    hold on;
    plot(t_history(1:end-1), u_history(2,:), 'r-', 'LineWidth', 1.5, 'DisplayName', '角速度');
    xlabel('时间 [s]'); ylabel('控制输入');
    title('控制输入历史'); legend; grid on;
    
    % 性能统计
    subplot(2,3,6);
    rmse_pos = sqrt(mean(pos_error.^2));
    rmse_angle = sqrt(mean(angle_error.^2));
    max_pos_error = max(pos_error);
    max_angle_error = max(angle_error);
    
    stats = {sprintf('位置RMSE: %.3f m', rmse_pos);
             sprintf('角度RMSE: %.3f rad', rmse_angle);
             sprintf('最大位置误差: %.3f m', max_pos_error);
             sprintf('最大角度误差: %.3f rad', max_angle_error)};
    
    text(0.1, 0.8, stats, 'FontSize', 12, 'VerticalAlignment', 'top');
    axis off;
    title('性能统计');
    
    fprintf('\n=== MPC轨迹跟踪性能统计 ===\n');
    fprintf('位置RMSE: %.4f m\n', rmse_pos);
    fprintf('角度RMSE: %.4f rad\n', rmse_angle);
    fprintf('最大位置误差: %.4f m\n', max_pos_error);
    fprintf('最大角度误差: %.4f rad\n', max_angle_error);
end