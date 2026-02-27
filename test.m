clc; clear; close all;

%% bag文件读取
bagdata = rosbag('ceil/ceil2-better.bag');

%% ==================== 1. 读取/ekf/ekf_odom ====================
ekf_topic = select(bagdata, 'Topic', '/ekf/ekf_odom');
ekf_msgs = readMessages(ekf_topic, 'DataFormat', 'struct');
ekf_timestamps = ekf_topic.MessageList.Time;

numEkfMsgs = length(ekf_msgs);
fprintf('EKF数据点数: %d\n', numEkfMsgs);
fprintf('EKF时间范围: %.2f - %.2f 秒\n', min(ekf_timestamps), max(ekf_timestamps));

%% ==================== 2. 读取外力数据 ====================
force_topic = select(bagdata, 'Topic', '/controller_node/force_compensation');
force_msgs = readMessages(force_topic, 'DataFormat', 'struct');
force_timestamps = force_topic.MessageList.Time;

numForceMsgs = length(force_msgs);
external_force = zeros(numForceMsgs, 3);

for i = 1:numForceMsgs
    external_force(i, 1) = force_msgs{i}.EstimatedForce.X;
    external_force(i, 2) = force_msgs{i}.EstimatedForce.Y;
    external_force(i, 3) = force_msgs{i}.EstimatedForce.Z;
end

fprintf('外力数据点数: %d\n', numForceMsgs);
fprintf('外力时间范围: %.2f - %.2f 秒\n', min(force_timestamps), max(force_timestamps));

%% ==================== 3. 读取debug_data ====================
debug_topic = select(bagdata, 'Topic', '/controller_node/debug_data');
debug_msgs = readMessages(debug_topic, 'DataFormat', 'struct');
debug_timestamps = debug_topic.MessageList.Time;

numDebugMsgs = length(debug_msgs);
external_moment = zeros(numDebugMsgs, 3);

for i = 1:numDebugMsgs
    if isfield(debug_msgs{i}, 'INDIaddThrustMoment') && ...
       isfield(debug_msgs{i}.INDIaddThrustMoment, 'Data')
        data_array = debug_msgs{i}.INDIaddThrustMoment.Data;
        if length(data_array) >= 3
            external_moment(i, 1) = data_array(2);    % Mx
            external_moment(i, 2) = data_array(3);    % My
            external_moment(i, 3) = data_array(4);    % Mz
        end
    end
end

fprintf('debug数据点数: %d\n', numDebugMsgs);
fprintf('debug时间范围: %.2f - %.2f 秒\n', min(debug_timestamps), max(debug_timestamps));

%% ==================== 4. 时间归一化并设置偏移 ====================
% 将所有时间转换为相对于开始时间的相对时间
start_time = min([ekf_timestamps(1), force_timestamps(1), debug_timestamps(1)]);
ekf_timestamps_norm = ekf_timestamps - start_time;
force_timestamps_norm = force_timestamps - start_time;
debug_timestamps_norm = debug_timestamps - start_time;

% 设置时间偏移量（19秒）
time_offset = 19;

% 应用时间偏移：所有时间减去19秒，使19秒变为0
ekf_timestamps_shifted = ekf_timestamps_norm - time_offset;
force_timestamps_shifted = force_timestamps_norm - time_offset;
debug_timestamps_shifted = debug_timestamps_norm - time_offset;

%% ==================== 5. 设置时间范围（使用偏移后的时间）====================
T1 = 0;  % 原19秒现在对应0秒
T2 = 26; % 原45秒现在对应26秒
dT = 5;

% 裁剪数据（使用偏移后的时间）
force_idx = force_timestamps_shifted >= T1 & force_timestamps_shifted <= T2;
debug_idx = debug_timestamps_shifted >= T1 & debug_timestamps_shifted <= T2;

force_timestamps_plot = force_timestamps_shifted(force_idx);
external_force_plot = external_force(force_idx, :);
debug_timestamps_plot = debug_timestamps_shifted(debug_idx);
external_moment_plot = external_moment(debug_idx, :);

%% ==================== 6. 绘制外力和外力矩（加大字体）====================
figure('Color', 'w', 'Position', [100, 100, 600, 800]);

% 外力图
subplot(2, 1, 1);
plot(force_timestamps_plot, external_force_plot, 'LineWidth', 2);
legend('fx', 'fy', 'fz', 'Location', 'northeast', ...
       'FontName', 'Times New Roman', 'FontSize', 18);  % 从14加大到18
xlim([T1, T2]);
xticks(T1:dT:T2);
ylabel({'External Force [N]'}, 'FontName', 'Times New Roman', 'FontSize', 24);  % 从20加大到24
grid on;

% 设置坐标轴属性
ax1 = gca;
ax1.XAxis.FontSize = 20;  % 从16加大到20
ax1.YAxis.FontSize = 20;  % 从16加大到20
ax1.XAxis.FontName = 'Times New Roman';
ax1.YAxis.FontName = 'Times New Roman';
ax1.XAxis.FontWeight = 'bold';  % 加粗X轴字体
ax1.YAxis.FontWeight = 'bold';  % 加粗Y轴字体
ax1.GridColor = [0.9, 0.9, 0.9];
ax1.GridAlpha = 1.0;
ax1.GridLineStyle = '-';
ax1.GridLineWidth = 0.7;
ax1.LineWidth = 1.5;  % 加粗边框

% 外力矩图
subplot(2, 1, 2);
plot(debug_timestamps_plot, external_moment_plot, 'LineWidth', 2);
legend('τx', 'τy', 'τz', ...
       'Location', 'northeast', 'FontName', 'Times New Roman', 'FontSize', 18);  % 从14加大到18
xlim([T1, T2]);
xticks(T1:dT:T2);
ylabel({'External Moment [Nm]'}, 'FontName', 'Times New Roman', 'FontSize', 24);  % 从20加大到24
xlabel('Time [s]', 'FontName', 'Times New Roman', 'FontSize', 22);  % 从16加大到22
grid on;

% 设置坐标轴属性
ax2 = gca;
ax2.XAxis.FontSize = 20;  % 从16加大到20
ax2.YAxis.FontSize = 20;  % 从16加大到20
ax2.XAxis.FontName = 'Times New Roman';
ax2.YAxis.FontName = 'Times New Roman';
ax2.XAxis.FontWeight = 'bold';  % 加粗X轴字体
ax2.YAxis.FontWeight = 'bold';  % 加粗Y轴字体
ax2.GridColor = [0.9, 0.9, 0.9];
ax2.GridAlpha = 1.0;
ax2.GridLineStyle = '-';
ax2.GridLineWidth = 0.7;
ax2.LineWidth = 1.5;  % 加粗边框

%% ==================== 7. 检查时间对齐（加大字体）====================
figure('Color', 'w', 'Position', [100, 100, 800, 400]);
hold on;
plot(ekf_timestamps_shifted, ones(size(ekf_timestamps_shifted)) * 1, 'b.', 'MarkerSize', 10);
plot(force_timestamps_shifted, ones(size(force_timestamps_shifted)) * 2, 'r.', 'MarkerSize', 10);
plot(debug_timestamps_shifted, ones(size(debug_timestamps_shifted)) * 3, 'g.', 'MarkerSize', 10);
ylim([0, 4]);
yticks([1, 2, 3]);
yticklabels({'/ekf/ekf_odom', '/force_compensation', '/debug_data'});
xlabel('Time [s]', 'FontName', 'Times New Roman', 'FontSize', 18);  % 从14加大到18
title('数据采样时间分布', 'FontName', 'Times New Roman', 'FontSize', 18);  % 从14加大到18
grid on;

% 设置坐标轴属性
ax3 = gca;
ax3.XAxis.FontSize = 16;  % 从12加大到16
ax3.YAxis.FontSize = 16;  % 从12加大到16
ax3.XAxis.FontName = 'Times New Roman';
ax3.YAxis.FontName = 'Times New Roman';
ax3.XAxis.FontWeight = 'bold';  % 加粗X轴字体
ax3.YAxis.FontWeight = 'bold';  % 加粗Y轴字体
ax3.LineWidth = 1.5;  % 加粗边框

%% ==================== 8. 输出统计信息 ====================
fprintf('\n========== 数据统计 ==========\n');
fprintf('EKF数据点数: %d, 采样率: %.2f Hz\n', numEkfMsgs, 1/mean(diff(ekf_timestamps_norm)));
fprintf('外力数据点数: %d, 采样率: %.2f Hz\n', numForceMsgs, 1/mean(diff(force_timestamps_norm)));
fprintf('力矩数据点数: %d, 采样率: %.2f Hz\n', numDebugMsgs, 1/mean(diff(debug_timestamps_norm)));
fprintf('绘图时间范围: %.1f - %.1f 秒（偏移后）\n', T1, T2);
fprintf('原始时间范围: %.1f - %.1f 秒\n', T1+time_offset, T2+time_offset);

fprintf('\n外力统计:\n');
fprintf('  fx: 均值 = %.4f N, 范围 [%.4f, %.4f]\n', ...
    mean(external_force_plot(:,1)), min(external_force_plot(:,1)), max(external_force_plot(:,1)));
fprintf('  fy: 均值 = %.4f N, 范围 [%.4f, %.4f]\n', ...
    mean(external_force_plot(:,2)), min(external_force_plot(:,2)), max(external_force_plot(:,2)));
fprintf('  fz: 均值 = %.4f N, 范围 [%.4f, %.4f]\n', ...
    mean(external_force_plot(:,3)), min(external_force_plot(:,3)), max(external_force_plot(:,3)));

fprintf('\n外力矩统计:\n');
fprintf('  τx: 均值 = %.6f Nm, 范围 [%.6f, %.6f]\n', ...
    mean(external_moment_plot(:,1)), min(external_moment_plot(:,1)), max(external_moment_plot(:,1)));
fprintf('  τy: 均值 = %.6f Nm, 范围 [%.6f, %.6f]\n', ...
    mean(external_moment_plot(:,2)), min(external_moment_plot(:,2)), max(external_moment_plot(:,2)));
fprintf('  τz: 均值 = %.6f Nm, 范围 [%.6f, %.6f]\n', ...
    mean(external_moment_plot(:,3)), min(external_moment_plot(:,3)), max(external_moment_plot(:,3)));