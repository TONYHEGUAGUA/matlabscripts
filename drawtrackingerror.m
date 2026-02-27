clc; clear; close all;

%% ==================== 读取两个bag文件 ====================
% 有INDI的bag
bagdata_indi = rosbag('ceil/ceil2-better.bag');
% 无INDI的bag
bagdata_noindi = rosbag('ceil/ceil3-noindi.bag');

%% ==================== 定义时间范围 ====================
% ceil2-better.bag (有INDI)
time_ranges_indi = struct(...
    'low', [18, 24], ...    % 低位置: 18s-24s
    'mid', [30, 35], ...    % 中位置: 30s-35s
    'high', [40, 45]);      % 高位置: 40s-45s

% ceil3-noindi.bag (无INDI)
time_ranges_noindi = struct(...
    'low', [18, 20], ...    % 低位置: 18s-20s
    'mid', [25, 30], ...    % 中位置: 25s-30s
    'high', [35, 42]);      % 高位置: 35s-42s

%% ==================== 首先查看时间戳信息用于调试 ====================
fprintf('========== 调试信息 ==========\n');

% 查看有INDI的bag的时间信息
ekf_topic_indi = select(bagdata_indi, 'Topic', '/ekf/ekf_odom');
ekf_timestamps_indi = ekf_topic_indi.MessageList.Time;
fprintf('有INDI - EKF原始时间范围: %.2f - %.2f 秒\n', min(ekf_timestamps_indi), max(ekf_timestamps_indi));

debug_topic_indi = select(bagdata_indi, 'Topic', '/controller_node/debug_data');
debug_timestamps_indi = debug_topic_indi.MessageList.Time;
fprintf('有INDI - Debug原始时间范围: %.2f - %.2f 秒\n', min(debug_timestamps_indi), max(debug_timestamps_indi));

% 使用共同的起始时间（取两个topic的最小值作为参考点）
common_start_indi = min([ekf_timestamps_indi(1), debug_timestamps_indi(1)]);
ekf_rel_indi = ekf_timestamps_indi - common_start_indi;
debug_rel_indi = debug_timestamps_indi - common_start_indi;
fprintf('有INDI - EKF相对时间范围: %.2f - %.2f 秒\n', min(ekf_rel_indi), max(ekf_rel_indi));
fprintf('有INDI - Debug相对时间范围: %.2f - %.2f 秒\n', min(debug_rel_indi), max(debug_rel_indi));

fprintf('\n');

% 查看无INDI的bag的时间信息
ekf_topic_noindi = select(bagdata_noindi, 'Topic', '/ekf/ekf_odom');
ekf_timestamps_noindi = ekf_topic_noindi.MessageList.Time;
fprintf('无INDI - EKF原始时间范围: %.2f - %.2f 秒\n', min(ekf_timestamps_noindi), max(ekf_timestamps_noindi));

debug_topic_noindi = select(bagdata_noindi, 'Topic', '/controller_node/debug_data');
debug_timestamps_noindi = debug_topic_noindi.MessageList.Time;
fprintf('无INDI - Debug原始时间范围: %.2f - %.2f 秒\n', min(debug_timestamps_noindi), max(debug_timestamps_noindi));

% 使用共同的起始时间
common_start_noindi = min([ekf_timestamps_noindi(1), debug_timestamps_noindi(1)]);
ekf_rel_noindi = ekf_timestamps_noindi - common_start_noindi;
debug_rel_noindi = debug_timestamps_noindi - common_start_noindi;
fprintf('无INDI - EKF相对时间范围: %.2f - %.2f 秒\n', min(ekf_rel_noindi), max(ekf_rel_noindi));
fprintf('无INDI - Debug相对时间范围: %.2f - %.2f 秒\n', min(debug_rel_noindi), max(debug_rel_noindi));

fprintf('\n========== 开始提取数据 ==========\n');

%% ==================== 提取数据（使用共同的时间基准）====================
fprintf('正在处理有INDI的数据...\n');

% 从有INDI的bag提取数据（使用共同时间基准）Low Position
[timestamps_indi, positions_indi, ref_data_indi] = extract_positions_and_ref_common(bagdata_indi);

fprintf('有INDI - 总数据点数: %d\n', length(timestamps_indi));
fprintf('有INDI - 时间范围: %.2f - %.2f 秒\n', min(timestamps_indi), max(timestamps_indi));

% 检查各时间段的数据
fprintf('\n有INDI - 各时间段数据统计:\n');
check_time_range(timestamps_indi, positions_indi, ref_data_indi, time_ranges_indi.low, '低位置');
check_time_range(timestamps_indi, positions_indi, ref_data_indi, time_ranges_indi.mid, '中位置');
check_time_range(timestamps_indi, positions_indi, ref_data_indi, time_ranges_indi.high, '高位置');

% 计算各时间段的误差
errors_indi_low = compute_errors(timestamps_indi, positions_indi, ref_data_indi, time_ranges_indi.low);
errors_indi_mid = compute_errors(timestamps_indi, positions_indi, ref_data_indi, time_ranges_indi.mid);
errors_indi_high = compute_errors(timestamps_indi, positions_indi, ref_data_indi, time_ranges_indi.high);

fprintf('\n有INDI - 误差数据点数:\n');
fprintf('  低位置: %d\n', length(errors_indi_low));
fprintf('  中位置: %d\n', length(errors_indi_mid));
fprintf('  高位置: %d\n', length(errors_indi_high));

fprintf('\n正在处理无INDI的数据...\n');

% 从无INDI的bag提取数据（使用共同时间基准）
[timestamps_noindi, positions_noindi, ref_data_noindi] = extract_positions_and_ref_common(bagdata_noindi);

fprintf('无INDI - 总数据点数: %d\n', length(timestamps_noindi));
fprintf('无INDI - 时间范围: %.2f - %.2f 秒\n', min(timestamps_noindi), max(timestamps_noindi));

% 检查各时间段的数据
fprintf('\n无INDI - 各时间段数据统计:\n');
check_time_range(timestamps_noindi, positions_noindi, ref_data_noindi, time_ranges_noindi.low, '低位置');
check_time_range(timestamps_noindi, positions_noindi, ref_data_noindi, time_ranges_noindi.mid, '中位置');
check_time_range(timestamps_noindi, positions_noindi, ref_data_noindi, time_ranges_noindi.high, '高位置');

% 计算各时间段的误差
errors_noindi_low = compute_errors(timestamps_noindi, positions_noindi, ref_data_noindi, time_ranges_noindi.low);
errors_noindi_mid = compute_errors(timestamps_noindi, positions_noindi, ref_data_noindi, time_ranges_noindi.mid);
errors_noindi_high = compute_errors(timestamps_noindi, positions_noindi, ref_data_noindi, time_ranges_noindi.high);

fprintf('\n无INDI - 误差数据点数:\n');
fprintf('  低位置: %d\n', length(errors_noindi_low));
fprintf('  中位置: %d\n', length(errors_noindi_mid));
fprintf('  高位置: %d\n', length(errors_noindi_high));

%% ==================== 绘制箱线图 ====================
figure('Color', 'w', 'Position', [100, 100, 1280, 400]);

% 颜色定义 - 改为绿色和黄色
colors = [0.2, 0.7, 0.2;  % 绿色 for NMPC
          1.0, 0.8, 0.0];  % 黄色 for Proposed

% 低位置
subplot(1, 3, 1);
hold on;
boxplot_data = {};
boxplot_positions = [];
boxplot_colors = [];

if ~isempty(errors_noindi_low)
    boxplot_data{end+1} = errors_noindi_low;
    boxplot_positions = [boxplot_positions, 1];
    boxplot_colors = [boxplot_colors; colors(1,:)];
end
if ~isempty(errors_indi_low)
    boxplot_data{end+1} = errors_indi_low;
    boxplot_positions = [boxplot_positions, 2];
    boxplot_colors = [boxplot_colors; colors(2,:)];
end

if ~isempty(boxplot_data)
    boxplot_custom(boxplot_data, boxplot_positions, boxplot_colors);
    ylabel({'Tracking Error [m]'}, 'FontName', 'Times New Roman', 'FontSize', 40);
    grid on;
    
    % 设置x轴标签
    xticks([1, 2]);
    xticklabels({'NMPC', 'Proposed'});
    
    % 添加样本数和均值
    text(1, 0.095, sprintf('n=%d\nμ=%.3f', length(errors_noindi_low), mean(errors_noindi_low)), ...
        'HorizontalAlignment', 'center', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'bold');
    text(2, 0.095, sprintf('n=%d\nμ=%.3f', length(errors_indi_low), mean(errors_indi_low)), ...
        'HorizontalAlignment', 'center', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'bold');
end

% 中位置
subplot(1, 3, 2);
hold on;
boxplot_data = {};
boxplot_positions = [];
boxplot_colors = [];

if ~isempty(errors_noindi_mid)
    boxplot_data{end+1} = errors_noindi_mid;
    boxplot_positions = [boxplot_positions, 1];
    boxplot_colors = [boxplot_colors; colors(1,:)];
end
if ~isempty(errors_indi_mid)
    boxplot_data{end+1} = errors_indi_mid;
    boxplot_positions = [boxplot_positions, 2];
    boxplot_colors = [boxplot_colors; colors(2,:)];
end

if ~isempty(boxplot_data)
    boxplot_custom(boxplot_data, boxplot_positions, boxplot_colors);
    ylabel({'Tracking Error [m]'}, 'FontName', 'Times New Roman', 'FontSize', 40);
    grid on;
    
    xticks([1, 2]);
    xticklabels({'NMPC', 'Proposed'});
    
    text(1, 0.095, sprintf('n=%d\nμ=%.3f', length(errors_noindi_mid), mean(errors_noindi_mid)), ...
        'HorizontalAlignment', 'center', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'bold');
    text(2, 0.095, sprintf('n=%d\nμ=%.3f', length(errors_indi_mid), mean(errors_indi_mid)), ...
        'HorizontalAlignment', 'center', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'bold');
end

% 高位置
subplot(1, 3, 3);
hold on;
boxplot_data = {};
boxplot_positions = [];
boxplot_colors = [];

if ~isempty(errors_noindi_high)
    boxplot_data{end+1} = errors_noindi_high;
    boxplot_positions = [boxplot_positions, 1];
    boxplot_colors = [boxplot_colors; colors(1,:)];
end
if ~isempty(errors_indi_high)
    boxplot_data{end+1} = errors_indi_high;
    boxplot_positions = [boxplot_positions, 2];
    boxplot_colors = [boxplot_colors; colors(2,:)];
end

if ~isempty(boxplot_data)
    boxplot_custom(boxplot_data, boxplot_positions, boxplot_colors);
    ylabel({'Tracking Error [m]'}, 'FontName', 'Times New Roman', 'FontSize', 40);
    %xlabel('Configuration', 'FontName', 'Times New Roman', 'FontSize', 14);
    grid on;
    
    xticks([1, 2]);
    xticklabels({'NMPC', 'Proposed'});
    
    pos = 1;
    if ~isempty(errors_noindi_high)
        text(pos, 0.095, sprintf('n=%d\nμ=%.3f', length(errors_noindi_high), mean(errors_noindi_high)), ...
            'HorizontalAlignment', 'center', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'bold');
        pos = pos + 1;
    end
    if ~isempty(errors_indi_high)
        text(pos, 0.095, sprintf('n=%d\nμ=%.3f', length(errors_indi_high), mean(errors_indi_high)), ...
            'HorizontalAlignment', 'center', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'bold');
    end
end

% 设置所有子图的共同属性 - 加大字体、加粗边框
for i = 1:3
    subplot(1, 3, i);
    ax = gca;
    
    % 加大坐标轴字体（覆盖整行整列）
    ax.XAxis.FontSize = 18;  % 加大到24
    ax.YAxis.FontSize = 18;  % 加大到24
    ax.XAxis.FontName = 'Times New Roman';
    ax.YAxis.FontName = 'Times New Roman';
    ax.XAxis.FontWeight = 'bold';  % 加粗X轴字体
    ax.YAxis.FontWeight = 'bold';  % 加粗Y轴字体

    % 单独设置Y轴标签（标题）的字体大小 - 关键修改
    ylh = ylabel(ax, {'Tracking Error [m]'});
    set(ylh, 'FontName', 'Times New Roman', 'FontSize', 24, 'FontWeight', 'bold');  % 这里单独设置标签大小
    
    % 设置全包围边框并加粗
    ax.Box = 'on';
    ax.LineWidth = 2.5;  % 加粗边框到2.5
    
    % 网格线设置
    ax.GridColor = [0.8, 0.8, 0.8];
    ax.GridAlpha = 0.8;
    ax.GridLineStyle = '-';
    ax.GridLineWidth = 1;  % 网格线加粗到1
    
    ylim([0, 0.08]);
    yticks(0:0.02:0.1);
    xlim([0.5, 2.5]);
end

%% ==================== 输出统计信息 ====================
fprintf('\n========== 误差统计 ==========\n');

if ~isempty(errors_noindi_low) && ~isempty(errors_indi_low)
    fprintf('\n【低位置】\n');
    fprintf('  无INDI: 均值 = %.4f m, 中位数 = %.4f m, 标准差 = %.4f m, 点数=%d\n', ...
        mean(errors_noindi_low), median(errors_noindi_low), std(errors_noindi_low), length(errors_noindi_low));
    fprintf('  有INDI: 均值 = %.4f m, 中位数 = %.4f m, 标准差 = %.4f m, 点数=%d\n', ...
        mean(errors_indi_low), median(errors_indi_low), std(errors_indi_low), length(errors_indi_low));
    fprintf('  改善率: %.2f%%\n', (mean(errors_noindi_low) - mean(errors_indi_low)) / mean(errors_noindi_low) * 100);
end

if ~isempty(errors_noindi_mid) && ~isempty(errors_indi_mid)
    fprintf('\n【中位置】\n');
    fprintf('  无INDI: 均值 = %.4f m, 中位数 = %.4f m, 标准差 = %.4f m, 点数=%d\n', ...
        mean(errors_noindi_mid), median(errors_noindi_mid), std(errors_noindi_mid), length(errors_noindi_mid));
    fprintf('  有INDI: 均值 = %.4f m, 中位数 = %.4f m, 标准差 = %.4f m, 点数=%d\n', ...
        mean(errors_indi_mid), median(errors_indi_mid), std(errors_indi_mid), length(errors_indi_mid));
    fprintf('  改善率: %.2f%%\n', (mean(errors_noindi_mid) - mean(errors_indi_mid)) / mean(errors_noindi_mid) * 100);
end

if ~isempty(errors_noindi_high)
    fprintf('\n【高位置】\n');
    fprintf('  无INDI: 均值 = %.4f m, 中位数 = %.4f m, 标准差 = %.4f m, 点数=%d\n', ...
        mean(errors_noindi_high), median(errors_noindi_high), std(errors_noindi_high), length(errors_noindi_high));
    if ~isempty(errors_indi_high)
        fprintf('  有INDI: 均值 = %.4f m, 中位数 = %.4f m, 标准差 = %.4f m, 点数=%d\n', ...
            mean(errors_indi_high), median(errors_indi_high), std(errors_indi_high), length(errors_indi_high));
        fprintf('  改善率: %.2f%%\n', (mean(errors_noindi_high) - mean(errors_indi_high)) / mean(errors_noindi_high) * 100);
    else
        fprintf('  有INDI: 无数据\n');
    end
end

%% ==================== 函数定义 =====================

function [timestamps, positions, ref_data] = extract_positions_and_ref_common(bagdata)
    % 读取EKF数据（实际位置）
    ekf_topic = select(bagdata, 'Topic', '/ekf/ekf_odom');
    ekf_msgs = readMessages(ekf_topic, 'DataFormat', 'struct');
    
    numEkfMsgs = length(ekf_msgs);
    ekf_timestamps = ekf_topic.MessageList.Time;
    ekf_positions = zeros(numEkfMsgs, 2); % [x, y]
    
    for i = 1:numEkfMsgs
        ekf_positions(i, 1) = ekf_msgs{i}.Pose.Pose.Position.X;
        ekf_positions(i, 2) = ekf_msgs{i}.Pose.Pose.Position.Y;
    end
    
    % 读取debug_data（参考位置）
    debug_topic = select(bagdata, 'Topic', '/controller_node/debug_data');
    debug_msgs = readMessages(debug_topic, 'DataFormat', 'struct');
    
    numDebugMsgs = length(debug_msgs);
    debug_timestamps = debug_topic.MessageList.Time;
    ref_positions = zeros(numDebugMsgs, 2); % [ref_x, ref_y]
    
    for i = 1:numDebugMsgs
        if isfield(debug_msgs{i}, 'ref_pos') && ~isempty(debug_msgs{i}.ref_pos)
            ref_positions(i, 1) = debug_msgs{i}.ref_pos(1).X;  % ref_x
            ref_positions(i, 2) = debug_msgs{i}.ref_pos(1).Y;  % ref_y
        end
    end
    
    % 使用共同的起始时间
    common_start = min([ekf_timestamps(1), debug_timestamps(1)]);
    timestamps = ekf_timestamps - common_start;
    
    % 将debug数据保存在结构体中返回（也使用共同时间基准）
    ref_data = struct(...
        'timestamps', debug_timestamps - common_start, ...
        'values', ref_positions);
    
    % 返回位置数据
    positions = ekf_positions;
end

function check_time_range(timestamps, positions, ref_data, time_range, name)
    start_time = time_range(1);
    end_time = time_range(2);
    
    pos_count = sum(timestamps >= start_time & timestamps <= end_time);
    ref_count = sum(ref_data.timestamps >= start_time & ref_data.timestamps <= end_time);
    
    fprintf('  %s: EKF点数=%d, Debug点数=%d\n', name, pos_count, ref_count);
    
    % 如果Debug点数为0，显示Debug时间范围
    if ref_count == 0
        fprintf('    Debug时间范围: %.2f - %.2f\n', min(ref_data.timestamps), max(ref_data.timestamps));
    end
end

function errors = compute_errors(timestamps, positions, ref_data, time_range)
    start_time = time_range(1);
    end_time = time_range(2);
    
    % 找到实际位置在时间范围内的索引
    pos_idx = timestamps >= start_time & timestamps <= end_time;
    pos_timestamps_trim = timestamps(pos_idx);
    pos_values_trim = positions(pos_idx, :);
    
    % 找到参考位置在时间范围内的索引
    ref_timestamps = ref_data.timestamps;
    ref_values = ref_data.values;
    ref_idx = ref_timestamps >= start_time & ref_timestamps <= end_time;
    ref_timestamps_trim = ref_timestamps(ref_idx);
    ref_values_trim = ref_values(ref_idx, :);
    
    % 如果某个时间段没有数据，返回空数组
    if isempty(pos_timestamps_trim) || isempty(ref_timestamps_trim)
        errors = [];
        return;
    end
    
    % 计算每个实际位置点对应的误差
    errors = zeros(length(pos_timestamps_trim), 1);
    
    for i = 1:length(pos_timestamps_trim)
        current_time = pos_timestamps_trim(i);
        
        % 找到最接近的参考时间点
        [~, closest_idx] = min(abs(ref_timestamps_trim - current_time));
        
        % 计算XY平面上的距离误差
        dx = pos_values_trim(i, 1) - ref_values_trim(closest_idx, 1);
        dy = pos_values_trim(i, 2) - ref_values_trim(closest_idx, 2);
        errors(i) = sqrt(dx^2 + dy^2);
    end
end

function boxplot_custom(data, positions, colors)
    % 自定义箱线图绘制函数
    % data: cell数组，每个元素是一个数据向量
    % positions: 每个箱线图的位置
    % colors: 每个箱线图的颜色
    
    box_width = 0.4;
    
    for i = 1:length(data)
        current_data = data{i};
        pos = positions(i);
        color = colors(i,:);
        
        % 计算统计量
        q1 = prctile(current_data, 25);
        q2 = median(current_data);
        q3 = prctile(current_data, 75);
        iqr_val = q3 - q1;
        
        % 计算须线范围（不包含异常值）
        lower_whisker = max(min(current_data), q1 - 1.5*iqr_val);
        upper_whisker = min(max(current_data), q3 + 1.5*iqr_val);
        
        % 绘制箱体（填充颜色）- 加粗边框
        rectangle('Position', [pos - box_width/2, q1, box_width, iqr_val], ...
            'EdgeColor', 'k', 'FaceColor', color, 'LineWidth', 2.5);  % 线宽从1.5改为2.5
        
        % 绘制中位线（黑色）- 加粗
        line([pos - box_width/2, pos + box_width/2], [q2, q2], ...
            'Color', 'k', 'LineWidth', 3.5);  % 线宽从2改为3.5
        
        % 绘制下须线 - 加粗
        line([pos, pos], [q1, lower_whisker], 'Color', 'k', 'LineWidth', 2.5);  % 线宽从1.5改为2.5
        line([pos - box_width/4, pos + box_width/4], [lower_whisker, lower_whisker], ...
            'Color', 'k', 'LineWidth', 2.5);  % 线宽从1.5改为2.5
        
        % 绘制上须线 - 加粗
        line([pos, pos], [q3, upper_whisker], 'Color', 'k', 'LineWidth', 2.5);  % 线宽从1.5改为2.5
        line([pos - box_width/4, pos + box_width/4], [upper_whisker, upper_whisker], ...
            'Color', 'k', 'LineWidth', 2.5);  % 线宽从1.5改为2.5
        
        % 不绘制异常值（直接跳过）
        
        % 绘制均值点 - 红色正十字，加大尺寸
        plot(pos, mean(current_data), '+', 'Color', 'r', ...
            'MarkerSize', 14, 'LineWidth', 3);  % 尺寸从10改为14，线宽从2改为3
    end
end