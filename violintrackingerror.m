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

% 从有INDI的bag提取数据（使用共同时间基准）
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

%% ==================== 绘制小提琴图 ====================
figure('Color', 'w', 'Position', [100, 100, 1500, 600]);

% 颜色定义
colors = [0.2, 0.2, 0.8;  % 蓝色 for w/o INDI
          0.8, 0.2, 0.2];  % 红色 for w/ INDI

% 低位置
subplot(1, 3, 1);
violin_data = {};
violin_names = {};
violin_colors = [];

if ~isempty(errors_noindi_low)
    violin_data{1} = errors_noindi_low;
    violin_names{1} = 'w/o INDI';
    violin_colors(1,:) = colors(1,:);
end
if ~isempty(errors_indi_low)
    violin_data{end+1} = errors_indi_low;
    violin_names{end+1} = 'w/ INDI';
    violin_colors(end+1,:) = colors(2,:);
end

if ~isempty(violin_data)
    violinplot_custom(violin_data, violin_names, violin_colors);
    ylabel({'Tracking Error'; '[m]'}, 'FontName', 'Times New Roman', 'FontSize', 16);
    title({'Low Position', sprintf('w/ INDI: %.1f-%.1fs, w/o INDI: %.1f-%.1fs', ...
        time_ranges_indi.low(1), time_ranges_indi.low(2), ...
        time_ranges_noindi.low(1), time_ranges_noindi.low(2))}, ...
        'FontName', 'Times New Roman', 'FontSize', 12);
    grid on;
    
    % 添加样本数
    text(1, 0.095, sprintf('n=%d\nμ=%.3f', length(errors_noindi_low), mean(errors_noindi_low)), ...
        'HorizontalAlignment', 'center', 'FontSize', 9, 'FontName', 'Times New Roman');
    text(2, 0.095, sprintf('n=%d\nμ=%.3f', length(errors_indi_low), mean(errors_indi_low)), ...
        'HorizontalAlignment', 'center', 'FontSize', 9, 'FontName', 'Times New Roman');
end

% 中位置
subplot(1, 3, 2);
violin_data = {};
violin_names = {};
violin_colors = [];

if ~isempty(errors_noindi_mid)
    violin_data{1} = errors_noindi_mid;
    violin_names{1} = 'w/o INDI';
    violin_colors(1,:) = colors(1,:);
end
if ~isempty(errors_indi_mid)
    violin_data{end+1} = errors_indi_mid;
    violin_names{end+1} = 'w/ INDI';
    violin_colors(end+1,:) = colors(2,:);
end

if ~isempty(violin_data)
    violinplot_custom(violin_data, violin_names, violin_colors);
    ylabel({'Tracking Error'; '[m]'}, 'FontName', 'Times New Roman', 'FontSize', 16);
    title({'Mid Position', sprintf('w/ INDI: %.1f-%.1fs, w/o INDI: %.1f-%.1fs', ...
        time_ranges_indi.mid(1), time_ranges_indi.mid(2), ...
        time_ranges_noindi.mid(1), time_ranges_noindi.mid(2))}, ...
        'FontName', 'Times New Roman', 'FontSize', 12);
    grid on;
    
    text(1, 0.095, sprintf('n=%d\nμ=%.3f', length(errors_noindi_mid), mean(errors_noindi_mid)), ...
        'HorizontalAlignment', 'center', 'FontSize', 9, 'FontName', 'Times New Roman');
    text(2, 0.095, sprintf('n=%d\nμ=%.3f', length(errors_indi_mid), mean(errors_indi_mid)), ...
        'HorizontalAlignment', 'center', 'FontSize', 9, 'FontName', 'Times New Roman');
end

% 高位置
subplot(1, 3, 3);
violin_data = {};
violin_names = {};
violin_colors = [];

if ~isempty(errors_noindi_high)
    violin_data{1} = errors_noindi_high;
    violin_names{1} = 'w/o INDI';
    violin_colors(1,:) = colors(1,:);
end
if ~isempty(errors_indi_high)
    violin_data{end+1} = errors_indi_high;
    violin_names{end+1} = 'w/ INDI';
    violin_colors(end+1,:) = colors(2,:);
end

if ~isempty(violin_data)
    violinplot_custom(violin_data, violin_names, violin_colors);
    ylabel({'Tracking Error'; '[m]'}, 'FontName', 'Times New Roman', 'FontSize', 16);
    title({'High Position', sprintf('w/ INDI: %.1f-%.1fs, w/o INDI: %.1f-%.1fs', ...
        time_ranges_indi.high(1), time_ranges_indi.high(2), ...
        time_ranges_noindi.high(1), time_ranges_noindi.high(2))}, ...
        'FontName', 'Times New Roman', 'FontSize', 12);
    xlabel('Configuration', 'FontName', 'Times New Roman', 'FontSize', 14);
    grid on;
    
    pos = 1;
    if ~isempty(errors_noindi_high)
        text(pos, 0.095, sprintf('n=%d\nμ=%.3f', length(errors_noindi_high), mean(errors_noindi_high)), ...
            'HorizontalAlignment', 'center', 'FontSize', 9, 'FontName', 'Times New Roman');
        pos = pos + 1;
    end
    if ~isempty(errors_indi_high)
        text(pos, 0.095, sprintf('n=%d\nμ=%.3f', length(errors_indi_high), mean(errors_indi_high)), ...
            'HorizontalAlignment', 'center', 'FontSize', 9, 'FontName', 'Times New Roman');
    end
end

% 设置所有子图的共同属性
for i = 1:3
    subplot(1, 3, i);
    ax = gca;
    ax.XAxis.FontSize = 14;
    ax.YAxis.FontSize = 14;
    ax.XAxis.FontName = 'Times New Roman';
    ax.YAxis.FontName = 'Times New Roman';
    ax.GridColor = [0.9, 0.9, 0.9];
    ax.GridAlpha = 1.0;
    ax.GridLineStyle = '-';
    ax.GridLineWidth = 0.5;
    ylim([0, 0.1]);
    yticks(0:0.02:0.1);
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

function violinplot_custom(data, names, colors)
    % 自定义小提琴图绘制函数
    % data: cell数组，每个元素是一个数据向量
    % names: 每个小提琴的名称
    % colors: 每个小提琴的颜色
    
    num_violins = length(data);
    violin_width = 0.5;
    
    for i = 1:num_violins
        % 获取当前数据
        current_data = data{i};
        if isempty(current_data)
            continue;
        end
        
        % 计算核密度估计
        [f, xi] = ksdensity(current_data, 'Support', [0, inf]);
        
        % 确保f和xi是列向量
        f = f(:);
        xi = xi(:);
        
        % 归一化密度值，使最大宽度为violin_width
        f = f / max(f) * violin_width / 2;
        
        % 创建完整的小提琴形状的x坐标
        x_left = i - f;
        x_right = i + f;
        
        % 创建完整的轮廓
        x_contour = [x_left; flipud(x_right)];
        y_contour = [xi; flipud(xi)];
        
        % 绘制填充的小提琴
        patch(x_contour, y_contour, colors(i,:), ...
            'FaceAlpha', 0.3, 'EdgeColor', colors(i,:), 'EdgeAlpha', 0.5, 'LineWidth', 0.5);
        hold on;
        
        % 计算统计量
        q1 = prctile(current_data, 25);
        q2 = median(current_data);
        q3 = prctile(current_data, 75);
        mean_val = mean(current_data);
        
        % 找到q1, q2, q3, mean在密度估计中的位置
        [~, idx_q1] = min(abs(xi - q1));
        [~, idx_q2] = min(abs(xi - q2));
        [~, idx_q3] = min(abs(xi - q3));
        [~, idx_mean] = min(abs(xi - mean_val));
        
        % 绘制中位线（横跨整个宽度）
        line([i - f(idx_q2), i + f(idx_q2)], [q2, q2], ...
            'Color', colors(i,:), 'LineWidth', 2.5);
        
        % 绘制四分位线（横跨整个宽度）
        line([i - f(idx_q1), i + f(idx_q1)], [q1, q1], ...
            'Color', colors(i,:), 'LineWidth', 1.5, 'LineStyle', '--');
        line([i - f(idx_q3), i + f(idx_q3)], [q3, q3], ...
            'Color', colors(i,:), 'LineWidth', 1.5, 'LineStyle', '--');
        
        % 绘制均值点（用小圆圈标记）
        plot(i, mean_val, 'o', 'Color', colors(i,:), ...
            'MarkerSize', 8, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', colors(i,:), 'LineWidth', 1.5);
        
        % 在均值点位置也画一条细线
        line([i - f(idx_mean)*0.6, i + f(idx_mean)*0.6], [mean_val, mean_val], ...
            'Color', colors(i,:), 'LineWidth', 1, 'LineStyle', ':');
    end
    
    % 设置x轴标签
    set(gca, 'XTick', 1:num_violins, 'XTickLabel', names);
    xlim([0, num_violins + 1]);
    
    % 设置y轴范围
    ylim([0, 0.1]);
    yticks(0:0.02:0.1);
end