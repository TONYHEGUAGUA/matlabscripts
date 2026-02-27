% 计算推力
% kf = 1.41e-08;
% time_offset = 1746515594.91191;
% thrust_data = rpmdata(:, 2:4).^2 * kf;
%横坐标（时间）修改
T1 = 0;
T2 = 25;
dT = 5;
% timestamps(:,1) = timestamps(:,1)-25;

% 可视化数据
% 创建一个图形窗口，设置大小和位置
figure('Color', 'w', 'Position', [100, 100, 600, 600]); % [left, bottom, width, height]

% 第一张图：推力
% subplot(4, 1, 1);
% h1 = plot(timestamps, thrust_data, 'LineWidth', 1.5); % 修改线条粗细
% legend('\itT_0', '\itT_1', '\itT_2', 'Location', 'northeast', 'FontName', 'Times New Roman', 'FontSize', 9);
% xlim([T1, T2]); % 设置x轴范围
% xticks(T1:dT:T2); % 设置x轴刻度
% ylim([-2, 8]); % 设置y轴范围
% yticks(-2:2:10); % 设置y轴刻度
% % 设置 X 轴和 Y 轴刻度的字体和大小
% ax1 = gca;
% ax1.XAxis.FontSize = 10; % X 轴刻度字体大小
% ax1.YAxis.FontSize = 10; % Y 轴刻度字体大小
% ax1.XAxis.FontName = 'Times New Roman'; % X 轴刻度字体
% ax1.YAxis.FontName = 'Times New Roman'; % Y 轴刻度字体
% ylabel({'Thrust'; '[\itN\rm]'}, 'FontName', 'Times New Roman', 'FontSize', 12);
% grid on; % 打开网格
% ax1.GridColor = [0.9, 0.9, 0.9]; % 设置网格颜色为灰色
% ax1.GridAlpha = 1.0; % 设置网格透明度
% ax1.GridLineStyle = '-'; % 设置网格线样式

% ax1.GridLineWidth = 0.7; % 设置网格线粗细

% % 第二张图：位置
subplot(3, 1, 1);
h2 = plot(timestamps, positions(:, 1:3), 'LineWidth', 2); % 修改线条粗细
legend('\itx_{}', '\ity_{}', '\itz_{}', 'Location', 'northeast', 'FontName', 'Times New Roman', 'FontSize', 14);
xlim([T1, T2]); % 设置x轴范围
xticks(T1:dT:T2); % 设置x轴刻度
ylim([-0.5, 1.5]); % 设置y轴范围
yticks(-0.5:0.5:1.5); % 设置y轴刻度
% 设置 X 轴和 Y 轴刻度的字体和大小
ax2 = gca;
ax2.XAxis.FontSize = 16; % X 轴刻度字体大小
ax2.YAxis.FontSize = 16; % Y 轴刻度字体大小
ax2.XAxis.FontName = 'Times New Roman'; % X 轴刻度字体
ax2.YAxis.FontName = 'Times New Roman'; % Y 轴刻度字体
ylabel({'Position'; '[\itm\rm]'}, 'FontName', 'Times New Roman', 'FontSize', 20);
grid on; % 打开网格
ax2.GridColor = [0.9, 0.9, 0.9]; % 设置网格颜色为灰色
ax2.GridAlpha = 1.0; % 设置网格透明度
ax2.GridLineStyle = '-'; % 设置网格线样式
% % ax2.GridLineWidth = 0.7; % 设置网格线粗细
% 绘制矩形时添加此属性
patch_h = patch([5, 20, 20, 5], [1.5, 1.5, -0.5, -0.5], ...  
    [0.9, 0.8, 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.5, ...
    'HandleVisibility', 'off');  % 不显示在图例中

% 第二张图：线速度
% subplot(4, 1, 2);
% h2 = plot(timestamps, velocity(:, 1:3), 'LineWidth', 1.5); % 修改线条粗细
% legend('\itv_x', '\itv_y', '\itv_z', 'Location', 'northeast', 'FontName', 'Times New Roman', 'FontSize', 9);
% xlim([T1, T2]); % 设置x轴范围
% xticks(T1:dT:T2); % 设置x轴刻度
% ylim([-2, 2]); % 设置y轴范围
% yticks(-2:1:2); % 设置y轴刻度
% % 设置 X 轴和 Y 轴刻度的字体和大小
% ax2 = gca;
% ax2.XAxis.FontSize = 10; % X 轴刻度字体大小
% ax2.YAxis.FontSize = 10; % Y 轴刻度字体大小
% ax2.XAxis.FontName = 'Times New Roman'; % X 轴刻度字体
% ax2.YAxis.FontName = 'Times New Roman'; % Y 轴刻度字体
% ylabel({'Velocity'; '[\itm/s\rm]'}, 'FontName', 'Times New Roman', 'FontSize', 12);
% grid on; % 打开网格
% ax2.GridColor = [0.9, 0.9, 0.9]; % 设置网格颜色为灰色
% ax2.GridAlpha = 1.0; % 设置网格透明度
% ax2.GridLineStyle = '-'; % 设置网格线样式
% ax2.GridLineWidth = 0.7; % 设置网格线粗细

% 第三张图：姿态
subplot(3, 1, 2);
roll_pitch = eulers(:, [1, 2]); % 滚转和俯仰角（弧度）
h3 = plot(timestamps, roll_pitch, 'LineWidth', 2); % 修改线条粗细
l3 = legend('\phi', '\theta', 'Location', 'northeast', 'FontName', 'Times New Roman', 'FontSize', 14);
xlim([T1, T2]); % 设置x轴范围
xticks(T1:dT:T2); % 设置x轴刻度
ylim([-0.4, 0.4]); % 设置y轴范围
yticks(-0.4:0.2:0.4); % 设置y轴刻度
% ylim([-pi, pi]); % 设置y轴范围
% yticks(-pi:pi/2:pi); % 设置y轴刻度
% yticklabels({'-\pi', '-0.5\pi', '0', '0.5\pi', '\pi'}); % 设置y轴刻度
% 设置 X 轴和 Y 轴刻度的字体和大小
ax3 = gca;
ax3.XAxis.FontSize = 16; % X 轴刻度字体大小
ax3.YAxis.FontSize = 16; % Y 轴刻度字体大小
ax3.XAxis.FontName = 'Times New Roman'; % X 轴刻度字体
ax3.YAxis.FontName = 'Times New Roman'; % Y 轴刻度字体
ylabel({'Attitude'; '[\itrad\rm]'}, 'FontName', 'Times New Roman', 'FontSize', 20);
grid on; % 打开网格
ax3.GridColor = [0.9, 0.9, 0.9]; % 设置网格颜色为灰色
ax3.GridAlpha = 1.0; % 设置网格透明度
ax3.GridLineStyle = '-'; % 设置网格线样式
% ax3.GridLineWidth = 0.7; % 设置网格线粗细
patch_h = patch([5, 20, 20, 5], [0.4, 0.4, -0.4, -0.4], ...  
    [0.9, 0.8, 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.5, ...
    'HandleVisibility', 'off');  % 不显示在图例中

% 第四张图：角速度
subplot(3, 1, 3);
h4 = plot(timestamps, agvelocity(:, 3:3), 'LineWidth', 2); % 修改线条粗细
legend('\it\omega_z', '\it\omega_y', '\it\omega_z', 'Location', 'northeast', 'FontName', 'Times New Roman', 'FontSize', 14);
xlim([T1, T2]); % 设置x轴范围
xticks(T1:dT:T2); % 设置x轴刻度
% ylim([-5, 15]); % 设置y轴范围
% yticks(-5:5:15); % 设置y轴刻度
ylim([0, 20]); % 设置y轴范围
yticks(0:5:20); % 设置y轴刻度
% ylim([-2*pi, 4*pi]); % 设置y轴范围
% yticks(-2 * pi:pi:4 * pi); % 设置y轴刻度
% yticklabels({'-2\pi', '-\pi', '0', '\pi', '2\pi', '3\pi', '4\pi'}); % 设置y轴刻度
% 设置 X 轴和 Y 轴刻度的字体和大小
ax4 = gca;
ax4.XAxis.FontSize = 16; % X 轴刻度字体大小
ax4.YAxis.FontSize = 16; % Y 轴刻度字体大小
ax4.XAxis.FontName = 'Times New Roman'; % X 轴刻度字体
ax4.YAxis.FontName = 'Times New Roman'; % Y 轴刻度字体
ylabel({'Angular Velocity'; '[\itrad/s\rm]'}, 'FontName', 'Times New Roman', 'FontSize', 20);
xlabel('Time [\its\rm]', 'FontName', 'Times New Roman', 'FontSize', 20);
grid on; % 打开网格
ax4.GridColor = [0.9, 0.9, 0.9]; % 设置网格颜色为灰色
ax4.GridAlpha = 1.0; % 设置网格透明度
ax4.GridLineStyle = '-'; % 设置网格线样式
% ax4.GridLineWidth = 0.7; % 设置网格线粗细
patch_h = patch([5, 20, 20, 5], [20, 20, 0, 0], ...  
    [0.9, 0.8, 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.5, ...
    'HandleVisibility', 'off');  % 不显示在图例中

xlabel('Time [\its\rm]', 'FontName', 'Times New Roman', 'FontSize', 20);

% % 1. 绘制位置随时间变化
% subplot(2, 1, 1);
% plot(timestamps, positions(:, 1), 'Color', colors(1, :));
% hold on;
% plot(timestamps, positions(:, 2), 'Color', colors(2, :));
% plot(timestamps, positions(:, 3), 'Color', colors(3, :));
% hold off;
% ylabel('Position [s]');
% legend('X', 'Y', 'Z', 'Location', 'best', 'FontSize', 8);
% set(gca, 'Box', 'off', 'TickDir', 'in');
% grid on;

% % 4. 绘制欧拉角（姿态）
% % 提取滚转和俯仰角（舍弃偏航角）
% roll_pitch = eulers(:, [1, 2]); % 滚转和俯仰角（弧度）
% subplot(2, 1, 2);
% plot(timestamps, roll_pitch(:, 1), 'Color', colors(1, :));
% hold on;
% plot(timestamps, roll_pitch(:, 2), 'Color', colors(2, :));
% hold off;
% legend('\phi','\theta', 'Location', 'best', 'FontSize', 8);
% ylabel('Attitude [rad]');
% xlabel('Time [s]');
% v=[0 80 -0.4 0.5];
% axis(v);
% set(gca, 'Box', 'off', 'TickDir', 'in');
% % 方法1
% set(gca, 'XTick', 0:50/5:50);  % 此时划分为了5段，每段长10，网格线和坐标轴都发生了变化
% grid on;
