clc;clear;

%% bag文件读取
bagdata = rosbag('kangfeng/anti-0.bag');
%% bag文件数据选择,选择Topic
bagtopic = select(bagdata,'Topic','/ekf/ekf_odom');
%% Topic数据读取
topicdata = readMessages(bagtopic);
%% 提取位姿数据
% 获取消息数量
numMsgs = length(topicdata);
% 预分配数组
timestamps = zeros(numMsgs, 1);
velocity = zeros(numMsgs,3);
positions = zeros(numMsgs, 3);
orientations = zeros(numMsgs, 4); % 四元数 [x, y, z, w]
agvelocity = zeros(numMsgs, 3);

%% 提取数据
for i = 1:numMsgs
    % 获取时间戳
    timestamps(i) = double(topicdata{i}.Header.Stamp.Sec) + ...
                   double(topicdata{i}.Header.Stamp.Nsec) * 1e-9;
%     timestampsrpm(i) = double(topicdatarpm{i}.Header.Stamp.Sec) + ...
%                    double(topicdatarpm{i}.Header.Stamp.Nsec) * 1e-9;
    % 获取位置
    positions(i, 1) = topicdata{i}.Pose.Pose.Position.X;
    positions(i, 2) = topicdata{i}.Pose.Pose.Position.Y;
    positions(i, 3) = topicdata{i}.Pose.Pose.Position.Z; 
    % 获取速度
    velocity(i,1) = topicdata{i}.Twist.Twist.Linear.X;
    velocity(i,2) = topicdata{i}.Twist.Twist.Linear.Y;
    velocity(i,3) = topicdata{i}.Twist.Twist.Linear.Z;
    % 获取方向（四元数）
    orientations(i, 1) = topicdata{i}.Pose.Pose.Orientation.X;
    orientations(i, 2) = topicdata{i}.Pose.Pose.Orientation.Y;
    orientations(i, 3) = topicdata{i}.Pose.Pose.Orientation.Z;
    orientations(i, 4) = topicdata{i}.Pose.Pose.Orientation.W;
    % 获取角速度
    agvelocity(i,1) = topicdata{i}.Twist.Twist.Angular.X;
    agvelocity(i,2) = topicdata{i}.Twist.Twist.Angular.Y;
    agvelocity(i,3) = topicdata{i}.Twist.Twist.Angular.Z;
end
% 将时间转换为相对时间（从0开始）
timestamps = timestamps - timestamps(1);
% 将四元数转换为欧拉角（弧度）
eulers = zeros(numMsgs, 3);
for i = 1:numMsgs
    % 注意：MATLAB的quat2eul期望四元数顺序为[w x y z]
    q = [orientations(i, 4), orientations(i, 1:3)];
    eulers(i, :) = quat2eul(q, 'XYZ'); % 顺序：ZYX (yaw, pitch, roll)
end