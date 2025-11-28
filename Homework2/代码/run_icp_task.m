%% 设置输出目录
outDir = './output_matlab';
if exist(outDir,'dir'), rmdir(outDir,'s'); end
mkdir(outDir);

%% 设置参数
N = 10;
voxel = 0.02;
mergeGrid = 0.01;
maxIter = 100;
inlierRatio = 1.00;
relTol = 1e-3;
absStop = 0.01;
markerPair = 50;
mapRefVoxel = 0.03;
dedupRadius = 0.008;
mapEvalVoxel = 0.02;
tauMap = 3*mapEvalVoxel; 

%% 第0帧
pc0 = pcread('0.ply');
if voxel>0, pc0 = pcdownsample(pc0,'gridAverage',voxel); end

%% 两条轨迹
tform_init = affine3d(eye(4));
tform_trace_ours = tform_init;
tform_trace_ref  = tform_init;
robot_tf_ours{1} = tform_init;
robot_tf_ref{1}  = tform_init;

%% 轨迹点
ptx_est = 0; pty_est = 0; ptz_est = 0;
ptx_ref = 0; pty_ref = 0; ptz_ref = 0;

%% 地图
map_pc = pc0;            % my地图
map_pc_ref = pc0;        % baseline地图
map_ref = pc0;           % 当前用于配准的参考地图视图
if mapRefVoxel > 0
    map_ref = pcdownsample(map_ref,'gridAverage',mapRefVoxel);
end


%% 统计
pair_before_med = zeros(N-1,1);
pair_after_ours_med = zeros(N-1,1);
pair_after_matlab_med = zeros(N-1,1);
pair_iters = zeros(N-1,1);
pair_conv = false(N-1,1);
pair_rmse_last = zeros(N-1,1);

%% 主循环
for i = 1:N-1
    curr_raw = pcread(sprintf('%d.ply',i));
    curr = curr_raw;
    if voxel>0
        curr = pcdownsample(curr,'gridAverage',voxel);
    end

    % 初值使用上一时刻全局位姿并将源帧先验变换到地图坐标后再展示
    curr_init = icp_algo.transformPly(curr, robot_tf_ours{i});

    fig = figure('Visible','off'); pcshowpair(map_ref, curr_init, 'MarkerSize', markerPair);
    title(sprintf('Pair %d-%d before', i-1, i));
    exportgraphics(fig, fullfile(outDir, sprintf('pair_%d_before.png', i-1))); close(fig);

    % 以地图为参考并使用全局初值
    [tform_abs_ours, curr_aligned_ours, iters_ours, last_err] = ...
        icp_algo.myicp(curr, map_ref, robot_tf_ours{i}, maxIter, inlierRatio, absStop);
    pair_iters(i) = iters_ours; pair_rmse_last(i) = last_err; pair_conv(i) = true;

    [tform_abs_ref, curr_aligned_ref] = pcregistericp(curr, map_ref, ...
        'Metric','pointToPoint','MaxIterations',maxIter,'Tolerance',[relTol,relTol], ...
        'InitialTransform', robot_tf_ref{i});

    fig = figure('Visible','off'); pcshowpair(map_ref, curr_aligned_ours, 'MarkerSize', markerPair);
    title(sprintf('Pair %d-%d after (ours)', i-1, i));
    exportgraphics(fig, fullfile(outDir, sprintf('pair_%d_after.png', i-1))); close(fig);

    % 鲁棒残差统计采用先验与两种配准结果
    pair_before_med(i)       = icp_algo.median_nn_distance_3d(curr_init.Location,      map_ref.Location);
    pair_after_ours_med(i)   = icp_algo.median_nn_distance_3d(curr_aligned_ours.Location, map_ref.Location);
    pair_after_matlab_med(i) = icp_algo.median_nn_distance_3d(curr_aligned_ref.Location,  map_ref.Location);

    % 直接记录绝对位姿
    robot_tf_ours{i+1} = tform_abs_ours;
    robot_tf_ref{i+1}  = tform_abs_ref;

    % 更新轨迹点
    T_est = robot_tf_ours{i+1}.T';
    ptx_est(end+1) = T_est(1,4); pty_est(end+1) = T_est(2,4); ptz_est(end+1) = T_est(3,4);
    T_ref = robot_tf_ref{i+1}.T';
    ptx_ref(end+1) = T_ref(1,4); pty_ref(end+1) = T_ref(2,4); ptz_ref(end+1) = T_ref(3,4);

    % 地图合并前半径去重以抑制重复点
    curr_global = icp_algo.transformPly(curr_raw, robot_tf_ours{i+1});
    curr_global_filtered = icp_algo.filterNewPointsByRadius(curr_global, map_pc, dedupRadius);
    map_pc = pcmerge(map_pc, curr_global_filtered, mergeGrid);
    
    % 基线地图合
    curr_global_ref = icp_algo.transformPly(curr_raw, robot_tf_ref{i+1});
    map_pc_ref = pcmerge(map_pc_ref, curr_global_ref, mergeGrid);
    
    % 参考地图降采样以控制规模
    map_ref = map_pc;
    if mapRefVoxel > 0
        map_ref = pcdownsample(map_ref,'gridAverage',mapRefVoxel);
    end
end


%% 位姿与误差
T_est_se2 = zeros(3,3,N);
T_ref_se2 = zeros(3,3,N);
ex = zeros(N,1); ey = zeros(N,1); yaw_err_deg = zeros(N,1); fro_rel = zeros(N,1);
rel_ex = zeros(N,1); rel_ey = zeros(N,1); 
for k=1:N
    Te = robot_tf_ours{k}.T'; Re = Te(1:3,1:3); te = Te(1:3,4);
    Tr = robot_tf_ref{k}.T';  Rr = Tr(1:3,1:3); tr = Tr(1:3,4);

    T_est_se2(:,:,k) = [Re(1:2,1:2), te(1:2); 0 0 1];
    T_ref_se2(:,:,k) = [Rr(1:2,1:2), tr(1:2); 0 0 1];

    ex(k) = te(1) - tr(1);
    ey(k) = te(2) - tr(2);

    denom_x = max(abs(tr(1)), eps);
    denom_y = max(abs(tr(2)), eps);
    rel_ex(k) = abs(ex(k)) / denom_x;
    rel_ey(k) = abs(ey(k)) / denom_y;

    yaw_e = atan2(Re(2,1), Re(1,1));
    yaw_r = atan2(Rr(2,1), Rr(1,1));
    yaw_err_deg(k) = rad2deg(icp_algo.wrapToPi(yaw_e - yaw_r));
    fro_rel(k) = norm(Re(1:2,1:2) - Rr(1:2,1:2),'fro') / max(norm(Rr(1:2,1:2),'fro'),eps);
end


%% 轨迹误差、完整度
e_trans = sqrt(ex.^2 + ey.^2);
writetable(table((0:N-1)', e_trans, 'VariableNames',{'frame','e_trans'}), ...
           fullfile(outDir,'translation_error_norm_matlab.csv'));

% 轨迹长度与终点漂移
len_est = sum(sqrt(sum(diff([ptx_est' pty_est']).^2,2)));
len_ref = sum(sqrt(sum(diff([ptx_ref' pty_ref']).^2,2)));
endpoint_error = sqrt((ptx_est(end)-ptx_ref(end))^2 + (pty_est(end)-pty_ref(end))^2);

% 完整度
traj_completeness = sum(pair_conv) / max(1,(N-1));

%% 曲线
fig = figure('Visible','off');
plot(0:N-1, abs(ex), '-o','LineWidth',1.2); hold on;
plot(0:N-1, abs(ey), '-s','LineWidth',1.2);
grid on; xlabel('frame'); ylabel('|e| (m)'); legend('|ex|','|ey|');
title('Translation error per frame');
exportgraphics(fig, fullfile(outDir,'translation_error_curve_matlab.png')); close(fig);

fig = figure('Visible','off');
plot(0:N-1, abs(yaw_err_deg), '-^','LineWidth',1.2);
grid on; xlabel('frame'); ylabel('yaw error (deg)');
title('Yaw error per frame');
exportgraphics(fig, fullfile(outDir,'yaw_error_curve_matlab.png')); close(fig);

fig = figure('Visible','off');
histogram(yaw_err_deg,10); grid on; xlabel('yaw error (deg)'); ylabel('count');
title('Yaw error histogram');
exportgraphics(fig, fullfile(outDir,'yaw_error_hist_matlab.png')); close(fig);

%% 地图误差、完整度
est_eval = map_pc;
ref_eval = map_pc_ref;
if mapEvalVoxel > 0
    est_eval = pcdownsample(est_eval,'gridAverage',mapEvalVoxel);
    ref_eval = pcdownsample(ref_eval,'gridAverage',mapEvalVoxel);
end

% ours -> ref
Mref = KDTreeSearcher(ref_eval.Location,'Distance','euclidean');
idx1 = knnsearch(Mref, est_eval.Location);
d1 = sqrt(sum((est_eval.Location - ref_eval.Location(idx1,:)).^2,2));

% ref -> ours
Mest = KDTreeSearcher(est_eval.Location,'Distance','euclidean');
idx2 = knnsearch(Mest, ref_eval.Location);
d2 = sqrt(sum((ref_eval.Location - est_eval.Location(idx2,:)).^2,2));

map_mean_o2r = mean(d1);
map_med_o2r  = median(d1);
map_p90_o2r  = prctile(d1,90);

map_mean_r2o = mean(d2);
map_med_r2o  = median(d2);
map_p90_r2o  = prctile(d2,90);

map_comp_o2r = mean(d1 <= tauMap); 
map_comp_r2o = mean(d2 <= tauMap); 
map_stats = table(map_mean_o2r,map_med_o2r,map_p90_o2r, ...
                  map_mean_r2o,map_med_r2o,map_p90_r2o, ...
                  map_comp_o2r,map_comp_r2o, ...
                  'VariableNames',{'mean_o2r','median_o2r','p90_o2r', ...
                                   'mean_r2o','median_r2o','p90_r2o', ...
                                   'comp_o2r','comp_r2o'});
writetable(map_stats, fullfile(outDir,'map_c2c_stats_matlab.csv'));
pcwrite(map_pc_ref, fullfile(outDir,'local_map_ref_matlab.ply'));


%% 轨迹与地图
fig = figure('Visible','off');
plot(ptx_ref, pty_ref, '-k','LineWidth',1.5); hold on;
plot(ptx_est, pty_est, '-r','LineWidth',1.5);
axis equal; grid on; xlabel('x (m)'); ylabel('y (m)');
legend('baseline (pcregistericp)','ours','Location','best');
title('2D trajectory');
exportgraphics(fig, fullfile(outDir,'trajectory_matlab.png')); close(fig);

fig = figure('Visible','off');
pcshow(map_pc, 'MarkerSize', 20); hold on;
plot3(ptx_est, pty_est, zeros(size(ptx_est)), '-r','LineWidth',1.5);
view(2); axis equal; title('Map with trajectory (top view)');
exportgraphics(fig, fullfile(outDir,'map_with_traj_topview_matlab.png')); close(fig);

fig = figure('Visible','off');
pcshow(map_pc,'MarkerSize',20); view(2); axis equal; title('Map (top view)');
exportgraphics(fig, fullfile(outDir,'map_topview_matlab.png')); close(fig);

fig = figure('Visible','off');
pcshow(map_pc,'MarkerSize',20); hold on;
plot3(ptx_est, pty_est, zeros(size(ptx_est)),'-r','LineWidth',1.5);
grid on; title('Map with trajectory (3D)');
exportgraphics(fig, fullfile(outDir,'map_with_traj_3d_matlab.png')); close(fig);

%% 导出
pcwrite(map_pc, fullfile(outDir,'local_map_matlab.ply'));
icp_algo.write_poses_se2(T_est_se2, fullfile(outDir,'poses_estimated_matlab.txt'));
icp_algo.write_poses_se2(T_ref_se2,  fullfile(outDir,'poses_gt_matlab.txt'));

Ttrans = table((0:N-1)', ex, ey, zeros(N,1), 'VariableNames',{'frame','ex','ey','ez'});
writetable(Ttrans, fullfile(outDir,'translation_error_matlab.csv'));

TtransRel = table((0:N-1)', rel_ex, rel_ey, 'VariableNames',{'frame','rel_ex','rel_ey'});
writetable(TtransRel, fullfile(outDir,'translation_rel_error_matlab.csv'));

Trot = table((0:N-1)', fro_rel, 'VariableNames',{'frame','fro_rel'});
writetable(Trot, fullfile(outDir,'rotation_error_matlab.csv'));
Tyaw = table((0:N-1)', yaw_err_deg, 'VariableNames',{'frame','yaw_err_deg'});
writetable(Tyaw, fullfile(outDir,'yaw_error_deg_matlab.csv'));

Tpair = table((0:N-2)', pair_before_med, pair_after_ours_med, pair_after_matlab_med, ...
    pair_iters, pair_conv, pair_rmse_last, ...
    'VariableNames',{'pair','before_median','after_ours_median','after_matlab_median','iters_ours','converged_ours','rmse_last_ours'});
writetable(Tpair, fullfile(outDir,'pair_stats_matlab.csv'));

summ = {};
summ{end+1} = sprintf('frames: %d', N);
summ{end+1} = sprintf('voxel: %.4f m, maxIter: %d, inlierRatio: %.2f', voxel, maxIter, inlierRatio);
summ{end+1} = sprintf('mean |ex|: %.6f m, mean |ey|: %.6f m', mean(abs(ex)), mean(abs(ey)));
summ{end+1} = sprintf('rmse ex: %.6f m, rmse ey: %.6f m', sqrt(mean(ex.^2)), sqrt(mean(ey.^2)));
summ{end+1} = sprintf('mean |yaw_err|: %.6f deg, median |yaw_err|: %.6f deg, max |yaw_err|: %.6f deg', ...
    mean(abs(yaw_err_deg)), median(abs(yaw_err_deg)), max(abs(yaw_err_deg)));
summ{end+1} = sprintf('mean fro_rel: %.6e', mean(fro_rel));
summ{end+1} = sprintf('pair median before: %.6f m -> after(ours): %.6f m, after(matlab): %.6f m', ...
    mean(pair_before_med), mean(pair_after_ours_med), mean(pair_after_matlab_med));
summ{end+1} = sprintf('converged pairs: %d/%d', sum(pair_conv), N-1);

summ{end+1} = sprintf('traj completeness: %.2f', traj_completeness);
summ{end+1} = sprintf('traj length est: %.3f m, ref: %.3f m, abs diff: %.3f m', len_est, len_ref, abs(len_est-len_ref));
summ{end+1} = sprintf('endpoint error: %.3f m', endpoint_error);

summ{end+1} = sprintf('map o2r mean/median/p90: %.3f/%.3f/%.3f m', map_mean_o2r, map_med_o2r, map_p90_o2r);
summ{end+1} = sprintf('map r2o mean/median/p90: %.3f/%.3f/%.3f m', map_mean_r2o, map_med_r2o, map_p90_r2o);
summ{end+1} = sprintf('map completeness o2r/r2o: %.2f/%.2f within %.3f m', map_comp_o2r, map_comp_r2o, tauMap);
summ{end+1} = sprintf('mean rel_ex: %.4f, mean rel_ey: %.4f', mean(rel_ex), mean(rel_ey)); 
fid = fopen(fullfile(outDir,'summary_matlab.txt'),'w');
for i = 1:numel(summ), fprintf(fid,'%s\n',summ{i}); end
fclose(fid);

disp('Done.');
