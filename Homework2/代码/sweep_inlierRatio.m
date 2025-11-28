% 扫描 inlierRatio 并按误差从小到大排序输出
base.N = 10;
base.voxel = 0.01;
base.mergeGrid = 0.01;
base.maxIter = 100;
base.inlierRatio = 0.90;
base.relTol = 1e-3;
base.absStop = 0.05;
base.markerPair = 50;
base.mapRefVoxel = 0.01;
base.dedupRadius = 0.01;
base.mapEvalVoxel = 0.02;
base.tauMap = 3*base.mapEvalVoxel;

vals = [0.80 0.85 0.90 0.95 1.00];
rootDir = './output_matlab_inlierRatio';
if exist(rootDir,'dir'), rmdir(rootDir,'s'); end
mkdir(rootDir);

S = [];  % 收集表
for v = vals
    P = base; P.inlierRatio = v;
    od = fullfile(rootDir, sprintf('%.2f', v));
    M = icp_run_once(P, od, false);
    row = table(v, M.sum_e_trans, M.sum_abs_yaw_deg, M.mean_fro_rel, M.endpoint_error, ...
                M.map_mean_o2r, M.map_mean_r2o, M.map_p90_o2r, M.map_p90_r2o, ...
                M.map_comp_o2r, M.map_comp_r2o, M.ok_pairs, ...
        'VariableNames',{'inlierRatio','sum_e_trans','sum_abs_yaw_deg','mean_fro_rel','endpoint_error', ...
                         'map_mean_o2r','map_mean_r2o','map_p90_o2r','map_p90_r2o', ...
                         'map_comp_o2r','map_comp_r2o','ok_pairs'});
    S = [S; row]; %#ok<AGROW>
end
writetable(S, fullfile(rootDir,'summary_sweep.csv'));

% 终端排序输出
fprintf('\n[inlierRatio] 按 sum_e_trans 从小到大:\n');
[~,ix] = sort(S.sum_e_trans); disp(S.inlierRatio(ix).');

fprintf('\n[inlierRatio] 按 sum_abs_yaw_deg 从小到大:\n');
[~,ix] = sort(S.sum_abs_yaw_deg); disp(S.inlierRatio(ix).');

fprintf('\n[inlierRatio] 按 mean_fro_rel 从小到大:\n');
[~,ix] = sort(S.mean_fro_rel); disp(S.inlierRatio(ix).');

fprintf('\n[inlierRatio] 按 endpoint_error 从小到大:\n');
[~,ix] = sort(S.endpoint_error); disp(S.inlierRatio(ix).');

fprintf('\n[inlierRatio] 按 map_p90_o2r 从小到大:\n');
[~,ix] = sort(S.map_p90_o2r); disp(S.inlierRatio(ix).');

fprintf('\n[inlierRatio] 按 map_p90_r2o 从小到大:\n');
[~,ix] = sort(S.map_p90_r2o); disp(S.inlierRatio(ix).');
