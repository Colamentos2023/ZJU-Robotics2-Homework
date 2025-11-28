% 扫描 mapRefVoxel 并按误差从小到大排序输出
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

vals = [0.01 0.015 0.02 0.025 0.03];
rootDir = './output_matlab_mapRefVoxel';
if exist(rootDir,'dir'), rmdir(rootDir,'s'); end
mkdir(rootDir);

S = [];
for v = vals
    P = base; P.mapRefVoxel = v;
    od = fullfile(rootDir, sprintf('%.3f', v));
    M = icp_run_once(P, od, false);
    row = table(v, M.sum_e_trans, M.sum_abs_yaw_deg, M.mean_fro_rel, M.endpoint_error, ...
                M.map_mean_o2r, M.map_mean_r2o, M.map_p90_o2r, M.map_p90_r2o, ...
                M.map_comp_o2r, M.map_comp_r2o, M.ok_pairs, ...
        'VariableNames',{'mapRefVoxel','sum_e_trans','sum_abs_yaw_deg','mean_fro_rel','endpoint_error', ...
                         'map_mean_o2r','map_mean_r2o','map_p90_o2r','map_p90_r2o', ...
                         'map_comp_o2r','map_comp_r2o','ok_pairs'});
    S = [S; row]; %#ok<AGROW>
end
writetable(S, fullfile(rootDir,'summary_sweep.csv'));

fprintf('\n[mapRefVoxel] 按 sum_e_trans 从小到大:\n');
[~,ix] = sort(S.sum_e_trans); disp(S.mapRefVoxel(ix).');

fprintf('\n[mapRefVoxel] 按 sum_abs_yaw_deg 从小到大:\n');
[~,ix] = sort(S.sum_abs_yaw_deg); disp(S.mapRefVoxel(ix).');

fprintf('\n[mapRefVoxel] 按 mean_fro_rel 从小到大:\n');
[~,ix] = sort(S.mean_fro_rel); disp(S.mapRefVoxel(ix).');

fprintf('\n[mapRefVoxel] 按 endpoint_error 从小到大:\n');
[~,ix] = sort(S.endpoint_error); disp(S.mapRefVoxel(ix).');

fprintf('\n[mapRefVoxel] 按 map_p90_o2r 从小到大:\n');
[~,ix] = sort(S.map_p90_o2r); disp(S.mapRefVoxel(ix).');

fprintf('\n[mapRefVoxel] 按 map_p90_r2o 从小到大:\n');
[~,ix] = sort(S.map_p90_r2o); disp(S.mapRefVoxel(ix).');
