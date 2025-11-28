- `icp_algo.m`
   实现 `myicp` 算法及若干工具函数（点云变换、半径去重、最近邻中位数距离、写出位姿）。被其它脚本调用，不单独运行。

- `run_icp_task.m`
   主实验脚本：读取 `0.ply`–`9.ply`，调用 `icp_algo.myicp` 与 MATLAB 库函数 `pcregistericp`，累计轨迹、融合局部地图并导出可视化与各类误差统计。
   **运行方式**：与 `icp_algo.m` 放在同一目录，直接运行 `run_icp_task.m`。
   **输出目录**：`./output_matlab/`（包含轨迹与地图图片、pair 前后对齐图、CSV 误差表、位姿 TXT、PLY 地图、summary 等）。

- `icp_run_once.m`
   将整套流程封装为可复用函数：给定参数结构体与输出目录，完成单次 ICP 里程计与地图构建，返回关键指标并写出与 `run_icp_task.m` 相同的结果文件。
   **输出目录**：由下列代码传入， `./output_matlab_[参数名]/[参数值]/`。

- `sweep_absStop.m`

- `sweep_inlierRatio.m`

- `sweep_mapRefVoxel.m`

- `sweep_dedupRadius.m`

- `sweep_voxel.m` 

  以上代码扫描单个参数的若干候选取值，逐个调用 `icp_run_once.m`，将每个取值的输出写入独立子目录，并按多种误差指标进行排序并打印。