classdef icp_algo
    methods(Static)
        function ply_out = filterNewPointsByRadius(ply_new, ply_map, r)
            % 仅保留与地图最近邻距离大于阈值的新增点
            if ply_map.Count == 0 || r <= 0
                ply_out = ply_new;
                return;
            end
            M = KDTreeSearcher(ply_map.Location,'Distance','euclidean');
            idx = knnsearch(M, ply_new.Location);
            d = sqrt(sum((ply_new.Location - ply_map.Location(idx,:)).^2,2));
            keep = d > r;
            if any(keep)
                ply_out = pointCloud(ply_new.Location(keep,:));
            else
                ply_out = pointCloud(zeros(0,3));
            end
        end

        function [tform, ply_aligned, iters, last_err] = myicp(curr, ref, tform_init, max_iter, inlierratio, abs_thresh)
            % 以ref为目标对齐curr并返回增量与对齐后的点云
            T = tform_init.T';
            R0 = T(1:3,1:3);
            t0 = T(1:3,4);
        
            % 将初始旋转投影为绕Z轴的偏航
            yaw0 = atan2(R0(2,1), R0(1,1));
            R = eye(3);
            R(1:2,1:2) = [cos(yaw0) -sin(yaw0); sin(yaw0) cos(yaw0)];
            % 仅保留水平平移分量
            t = [t0(1); t0(2); 0];
        
            points_curr = curr.Location;
            points_ref  = ref.Location;
            points_curr_old = points_curr;
        
            % KD树与最近邻只在XY平面进行
            kdtree = KDTreeSearcher(points_ref(:,1:2),"BucketSize",10);
            points_num = size(points_curr,1);
        
            err_prev = 1;
            last_err = inf;
            iters = 0;
        
            for i = 1:max_iter
                % 用当前变换后的源点XY做最近邻
                src_xy = points_curr(:,1:2);
                [idx, dist] = knnsearch(kdtree, src_xy);
                [~, sorted_idx] = sort(dist);
                num_inliers = max(3, round(inlierratio * points_num));
                inlier_idx = sorted_idx(1:num_inliers);
        
                % 仅使用XY内点做SVD解
                match_xy = points_ref(idx(inlier_idx), 1:2);
                curr_xy  = points_curr(inlier_idx, 1:2);
        
                X = match_xy - mean(match_xy,1);
                Y = curr_xy  - mean(curr_xy,1);
                H = Y' * X;
                [U,~,V] = svd(H);
                R2 = V * U';
                if det(R2) < 0
                    V(:,2) = -V(:,2);
                    R2 = V * U';
                end
                t2 = mean(match_xy,1)' - R2 * mean(curr_xy,1)';
        
                % 将二维解嵌入三维并限制为偏航与水平平移
                R1 = eye(3); R1(1:2,1:2) = R2;
                t1 = [t2; 0];
        
                % 左乘更新保持SE2约束
                R = R1 * R;
                t(1:2) = R2 * t(1:2) + t2;
                t(3) = 0;
        
                % 用受限变换作用在原始源点以得到当前点位置
                points_curr = (R * points_curr_old' + t*ones(1, points_num))';
        
                % 终止判据沿用均值对应距离
                last_err = mean(dist);
                iters = i;
                if last_err < abs_thresh
                    break;
                end
                if abs((last_err - err_prev)/max(err_prev,eps)) < 1e-3
                    break;
                end
                err_prev = last_err;
            end
        
            tform = affine3d([R, t; 0, 0, 0, 1]');
            ply_aligned = pointCloud(points_curr);
        end


        function ply_t = transformPly(ply, Tf)
            % 以Tf将点云从局部坐标变换到全局坐标
            points = ply.Location;
            T = Tf.T';
            R = T(1:3,1:3);
            t = T(1:3,4);
            points_t = R * points' + t;
            ply_t = pointCloud(points_t');
        end

        function d = median_nn_distance_3d(A, B)
            % 计算A到B最近邻距离的中位数
            M = KDTreeSearcher(B,'Distance','euclidean');
            idx = knnsearch(M, A);
            d = median(sqrt(sum((A - B(idx,:)).^2,2)));
        end

        function write_poses_se2(Tseq, path)
            % 逐帧写出3x3 SE2矩阵文本
            fid = fopen(path,'w');
            N = size(Tseq,3);
            for k = 1:N
                T = Tseq(:,:,k);
                fprintf(fid,'Frame %d\n', k-1);
                fprintf(fid,'%.15f %.15f %.15f\n', T(1,1), T(1,2), T(1,3));
                fprintf(fid,'%.15f %.15f %.15f\n', T(2,1), T(2,2), T(2,3));
                fprintf(fid,'0 0 1\n\n');
            end
            fclose(fid);
        end

        function ang = wrapToPi(a)
            % 将角度归一化到负pi到正pi
            ang = mod(a + pi, 2*pi) - pi;
        end

    end
end
