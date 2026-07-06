function [A_sequence, B_sequence, g_sequence] = linearize_error_model(horizon, params)
    N = params.mpc.N;
    dt = params.sim.dt;
    L = params.vehicle.L;

    % 在这个模型里，系统形式是：e[k+1] = A * e[k] + B * u[k] + g
    % e = [e_y; e_psi; e_v; e_delta] 是误差状态向量
    % u = [a; delta_rate] 是控制输入向量
    % A 是状态转移矩阵，描述误差在没有控制输入时的自然演化
    % B 是控制增益矩阵，描述控制输入如何直接改变误差状态
    % g 是偏置项，描述参考轨迹本身的运动对误差的“拉扯”作用
    A_sequence = cell(1, N);
    B_sequence = cell(1, N);
    g_sequence = cell(1, N);

    for k = 1:N
        refPointK = horizon(k);
        refVelocity = max(refPointK.v, 0.1);
        refCurvature = refPointK.kappa;

        % 计算参考前轮转角 (Ackermann 几何)
        refDelta = atan(L * refCurvature);

        % 计算线性化点的雅可比系数
        % tan(delta) 在 refDelta 处的导数是 1 / cos^2(refDelta)
        % 当 refDelta 接近 0 时，此项接近 1；大曲率时此项 > 1，提供正确的增益补偿
        cos2_refDelta = cos(refDelta)^2;

        % Error dynamics around path-aligned frame (small-angle approximation).
        % A 是系统的“状态传播矩阵”，描述当前误差状态如何自然演化到下一时刻。
        % 假设状态向量是：
        % e_y：横向误差
        % e_psi：航向误差
        % e_v：速度误差
        % e_delta：转向角误差

        % A = [1, dt*v_ref, 0,    0
        %      0,     1,    dt*tan(delta)/L,    dt*v_ref/(L*cos^2(delta))
        %      0,     0,    1,    0
        %      0,     0,    0,    1]

        % 第 1 行：e_y 的更新
        % e_y[k+1] = e_y[k] + dt * v_ref * e_psi[k]
        % 解释：当车辆沿路径前进时，当前航向误差会产生横向偏移。速度越大、航向误差越大，横向误差增长越快。
        % 这里做了一个小角度近似，假设 e_psi 很小，sin(e_psi) ≈ e_psi。原本的横向误差更新公式是：
        % e_y[k+1] = e_y[k] + dt * v_ref * sin(e_psi[k])

        % 第 2 行：e_psi 的更新
        % e_psi[k+1] = e_psi[k] + dt * (tan(refDelta) / L * e_v[k] + refVelocity / (L * cos^2(refDelta)) * e_delta[k])
        % 解释：航向误差的变化受两个因素影响：
        % 1) 速度误差 e_v：如果车辆比参考速度快（e_v > 0），它会更快地转向，增加航向误差。
        % 2) 转向角误差 e_delta：如果车辆的转向角比参考转向角大（e_delta > 0），它会产生更大的航向误差。这个影响随着速度增加而增强。

        % 第 3 行：e_v 的更新
        % e_v[k+1] = e_v[k]
        % 表示速度误差本身在无控制输入下保持不变（后面由 B 处理）。

        % 第 4 行：e_delta 的更新
        % e_delta[k+1] = e_delta[k]
        % 转向角误差本身也保持不变，转向速率输入由 B 影响。
        A = eye(4);
        A(1, 2) = dt * refVelocity;
        A(2, 3) = dt * tan(refDelta) / L;
        A(2, 4) = dt * refVelocity / (L * cos2_refDelta);
        A(3, 3) = 1.0;
        A(4, 4) = 1.0;

        % B 是输入矩阵，描述两个控制输入对误差状态的直接影响。
        % B = [0,           0
        %      0,           0
        %      dt,          0
        %      0,           dt]

        % 解释：
        % B(:,1) 对应加速度 a
        % 只有第 3 行非零：e_v[k+1] = e_v[k] + dt * a
        % 这就是速度误差的积分关系：加速度直接改变速度误差。

        % B(:,2) 对应转向速率 delta_rate
        % B(4,2) = dt：
        % e_delta[k+1] = e_delta[k] + dt * delta_rate

        B = zeros(4, 2);
        B(3, 1) = dt;
        B(4, 2) = dt;

        % g 不是一个“控制矩阵”，而是一个仿射项（bias term），用于补偿参考轨迹本身的非零运动。
        % e[k+1] = A * e[k] + B * u[k] + g
        % 所以 g 表示即使误差 e 和控制 u 都为零时，系统状态也会因为参考轨迹本身变化而发生的偏移。
        g = zeros(4, 1);
        % 为什么是负号？如果参考路径是左转（refCurvature > 0），则参考航向在正方向变化
        % 配合误差模型来理解：如果车辆在路径上（e_y = 0, e_psi = 0），但路径本身在左转，那么车辆会自然产生一个向右的航向误差（e_psi < 0），因为它需要跟随一个向左转的路径。
        g(2) = -dt * refVelocity * refCurvature;

        A_sequence{k} = A;
        B_sequence{k} = B;
        g_sequence{k} = g;
    end

end
