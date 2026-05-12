function [A_sequence, B_sequence, g_sequence] = linearize_error_model(horizon, params)
    N = params.mpc.N;
    Ts = params.sim.Ts;
    L = params.vehicle.L;

    % 在这个模型里，系统形式是：e[k+1] = A * e[k] + B * u[k] + g
    % e = [e_y; e_psi; e_v; e_delta] 是误差状态向量
    % u = [a; delta_rate] 是控制输入向量
    % A 是系统矩阵，描述误差状态的自然演化
    % B 是输入矩阵，描述控制输入对误差状态的直接影响
    % g 是偏置项，主要来自路径曲率对航向误差的影响
    A_sequence = cell(1, N);
    B_sequence = cell(1, N);
    g_sequence = cell(1, N);

    for k = 1:N
        refPointK = horizon(k);
        refVelocity = max(refPointK.v, 0.1);
        refCurvature = refPointK.kappa;

        % Error dynamics around path-aligned frame (small-angle approximation).
        % A 是系统的“状态传播矩阵”，描述当前误差状态如何自然演化到下一时刻。
        % 假设状态向量是：
        % e_y：横向误差
        % e_psi：航向误差
        % e_v：速度误差
        % e_delta：转向角误差

        % A = [1, Ts*v_ref, 0,    0
        %      0,     1,    0,    0
        %      0,     0,    1,    0
        %      0,     0,    0,    1]

        % 解释：
        % 第 1 行：e_y 的更新
        % e_y[k+1] = e_y[k] + Ts * v_ref * e_psi[k]
        % 解释：当车辆沿路径前进时，当前航向误差会产生横向偏移。速度越大、航向误差越大，横向误差增长越快。
        % 第 2 行：e_psi 的更新
        % e_psi[k+1] = e_psi[k]
        % 当前模型中没有把速度误差或转向角误差直接放进 A 里，因此航向误差自己传递。
        % 第 3 行：e_v 的更新
        % e_v[k+1] = e_v[k]
        % 表示速度误差本身在无控制输入下保持不变（后面由 B 处理）。
        % 第 4 行：e_delta 的更新
        % e_delta[k+1] = e_delta[k]
        % 转向角误差本身也保持不变，转向速率输入由 B 影响。
        A = eye(4);
        A(1, 2) = Ts * refVelocity;
        A(2, 3) = Ts * tan(0) / L;
        A(3, 3) = 1.0;
        A(4, 4) = 1.0;

        % B 是输入矩阵，描述两个控制输入对误差状态的直接影响。
        % B = [0,           0
        %      0,   Ts * v_ref / L
        %      Ts,          0
        %      0,           Ts]
        % 解释：
        % B(:,1) 对应加速度 a
        % 只有第 3 行非零：e_v[k+1] = e_v[k] + Ts * a
        % 这就是速度误差的积分关系：加速度直接改变速度误差。

        % B(:,2) 对应转向速率 delta_rate
        % B(4,2) = Ts：
        % e_delta[k+1] = e_delta[k] + Ts * delta_rate
        % 转向速率直接改变转向角误差。
        % B(2,2) = Ts * v_ref / L：
        % 这表示转向率也会影响航向误差 e_psi。
        % 物理上就是车辆转角变化会改变航向角增量，速度越大、轴距越小，影响越大。
        B = zeros(4, 2);
        B(3, 1) = Ts;
        B(4, 2) = Ts;
        B(2, 2) = Ts * refVelocity / L; % first-order effect from steering-rate to yaw error

        % g 不是一个“控制矩阵”，而是一个仿射项（bias term），用于补偿参考轨迹本身的非零运动。
        % e[k+1] = A * e[k] + B * u[k] + g
        % 所以 g 表示即使误差 e 和控制 u 都为零时，系统状态也会因为参考轨迹本身变化而发生的偏移。
        g = zeros(4, 1);
        % 为什么是负号？如果参考路径是左转（refCurvature > 0），则参考航向在正方向变化
        % 配合误差模型来理解：如果车辆在路径上（e_y = 0, e_psi = 0），但路径本身在左转，那么车辆会自然产生一个向右的航向误差（e_psi < 0），因为它需要跟随一个向左转的路径。
        g(2) = -Ts * refVelocity * refCurvature;

        A_sequence{k} = A;
        B_sequence{k} = B;
        g_sequence{k} = g;
    end

end
