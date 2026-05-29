function [u0, info] = solve_mpc(initialError, prevControl, A_sequence, B_sequence, g_sequence, horizon, params)
    % MPC 预测步数和维度
    N = params.mpc.N;
    numStates = size(A_sequence{1}, 1);   % 4 个误差状态：e_y, e_psi, e_v, e_delta
    numInputs = size(B_sequence{1}, 2);   % 2 个控制输入：a, delta_rate

    % 读取代价矩阵
    Q = params.mpc.Q;    % 状态误差运行权重
    Qf = params.mpc.Qf;  % 终端状态误差权重
    R = params.mpc.R;    % 控制输入幅度权重
    Rd = params.mpc.Rd;  % 控制输入变化率权重

    % 预测矩阵构建
    % 这里把时变线性模型 A_k, B_k, g_k 展开成用于 MPC 的预测矩阵
    % X = S_x * x0 + S_u * U + S_d
    % 其中 x0 = initialError, U = [u[0]; ...; u[N-1]]
    [S_x, S_u, S_d] = buildPredictionMatrices(A_sequence, B_sequence, g_sequence, numStates, numInputs, N);

    % 构造状态误差权重的块对角矩阵
    % 对应 J_state = sum_{k=0..N-1} e[k]' Q e[k] + e[N]' Qf e[N]
    Q_block = blkdiag(kron(eye(N), Q), Qf);

    % 构造控制输入权重的块对角矩阵
    % 对应 J_control = sum_{k=0..N-1} u[k]' R u[k]
    R_block = kron(eye(N), R);

    % 构造控制变化率惩罚矩阵 D
    % D * U 计算的是每步控制输入增量： [u[0]; u[1]-u[0]; u[2]-u[1]; ...]
    D = zeros(numInputs * N, numInputs * N);

    for k = 1:N
        idx = (k - 1) * numInputs + (1:numInputs);
        D(idx, idx) = eye(numInputs);

        if k > 1
            idxPrev = (k - 2) * numInputs + (1:numInputs);
            D(idx, idxPrev) = -eye(numInputs);
        end

    end

    % 将控制变化率权重 Rd 扩展到整个预测期
    Rd_block = kron(eye(N), Rd);

    % 预测状态向量，仅依赖初始误差和偏置项 g
    predictedStates = S_x * initialError + S_d;

    % Hessian 矩阵 H 中包含三部分：
    %   1. 状态误差通过控制输入引起的代价 S_u' Q_block S_u
    %   2. 控制输入幅度的直接代价 R_block
    %   3. 控制变化率的代价 D' Rd_block D
    H = 2 * (S_u' * Q_block * S_u + R_block + D' * Rd_block * D);

    % 线性项 f 由当前初始误差和偏置 g 贡献
    f = 2 * (S_u' * Q_block * predictedStates);

    % 将第一步控制量的增量相对于上一步控制输入 prevControl 计算
    % 这是为了让第一步控制更平滑，不会突然跳变到一个和上一时刻差异很大的值。
    f(1:numInputs) = f(1:numInputs) - 2 * Rd * prevControl;

    % Hessian 正则化，提高数值稳定性并避免病态矩阵
    H = H + params.mpc.regularization * eye(size(H));
    % 确保 H 对称，避免 quadprog 因数值精度导致的警告或错误
    H = (H + H') / 2;

    % 仅对控制输入做约束，不对状态做显式约束
    lowerBounds = repmat([params.mpc.aMin; params.mpc.minSteeringRate], N, 1);
    upperBounds = repmat([params.mpc.aMax; params.mpc.maxSteeringRate], N, 1);

    isFallbackUsed = false;
    U = [];

    if exist('quadprog', 'file') == 2
        % 尝试使用 quadprog 求解有界二次规划
        opts = optimoptions('quadprog', 'Display', 'off');
        [U, ~, exitflag] = quadprog(H, f, [], [], [], [], lowerBounds, upperBounds, [], opts);

        if isempty(U) || exitflag <= 0
            isFallbackUsed = true;
        end

    else
        % 如果 quadprog 不可用，则使用简化的解析解
        isFallbackUsed = true;
    end

    if isFallbackUsed
        % 退化求解：直接求 H^{-1} f，并投影到约束区间
        U = -H \ f;
        U = min(max(U, lowerBounds), upperBounds);
    end

    % 只取第一步控制输入 u[0] 作为当前时刻的输出
    u0 = U(1:numInputs);

    % 对转向速率做一个额外的参考曲率偏置
    % 这是一种启发式修正，用于使当前转向率更符合第一步参考曲率
    refVelocity0 = max(horizon(1).v, 0.1);
    refSteeringAngle = atan(params.vehicle.L * horizon(1).kappa);
    steeringRateBias = (refSteeringAngle - initialError(4)) / max(params.sim.dt, 1e-3);
    u0(2) = 0.85 * u0(2) + 0.15 * steeringRateBias;
    u0(2) = min(max(u0(2), params.mpc.minSteeringRate), params.mpc.maxSteeringRate);

    % 记录 MPC 二次规划的目标值和退化求解标志
    info.qpCost = 0.5 * U' * H * U + f' * U;
    info.isFallbackUsed = isFallbackUsed;
end

function [S_x, S_u, S_d] = buildPredictionMatrices(A_sequence, B_sequence, g_sequence, numStates, numInputs, N)
    % 构建整个预测期的线性映射矩阵
    % S_x: 初始误差 x0 对每个未来状态的影响
    % S_u: 每个未来输入 u[j] 对每个未来状态的影响
    % S_d: 偏置项 g_k 对未来状态的累积影响
    S_x = zeros(numStates * (N + 1), numStates);
    S_u = zeros(numStates * (N + 1), numInputs * N);
    S_d = zeros(numStates * (N + 1), 1);

    % 初始时刻 state[0] = x0
    S_x(1:numStates, :) = eye(numStates);

    % 递推关系说明：
    % S_x(0) = I
    % S_d(0) = 0
    % 对于第 i 步，状态公式为 e[i] = A_i * e[i-1] + B_i * u[i-1] + g_i
    % 因此：
    % S_x(i) = A_i * S_x(i-1)
    % S_d(i) = A_i * S_d(i-1) + g_i
    % S_u(i,j) = A_i * S_u(i-1,j)  (j < i)
    % S_u(i,i) = B_i

    for i = 1:N
        row_i = i * numStates + (1:numStates);
        row_prev = (i - 1) * numStates + (1:numStates);

        A_i = A_sequence{i};
        B_i = B_sequence{i};
        g_i = g_sequence{i};

        S_x(row_i, :) = A_i * S_x(row_prev, :);
        S_d(row_i) = A_i * S_d(row_prev) + g_i;

        for j = 1:i
            col_j = (j - 1) * numInputs + (1:numInputs);
            % S_u(i,j) 表示第 j 步控制量 u[j] 对第 i 步状态 e[i] 的影响
            if j == i
                S_u(row_i, col_j) = B_i;
            else
                S_u(row_i, col_j) = A_i * S_u(row_prev, col_j);
            end

        end

    end

end
