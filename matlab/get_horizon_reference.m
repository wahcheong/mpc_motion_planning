function [closestIdx, initialError] = get_horizon_reference(state, ref, N, Ts, dxRef)
    x = state(1);
    y = state(2);
    heading = state(3);
    velocity = state(4);
    steeringAngle = state(5);

    refX = reshape([ref(1:numel(ref)).x], [], 1);
    refY = reshape([ref(1:numel(ref)).y], [], 1);
    [~, closestIdx] = min((refX - x) .^ 2 + (refY - y) .^ 2);

    refPoint = ref(closestIdx);
    dx = x - refPoint.x;
    dy = y - refPoint.y;

    % Signed cross-track error in local path frame.
    % 参考点的航向为 psi_ref，定义了一个局部坐标系
    % 纵向轴（沿路径）方向：[cos(psi_ref); sin(psi_ref)]
    % 横向轴（垂直于路径）方向：[-sin(psi_ref); cos(psi_ref)]，
    % 向量 [-sin(psi_ref); cos(psi_ref)] 是纵向轴 [cos(psi_ref); sin(psi_ref)] 逆时针旋转 90 度的结果
    % 在车辆控制中，这通常定义为"左侧正"的约定
    % 横向误差 = 位置偏差在横向轴上的投影
    % e_y = (dx, dy) · [-sin(psi_ref); cos(psi_ref)]
    % 负号的含义：正的 e_y 表示车辆在参考路径的左侧
    lateralError = -sin(refPoint.psi) * dx + cos(refPoint.psi) * dy;
    headingError = wrap_angle_pi(heading - refPoint.psi);
    speedError = velocity - refPoint.v;
    % TODO: 这里的转向误差定义为当前转向角与0的差值，是否合理？是否应该与参考路径的曲率相关？需要进一步验证。
    steeringError = steeringAngle;

    initialError = [lateralError; headingError; speedError; steeringError];

    % Shift forward to avoid "looking behind" when moving.
    % Convert forward distance into reference indices using dxRef.
    lookAhead = max(0, round(velocity * Ts * (N / 5) / dxRef));
    closestIdx = min(numel(ref), closestIdx + lookAhead);
end
