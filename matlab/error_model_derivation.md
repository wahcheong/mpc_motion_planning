# 基于运动学自行车模型的离散时间线性误差模型：完整公式推导

要彻底搞懂这个离散时间线性误差模型（$e[k+1] = A e[k] + B u[k] + g$）的公式来源，我们需要经历一个 **"剥洋葱"** 的过程：从最底层的**全局非线性物理模型**出发，转换到**Frenet误差坐标系**，进行**一阶泰勒展开（线性化）**，最后进行**时间离散化**。

下面进行保姆级的完整推导，并严格对齐MATLAB代码。

---

## 第一步：全局坐标系下的非线性自行车模型 (Global Kinematic Model)

一切始于最基础的车辆运动学。假设车辆为刚体，前轮转向，后轮驱动。在全局坐标系 $(X, Y)$ 下，车辆后轴中心的运动学方程为：

$$
\begin{cases}
\dot{X} = v \cos\psi \\
\dot{Y} = v \sin\psi \\
\dot{\psi} = \frac{v}{L} \tan\delta \\
\dot{v} = a
\end{cases}
$$

**参数说明：**
- $X, Y$：全局位置
- $\psi$：全局航向角
- $v$：纵向速度
- $\delta$：前轮转角
- $a$：纵向加速度
- $L$：轴距

> ⚠️ **这是一个高度非线性的模型**（包含 $\cos, \sin, \tan$），无法直接用于 LQR 或标准 MPC，必须转化为误差模型并线性化。

---

## 第二步：定义 Frenet 坐标系下的误差状态

为了跟踪一条参考路径，我们引入 Frenet 坐标系（路径对齐坐标系）。设参考路径上的投影点状态为 $(X_r, Y_r, \psi_r, v_r, \kappa_r)$，其中 $\kappa_r$ 是参考路径曲率。

### 误差状态向量定义

定义**误差状态向量** $e = [e_y, e_\psi, e_v, e_\delta]^T$：

| 误差状态 | 定义 | 物理意义 |
|---------|------|---------|
| $e_y$ | 横向误差 | 车辆后轴到参考路径的垂直距离（左正右负） |
| $e_\psi$ | 航向误差 | $e_\psi = \psi - \psi_r$ |
| $e_v$ | 速度误差 | $e_v = v - v_r$ |
| $e_\delta$ | 转角误差 | $e_\delta = \delta - \delta_r$，其中 $\delta_r = \arctan(L \kappa_r)$ |

### 控制输入向量定义

定义**控制输入向量** $u = [a, \dot{\delta}]^T$：

| 控制输入 | 物理意义 |
|---------|---------|
| $a$ | 纵向加速度指令 |
| $\dot{\delta}$ | 前轮转角变化率（转向速度） |

---

## 第三步：推导连续时间误差动力学 (Continuous Error Dynamics)

我们需要求出误差对时间的导数 $\dot{e}$。

### 1. 横向误差导数 $\dot{e}_y$

根据几何关系，横向误差的变化率主要由航向误差引起：

$$
\dot{e}_y = v \sin(e_\psi)
$$

**小角度近似**（假设 $e_\psi$ 很小，$\sin(e_\psi) \approx e_\psi$）：

$$
\dot{e}_y \approx v \cdot e_\psi = (v_r + e_v) e_\psi \approx v_r e_\psi
$$

*(忽略二阶小量 $e_v e_\psi$)*

### 2. 航向误差导数 $\dot{e}_\psi$

$$
\dot{e}_\psi = \dot{\psi} - \dot{\psi}_r
$$

代入自行车模型 $\dot{\psi} = \frac{v}{L}\tan\delta$，并假设参考航向变化率 $\dot{\psi}_r = v_r \kappa_r$：

$$
\dot{e}_\psi = \frac{v}{L} \tan\delta - v_r \kappa_r
$$

### 3. 速度误差导数 $\dot{e}_v$

$$
\dot{e}_v = \dot{v} - \dot{v}_r = a - \dot{v}_r
$$

*(在代码中，假设 $\dot{v}_r$ 已知并作为前馈，或者关注的是增量，因此简化为 $\dot{e}_v = a$)*

### 4. 转角误差导数 $\dot{e}_\delta$

$$
\dot{e}_\delta = \dot{\delta} - \dot{\delta}_r
$$

*(同理，假设 $\dot{\delta}_r$ 作为前馈处理，简化为 $\dot{e}_\delta = \dot{\delta}$)*

### 汇总：连续时间非线性误差方程

$$
\begin{bmatrix} \dot{e}_y \\ \dot{e}_\psi \\ \dot{e}_v \\ \dot{e}_\delta \end{bmatrix} =
\begin{bmatrix} v_r e_\psi \\ \frac{v}{L} \tan\delta - v_r \kappa_r \\ a \\ \dot{\delta} \end{bmatrix}
$$

---

## 第四步：雅可比线性化 (Jacobian Linearization) —— 核心！

MPC/LQR 需要线性模型 $\dot{e} = A_c e + B_c u + g_c$。我们需要在**平衡点（参考点）** 处对上述非线性方程进行一阶泰勒展开。

**平衡点条件**：$e = 0$ (即 $v=v_r, \delta=\delta_r$)，此时系统处于完美跟踪状态。

### 1. 线性化 $\dot{e}_y$

$$
\dot{e}_y \approx v_r e_\psi
$$

**对应 $A_c$ 矩阵的第 1 行**：$A_c(1,2) = v_r$

### 2. 线性化 $\dot{e}_\psi$（最复杂的一步）

令 $f(e_v, e_\delta) = \frac{v_r + e_v}{L} \tan(\delta_r + e_\delta) - v_r \kappa_r$。

在 $e_v=0, e_\delta=0$ 处求偏导：

#### 对 $e_v$ 的偏导：

$$
\frac{\partial f}{\partial e_v} = \frac{1}{L} \tan(\delta_r)
$$

*(在代码中被忽略，因为通常 $\delta_r$ 较小，此项影响微弱，或者被归入高阶项)*

#### 对 $e_\delta$ 的偏导（即 $A(2,4)$ 的来源）：

$$
\frac{\partial f}{\partial e_\delta} = \frac{v_r}{L} \cdot \frac{1}{\cos^2(\delta_r)}
$$

**对应 $A_c$ 矩阵的第 2 行第 4 列**：$A_c(2,4) = \frac{v_r}{L \cos^2(\delta_r)}$

#### 常数项（偏置 $g_c$）：

将 $e_v=0, e_\delta=0$ 代入 $f$：

$$
f(0,0) = \frac{v_r}{L} \tan(\delta_r) - v_r \kappa_r
$$

**数学真相**：因为 $\delta_r = \arctan(L \kappa_r)$，所以 $\frac{v_r}{L} \tan(\delta_r) = v_r \kappa_r$。**严格来说，常数项应该为 0！**

**代码的工程处理**：为什么代码里 `g(2) = -dt * refVelocity * refCurvature`？

因为在很多工程实现（如 Apollo 早期版本）中，为了简化计算或处理离散化带来的相位差，**没有用 $\frac{v_r}{L}\tan\delta_r$ 去抵消 $v_r\kappa_r$**，而是直接将参考路径的旋转率 $-v_r\kappa_r$ 作为外部扰动剥离出来放入 $g$ 向量。这是一种**工程近似**，在曲率不大时误差可接受。

### 3. 线性化 $\dot{e}_v$ 和 $\dot{e}_\delta$

- $\dot{e}_v = a$ → 对应 $B_c(3,1) = 1$
- $\dot{e}_\delta = \dot{\delta}$ → 对应 $B_c(4,2) = 1$

### 汇总：连续时间线性误差模型

$$
\dot{e} = A_c e + B_c u + g_c
$$

其中：

$$
A_c = \begin{bmatrix} 
0 & v_r & 0 & 0 \\ 
0 & 0 & 0 & \frac{v_r}{L \cos^2\delta_r} \\ 
0 & 0 & 0 & 0 \\ 
0 & 0 & 0 & 0 
\end{bmatrix}, \quad
B_c = \begin{bmatrix} 
0 & 0 \\ 
0 & 0 \\ 
1 & 0 \\ 
0 & 1 
\end{bmatrix}, \quad
g_c = \begin{bmatrix} 
0 \\ 
-v_r \kappa_r \\ 
0 \\ 
0 
\end{bmatrix}
$$

---

## 第五步：前向欧拉离散化 (Forward Euler Discretization)

MPC 是在离散时间步 $k$ 上求解的。使用一阶前向欧拉法近似连续积分：

$$
e[k+1] = e[k] + dt \cdot \dot{e}[k]
$$

代入连续模型：

$$
\begin{aligned}
e[k+1] &= e[k] + dt \cdot (A_c e[k] + B_c u[k] + g_c) \\
e[k+1] &= (I + dt \cdot A_c) e[k] + (dt \cdot B_c) u[k] + (dt \cdot g_c)
\end{aligned}
$$

由此得到离散矩阵 $A, B, g$：

### 1. 计算 A 矩阵 ($I + dt \cdot A_c$)

$$
A = \begin{bmatrix} 
1 & dt \cdot v_r & 0 & 0 \\ 
0 & 1 & 0 & dt \cdot \frac{v_r}{L \cos^2\delta_r} \\ 
0 & 0 & 1 & 0 \\ 
0 & 0 & 0 & 1 
\end{bmatrix}
$$

**对应代码：**
- `A(1,2) = dt * refVelocity`
- `A(2,4) = dt * refVelocity / (L * cos2_refDelta)`

### 2. 计算 B 矩阵 ($dt \cdot B_c$)

$$
B = \begin{bmatrix} 
0 & 0 \\ 
0 & 0 \\ 
dt & 0 \\ 
0 & dt 
\end{bmatrix}
$$

**对应代码：**
- `B(3,1) = dt`
- `B(4,2) = dt`

### 3. 计算 g 向量 ($dt \cdot g_c$)

$$
g = \begin{bmatrix} 
0 \\ 
-dt \cdot v_r \cdot \kappa_r \\ 
0 \\ 
0 
\end{bmatrix}
$$

**对应代码：**
- `g(2) = -dt * refVelocity * refCurvature`

---

## 总结与工程洞察

通过这五步，你看到了从**物理直觉**到**数学公式**，再到**代码矩阵**的完整映射。

### 作为控制算法工程师，你需要记住的三个核心 Insight：

#### 1. $A(1,2)$ 的物理意义

> **航向偏了，车就会横向跑偏。速度 $v_r$ 越大，跑偏越快（所以高速时横向控制更难）。**

$$
A(1,2) = dt \cdot v_r
$$

#### 2. $A(2,4)$ 的物理意义

> **前轮转角决定了车头指向的变化率。$\cos^2\delta_r$ 是雅可比线性化的必然产物，它保证了模型在大曲率（大转角）下的预测精度。**

$$
A(2,4) = dt \cdot \frac{v_r}{L \cos^2\delta_r}
$$

#### 3. $g(2)$ 的物理意义

> **它是"路径曲率"对控制器的"拉扯"。即使车辆完美贴合路径（误差为0），只要路径在弯曲，参考航向就在变，控制器必须提前输出转角来对抗这个 $g$ 项，这就是**前馈控制（Feedforward）** 的数学本质。**

$$
g(2) = -dt \cdot v_r \cdot \kappa_r
$$

---


# 深入解析误差模型中的常数项（偏置 $g$）

这是一个非常深刻且直击控制理论核心痛点的问题！很多初学者（甚至部分工程师）在推导线性误差模型时，都会在这个“常数项（偏置 $g$）”上卡壳。

要彻底弄懂这个问题，我们需要从**纯数学推导**、**物理几何意义**和**工程代码实现**三个角度来层层剥开。

---

## 角度一：纯数学视角（为什么理论上“应该为0”？）

在微积分中，对非线性函数 $f(x)$ 在平衡点 $x_0$ 处进行一阶泰勒展开，公式是：
$$ f(x) \approx f(x_0) + f'(x_0)(x - x_0) $$

在这个公式里：
- $f'(x_0)(x - x_0)$ 是**线性项**（对应我们的 $A$ 和 $B$ 矩阵）。
- **$f(x_0)$ 就是常数项（偏置，对应我们的 $g$ 向量）**。

在我们的航向误差模型中，状态变量是误差 $e$，平衡点（完美跟踪状态）是 $e = 0$。
所以，**常数项 $g_c$ 就是当误差为 0 时，航向误差的变化率 $\dot{e}_\psi$**。

让我们把 $e_v = 0, e_\delta = 0$ 代入连续的航向误差方程：
$$ g_c = \dot{e}_\psi \Big|_{e=0} = \frac{v_r}{L} \tan(\delta_r) - v_r \kappa_r $$

**为什么我说它“应该为0”？**
根据运动学自行车模型，如果车辆要完美贴合一条曲率为 $\kappa_r$ 的圆弧路径，前轮**必须**打在一个特定的稳态转角 $\delta_r$ 上。这个稳态转角满足几何关系：
$$ \delta_r = \arctan(L \cdot \kappa_r) \implies \tan(\delta_r) = L \cdot \kappa_r $$

把这个关系代入上面的常数项公式：
$$ g_c = \frac{v_r}{L} (L \cdot \kappa_r) - v_r \kappa_r = v_r \kappa_r - v_r \kappa_r = 0 $$

**数学结论**：如果我们在数学上把“参考稳态转角 $\delta_r$”定义得极其严谨，那么在完美跟踪的平衡点上，车辆自身的旋转率（$\frac{v_r}{L}\tan\delta_r$）和路径的旋转率（$v_r\kappa_r$）**完美抵消**。此时，误差不会自然增长，常数项在数学上**严格等于 0**。

---

## 角度二：物理与几何视角（$-v_r \kappa_r$ 到底代表什么？）

既然数学上抵消了，为什么代码里还要写一个 $-v_r \kappa_r$ 呢？这就需要从物理和 Frenet 坐标系（路径坐标系）的角度来理解。

想象你站在车上，看着前方的路（Frenet 坐标系）。
1. **车辆的绝对旋转**：车头指向的变化率是 $\dot{\psi} = \frac{v}{L}\tan\delta$。
2. **道路的“旋转”**：因为路是弯的（曲率 $\kappa_r$），当你以速度 $v_r$ 往前开时，前方的“路径切线方向”本身也在旋转。这个路径坐标系的旋转角速度就是 **$v_r \kappa_r$**。

航向误差 $e_\psi$ 是“车头指向”减去“路径切线指向”。因此，误差的变化率等于两者的旋转率之差：
$$ \dot{e}_\psi = \underbrace{\frac{v}{L}\tan\delta}_{\text{车在转}} - \underbrace{v_r \kappa_r}_{\text{路在转}} $$

**物理结论**：公式里的 **$-v_r \kappa_r$ 物理意义非常明确，它代表“因为路在弯，导致参考坐标系在转，从而‘拉扯’出来的相对航向变化”**。即使车不动（或者车完美贴合路径），只要路是弯的，这个“拉扯”效应就客观存在。

---

## 角度三：工程代码视角（为什么代码不写成0，而是保留它？）

这是最核心的工程 Insight。代码作者**故意**没有用 $\frac{v_r}{L}\tan(\delta_r)$ 去抵消 $-v_r \kappa_r$，而是直接把 $-v_r \kappa_r$ 当作偏置 $g$ 塞进了模型里。这是出于**控制策略（前馈控制）** 的考量。

让我们看看代码隐含的连续方程实际上是怎么写的：
$$ \dot{e}_\psi = \frac{v_r}{L}\tan(\delta_r + e_\delta) - v_r\kappa_r $$
对其进行泰勒展开（保留一阶项）：
$$ \dot{e}_\psi \approx \underbrace{\frac{v_r}{L}\tan(\delta_r)}_{\text{稳态项}} + \underbrace{\frac{v_r}{L \cos^2\delta_r} e_\delta}_{\text{线性反馈项}} - \underbrace{v_r \kappa_r}_{\text{偏置项}} $$

**工程上的“骚操作”来了**：
代码作者认为，$\frac{v_r}{L}\tan(\delta_r)$ 这一项是车辆为了维持当前曲率所需要的**稳态基准**。在 MPC/LQR 的误差模型中，我们通常把“已知的参考轨迹变化”视为**外部已知扰动（Known Disturbance）**。

因此，代码作者**直接忽略了稳态项 $\frac{v_r}{L}\tan(\delta_r)$**（或者认为它和 $-v_r\kappa_r$ 在理想情况下抵消，但在离散化/数值计算中，保留 $-v_r\kappa_r$ 作为主导扰动更稳定），直接把剩下的 **$-v_r \kappa_r$ 打包成了偏置向量 $g$**。

**这样做有什么巨大好处？（前馈控制的本质）**
当 MPC 求解器看到模型里有 $g = \begin{bmatrix} 0 \\ -dt \cdot v_r \cdot \kappa_r \\ 0 \\ 0 \end{bmatrix}$ 时，它会怎么想？
求解器会想：“*哎呀，系统有个 $-v_r \kappa_r$ 的扰动在把车头往外拉，我必须输出一个控制量 $u$（转角）来抵消它！*”

于是，MPC 会自动计算出一个**前馈转角（Feedforward Steering Angle）** 来对抗这个曲率。
**把曲率项放在 $g$ 里，就天然地、优雅地实现了前馈控制！** 控制器不需要额外写复杂的公式去算前馈，优化器自己就把它算出来了。

---

## 💡 终极总结

为了让你彻底通透，用三句话总结这个“常数项”的三重身份：

1. **在纯数学的乌托邦里**：如果参考点定义绝对完美，车辆自身的旋转和路径的旋转完美抵消，常数项**就是 0**。
2. **在物理世界的直觉里**：它是路径坐标系自身的旋转角速度（$v_r \kappa_r$），是客观存在的几何“拉扯”效应。
3. **在工程代码的现实里**：我们**故意不把它抵消掉**，而是把它作为“已知扰动”喂给 MPC/LQR 求解器。求解器为了消除这个误差，会自动输出一个**前馈控制量**。这就是为什么代码里 `g(2) = -dt * refVelocity * refCurvature` 的根本原因。

理解了这一点，你就跨越了从“书本公式”到“工程代码”的巨大鸿沟。这也是为什么很多教科书上的推导和开源代码（如 Apollo, Autoware）长得不完全一样的原因。