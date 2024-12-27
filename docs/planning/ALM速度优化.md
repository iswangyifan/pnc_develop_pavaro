# 增广拉格朗日函数法在速度优化问题中的应用

# 1. 理论基础

## 1.1. 增广拉格朗日函数法及其求解过程

### 1.1.1.

对于一般的约束优化问题：

$$
\begin{aligned}&
\min \ f(x) \\ 
&s.t. \ \ \ \ h_i(x) = 0, i = 1,2,...,m\\
& \ \ \ \ \ \ \ \ \ g_j(x)\le 0, j=1,2,..., r
\end{aligned}\tag{1-1}

$$

增广拉格朗日函数法就是会构造一个增广拉格朗日函数，该函数的构造依赖于拉格朗日函数和约束的二次罚函数。

以等式约束为例，增广拉格朗日函数的定义为：

$$
\mathcal{L}_{\rho}(x,\lambda) = f(x) + \sum_{i=1}^m  \lambda_ih_i(x) + \frac{\rho}{2}\sum_{i=1}^m h_i(x)^2\tag{1-2}
$$

上式中:  $\lambda_i$为等式约束所对应的对偶变量， $\rho$为罚因子。

在工程实践中针对优化问题（1-1）常构造的增广拉格朗日函数如（1-3）所示。此时将带约束优化问题转换为了无约束优化问题

$$
\mathcal{L}_{\rho}(x,\lambda,\mu) = f(x) + \frac{\rho}{2}\sum_{i=1}^m \big\|h_i(x) +\dfrac{\lambda_i}{\rho}\big\| ^2+\frac{\rho}{2}\sum_{j=1}^r\big\|\max[{g_j(x) + \frac{\mu_j}{\rho},0}]\big\|^2\tag{1-3}
$$

其中：

- $\lambda_i$为等式约束所对应的对偶变量,  $\dfrac{\rho}{2}\sum_{i=1}^m \big\|h_i(x) +\dfrac{\lambda_i}{\rho}\big\| ^2$ 为等式约束对应的罚函数
- $\mu_i$为不等式约束对应的对偶变量, $\dfrac{\rho}{2}\sum_{j=1}^r\big\|\max[{g_j(x) + \frac{\mu_j}{\rho},0}]\big\|^2$ 为不等式约束对应的罚函数
- $\rho$为罚因子。

假设求解OCP问题的基本形式如（1-4），

$$
\begin{aligned}&
\min \ J \\ 
&s.t. \ \ \ \ x_0= \hat{x_0}\\
& \ \ \ \ \ \ \ \ \ x_{k + 1} = f (x_k, u_k)\\
& \ \ \ \ \ \ \ \ \ g_j(u_k)\le 0, j=1,2,..., r
\end{aligned}\tag{1-4}

$$

当系统初始状态及控制变量已知时，状态变量可以通过系统的状态方程得到。那么待优化变量可以仅为控制变量。

并且我们在使用时约束条件多为边界约束。等式约束也可以通过不等式约束进行表示。因此可对(1-4)应用phr-alm方法时，仅考虑不等式约束的形式，得到：

$$
\mathcal{L}_{\rho}(U,\mu) = J + \frac{\rho}{2}\sum\big\|\max[g_i(U) + \frac{\mu_i}{\rho},0]\big\|^2\tag{1-4}
$$

其中，$U$ 表示待优化的控制变量序列， $J$ 为目标函数。

### 1.1.2.

当增广拉格朗日函数构建完成后，可对于其进行优化求解。求解过程，可以看作有两层循环。

   内循环： 对于一个给定的对偶变量 $\mu_k$ 可以通过解无约束优化问题 (1-5), 计算最优的控制变量 $U_{k+1}$;  (原始变量下降过程)

$$
U_{k+1}\leftarrow\argmin_{U_k}\mathcal{L}_{\rho}({U_k},\mu)\ \  J + \frac{\rho}{2}\sum\big\|\max[g_i({U_k}) + \frac{\mu_i}{\rho},0]\big\|^2\tag{1-5}
$$

       对问题（1-5）可以通过L-BFGS 等方法进行求解。  同时在迭代过程中可以逐步减小允许的误差大小, 如公式（1-6）

$$
 \epsilon_{prec}^k = \xi^k *\min[1, \big\| \max[g(U_k), -\frac{\mu}{\rho}]\big\|] \tag{1-6}
$$

 根据kkt 稳定性条件，基于当前 $x_{k+1}$对 $u_{k+1}$ 进行更新 .(对偶变量过程，不断的逼近最优的 $u^*$)：

$$
u_{k+1} \leftarrow \max[u+\rho g(U_k), 0]\tag{1-6}
$$

则整个求解过程的循环迭代终止条件为：

$$
\begin{aligned}
&\big\|\max [ g(U), -\frac{\mu}{\rho} ]\big\|_{\infty} < \epsilon_{cons}, \\
&\big\|\nabla_U\mathcal{L}(U, \mu)\big\| < \epsilon_{prec}
\end{aligned}\tag{1-7}
$$

其中，误差的计算可以通过二范数得到，也可通过通过无穷范数得到。

**伪代码** 

---

增广拉朗格日函数法

---

1. 选取初始控制序列 $U^0$ ，乘子 $u^0$， 罚因子 $\rho_0 > 0$ .  约束违反度常数 $\epsilon >0$ ，精度常数 $\eta >0$ 以及  常数 $\gamma$,  $\beta$ , 变量 $\xi$;
2. **for** k = 0, 1, 2, …., **do** 
3.   以 $U^k$为初始点，求解
    
            $\min_{U^k}\mathcal{L}({U^k}, u^k),$   直到满足精度条件 $\big\|\nabla_{U^k}\mathcal{L}({U^k},\mu)\big\|< \eta_k$  得解 $U^{k+1}$
    
4. 计算 $U^{k+1}$ 对应得约束违反度 $v=\big\|\max(g(U^{k+1}), -\frac{\mu}{\rho})\big\|_{\infty}$
5. **if**  $v < \epsilon$  且  $\big\|\nabla_{U^k}\mathcal{L}({U^k},\mu)\big\|< \eta$  **then**
    
        得到逼近解，终止迭代
    
6. 更新乘子：
    
         $u_{k+1} \leftarrow \max[u+\rho g(U^{k+1}), 0]$
    
7. 更新罚因子 
    
        $\rho_{k+1} \leftarrow \min[(1 + \gamma)\rho_k,\beta]$
    
8. 减小子问题求解误差:
    
          $\xi =\xi * 0.1$
    
         $\eta_k =  \xi * \min(1.0, v)$
    

---

## 1.2 无约束优化求解方法：有限内存BFGS法（L-BFGS）

对于一个无约束优化问题，假定其Hessian 为正定的，待优化函数如下，

牛顿法在进行迭代优化求解时，不仅仅会考虑梯度信息，同时考虑目标函数的曲率信息(Hessian矩阵)，

$$
\min f(x)\tag{1-8}
$$

根据泰勒公式将 $f(x)$ 在 $x_k$ 处进行二阶泰勒展开,  其图像如下：

$$
f(x)≈\hat f(x) \triangleq f(x_k)+\nabla f(x_k)^T(x−x_k)+\frac{1}{2}(x−x_k)^T\nabla^2f(x_k)(x−x_k)
$$

![Untitled](%E5%A2%9E%E5%B9%BF%E6%8B%89%E6%A0%BC%E6%9C%97%E6%97%A5%E5%87%BD%E6%95%B0%E6%B3%95%E5%9C%A8%E9%80%9F%E5%BA%A6%E4%BC%98%E5%8C%96%E9%97%AE%E9%A2%98%E4%B8%AD%E7%9A%84%E5%BA%94%E7%94%A8%20633c7438bf5f4697a030aec6397f333e/Untitled.png)

将展开后的二次函数对x 进行求导，来计算展开后的函数的最优值：

$$
\nabla \hat f(x)=\nabla^2f(x_k)(x−x_k)+\nabla f(x_k)=0 
$$

解得：

$$
x=x_k−[\nabla^2f(x_k)]^{−1}\nabla f(x_k)
$$

因此牛顿法得迭代为：

$$
x_{k+1}=x_k−[\nabla^2f(x_k)]^{−1}\nabla f(x_k)
$$

得到其搜索方向为：

$$
d_k = -[\nabla^2 f(x_k)]^{-1} \nabla f(x_k)\tag{1-9}
$$

在纯牛顿法 （Pure Newton method)中，搜索步长为 $\alpha_k=1$。

但是牛顿法在其迭代优化过程中，需要计算Hessian矩阵及其逆矩阵。计算复杂度高。

为了解决上述问题，BFGS 拟牛顿法的主要目标就是找到一个矩阵 $B$ 使其逼近 $Hessian$ 矩阵的逆矩阵。

**伪代码如下：** 

![Untitled](%E5%A2%9E%E5%B9%BF%E6%8B%89%E6%A0%BC%E6%9C%97%E6%97%A5%E5%87%BD%E6%95%B0%E6%B3%95%E5%9C%A8%E9%80%9F%E5%BA%A6%E4%BC%98%E5%8C%96%E9%97%AE%E9%A2%98%E4%B8%AD%E7%9A%84%E5%BA%94%E7%94%A8%20633c7438bf5f4697a030aec6397f333e/Untitled%201.png)

其中，矩阵B的计算如公式

$$
B^{k+1} = (I-\dfrac{\Delta x\Delta g}{\Delta g^T\Delta x})B^k(I-\dfrac{\Delta g\Delta x^T}{\Delta g^T\Delta x})+\dfrac{\Delta x\Delta x^T}{\Delta g^T\Delta x} \tag{1-10}

$$

BFGS 拟牛顿法虽然克服了计算Hessian矩阵的困难，但$B^k$是稠密矩阵，存储该类型矩阵需要消耗$\mathcal{O}\left(n^2\right)$的内存，这还是不能适用于大规模问题。

L-BFGS 就是采用双循环递归算法解决该问题。

**伪代码如下：**

![Untitled](%E5%A2%9E%E5%B9%BF%E6%8B%89%E6%A0%BC%E6%9C%97%E6%97%A5%E5%87%BD%E6%95%B0%E6%B3%95%E5%9C%A8%E9%80%9F%E5%BA%A6%E4%BC%98%E5%8C%96%E9%97%AE%E9%A2%98%E4%B8%AD%E7%9A%84%E5%BA%94%E7%94%A8%20633c7438bf5f4697a030aec6397f333e/Untitled%202.png)

## 1.3. 矩阵求导基础：

**矩阵求导基础** ：

$$
\frac{\partial (x^T A x)}{\partial x} = Ax + A^T x\tag{1-11}
$$

**链式求导：**

[小白都能理解的矩阵与向量求导链式法则_矩阵的链式法则-CSDN博客](https://blog.csdn.net/bitcarmanlee/article/details/105668357)

标量对多向量的链式求导： $x\to y\to z$,其中 $z$ 为标量, $x、y$为向量,则

$$
\dfrac{\partial z}{\partial y} = (\dfrac{\partial y}{\partial x})^T \dfrac{\partial z}{\partial y}\tag{1-12}
$$

# 2. 速度规划问题构建

## 2.1. 系统状态方程：

定义系统状态变量 $X=[x_k, y_k, \phi_k,v_k ]$  控制变量为 $u = [a_k, \delta_k]$, 则系统的状态方程为：

$$
\begin{aligned}
\ddot{s}_{i+1} &= \ddot{s}_{i} + \int^{\Delta t}_{0} {j_{i \rightarrow i+1}} dt 
                         = \ddot{s}_{i} + j_{i \rightarrow i+1} \times \Delta t \\
\dot{s}_{i+1} &= \dot{s}_{i} + \int^{\Delta t}_{0} {\ddot{s}_{i \rightarrow i+1}} dt 
                  = \dot{s}_{i} + \ddot{s}_{i} \times \Delta t 
                  + \frac{1}{2} j_{i \rightarrow i+1} \times {\Delta t}^2 \\
s_{i+1} &= s_{i} + \int^{\Delta t}_{0} {\dot{s}_{i \rightarrow i+1}} dt 
         = s_{i} + \dot{s}_{i} \times \Delta t + \frac{1}{2} \ddot{s}_{i} \times {\Delta t}^2
         + \frac{1}{6} j_{i \rightarrow i+1} \times {\Delta t}^3
\end{aligned}\tag{2-1}
$$

## 2.2. 目标函数

$$
\begin{aligned}
 J=\min\ \ \displaystyle & w_{s_{ref}}\sum_{i = 0}^{n-1} (s_i-s_{ref})^2+ w_{v_{ref}}\sum_{i = 0}^{n-1} (\dot{s}-\dot{s}_{ref})^2+w_{ac}\sum_{i=0}^{n-1}\dot{s}_{i}^2* \kappa (s_i)\\
+&w_{\ddot{s}}\sum_{i=0}^{n-1}\ddot{s}_i^2 
+w_{j}\sum_{i=0}^{n-2}j_i^2 
\end{aligned}
\tag{2-2}
$$

## 2.3.   约束条件

边界约束：

$$
\begin{aligned}
&s_i \in s_{free}(i * \Delta t) \\
&\dot{s}_{i} \in [0, \dot{s}_{max}]  \\
&\ddot{s}_{i} \in [\ddot{s}_{min}, \ddot{s}_{max}] \\
&j_{i \rightarrow i+1} \in [j_{min}, j_{max}]  
\end{aligned} \tag{2-3}
$$

起点约束：

$$
s_0 = init\_s \\
\dot s_0 = init\_v\\
\ddot s_0 = init\_a \tag{2-4}
$$

# 3. 优化求解

## 3.1. LBFGS 求解库 使用

[https://github.com/ZJU-FAST-Lab/LBFGS-Lite](https://github.com/ZJU-FAST-Lab/LBFGS-Lite)

1. **优化主函数：**

```cpp
inline int lbfgs_optimize(int n,
                          double *x,
                          double *ptr_fx,
                          lbfgs_evaluate_t proc_evaluate,
                          lbfgs_stepbound_t proc_stepbound,
                          lbfgs_progress_t proc_progress,
                          void *instance,
                          lbfgs_parameter_t *_param,
                          double& gradient_norm,
                          int& iteration_count)
```

`proc_evaluate` 函数主要用来计算待优化函数的cost 及 梯度信息 

1. **`lbfgs_parameter_t` 参数信息：**

`mem_size`; //l-bfgs 中hessian逆矩阵的记录次数

`g_epsilon`; // 迭代停止条件, 梯度。

`past`; // 基于delta的收敛测试的距离。该参数确定迭代中的距离，以计算目标函数的下降率。如果此参数的值为零，则库不会执行基于增量的收敛测试。默认值为0。

`delta`; // 使用增量式时 目标函数的停止迭代条件 |f_per - f| / f < delta

`max_iterations`; // L-BFGS 最大迭代次数

`max_linesearch`; // 线搜索最大迭代步长

`min_step`; // 线搜索最小步长

`max_step`; // 线搜索最大步长

`f_dec_coeff`; // 线搜索，充分下降条件，系数

`s_curv_coeff`; // 线搜索， 曲率条件系数

`xtol`; // float 类型最小数值精度

`line_search_type`; // 线搜索方法

## 3.2**. 状态变量生成**

已知系统的状态方程，当系统的控制变量及初始状态明确后，可通过正向递推获取对应的状态变量。 

`forward` 函数主要用来正向递推更新状态变量的值。

```cpp
void forward(const Eigen::VectorXd& xk,const Eigen::VectorXd& uk,
                               Eigen::VectorXd& xk_1) {
  double dt2_ = dt_ * dt_;
  double dt3_ = dt2_ * dt_;
  xk_1 = xk;
  // a = a0 + j * t;
  xk_1(2) += uk(0) * dt_;
  // v = v0 + a0 * t + 1 / 2 * j * t ^ 2;
  xk_1(1) += xk(2) * dt_ + uk(0) * dt2_ / 2;
  // s = s0 + v0 * t + 1 / 2 * a0 * t ^ 2 + 1 / 6 * j * t ^ 3;
  xk_1(0) += xk(1) * dt_ + xk(2) * dt2_ / 2 + uk(0) * dt3_ / 6;
}
```

- 非线性系统状态空间方程也可进行表示：
    
    系统状态变量 $X=[x_k, y_k, \phi_k,v_k ]$  控制变量为 $u = [a_k, \delta_k]$, 系统的状态方程为：
    
    $$
    \begin{cases} 
    \dot x = v\cos(\phi) \\
    \dot y = v\sin(\phi) \\
    \dot \phi = v \tan(\delta)/L \\
    \dot v = a
    
    \end{cases}
    $$
    
    ```cpp
    void forward(const VectorXd& xk, const VectorXd& uk, VectorXd& xk_1) {
        // const auto& x = xk(0);
        // const auto& y = xk(1);
        const auto& phi = xk(2);
        const auto& v = xk(3);
        const auto& a = uk(0);
        const auto& delta = uk(1);
        xk_1 = xk;
        xk_1(0) += v * std::cos(phi) * dt_; //  
        xk_1(1) += v * std::sin(phi) * dt_; // 
        xk_1(2) += v / ll_ * std::tan(delta) * dt_; // 
        xk_1(3) += a * dt_; // 
      }
    ```
    

## 3.3   目标函数对控制变量梯度计算

因为 $x_{k+1} = f(x_k, u_k, \Delta_t)$，因此控制变量求梯度时，需要同时计算 $\dfrac{\partial \mathcal L}{\partial x_{k}}$ 。

因为下一时刻的状态变量同当前时刻状态变量相关，无法直接得到目标函数对当前时刻状态变量得梯度。但可以通过回溯的方法，反向求解各状态量及控制量的梯度。

令 $V(x_t, t)$ 表示 $t$ 时刻对应的cost, 用 $V_t$ 进行简化表示,

根据链式求导 目标函数对x(k)求偏导有k时刻和k+1时刻两部分组成：

$$
\dfrac{\partial \mathcal L}{\partial x_k}= \dfrac{\partial V_k}{\partial x_k} + \dfrac{\partial \mathcal L}{\partial x_{k+1}}*\dfrac{\partial x_{k+1}}{\partial x_k} \tag{3-1}
$$

则待优化问题对控制量**梯度为：**

$$
\dfrac{\partial \mathcal L }{\partial u_k} = \dfrac{\partial V_k}{\partial u} + \dfrac{\partial \mathcal L}{\partial x_{k+1}} \dfrac{\partial x_{k+1}}{\partial u_{k+1}}\tag{3-2}
$$

`backward` 函数主要用来求解 $\dfrac{\partial J_X }{\partial u_k} = \dfrac{\partial x_{k+1}}{\partial u_{k+1}}$  及 $\dfrac{\partial J}{\partial x_{k+1}}*\dfrac{\partial x_{k+1}}{\partial x_k}$

```cpp
void backward(const Eigen::VectorXd& xk,const Eigen::VectorXd& uk,
              const Eigen::VectorXd& grad_xk_1,
              Eigen::VectorXd& grad_xk,
              Eigen::VectorXd& grad_uk) {

  double dt2_ = dt_ * dt_;
  double dt3_ = dt2_ * dt_;
  grad_uk.setZero();
  grad_xk = grad_xk_1;

  grad_uk(0) += grad_xk_1(2) * dt_;

  grad_xk(2) += grad_xk_1(1) * dt_;
  grad_uk(0) += grad_xk_1(1) * dt2_ / 2;

  grad_xk(1) += grad_xk_1(0) * dt_;
  grad_xk(2) += grad_xk_1(0) * dt2_ / 2;
  grad_uk(0) += grad_xk_1(0) * dt3_ / 6;
}
```

- 非线性问题实例（车辆运动学方程)
    
    ```cpp
    
      void backward(const VectorX& xk, const VectorU& uk, const VectorX& grad_xk_1,
                    VectorX& grad_xk, VectorU& grad_uk) {
        // const auto& x = xk(0);
        // const auto& y = xk(1);
        const auto& phi = xk(2);
        const auto& v = xk(3);
        // const auto& a = uk(0);
        const auto& delta = uk(1);
        const auto& grad_x_1 = grad_xk_1(0);
        const auto& grad_y_1 = grad_xk_1(1);
        const auto& grad_phi_1 = grad_xk_1(2);
        const auto& grad_v_1 = grad_xk_1(3);
        // auto& grad_x = grad_xk(0);
        // auto& grad_y = grad_xk(1);
        auto& grad_phi = grad_xk(2);  
        auto& grad_v = grad_xk(3);
        auto& grad_a = grad_uk(0);
        auto& grad_delta = grad_uk(1);
        grad_xk = grad_xk_1;
        grad_uk.setZero();
        grad_v += grad_x_1 * std::cos(phi) * dt_;
        grad_phi += grad_x_1 * v * (-std::sin(phi)) * dt_;
        grad_v += grad_y_1 * std::sin(phi) * dt_;
        grad_phi += grad_y_1 * v * std::cos(phi) * dt_;
        grad_v += grad_phi_1 * std::tan(delta) / ll_ * dt_;
        // 由于grad_uk设为0了 故+=没关系
        grad_delta +=
            grad_phi_1 * v / ll_ / std::cos(delta) / std::cos(delta) * dt_;
        grad_a += grad_v_1 * dt_;
      }
    ```
    

## 3.4. 无约束优化问题构建：

$$
\argmin_{U} \mathcal{L}(U,\mu) = J + \frac{\rho}{2}||\max{g(U) + \frac{\mu}{\rho},0}||^2\tag{3-3}
$$

### 3.4.1. 基本

- 基于初始控制序列或上一步优化得到的最优控制序列，以及初始状态，更新未来时刻状态变量：
- 通过回溯计算cost及梯度：
    - 计算k+1 时刻 函数 $\mathcal L$关于控制变量的cost 及梯度；
        - 原代价函数关于 $x_{k +1}$ 的cost 及 梯度
        - 计算二次罚函数 关于  $x_{k +1}$ 的cost 及 梯度
    - 计算状态变量对 $x_{k+1}$ 对 k 时刻状态变量 $x_k$ 及控制量 $u_k$ 的导数
    - 更新k 时刻 函数 $\mathcal L$关于控制变量的cost及梯度；

### 3.4.2. **约束的二次罚函数的cost及梯度**

二次罚函数的基本形式为：

$$
P = \frac{\rho}{2}\big\|\max{g(U) + \frac{\mu}{\rho},0}\big\|^2\tag{3-4}
$$

 以 $a_{\min} < a  < a_{\max}$ 为例，计算cost 及梯度

- 上边界：
    
    $g(a_i): a_i - a_{\max} < 0$ 则，对应的cost为
    
    $$
    P_{a_i} = \begin{cases}
    \begin{aligned}
    &\dfrac{\rho}{2}(a_i-a_{\max} +\dfrac{\mu_{1}}{\rho} )^2, &a_i-a_{\max} +\dfrac{\mu_1}{\rho} > 0 \\
    &0 , &a_i-a_{\max} +\dfrac{\mu_1}{\rho} \le 0
    \end{aligned}
    \end{cases}\tag{3-5}
    $$
    
    对应的梯度：
    
    $$
    \dfrac{\partial P}{\partial a_i} = \begin{cases}
    \begin{aligned}
    &\rho(a_i-a_{\max} +\dfrac{\mu_1}{\rho} ), &a_i-a_{\max} +\dfrac{\mu_1}{\rho} > 0 \\
    &0 , &a_i-a_{\max} +\dfrac{\mu_1}{\rho} \le 0
    \end{aligned}
    \end{cases}\tag{3-6}
    $$
    
- 下边界：

$g(a_i): -a_i + a_{\min} < 0$ 则，对应的cost为

$$
P_{a_i} = \begin{cases}
\begin{aligned}
&\dfrac{\rho}{2}(-a_i+a_{\min} +\dfrac{\mu_{2}}{\rho} )^2, &-a_i+a_{\min}  +\dfrac{\mu_2}{\rho} > 0 \\
&0 , &-a_i+a_{\min}  +\dfrac{\mu_2}{\rho} \le 0
\end{aligned}
\end{cases}\tag{3-7}
$$

对应的梯度：

$$
\dfrac{\partial P}{\partial a_i} = \begin{cases}
\begin{aligned}
&-\rho(-a_i+a_{\min}+\dfrac{\mu_2}{\rho} ), &-a_i+a_{\min}+\dfrac{\mu_2}{\rho} > 0 \\
&0 , &-a_i+a_{\min} +\dfrac{\mu_2}{\rho} \le 0
\end{aligned}
\end{cases}\tag{3-8}
$$

## 3.5. 更新拉格朗日乘子 ，内循环求解精度，罚因子等

$$
u\leftarrow \max[u+\rho g(U), 0]\tag{3-9}
$$

$$
 \epsilon_{prec}^k = \xi^k *\min[1, \big\| \max[g(U_k), -\frac{\mu}{\rho}]\big\|] \tag{3-10}
$$

$$
\rho \leftarrow \min[(1 + \gamma)\rho,\beta] \tag{3-11}
$$

## 3.6. 判断是否满足迭代停止条件：

$$
\begin{aligned}
&\big\|\max[g(U), -\frac{\mu}{\rho}]\big\|_{\infty} < \epsilon_{cons}, \\
&||\nabla_U\mathcal{L}(U, \mu)|| < \epsilon_{prec}
\end{aligned}\tag{3-9}
$$

# 4. 同osqp对比：

运行速度：采用benchmark 对同一数据进行优化求解：