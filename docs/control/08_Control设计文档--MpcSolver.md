# 08\_Control设计文档--MpcSolver

|  项目名称  |  L4-Control  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |   |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**控制模块-MpcSolver设计文档**

|  编制：  |  施文征  |  日期：  |   2023-04-27   |
| --- | --- | --- | --- |
|  审核：  |   |  日期：  |   |
|  批准：  |   |  日期：  |   |

**修订记录**

|  撰写人  |  时间  |  版本  |  修改内容  |
| --- | --- | --- | --- |
|  施文征  |   2023-04-27   |  v0.1  |  初版  |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |

**目录**

1 模块功能描述1

2 接口说明1

3 算法设计1

4 接口补充1

5 问题讨论1

## 1 模块功能描述

该模块为OSQP二次规划的求解器，为求解MPC问题，定义了MpcSolver类，主要实现了OSQP优化求解MPC的功能。

利用MpcOptimizer的输入，得到车辆的加速和方向盘转角命令。

## 2 接口说明

 1、构造函数，初始化该类的各个全局变量

```plaintext
  MpcOsqp(const std::vector<Eigen::MatrixXd> &matrix_a, 
  				const std::vector<Eigen::MatrixXd> &matrix_b,  				
          const std::vector<Eigen::MatrixXd> &matrix_c,
          const Eigen::MatrixXd &matrix_q,           
          const Eigen::MatrixXd &matrix_q_f, 
          const Eigen::MatrixXd &matrix_r,
          const Eigen::MatrixXd &matrix_rd, 
          const Eigen::MatrixXd &matrix_initial_x,
          const Eigen::MatrixXd &matrix_u_lower,
          const Eigen::MatrixXd &matrix_u_upper,
          const Eigen::MatrixXd &matrix_dot_u_lower,
          const Eigen::MatrixXd &matrix_dot_u_upper,
          const std::vector<Eigen::MatrixXd> &matrix_x_lower,
          const std::vector<Eigen::MatrixXd> &matrix_x_upper,
          const std::vector<Eigen::MatrixXd> &matrix_x_ref, 
		  const MpcSolverData &mpc_solver_data)
```

假设在采样时刻k得到系统的状态方程：

$X(k+1) = A(k)\*X(k) + B(k)\*U(k) + C(k)$

式中，$A(k)$, $B(k)$,$B(k)$分别为k时刻线性化的系统矩阵、输入矩阵和干扰矩阵。

同时已经得到状态量和输入量的上下限$X\_{min}$,$X\_{max}$,$U\_{min}$,$U\_{max}$,$dU\_{min}$,$dU\_{max}$ $Q(k)$, $R(k)$为k时刻的状态惩罚矩阵和输入惩罚矩阵。各参数对应表格如下：

|  参数  |  代码变量名称  |  备注  |
| --- | --- | --- |
|  A(k)  |  matrix\_a  |  vector  |
|  B(k)  |  matrix\_b  |  vector  |
|  C(k)  |  matrix\_c  |  vector  |
|  Q(k)  |  matrix\_q  |  状态量权重矩阵，配置参数  |
|  R(k)  |  matrix\_r  |  控制量权重矩阵，配置参数  |
|  Rd  |  matrix\_rd  |  控制量速率权重矩阵，配置参数  |
|  x(k)  |  matrix\_initial\_x  |  初始状态  |
|  $X\_{max}$  |  matrix\_x\_upper  |  vector 状态量限制  |
|  $X\_{min}$  |  matrix\_x\_lower  |  vector 状态量限制  |
|  $U\_{max}$  |  matrix\_u\_upper  |  控制量物理限制  |
|  $U\_{min}$  |  matrix\_u\_lower  |  控制量物理限制  |
|  $dU\_{min}$  |  matrix\_dot\_u\_lower  |  控制量速率约束  |
|  $dU\_{max}$  |  matrix\_dot\_u\_upper  |  控制量速率约束  |
|  参考轨迹  |  matrix\_x\_ref  |  vector 参考轨迹  |
|  求解器数据  |  mpc\_solver\_data  |  struct 求解器的配置参数  |

mpc\_solver\_data 中，  max\_iter为最大迭代次数(配置参数); prediction\_horizon为预测时域(配置参数); control\_horizon为控制时域(配置参数)；eps\_abs为绝对收敛阈值(配置参数)，eps\_rel 为相对收敛阈值，time\_limit 为时间收敛阈值。

state\_dim\_是状态矩阵的维度，等于矩阵Bd的行数 ；control\_dim\_是控制矩阵的维度，等于矩阵Bd的列数 ；num\_param\_是OSQP求解器待求解的变量X包含的参数个数。

2、求解函数，将求解的结果存储vector control\_cmd中。

```plaintext
 bool Solve(std::vector<double> *control_cmd)
```

在MpcOptimizer类中使用cmd中第一个控制量进行控制。

## 3 算法设计

求解函数`bool Solve(std::vector *control_cmd)`的主流程如下：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/RyPE1k8QKix3qZJK/259f38cae3ff4bfa80fa6f789f36c14b0706.png)

**3.1  优化目标函数如下**

$J = Q\_f(z\_{N\_p,ref}-z\_{N\_p})^2+Q\sum\_{t = 0}^{N\_p -1}({z\_{t,ref}-z\_{t}})^2+R\sum\_{t = 0}^{N\_c -1}{u\_t}^2 + R\_d\sum\_{t = 0}^{N\_c -2}({u\_{t+1} - u\_t})^2$

其中，$z\_{ref}$为参考点的状态；$Q\_f$为 终点状态向量权重矩阵， 4\*4 的对角阵；Q 为 状态向量权重矩阵， 4\*4 的对角阵； R 为控制向量权重矩阵， 2\*2 的对角阵；Rd 为控制向量权重速率矩阵，2\*2 的对角阵。

约束如下：

$x\_{k+1} = A(k)\*x(k) + B(k)\*u(k) + C(k)$

$x\_{min}<= x\_k <= u\_{max}$

$u\_{min}<= u\_k <= u\_{max}$

$du\_{min}<= du\_k <= du\_{max}$

$x\_0 = x\_{init}$

mpc\_solver 中x为二次规划问题的决策变量，由当前时刻的状态变量，当前时刻的输入，预测的状态变量和输入构成。

$x = \left\[ \begin{matrix} x(k) \\ x(k+1)  \\ ... \\ x(k +N\_p ) \\ u(k) \\ u(k+1)  \\ ... \\ u(k +N\_c -1 ) \end{matrix} \right\]$

state\_dim\*（ prediction\_horizon+1）+ control\_dim\*control\_horizon 行，1列；state\_dim为状态变量个数，control\_dim为控制变量个数。Np 为预测时域， Nc 为控制时域。

OSQP二次规划的标准形式如下：

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/EPd6l2gYLm92n7Ma/img/a67012ca-3670-4d74-a9b5-7e895fe5bce9.png)

上述规划问题只包含不等式约束。 对于等式约束$A\_{eq} = b\_{eq}$，应该对其进行如下变换，将其转化为不等式约束, 如下。

$b\_{eq}<=A\_{eq} <= b\_{eq}$

约束中的等式约束转成如下的形式：

$-C(k) <= A(k)\*x(k) + B(k)\*u(k) - x\_{k+1} <= -C(k)$

$-x\_{init} <= -x\_0 <= -x\_{init}$

针对OSQP的该种接口形式，需要对MPC优化问题进行重新构造，从而适配接口。也就是求上面的Hessian Matrix P, Gradient Vector q, Equality Constraint Matrix Ac 和Equality Constraint Vectors l,u。OSQP Solver中的矩阵采用CSC格式。

**3.2  矩阵 P A，向量 q l u 构造：**

Hessian矩阵P形式如下：

$\begin{bmatrix}   &Q  &0  &0  &0  &0  &0  &0  &0  &0 &0 \\   &0  &Q  &0  &0  &0  &0  &0  &0  &0 &0\\   &0  &0  &...  &0  &0  &0  &0  &0  &0 &0\\   &0  &0  &0  &Q  &0  &0  &0  &0  &0 &0\\   &0  &0  &0  &0  &Qf  &0  &0  &0  &0 &0\\   &0  &0  &0  &0  &0  &R+Rd  &-Rd  &0  &0 &0\\   &0  &0  &0  &0  &0  &-Rd  &R+2Rd  &-Rd  &0 &0\\   &0  &0  &0  &0  &0  &0  &-Rd  &...  &0 &0\\   &0  &0  &0  &0  &0  &0  &0  &0  &R+2Rd &-Rd\\   &0  &0  &0  &0  &0  &0  &0  &0  &-Rd &R+Rd \end{bmatrix}$

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/X8oLl9JjKdJynapY/img/75a15033-ca60-4edb-bace-dd4e8ea2df97.png)

Np 个Q，1 个Qf，Nc 个R； P为state\_dim\*（Np+1）+ control\_dim\*Nc 行，state\_dim\*（Np+1）+ control\_dim\*Nc 列矩阵。通过如下函数计算：

```plaintext
  void CalculateKernel(std::vector<c_float> *P_data,
                       std::vector<c_int> *P_indices,
                       std::vector<c_int> *P_indptr)
```

Gradient Vector q构造形式如下：

$q = \left\[ \begin{matrix} -Q\*x\_{ref}(k) \\ -Q\*x\_{ref}(k+1)  \\ ... \\ -Q\_f\*x\_{ref}(k +N\_p ) \\ 0 \\ 0  \\ ... \\ 0 \end{matrix} \right\]$

Np个Q\*Xref, 1 个Qf\*Xref； q为state\_dim\*（Np+1）+ control\_dim\*Nc 行，1列矩阵。通过如下函数计算：

```plaintext
  void CalculateGradient()
```

里面反复用到了Eigen中的块操作.block方法：

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/EPd6l2gYLm92n7Ma/img/e7ede266-d95d-4b1d-b24f-6346be9c5ae2.png)

Equality Constraint Matrix(2\*state\_dim\*（Np+1）+ control\_dim\*Nc + control\_dim\*(Nc-1) 行，state\_dim\*（Np+1）+ control\_dim\*Np 列矩阵)构造如下， 包括上下两个部分，上部分对应等式约束(state\_dim\*（Np+1）行，state\_dim\*（Np+1）+ control\_dim\*Np 列矩阵)，下部分对应不等式约束（state\_dim\*（Np+1）+ control\_dim\*Nc + control\_dim\*()Nc-1) 行，state\_dim\*（Np+1）+ control\_dim\*Np 列矩阵）， 每个部分又分为左右两部分， 左部分对应于决策变量中的状态量x(k)部分（state\_dim\*（Np+1）\*2 行，state\_dim\*（Np+1）列），右部分对应决策变量中输入量u(k)部分（state\_dim\*（Nc+1）行，state\_dim\*Np + control\_dim\*Np 列）。

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/X8oLl9JjKdJynapY/img/f019eac1-3976-4e22-aeb5-8c053f0d985f.png)

通过如下函数计算：

```plaintext
  void CalculateEqualityConstraint(std::vector<c_float> *A_data,
                                   std::vector<c_int> *A_indices,
                                   std::vector<c_int> *A_indptr)
```

Constraint Vector 中， l 和 u 形式如下：

l =$\begin{bmatrix}  -x0\\  -C\\  ...\\  -C\\  Xmin\\  ...\\  Xmin\\  Umin\\  ...\\  Umin\\  dt\*delta\_{min}\\  ...\\  dt\*delta\_{min}\\ \end{bmatrix}$; u =$\begin{bmatrix}  -x0\\  -C\\  ...\\  -C\\  Xmax\\  ...\\  Xmax\\  Umax\\  ...\\  Umax\\  dt\*delta\_{max}\\  ...\\  dt\*delta\_{max}\\ \end{bmatrix}$

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/X8oLl9JjKdJynapY/img/9bf26ef9-e59f-420c-86cb-61b0ed5db0f6.png)

2\*state\_dim\*（Np+1）+ control\_dim\*Nc  +control\_dim\*(Nc-1) 行，1列矩阵。通过如下函数计算：

```plaintext
  void CalculateConstraintVectors()
```

根据以上的数据构造OSQPData；OSQPData 成员定义如下：

|  成员  |  描述  |
| --- | --- |
|  c\_int n  |  number of variables n  |
|  c\_int m  |  number of constraints m  |
|  csc \*p  |  the upper triangular part of the quadratic cost matrix P in csc format (size n x n).  |
|  csc \*A  |  linear constraints matrix A in csc format (size m x n)  |
|  c\_float \*q  |  dense array for linear part of cost function (size n)  |
|  c\_float \*l  |  dense array for lower bound (size m)  |
|  c\_float \*u  |  dense array for upper bound (size m)  |

\*p对应于上文中的P矩阵，通过`CalculateKernel(&P_data, &P_indices, &P_indptr)`求解。 \*A对应于上文中的A矩阵，通过CalculateEqualityConstraint(&A\_data, &A\_indices, &A\_indptr) 进行求解，最终把它们转化成csc矩阵的形式。

难点在于\*p 和\*A的构造，它们采用了稀疏矩阵存储格式(CSC矩阵)形式。CSC矩阵的格式如下：

```plaintext
/**
 * Create Compressed-Column-Sparse matrix from existing arrays
    (no MALLOC to create inner arrays x, i, p)
 * @param  m     First dimension
 * @param  n     Second dimension
 * @param  nzmax Maximum number of nonzero elements
 * @param  x     Vector of data
 * @param  i     Vector of row indices
 * @param  p     Vector of column pointers
 * @return       New matrix pointer
 */
csc* csc_matrix(c_int    m,
                c_int    n,
                c_int    nzmax,
                c_float *x,
                c_int   *i,
                c_int   *p);
```

**3.3  构造OSQPSettings****：**

参考 如下链接的定义， 定义需要的 settings，相关参数由配置参数设定。

[https://osqp.org/docs/interfaces/solver\_settings.html](https://osqp.org/docs/interfaces/solver_settings.html)

目前采用的参数设置如下：

|  参数  |  描述  |  允许值  |  设定值  |
| --- | --- | --- | --- |
|  polish   |  Perform polishing  |  True/False  |  True  |
|  max\_iter   |  Maximum number of iterations  |  0 < max\_iter (integer)  |  500  |
|  eps\_abs   |  Absolute tolerance  |  0 <= eps\_abs  |  0.01  |
|  eps\_rel   |  Relative tolerance  |  0 <= eps\_rel  |  0.01  |
|  verbose   |  Print output  |  True/False  |  False  |
|  scaled\_termination   |  Scaled termination conditions  |  True/False  |  True  |
|  time\_limit   |  Run time limit in seconds  |  0 (disabled) or 0 <= time\_limit  |  1  |

**3.4 构造 OSQPWorkspace：**

通过

```plaintext
/**
 * Initialize OSQP solver allocating memory.
 *
 * All the inputs must be already allocated in memory before calling.
 *
 * It performs:
 * - data and settings validation
 * - problem data scaling
 * - automatic parameters tuning (if enabled)
 * - setup linear system solver:
 *      - direct solver: KKT matrix factorization is performed here
 *      - indirect solver: KKT matrix preconditioning is performed here
 *
 * NB: This is the only function that allocates dynamic memory and is not used
 *during code generation
 *
 * @param  data         Problem data
 * @param  settings     Solver settings
 * @return              Solver environment
 */
OSQPWorkspace* osqp_setup(const OSQPData *data,
                          OSQPSettings   *settings);
```

使用Data和Settings构造`OSQPWorkspace`，`OSQPWorkspace`定义如下：

[https://osqp.org/docs/interfaces/C.html#\_CPPv413OSQPWorkspace](https://osqp.org/docs/interfaces/C.html#_CPPv413OSQPWorkspace)

**3.5 OSQP 求解**

最终通过`c_int osqp_solve(OSQPWorkspace *work)`

调用OSQP库进行求解。返回的状态有以下几种：

|  **Status**  |  **Constant**  |  **Value**  |
| --- | --- | --- |
|  solved  |  OSQP\_SOLVED  |  1  |
|  solved inaccurate  |  OSQP\_SOLVED\_INACCURATE  |  2  |
|  maximum iterations reached  |  OSQP\_MAX\_ITER\_REACHED  |  \-2  |
|  primal infeasible  |  OSQP\_PRIMAL\_INFEASIBLE  |  \-3  |
|  primal infeasible inaccurate  |  OSQP\_PRIMAL\_INFEASIBLE\_INACCURATE  |  3  |
|  dual infeasible  |  OSQP\_DUAL\_INFEASIBLE  |  \-4  |
|  dual infeasible inaccurate  |  OSQP\_DUAL\_INFEASIBLE\_INACCURATE  |  4  |
|  interrupted by user  |  OSQP\_SIGINT  |  \-5  |
|  run time limit reached  |  OSQP\_TIME\_LIMIT\_REACHED  |  \-6  |
|  unsolved  |  OSQP\_UNSOLVED  |  \-10  |
|  problem non convex  |  OSQP\_NON\_CVX  |  \-7  |

最终求解器的信息存储在 workspace->info 结构中；计算结果存储在osqp\_workspace 的 solution 中。

## 4 接口补充

## 5 问题讨论

参考 1. 

[https://github.com/osqp/osqp](https://github.com/osqp/osqp)

参考 2.