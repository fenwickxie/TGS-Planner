# 从点云到跨层导航：TGS-Planner 原理与源码图解

[第一篇 · 论文中文译文](./README.md) · 第二篇 · 对照仓库 `abd91c9`。式号沿用所附预印本；下文自行推导的等价式、手算数据和示意图用于理解算法，不是论文实验数据。源码链接定位到文件及关键行，若预览器不跳行，可在文件内搜索相邻的函数名。

**为什么同样是 8 cm 的高度差，有时要走过去，有时必须绕开？** 如果地图本就有一级 8 cm 的台阶，回波与踏面重合，残差接近零；如果先验是平地，回波却整体高了 8 cm，就可能是新放的箱子。还有一种情况：整片地面都高了 8 cm，可能是定位漂移。判断顺序至关重要：先选对层，再估计共同偏差，最后才判断局部变化。

![三阶段数据流：地图同时输入规划与融合，实时扫描只输入融合](./pipeline.svg)

| 阅读问题 | 论文 | 实现入口 |
|---|---|---|
| 一列 XY 怎么放下两层楼？ | III-A，式 1 | [surface.hpp](../../src/tgs_core/include/tgs_core/surface.hpp#L11) |
| 楼梯下方点更多，为什么不选下层？ | III-B，式 2–4 | [support_curve.hpp](../../src/tgs_core/mapping/src/surface_builder/support_curve.hpp#L146) |
| 什么时候应平滑、补面，什么时候只连边？ | III-C/D，式 5–9 | [joint_carriers.hpp](../../src/tgs_core/mapping/src/surface_builder/joint_carriers.hpp#L85)、[topology.cpp](../../src/tgs_core/mapping/src/surface_builder/common/topology.cpp#L124) |
| 如何证明一条捷径全程有地面？ | IV-A，式 10–11 | [surface_planner.cpp](../../src/tgs_core/src/surface_planner.cpp#L605) |
| 如何区分漂移、踏面、箱子和坑洞？ | IV-B，式 12–14 | [online_fusion.cpp](../../src/tgs_core/src/online_fusion.cpp#L1512) |
| 怎样核对参数和实验结论？ | V–VI | [工程指南](../ENGINEERING.md)、[核心测试](../../src/tgs_core/tests/test_tgs_core.cpp) |

## 1. 先把四种“高度”和两条“轨迹”分开

历史传感器轨迹 $T$ 是采集时的记录；全局路线 $\mathcal P$ 是现在要走的路，允许反向、绕行或换目标。两者不等价。前者帮助判断曾经踩在哪一层；后者告诉在线模块当前应与哪一层比较。

| 高度 | 含义 | 误用后果 |
|---|---|---|
| $z_T$ | 历史传感器原点在世界系的高程 | 当作地面，整张图会被抬高 |
| $z_T-H_0$ | 标称安装高度给出的地面初猜 | 当成真值，会把步态起伏写进地图 |
| $h_i(x,y)$ | 某层有限面片上的支撑高度 | 忽略层号或定义域，会在楼梯井里查到别层 |
| $h_i+h_{\rm base}$ | 机身参考高度（未作坐标反变换前） | 当成支撑路线，再加一次机身高度会重复抬升 |

建图输入是同一坐标系、米制、Z 轴向上的已配准点云和有序传感器位姿。若只有机身位姿，需要先用外参 $T_{WS}=T_{WB}T_{BS}$ 得到传感器位姿。这里 $T_{AB}$ 把 B 系坐标变到 A 系。安装点不在机身中心时，俯仰会改变安装偏移在世界 Z 方向上的分量，不能只给每一帧加一个常数。

### 式（1）在内存里是什么

在 [Surface](../../src/tgs_core/include/tgs_core/surface.hpp#L32) 中，`vertices` 是三维坐标，`faces` 用三个顶点索引表面，`owner` 指向所属单元。`cells` 保存栅格坐标 `gx, gy`、层标识 `sheet` 与来源位掩码 `evidence`。`links` 指明两个单元能否转移，`is_step` 区分连续接缝和离散步阶。标签 $\mathcal B$ 并不是独立的二维代价图：`SurfaceFace::IsTraversable()` 要求 `cost` 和 `status` **同时为零**。来源 $\Pi$ 和通行标签回答不同问题：“从何而来”不等于“能否通行”。

同一 XY 上可以有高度 0 m 和 3 m 的两个面。以 2.97 m 和 0.16 m 容差查找时，上层残差 0.03 m，下层残差 2.97 m。以 1.5 m 查询时，两个都不合格；不能因为某个面比较近就强制吸附。需要检查所有层时用 [QueryAllHeights](../../src/tgs_core/src/surface_planner.cpp#L1189)，而非只看一次最近高度查询。

**调用顺序也有差异。** 论文算法 1 先述连接，再述标签。实际 [建图主程序](../../src/tgs_core/mapping/src/continuous/stair/main.cpp#L77) 先按配置过滤静止姿态、整理轨迹，再调用 `buildGround`，可选地做标签前清理，随后 `labelGround → rebuildTopology → postTopologyCleanup`（最后一步按配置触发）。调试时应按可执行程序顺序读日志。[建图 CMake](../../src/tgs_core/mapping/CMakeLists.txt#L104) 指明了参与构建的 `surface_builder` 源文件；不能只凭搜索到的同名头文件判断实现。

![四幅几何图：高度分支、端点约束、足迹扫掠和射线穿越](./geometry.svg)

## 2. 沿楼梯选层：为什么要动态规划

### 2.1 一段楼梯变成一串选择题（图 A）

局部梯段的起终点水平坐标为 $a,b$。取

$$
e_s=\frac{b-a}{\|b-a\|_2},\qquad e_u=(-e_{s,y},e_{s,x}),\qquad
\begin{pmatrix}s\\u\end{pmatrix}=
\begin{pmatrix}e_s^\top\\e_u^\top\end{pmatrix}(p_{xy}-a).
$$

这只是一次平移和旋转，不改变米制距离。直梯上 $s$ 随行进大致递增，$u$ 表示左右偏离。若把折返楼梯强行投到同一条轴上，去程和回程就会共用同一个 $s$，甚至连 $b-a$ 都可能接近零。因此 [局部曲线构建](../../src/tgs_core/mapping/src/surface_builder/support_curve.hpp#L148) 拒绝水平弦长小于 0.5 m 或沿轴回退超过 0.50 m 的单段拟合；这不是说全局路线不能折返。

长度 $L$、分辨率 $r$ 产生 $N=\lceil L/r\rceil+1$ 个站，实际站距 $L/(N-1)$。该曲线分支要求 $|n_z|\ge0.70$、距轨迹横向不超过 0.30 m、位于传感器下方 0.15–1.50 m。点在最近站及相邻站中按纵距不超过 0.08 m 入桶。桶内高度排序，相邻差不超过 0.04 m 的点串为一簇，至少 3 点才形成候选，取中位数。注意这是**相邻差**而非整簇高差。少于 4 个有效观测站时，该拟合不能成立。

### 2.2 两套 DP 的目标不同

1. **整条采集轨迹的地面初猜**。[buildGround](../../src/tgs_core/mapping/src/surface_builder/trajectory_ground.cpp#L387) 通过 [prepareGroundPrior](../../src/tgs_core/mapping/src/common/input_preparation.cpp#L73) 进入 [recorded_ground_fit.hpp](../../src/tgs_core/mapping/src/common/recorded_ground_fit.hpp#L356)。启用地面 DP 时，除实测候选外，还在目标离地高度对应的地面初值上添加偏移 $0,-0.16,+0.16,-0.32$ m 的合成候选，代价为 $1.35+1.4|\text{offset}|$。若候选地面高差为 $\Delta f$、传感器高差为 $\Delta p_z$，基本转移代价为 $2.8|\Delta f-\Delta p_z|$；超过 $0.22+0.85d_{xy}+|\Delta p_z|$ 的部分再乘 12 惩罚，近乎原地的大跳变还有附加惩罚。这些是软代价，合成高度不是实测踏面。
2. **局部梯段拟合**。[stair_curve::build](../../src/tgs_core/mapping/src/surface_builder/support_curve.hpp#L185) 才是式（2）–（4）最直接的对应。它用观测站的中位高度，禁止过大的转移，不沿用上一步的合成节点。四足配置中的 `enable_dp_ground_prior` 控制第一类，不能把它解读成论文所有选层逻辑的总开关。

### 2.3 从整条序列的代价推出递推式

设选层序列为 $m_1,\dots,m_K$。总代价是所有站的一元代价加相邻站的转移代价：

$$
J=\sum_{k=1}^K U_{k,m_k}+\sum_{k=2}^K T_k(m_{k-1},m_k),\quad
T_k=
\begin{cases}
0.25\,\Delta z^2/(H_s^2+\Delta s^2),&|\Delta z|\le H_s+0.85\Delta s,\\
+\infty,&\text{其余情况}.
\end{cases}
$$

一旦固定第 $k$ 站的层，未来代价就不再依赖更早的选择。因此，到同一个候选的所有前缀中只需保留最便宜的一个，这就是式（2）。式（3）在该实现中取 $\lambda_n=0.02,\lambda_0=0.10,\sigma_0=0.30$ m。对数的导数是 $1/(1+n)$，点越多，新增一个点的收益越小。首站锚定只出现一次，但它对后续站仍能通过累计代价产生影响。

**手算一次。** 取 $H_s=0.20$ m、$\Delta s=0.10$ m，允许的相邻站高差为 0.285 m。设前一站已在 0 m：

| 下一个候选 | 点数 | 转移项 | 点数项 | 结果 |
|---|---:|---:|---:|---|
| 0.16 m 踏面 | 9 | $0.25(0.16)^2/0.05=0.128$ | $-0.02\ln 10\approx-0.0461$ | 累计代价增加 0.0819 |
| −0.40 m 下层 | 99 | 无穷大 | $-0.02\ln100\approx-0.0921$ | 点更多也不可达 |

再看一个局部贪心会失败的情形：若第二站还有同点数的 0 m 候选，贪心会继续走平地；第三站若只剩 0.32 m，平地分支的 0.32 m 跳变不合法，而经 0.16 m 的两次转移都合法。DP 存储 `previous`，从末站最低分沿式（4）回溯，就能找回中间踏面。每站至多 $M$ 层时，直接枚举前驱的时间为 $O(KM^2)$，保留回溯信息需要 $O(KM)$ 空间。

**0.285 m 不是机器人可迈过的单级高度。** 它允许证据序列随坡度变化；成图时共享边仍要独立满足式（9）的 0.20 m 限制。没有有限代价的末站就不能回溯该块；所有块都失败时，局部拟合报告 `No continuous measured height branch`。

## 3. 从离散高度到有限面片

### 3.1 式（5）：为什么惩罚二阶差分

高度序列 $[0,0.1,0.2]$ 的二阶差分是零，$[0,0.1,0]$ 则为 −0.2。惩罚一阶差分会把真实坡道拉平，二阶差分主要抑制斜率的突变。但真实台阶也是突变，所以必须限制平滑后能移动多远。

令 $D$ 每行在相邻三列填入 $[1,-2,1]$，$W=\operatorname{diag}(w_k+\epsilon)$。对式（5）求梯度并置零：

$$
\begin{aligned}
J(g)&=(g-\mu)^\top W(g-\mu)+\lambda_g g^\top D^\top Dg,\\
\nabla J&=2W(g-\mu)+2\lambda_gD^\top Dg=0,\\
(W+\lambda_g D^\top D)g&=W\mu.
\end{aligned}
$$

一个观测只与前后两站耦合，系数矩阵是五对角结构。[regularize](../../src/tgs_core/mapping/src/surface_builder/support_curve.hpp#L135) 按三元组累加 $D^\top D$，用 Eigen 稀疏 LDLᵀ 分解，不显式求逆。细微区别是源码只在左侧对角加 $10^{-9}$，右侧仍用 $w_k\mu_k$。基线阶段有效站权重 1，域外数值占位权重 0.001，$\lambda_g=1$，求解后逐点夹到观测 ±0.08 m。**先解再夹**一般不等于带盒约束问题的精确最优解；占位值也不授予域外通行权。

### 3.2 纵向插值、横坡和踏面修正

相邻两站间距 $\ell$，局部参数 $t=(s-s_j)/\ell$。给定两端值 $z_j,z_{j+1}$ 和切线斜率 $m_j,m_{j+1}$，三次 Hermite 插值为

$$
g(s)=(2t^3-3t^2+1)z_j+(t^3-2t^2+t)\ell m_j
+(-2t^3+3t^2)z_{j+1}+(t^3-t^2)\ell m_{j+1}.
$$

代入 $t=0,1$ 可核对端点，求导可恢复两端斜率。源码在相邻割线同号时取调和平均 $2ab/(a+b)$，异号或含零时取零，减少平台边缘的过冲。注意这里的局部曲线是**估高工具**，并不意味着成图时会把所有楼梯都焊成斜坡。

令点相对纵向基线的高差为 $e_i$。固定基线，只拟合横坡，最小化 $\sum_i w_i(e_i-au_i)^2$，得到

$$
a=\frac{\sum_i w_i u_i e_i}{\sum_i w_i u_i^2},\qquad
w_i=\frac{1}{\sqrt{1+(e_i/0.06)^2}}.
$$

[横坡实现](../../src/tgs_core/mapping/src/surface_builder/support_curve.hpp#L225) 排除绝对残差大于 0.14 m 的点。分母不超过 0.01 时，样本没有足够横向分布，初值取零并降权；否则初值限制为 ±0.25，再沿纵向平滑。若所有点都在 $u=0$，无论坡度取何值都能解释这些点，这正是分母退化的原因。

[exposed_tread::refine](../../src/tgs_core/mapping/src/surface_builder/exposed_tread_field.hpp#L52) 对分簇后的实测点做局部拟合，只在距原曲线不超过 `max_step` 的合格结果中选最高者。至少 4 站有支撑才应用；有证据的残差权重为 4，其余站以零残差、权重 1 抑制无依据修正。平滑后按 ±`max_step` 限幅，重新计算切线。修正可能为负，并非无条件抬高。

[Chart::height](../../src/tgs_core/mapping/src/surface_builder/support_curve.hpp#L100) 中式（6）的 $d_0=0.175$ m、$d_1=0.35$ m。$\phi(v)=3v^2-2v^3$ 的导数 $6v(1-v)$ 在两端均为零，所以修正项接入和退出时不会突然改变横向斜率。假设踏面比基线高 6 cm：

| 横向距离 $d$ | $v$ | 叠加到基线和横坡上的修正 |
|---:|---:|---:|
| 0.10 m | 1 | 6 cm |
| 0.2625 m | 0.5 | 3 cm |
| 0.40 m | 0 | 0 cm |

### 3.3 式（7）–（8）：为什么缺口用相对运动（图 B）

写成 $z_T(s)=z_{\rm ground}(s)+H_0+b(s)$。从传感器高度减去两端传感器高度的弦线，常量项为 $H_0-(1-t)H_0-tH_0=0$。关于 $s$ 的线性漂移也会抵消；非线性漂移、步态颠簸不会，所以还要限幅。端点处偏差为零，中心线高程自然回到两个实测锚点。

例如，1 m 长的缺口两端地面高程为 0 和 0.16 m，传感器两端为 0.40 和 0.56 m，中点为 0.51 m。中点相对弦线高出 $0.51-0.48=0.03$ m；若未触发限幅，中心线补到 $0.08+0.03=0.11$ m。若两端横坡均为 0.05，位于 $u=0.2$ m 的点再加 0.01 m。给全部传感器高度加 0.10 m，答案仍为 0.12 m。这里只算高度，单凭三个高度样本不能通过以下所有准入检查。

**实现并非一个“填洞开关”。** 四足配置中要区分：

| 路径 | 条件与作用 |
|---|---|
| [观测站间插值](../../src/tgs_core/mapping/src/surface_builder/support_curve.hpp#L188) | 相邻实测站距离不超过 `max_gap_span`（0.70 m）才放进同一 DP 块。回溯后对块内空站按索引线性插值，不能把插值说成新测量。 |
| [轨迹跨缺口](../../src/tgs_core/mapping/src/surface_builder/support_curve.hpp#L40) | `bindExecutedGaps` 处理两侧有锚点且 **大于** 0.70 m、**不超过** `trajectory_max_segment`（1.50 m）的缺口。要求区间内至少两个位姿、相关相邻位姿水平步长不超限、端点高差通过联合门限。形状偏差以 `corner_spread`（0.24 m）限幅。[调用位置](../../src/tgs_core/mapping/src/surface_builder/joint_carriers.hpp#L120)。 |
| [同面补格](../../src/tgs_core/mapping/src/surface_builder/trajectory_ground.cpp#L710) | 从同一模型的支撑集合生成两侧夹住的候选，若原始下层地面证据触发 `lowerGround` 则拒绝。新增推断格不能再作夹持端点，避免递归扩张。 |
| [行走路径锚点校正](../../src/tgs_core/mapping/src/surface_builder/trajectory_ground.cpp#L283) | 在同一连续行走段沿弧长传播“实测减行走估计”的残差，避免把楼梯平面无限延伸到平台。实现允许缺一侧时复用另一锚点，不等同于式（7）的双端桥接。 |

因此，`max_gap_span` 不是所有推断几何的统一最大长度。曲线能求值也不表示必然能输出面片；还要经过有限域、归属、障碍标签和连接检查。没有轨迹经过的楼梯井不能仅凭两端等高就按式（7）填平。

### 3.4 式（9）：连续接缝与台阶连接

公共边两侧若均为线性高度，差值为 $d(t)=(1-t)d_0+td_1$。由三角不等式，

$$
|d(t)|\le(1-t)|d_0|+t|d_1|\le\max(|d_0|,|d_1|).
$$

因此只需比较两端就能控制整条线性边。假设两端高差为 0.12 和 0.24 m，均值 0.18 m 虽低于四足步高上限，端点最大值却超限，不能连成台阶。此证明不适用于未分段的任意曲边。

[rebuildTopology](../../src/tgs_core/mapping/src/surface_builder/common/topology.cpp#L124) 还要求邻接匹配：连续候选做角点合并前，检查象限冲突和合并后的高度跨度；已有平滑伙伴的边不能随意再接台阶。台阶候选还需通过 `stepEvidence` 等检查。**接缝改变共享几何，台阶连接保留两侧高度，只新增可转移关系。** 这就是在线阶段还能查询已知立面的原因。

## 4. 全局规划：先证实能走，再比较哪条路更好

### 4.1 式（10）如何从连续区间变成可计算的判定

[EdgeCost](../../src/tgs_core/src/surface_planner.cpp#L605) 将边 $q(t)=a+t(b-a)$ 在所有穿过的 XY 网格线上切开。例如横穿 $x=kr$ 的参数是 $(kr-a_x)/(b_x-a_x)$。排序、去重后，每个开区间的中点用于找到所在栅格柱，**中点不负责证明整段有支撑**。

对一个三角形，水平重心坐标满足 $q_{xy}=uA_{xy}+vB_{xy}+wC_{xy}$、$u+v+w=1$。非退化时，$u,v,w$ 都是 $t$ 的仿射函数，三角面高度 $h=uA_z+vB_z+wC_z$ 也是。令 $\Delta=q_z-h$，[CoversInterval](../../src/tgs_core/src/surface_planner.cpp#L354) 把问题化为五个一次不等式：

$$
u(t)\ge0,\quad v(t)\ge0,\quad w(t)\ge0,\quad
\epsilon_s-\Delta(t)\ge0,\quad \epsilon_s+\Delta(t)\ge0.
$$

前三个保证投影在三角形内，后两个保证垂向接近。任一条件 $f(t)\ge0$ 若两端异号，零点为 $t_*=f(0)/(f(0)-f(1))$，用它收紧左界或右界。单个三角形取五个区间的交集，同一单元多个自由三角形再取并集。若两片只覆盖 $[0,0.49]$ 和 $[0.51,1]$，哪怕起终点都落在地面上，中间仍缺 2% 的支撑。

跨柱时程序不是分别选最近层，而是把上一段能到达的单元集 `prev` 传播成 `next`。若为空，边代价为无穷大。进入下一格必须满足 [TransitionAllowed](../../src/tgs_core/src/surface_planner.cpp#L588)：相同单元、已连接，或对角过格时两个正交方向都存在高度匹配的两跳连接。这样就不能仅凭两个格子在角点相触而穿墙。中心线要求完整单元，边缘部分面片仍可能贡献足迹净空。

### 4.2 为什么足迹检查可以递归二分（图 C）

以半径 $R$ 的圆盘近似水平足迹。设一小段水平长度为 $2l$，中点为 $m$，到同层外部的距离为 $d$。距离函数满足 $d(x)\ge d(m)-\|x-m\|$，而段上任一点到中点距离不超过 $l$。因此：

* 若 $d(m)\ge R+l$，整段都有至少 $R$ 的净空。
* 若 $d(m)<R$，中点已不合格。
* 中间情形不能下结论，把线段一分为二，两个子段都要通过。

[SegmentAllowed / SweptSupported](../../src/tgs_core/src/surface_planner.cpp#L562) 先尝试单元中心净空下界和完整网格盒快速判定，再递归，初始深度为 7。到深度上限仍证明不了就拒绝。这样做可能保守，但不会把“没检查清楚”当作“通过”。圆盘是规划近似，不是对每只脚的实际落足或动态稳定性证明。

### 4.3 式（11）：较长路线为什么可能更便宜

净空硬检查通过后才比较软代价。以 ROS 2 四足参数 $\rho_b=0.70$ m、$\lambda_b=3$ 为例，假设两条边都满足半径 0.30 m 的硬检查，且各自沿途净距一致：

| 路线 | 长度 | 净距 | 代价 |
|---|---:|---:|---:|
| 靠边短路 | 2.0 m | 0.35 m | $2[1+3(1-0.35/0.70)^2]=3.50$ |
| 居中绕行 | 2.3 m | 0.70 m | $2.3[1+0]=2.30$ |

第二条多走 0.3 m，却更便宜。若通道只有一条居中路线且仍在排斥范围内，代价变高不代表无路。反过来，将权重设为零也不会取消支撑检查。

实现中 $M_s=\max(1,\lceil2L_e/r\rceil)$。程序用单元的 `Clearance(id)` 计算风险；同一区间有多个可行单元时取最大风险，再按落入区间的样本权重累加平方。它不是对每个连续位置重新测一次精确边界距离。

### 4.4 搜索、捷径与最优性的范围

因为 $c(e)\ge L_e$，从当前点到目标的直线距离不超过任何剩余路线的代价。若另有有效的反向距离下界，两个下界取最大仍是下界。[搜索代码](../../src/tgs_core/src/surface_planner.cpp#L903) 使用

$$
f(n)=g(n)+\max\left(\|p_n-p_{\rm goal}\|_2,\ \max(0,0.1r\,d_{\rm int}-1.5r)\right),
$$

其中 $g$ 为已走代价，$d_{\rm int}$ 来自[反向距离计算](../../src/tgs_core/src/surface_planner.cpp#L765)，不是高度差。最小优先队列按 $f$ 扩展。按需生成单元中心，细化模式下在净空临界区尝试横纵偏移为 $-0.3r,0,0.3r$ 的八个非中心点。惰性指延后生成或验证，不是省略检查。

[捷径阶段](../../src/tgs_core/src/surface_planner.cpp#L1019) 用前缀和比较原子路径与直连边，最多向前看 32 个索引，直连代价不得高于原代价加 $10^{-6}$。输出仅剩 XYZ 后再逐段重新绑定并验证，避免丢失层标识引入歧义。论文的最优性指给定搜索图及可采纳启发式下的结果，不代表连续空间全局最优，也不表示有限时间和扩展预算内一定能返回路线。

## 5. 实时融合：先消除共同误差，再识别局部变化

### 5.1 路线关联不是逐点找最近楼层

[SetRoute](../../src/tgs_core/src/online_fusion.cpp#L1031) 重置状态、加密支撑路线、关联表面并计算弧长。[AssociateRouteToSheets](../../src/tgs_core/src/online_fusion.cpp#L953) 比较 $s-0.70,s,s+0.70$ m 处的路线高度，极差达到 0.07 m 视为非平坦。正向用前一站高度查找本层，反向从另一端重复；候选还要与原航点高度相差不超过 0.35 m。非平坦航点选离原路线更近的结果，平坦航点不改。双向检查减轻单侧从错误高度开始跟踪的影响，并不等同于再跑一次全局 DP。

逐帧 [Update](../../src/tgs_core/src/online_fusion.cpp#L1597) 把点投到局部路线，在点自身 XY、投影点的 Z 上查图，而不是直接拿回波 Z 选层。这样坑底回波不会轻易把当前路线拉到下层。这里平坦判定用配置 `flat_span_thresh`；前述航点关联中的 0.07 是函数内常量。常规查询还区分“命中阻塞面”和“没有面”，仅后者在平坦且启用相应选项时尝试内部小孔查询。

### 5.2 式（12）：三自由度如何从平坦格中估出来

在机器人附近，假设里程计的垂向误差是一张微倾的平面。每个合格格子提供一行 $X_c=[1,\Delta x_c,\Delta y_c]$，观测为 $y_c=\overline{z-h_p}$，模型是 $y=X\theta+\varepsilon$。按格而非按原始点计票，避免近处一团密集回波支配整次估计。此模型不估计 XY 平移和偏航，不能替代定位。

若 3 m 外存在 1° 俯仰偏差，垂向误差约为 $3\tan(1^\circ)=0.0524$ m，已超过 5 cm 低障阈值。只扣除机器人正下方的常量偏移，远端仍会误报。另一方面，若把新增箱子也拿来拟合，估计平面可能被箱顶拉高。

式（12）最大化的分数等价于最小化 $\sum_c\min(r_c^2/\tau_{\rm in}^2,1)$。残差为 0、半个阈值、两倍阈值的格子分别贡献 1、0.75、0 分。超阈值后不再增大影响。[LocalPriorAligner::Update](../../src/tgs_core/src/online_fusion.cpp#L688) 的实现步骤：

1. 将零校正、一维垂向众数和可用的历史估计列入候选。固定随机种子抽三个互异格子，若 XY 差向量的行列式绝对值小于 0.30 则跳过。该行列式等于三角形面积的两倍，近共线点不能稳定决定两个倾斜方向。
2. 用带列主元 QR 解三点方程，过滤越界解，按 MSAC 分数择优。在内点上最多两轮重新筛选、求解：

$$
\left(X_{\rm in}^\top X_{\rm in}+\operatorname{diag}(0,0.05,0.05)\right)\theta
=X_{\rm in}^\top y_{\rm in}.
$$

3. 只惩罚坡度，不惩罚截距。若格子沿一条线分布，即便数量很多，垂直于该线的坡度仍不可观；检查内点分布与拟合质量，退化时尝试仅垂向估计。跨帧平滑可写作 $\theta_t=(1-\beta)\theta_{t-1}+\beta\hat\theta_t$。死区避免微小校正反复扰动结果；无可靠观测时另有 [HoldOrDecay](../../src/tgs_core/src/online_fusion.cpp#L618) 处理历史状态。

**如何把斜率变成旋转？** 令 $g=\sqrt{g_x^2+g_y^2}$。当 $g>0$ 时，源码取轴 $k=(-g_y,g_x,0)^\top/g$、角度 $\alpha=\arcsin(\min(g,0.25))$。记 $Kx=k\times x$，Rodrigues 公式为

$$
R=I+\sin\alpha\,K+(1-\cos\alpha)K^2,\qquad
p'=a+R(p-b_z e_z-a).
$$

$a$ 是已减去垂向偏移的锚点，$e_z$ 是竖直单位向量。小角度下垂向增量约为 $-g_x\Delta x-g_y\Delta y$，恰好抵消原来的倾斜；零梯度时旋转为单位阵。逆变换为 $p=a+R^\top(p'-a)+b_z e_z$。见 [SetAppliedTransform](../../src/tgs_core/src/online_fusion.cpp#L593) 和 [ToPriorFrame / ToOdomFrame](../../src/tgs_core/src/online_fusion.cpp#L646)。**点和激光原点必须做同一变换**，否则式（14）计算的是一条并不存在的射线。

### 5.3 式（13）中的局部平面和台阶立面如何验证

[FitSlidingPlanes](../../src/tgs_core/src/online_fusion.cpp#L214) 每 0.25 m 设置一个站，取距站中心纵向小于 0.32 m 的样本。至少 12 点，横向覆盖至 −0.18 m 和 +0.18 m，且总宽至少 0.50 m。这样一小片仅出现在路线一侧的箱顶不容易被当作地面。

令质心为 $\bar p$，散布矩阵 $C=\sum_i(p_i-\bar p)(p_i-\bar p)^\top$。最小化点到平面的正交距离平方和等价于

$$
\min_{\|n\|=1}n^\top Cn,\qquad Cn=\lambda_{\min} n,\qquad
\hat h(x,y)=\bar z-\frac{n_x(x-\bar x)+n_y(y-\bar y)}{n_z}.
$$

最小特征向量给出法向，$\sqrt{\lambda_{\min}/N}$ 是正交残差均方根。代码要求 $|n_z|\ge0.80$、第二小特征值的平方根至少 0.04、均方根不超过 0.022 m。它们分别剔除过陡、近共线、过于粗糙的点集。变量名中虽有 SVD，具体求解用的是对称特征分解。

陡直的楼梯立面恰好会被上述平面检查拒绝。因此另设两条证据路径：

* [DetectVerifiedRisers](../../src/tgs_core/src/online_fusion.cpp#L319) 合并当前帧和可用短时历史，从 2.5 cm 纵向条带寻找明显垂向跨度，用空间哈希和并查集聚类。候选组检查点数、横跨宽度（至少 0.55 m）、XY 主方向线性度、高度跨度，然后核对连续多级的进深、级高一致性和先验高度单调性。单个箱体前沿即使笔直，也未必构成梯段。
* [MatchesStepLinkRiser](../../src/tgs_core/src/surface_planner.cpp#L1166) 直接利用地图中的台阶连接验证立面。这个通道不需要重新从稀疏点中完整识别一串楼梯。

### 5.4 从论文集合到实际布尔条件

参见[逐点分类](../../src/tgs_core/src/online_fusion.cpp#L1722)。设 $r=z-h_p$，$C$ 表示 $|r|\le\tau_p$，$F$ 表示局部平面有效，$R$ 表示已验证立面。以下针对已有有效先验高度的主分支，未包含后续平台交接与去噪。

**平坦段**：有平面时 $h_{\rm ref}=\min(h_p,\hat h)$，否则取 $h_p$。要求同时满足

$$
C\ \land\ z<h_{\rm ref}+\tau_{\rm obs}\ \land\
(F\lor |r|<\tau_{\rm obs})\ \land\ r\ge-\tau_{\rm obs}.
$$

取较低者是为了防止宽箱顶即使拟合成平面也被放过。论文简式只写了上界，代码额外限制负残差，避免把深回波当支撑。非支撑点若在参考面上方 0.05–0.30 m，才打低障标记；**低障标记为零不等于可以通行**。

**非平坦段**：要求

$$
\big[(C\land F\land z-\hat h<\tau_{\rm obs})\lor
|r|<\tau_{\rm obs}\lor R\big]\ \land\ r\ge-H_s.
$$

贴合踏面的点可以不依赖平面，立面有独立通道，但仍有负残差下界。以下以 $\tau_p=0.16$ m、$\tau_{\rm obs}=0.05$ m 为例：

| 场景 | 先验与观测（m） | 推理 |
|---|---|---|
| 平地上宽箱 | $h_p=0,\hat h=0.08,z=0.08$ | 参考取 0，超过 0.05，非支撑且是低障 |
| 已知踏面 | $h_p=0.08,z=0.08$，无平面 | 非平坦段残差为 0，保留 |
| 已知立面 | $h_p=0,z=0.10$，无平面，$R$ 成立 | 立面分支保留，不等价于把所有 10 cm 物体放行 |
| 疑似坑底 | 平地 $h_p=0,z=-0.12$ | 虽在 0.16 m 匹配带内，负残差下界仍拒绝；还需射线验证 |

### 5.5 式（14）：为什么禁入点不在坑底（图 D）

沿射线 $x(\alpha)=o+\alpha(p-o)$，令垂向分量为 $z_0$，解得 $\alpha=(z_0-o_z)/(p_z-o_z)$。若 $o=(0,0,0.60)$、$p=(1.50,0,-0.30)$、$z_0=0$，则 $\alpha=2/3$，穿越位置是 $(1.00,0)$，比回波水平位置早 0.50 m。若只标坑底，机器人可能已经到达坑沿才开始绕行。

[DetectRayDrops](../../src/tgs_core/src/online_fusion.cpp#L1048) 并非“低于地图就判坑”。按四足 ROS 2 配置，判定顺序如下：

1. 当前帧要有支撑回波。候选必须是非支撑点、有先验高度、原点在面上方、回波低于面至少相应门限（代码用严格小于）。平地门限为 `tau_obs`，非平坦段为地图步高。若在回波自身高度以 `tau_obs` 查询能命中可通行下层，排除该射线。
2. 先用回波位置的先验高度求初交点，量化到 0.05 m 单元中心。再将中心投影到局部路径，重新查该位置的实际面高，重算交点和深度。这一步避免在斜面上错把远端高度当成交点高度。
3. 重算交点距格心不超过 0.08 m，候选附近 0.20 m 三维邻域内还要有地面回波作为坑沿证据。按 XY 0.05 m、Z 0.10 m 建键，减少不同楼层的票混在一起。
4. 单元每帧至少 2 条合格射线才计一次。与上次有效票间隔不超过 0.25 s 则累加，否则从 1 重计；距最后一票超过 0.45 s 的记录过期。达到 3 帧后，输出间距 0.05 m 的 $3\times3$ 禁入点并去重。0.45 s 是按最后更新时间清理，不是把全部票强制截成固定滑窗。

例如时间戳 0、0.10、0.20 s 的三个合格帧可确认；0、0.10、0.40 s 则第三帧重新计数。没有回波的黑洞没有 $p$，无法仅凭式（14）确认；没有证据不能推导出地面安全。论文把非反射空洞的视觉融合与实地坑洞测试列为未来工作。

### 5.6 输出交给谁

[融合尾部](../../src/tgs_core/src/online_fusion.cpp#L1769) 先完成射线检测并反变换禁入点，再按开关做平台交接和近场孤立噪点过滤。平台交接用于路线参考层与机身实际所在平台不一致的情况，不会在本帧重新计算已完成的射线投票。最后给加密支撑路线窗口加上机身高度并反变换，生成机身参考路径。

| ROS 2 输出 | 含义与集成注意事项 |
|---|---|
| `/tgs/cloud` | XYZ 加浮点 `support`、`low_obstacle` 标志，可检查单个回波的判别 |
| `/tgs/obstacles` | 非支撑且未被孤立点过滤的原始点，**已追加禁入点** |
| `/tgs/exclusions` | 单列的禁入点；[发布端](../../ros2/tgs_planner_ros2/src/tgs_online_fusion_node.cpp#L299) 仅在非空时发布，接收端不能把最后一条消息永久当作当前状态 |
| `/tgs/reference` | 机身参考路径，不是足端轨迹，也不是速度指令 |
| `/tgs/fusion_diagnostics` | 融合诊断；其中 `pits` 是禁入点数，不能当作独立坑洞个数 |

见 [ROS 2 点云打包](../../ros2/tgs_planner_ros2/src/tgs_online_fusion_node.cpp#L254)。局部规划器若同时使用障碍和禁入话题，须注意重复。论文闭环采用 SCAN；本仓库的表面规划与融合输出不能单独完成运动控制、动态稳定性验证或紧急停机。

## 6. 把论文结果与仓库验证分开

### 6.1 参数对照

来源：[四足建图 YAML](../../config/tgs_mapping_quadruped.yaml)、[四足 ROS 2 YAML](../../ros2/tgs_planner_ros2/config/tgs_planner_ros2_quadruped.yaml)、[规划策略](../../src/tgs_core/include/tgs_core/surface_planner.hpp#L18)。这里只比较指定配置，不代表所有预设；命令行和启动参数还可能覆盖它们。

| 参数 | 论文实验 | 仓库四足配置 | 影响 |
|---|---:|---:|---|
| 表面分辨率 | 0.10 m | 0.10 m | 纵向采样与网格尺度，不是雷达量测精度 |
| $H_s$ | 0.22 m | `max_step: 0.20` m | 0.21 m 的边在两者之间可能得到不同判定 |
| $\rho_b$ | 0.60 m | `boundary_range: 0.70` m | C++ 策略初值为 0.60 m，不能代替 ROS 2 显式值 |
| $\tau_p,\tau_{\rm obs}$ | 0.16、0.05 m | 0.16、0.05 m | 前者决定是否相符，后者判断是否突出 |
| $H_0$ | 随平台 | `sensor_height: 0.396` m | 工程示例可用实测 0.406 m 覆盖；不同于 `base_height: 0.48` m |
| 机器人水平半径 | 未在默认值段给出 | `robot_radius: 0.30` m | `allow_radius_fallback: false`；不能靠缩小模型证明能通过 |

尤其不能把论文 SCAN 的 0.05 m 栅格与 TGS 内部 0.05 m 射线投票单元当作同一个配置项。数值相同，所属模块不同。

### 6.2 表 II 和表 III 到底验证了什么

令第 $i$ 次安全到达指示量为 $S_i$，最短安全路径长为 $l_i$，实际行程为 $p_i$。对非零路径，论文的指标可写为

$$
\mathrm{SR}=\frac1N\sum_i S_i,\qquad
\mathrm{SPL}=\frac1N\sum_i S_i\frac{l_i}{\max(l_i,p_i)}.
$$

例如两次任务，一次最短 8 m、实际 10 m 并成功，一次失败，则 SR 为 50%，SPL 为 0.40 而非 0.80。表 III 中 $63+16+16=95$，$95/96=98.958\ldots\%$，四舍五入为 99.0%。96/96 是找到全局路线，不是 96 次安全到达。仅凭成功次数也不能反推出 0.790 SPL。

表 II 的差异集中在 Indoor Stairwell：补全使 3/6 变为 6/6，其他五列不变。49 次空洞查询无误桥接，说明在这组样本上改善连通性没有观察到该类错误，不等于任意环境都不会误连。16/16 坑洞来自仿真；真实三场地验证的是另一组任务。13.6 ms 是论文平台上每帧融合耗时，不是感知到机器人完成避让的总延迟，更没有消除多帧确认所需的等待。

### 6.3 建议的源码验证路线

先按[安装与示例](../ENGINEERING.md) 准备构建环境、示例数据与 `TGS_BUILD_BIN`、`TGS_CORE_LIB`、`PYTHONPATH`。以下在仓库根目录运行，输出到新建临时目录，不覆盖已有地图：

```bash
work=$(mktemp -d)
python3 -m tgs_py build \
  --pcd examples/real_world/indoor_two_floor.pcd \
  --trajectory examples/real_world/indoor_two_floor_trajectory.txt \
  --config config/tgs_mapping_quadruped.yaml --sensor-height 0.406 \
  --out "$work/site.tgs" --keep-build "$work/build"
python3 -m tgs_py inspect "$work/site.tgs"
python3 -m tgs_py audit "$work/site.tgs" \
  --trajectory examples/real_world/indoor_two_floor_trajectory.txt \
  --sensor-height 0.406 --radius 0.30
```

| 遇到的现象 | 先查什么 | 如何区分原因 |
|---|---|---|
| 梯段在地图上断开 | 建图报告 `ground_prior_fallback_poses`、`same_surface_gaps`、`joint_curved_carriers` | 分清没有足够原始点、下层证据否决、曲线未获归属；不要先放宽步高 |
| 看得到楼梯但规划失败 | `step_links`、`maximum_step_endpoint_gap_m`、[Diagnose](../../src/tgs_core/src/surface_planner.cpp#L1359) | 有台阶连接不代表有整条有净空的路线；分别检查端点、方向和足迹 |
| 平地远端成排误报 | 先验层、时间同步、点云是否重复变换、平坦格覆盖和倾斜估计 | 全局共同偏差、随距离线性增大的偏差，与局部箱体残差的空间分布不同 |
| 深回波却无禁入点 | 原点坐标、已知下层、坑沿邻居、单帧射线数和有效帧时间差 | 先排除可解释回波，再检查几何门限和时序；缺少禁入点不是通行许可 |

最后对照[核心回归测试](../../src/tgs_core/tests/test_tgs_core.cpp)：第 3、4 组分别检查漂移、低箱、坑洞与楼梯误报；第 5 组用实际半宽 0.20 m 的带状支撑验证半径 0.22 m 必须失败；第 7、8 组覆盖平台交接、内部小孔和开放临空区的区别。测试注释中的部分式号与本版预印本相差一位，应按功能对应。它们用于验证局部机制，不能替代论文的 27 条人工标注查询、480 次闭环运行或真实机器人实验。
