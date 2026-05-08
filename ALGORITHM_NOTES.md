# 2E-VRP-D BCP 复现说明

本文档对应 `bpc.pdf`：Lichau et al. (2025), *A branch-cut-and-price approach for the two-echelon vehicle routing problem with drones*。

## 代码位置

最终实现目录：

```text
G:\optbp\2evrpd_implement
```

Gurobi 配置：

```text
D:\Application_install\gurobi\win64
```

编译：

```bat
cd /d G:\optbp\2evrpd_implement
build.bat
```

运行：

```bat
run.bat 2E-VRP-D_instances\10_and_15_customers\Cardiff10_01.txt --time 60 --quiet
```

批量 25 客户 benchmark：

```powershell
powershell -ExecutionPolicy Bypass -File .\benchmark25.ps1
```

脚本默认每个实例 `-MaxTime 180 -NodeTime 130 -PricingTime 20`，默认运行 root-only 列生成和最终整数 RMP，并在外层强制 `MaxTime + WallTimeGrace` 的墙钟超时；超时实例会在 CSV 中标记 `TimedOut=True`。如果程序在超时前输出了 `Initial integer RMP UB` 或 `New incumbent`，脚本会把它们记录为可用的 primal 值。脚本会顺序运行匹配到的 `Cardiff25_*.txt`，保存单实例 log，并导出 primal/dual/gap/elapsed/schedule 数到 CSV。需要证明优先时可显式使用 `-Exact -FullTree`，但该模式在 25 客户上明显更慢。

## 论文算法到代码模块的映射

- `InstanceData.java`
  - 解析 Cardiff 距离矩阵格式和 Solomon/Homberger 坐标格式。
  - 构建 truck/drone time matrix。
  - 按论文 Appendix A 的能耗约束构建 drone-reachable neighborhood `N_i`。
  - 预处理一个安全的 truck successor 表：若以最早可能到达 `from` 的时间出发仍无法服务 `to` 并返回 depot，则该 truck arc 不进入 pricing 枚举。`PricingSolver` 现在会在此基础上再按 time/load bucket 构建 forward/backward truck-arc profiles，用于 split pricing 的局部扩展剪枝；这仍是 bucket-arc elimination 的保守子集，不替代论文完整版本。

- `DroneScheduleEnumerator.java`, `DroneSchedule.java`
  - 对应论文 Section 5.2。
  - 对每个停靠客户 `i`、每个 drone 数量 `d`、每个 `K subset N_i`，用动态规划枚举 Pareto front。
  - 目标维度是 `makespan` 最小、`latestStart` 最大。
  - 为 pricing 生成两种顺序：默认顺序偏向覆盖更多客户；`latestStart` 顺序用于 label arrival time 的快速可行前缀筛选。
  - 单无人机 schedule 和组合 schedule 都统一经过 `addPareto`，应用论文 Section 5.2.4 的容量型有效弧消除：`demand(launch) + d * droneEquipmentWeight + demand(schedule) <= Q`。
  - `addPareto` 中 dominated schedule 删除改成手写写指针循环，减少 DP 热路径上的 lambda/iterator 分配。
  - 同一 `launch,d,K` 下如果 `makespan/latestStart` 完全相同，则 schedule 在当前 master/pricing/branching 系数中等价，保留一个即可；修正 `Cardiff25_02` drone speed 为 reference/paper 的 `15` 后，当前 root-only benchmark 枚举为 `2890` 个 schedule。
  - 默认启用保守 SPR pruning：若从 launch 出发、用 truck-only partial route 服务同一组 drone customers，到任一可行后继都严格短于论文中的 `ms(s) + c_ij` 比较式，并满足 deadline，则删除该 drone schedule。SPR 比较两侧都不再把 launch 点的 truck service time 计入时长；`Cardiff25_14` 的 2026-05-07 诊断表明，若把该服务时间计入比较式，会把 paper route 的 root incumbent 从 `2530.683333` 推高到 `2551.350000`。可用 `--no-spr` 关闭；`--exact` 会关闭该剪枝以便做保守证明实验；`--spr-exact-customers N` 可启用小 mask 的混合 truck+drone SPR DP，仍保持实验状态，默认关闭。
  - 增加实验开关 `--alt-spr-repair N` / `--alt-spr-init N` / `--alt-spr-pricing N`，用于用另一套 mixed-SPR threshold 做 incumbent repair、初始列或常规 pricing 对照。它们默认关闭；`--alt-spr-repair` 不参与 dual proof。
  - SPR 的 truck-only replacement DP 对同一个 schedule 只计算一次，并复用到所有 feasible successor；这保持剪枝逻辑不变，但避免对 dominated schedule 重复计算相同子问题。
  - `InitialColumns.makeRoute` 会拒绝无人机 schedule 的 launch 不在 truck path 上的列，并允许 schedule 使用的无人机数不超过 route 的 `d`；这避免 route refinement 和启发式列池向 master 注入不可执行列。

- `RouteColumn.java`
  - 对应论文中的 route column `r in R_d`。
  - 存储 truck route、drone schedules、覆盖客户集合、成本、载重、分支/割系数。

- `MasterProblem.java`
  - Gurobi 实现 set-partitioning restricted master problem。
  - 包含客户覆盖、车辆数量、无人机数量、ARCC cuts、branch constraints。
  - 使用 `com.gurobi.gurobi` 包名，兼容本机 Gurobi 13。

- `PricingSolver.java`
  - 对应论文 Section 5 的 RCSP pricing。
  - label 状态包括当前 truck node、时间、载重、覆盖集合、truck path、drone schedules、约化成本。
  - 新增实验开关 `--split-pricing`：提供一条显式 `V / V'` 两相扩展路径。该路径把“truck arc 到客户”和“客户点 service / drone schedule arc”拆成两个 label transition，更贴近论文 5.1 的图定义。
  - `--exact` 现在会自动启用 `--split-pricing`。也就是说，严格证明 / 严格复现实验默认走更接近论文图语义的 pricing 路径，而默认 fused pricing 继续承担当前性能主线。
  - `--exact` 保持 strict split-forward exact pricing，并继续关闭 `MIP proof fallback`，避免 strict mode 混入额外的证明 shortcut；但它不再关闭 route-inspection 相关机制，因为论文本身就把 route enumeration / inspection 当作 pricing 主流程的一部分。
  - `--split-pricing` 路径现已额外维护 `omega1 / omega2` 风格的可达集合掩码：在 `V'` 相位记录后续可达 truck customers，在 `V` 相位记录当前 launch 点下可由 drone schedule 覆盖的 customer union。dominance 会要求被支配标签的可达集合是支配标签可达集合的子集，这比默认 fused 路径更接近 reference 中的 Proposition 1 / omega-set 语义。
  - 为了让 `--split-pricing` 更像严格复现路径，它不再沿用默认 fused 路径的 `maxSchedulesPerExtension` 截断；schedule cap 仍保留在默认主线中。
  - 同理，`--split-pricing` 也不再使用 `candidatePoolSaturatedStop` 这个性能启发式提前停止条件；默认主线仍保留该停机规则。
  - `--split-pricing` 还在 split label buckets 上加入了额外的 load 维度：现在 bucket key 是 `(node, phase, timeBucket, loadBucket)`。`PricingSolver` 同时会用 bucketed forward/backward truck-arc profile 过滤每个 bucket 的扩展候选，并为 drone schedule 扩展建立 launch/time/load bucket 的保守 schedule profile，用来提前跳过粗粒度上已经不可能可行的 schedule。默认 fused 路径使用 exact-`d` schedule profile；split 路径使用更贴近论文图语义的 up-to-`d` schedule profile。当前 split 路径里，这个 schedule profile 不只服务实际 schedule 扩展，也服务 `reachableDroneMask / reachableBackwardDroneMask` 的候选列表筛选。这样从“只有时间 bucket”进一步靠近论文中“按资源 bucket 组织 label”的思路，但仍未达到完整 bucket-graph / bucket-arc elimination。
  - 2026-05-08 又补了一层 schedule-side bucket cache：`ScheduleBucketProfile` 现在会为每个 `(launch, timeBucket, loadBucket)` 额外缓存一个 customer-mask 并集。若当前节点没有 forbidden drone-dispatch 约束，`reachableDroneMask / reachableBackwardDroneMask` 就可以直接从这个 bucket union 读 reachability，而不必再把 bucket 里的每条 schedule 重扫一遍。这个优化不改变精确性，但让现有 bucket profile 更像一个真正可被状态转移直接消费的 bucket-side arc cache。
  - 2026-05-08 继续往 bucket-graph 方向推进：在 split pricing 路径上新增了一个 optimistic 的 bucket reachability fixed-point。状态是 `(node, phase, timeBucket, loadBucket)`；prime bucket 若可直接回 depot，或存在一条 optimistic truck arc 指向 live 的 vehicle bucket，则记为 live；vehicle bucket 若存在一条 optimistic service/schedule arc 指向 live 的 prime bucket，则记为 live。forward split label 在扩展前、drive arc 和 service arc 生成时，都会额外检查目标 bucket 是否 live；`reachableTruckMask / reachableDroneMask` 也会复用这层 live bucket 过滤。它还不是论文里的完整 bucket-arc elimination，但已经不只是静态 bucket cache，而是一个真正的 bucket-state dead-end elimination。
  - 2026-05-08 又把这层 bucket reachability 扩成了双侧：除了原来“能否到 sink”的 optimistic fixed-point 外，现在还会额外计算“能否从 source 到达”的 optimistic fixed-point，并把它做成 backward frontier 和 backward reachability mask 的过滤条件。这样 split-bidirectional 里的 backward truck/service 扩展不再只受时间/载重和 schedule 可行性约束，还必须落在某个既可从 source 到达、又可到 sink 的 bucket state 上。这个改动仍然是 conservative 的 bucket-state elimination，但已经比单侧 pruning 更接近一个真正的 bucket graph。
  - 2026-05-08 继续往真正的 bucket-arc elimination 靠：在双侧 bucket reachability fixed-point 之后，split pricing 现在还会直接预计算 bucket-conditioned 的 truck successor / predecessor lists。也就是，某条 truck arc 若只会把当前 bucket state 送进一个已经被 source/sink closure 判死的 bucket，就不再留到 label 扩展时临时判断，而是直接从该 bucket 的 arc list 中删除。这样 split path 终于不只是“bucket state dead-end elimination”，也开始做“bucket-conditioned arc elimination”。
  - 2026-05-08 同样的思路现在也落到了 schedule arc 上：在双侧 bucket closure 之后，split pricing 会直接为每个 `(launch, timeBucket, loadBucket)` 预计算 forward / backward live schedule lists。也就是，若某个 drone schedule 只会把当前 bucket state 送到一个已经被判死的 bucket，就不再留到 label 扩展时动态判断，而是直接从该 bucket 的 schedule arc list 中删除。这样 split bucket graph 里 truck arc 和 schedule arc 两类边都开始被显式裁剪。
  - 2026-05-08 继续把 `--split-bidirectional` 从“只适合启发式提速的实验路径”往可闭合主线推：现在当 split-bidirectional 在某一轮返回“无新列”时，最终 proof 不再优先走 MIP proof shortcut，而是直接退回到纯 split-forward exact pricing 做 absence-of-negative-columns 复核。这样 bidirectional 仍然负责较快地挖列和做 bucket-state pruning，但不会再因为 join / dominance 仍不完整，就过早把一个较弱的 root bound 当成已证明最优。`Cardiff25_02 --split-bidirectional --r1c --root-only` 现在已经能通过这条 proof fallback 回到 `1979.950000`。
  - 2026-05-08 又把这条链再往前推了一步：bidirectional 不只在 final proof 才回落到 exact split-forward，当某轮 regular pricing 的产列量已经很低时，也会直接补跑一次 exact split-forward follow-up，并按真实 reduced cost 重新筛列后并回本轮结果。这样 split-bidirectional 不再只是“提早收敛到一个较弱 bound，再靠 final proof 救回来”，而是开始表现成更接近论文三阶段定价里的 heuristic/exact 组合路径。
  - 2026-05-08 继续把 split forward dominance 往 reference `pi` 资源语义上收：`SplitLabel` 现在会显式保存当前节点 `d` 个 drone slot 的 sorted ready-time 向量。空闲 drone slot 的 ready time 记为 truck arrival，非空 slot 则记为对应 local drone path 的返回时刻。dominance 不再只看 `(time, load, reduced cost)` 和 reachability mask，还要求这条 ready-time 向量逐分量不更差。这样在保持 schedule-batched 扩展的前提下，forward 侧已经有了一个更接近 reference forward `pi` 比较的充分条件。
  - `--split-pricing` 当前在固定 `d` 的子问题里，不再只枚举“恰好使用 `d` 架无人机”的 launch schedules，而是允许使用“至多 `d` 架”的 schedule 聚合视图。这更贴近论文中“卡车 equipped with `d` drones，但某次 launch 可以实际只用其中一部分”的图语义。
  - 2026-05-07 严格定价路径审计结论：`--split-pricing` 已经补上 `V/V'`、`omega1/omega2`、time+load buckets、up-to-`d` schedules、去掉 schedule cap / candidate-pool early stop / proof shortcuts 等结构，但相对 reference `BidirectionalLabeling.java` 仍缺四块核心能力：
    1. 前向 label 还没有 reference 中的完整 `pi[0..d]` 多机时间向量；
    2. 没有 backward labels、half-time cutoff 和前后向 join；
    3. 没有 backward 侧的 `rho / C1 / C2` 资源与对应 dominance；
    4. 没有 reference 中基于前后向状态的更强定价证明链。
  - 因此，后续若继续推进论文级严格复现，下一阶段应直接做 `bidirectional / richer-state` 大重构，而不是继续在当前 split label 上拼局部 dominance 条件。
  - `--split-bidirectional` 现已接入 backward frontier 扩展与一个最小 prime-state join skeleton。它已经不再只是数据结构 scaffold，但由于还缺 half-time cutoff、完整 backward resource state 和更严格的 join 条件，当前只应视为 bidirectional path 的早期实验层。
  - 2026-05-08 已把 `--split-bidirectional` 切成更接近 reference 的“两阶段”结构：phase 1 扩前向/后向 frontier，phase 2 统一 join，并加入了 half-time cutoff。join 端现在还会先做状态级容量兼容检查：prime-phase 仍用 `load_f <= rem_b + q_sigma`，而 vehicle-phase join 则进一步把 backward 当前 schedule 的 demand 计回 `rem_b`，避免只靠 route 重建后才发现“join 点尚未并入的 drone schedule”造成超容量。对 `atPrime=false` join，若 backward 当前 schedule 非空，则还要求 forward 到达该 join 点的时间不晚于这条 backward schedule 的 `latestStart`。backward 侧的 `reachableDroneMask` 也不再只看载重，而会复用和 `extendBackwardService` 一致的 schedule-feasibility 检查，这让 backward dominance 用到的可达集合更接近真实可扩展 schedule 集。与此同时，backward label 的本地 carry 不再只是一条标量 `serviceCarry`：对 `atPrime=false` label，当前实现会把本地 dwell 拆成“一条 truck carry + 一个完整 `d` 槽 drone-carry 向量”，空闲槽填公共 offset，活跃槽填 offset 加路径时长，再把这些和 `futureReducedCost` 合成 reduced-cost-adjusted carry 向量。除此之外，backward label 现在也会像 forward label 一样显式保存一个长度为 `d` 的 ready-time 向量：空闲 drone slot 的 ready time 记为当前 `latestTime`，非空 slot 则记为当前 schedule 的 path-level latest start。dominance 先比较这条 ready-time 向量，再比较 adjusted carry 向量，因此比之前只看 raw `serviceCarry + futureReducedCost` 或单一 `latestTime` 更接近 reference 里的 backward `pi/rho` 双资源条件；join 阶段也不再只看 scalar `forward.time <= backward.latestTime`，而会额外逐分量检查前后向的 `d` 槽 ready-time 向量可兼容，再决定是否值得重建整条 route。它仍然停留在 schedule-batched 状态上，还不是原论文按 drone slot 显式维护的完整 backward `pi/rho` 数组。join 前还会对 forward/backward `stateLabels` 做一次 active-only compact，避免把已经被 dominance 杀掉的状态继续拿去做 pair scan；另外还会用 `forward.reducedCostSoFar + backward.futureReducedCost` 构造一个安全的 join RC 下界，先筛掉显然不可能生成负列的 state pair，再决定是否重建整条 route。当前小实例能稳定跑通，但 backward frontier 的状态数仍然膨胀明显，说明下一步更应优先补 stronger backward pruning / bucket-arc work，而不是继续先加更复杂的 join 条件。
  - 支持 forbidden truck arc / drone dispatch 预过滤；右分支 `>=` 约束保留在 master 中，并通过分支约束对偶进入 pricing，不能把每条新列都强制过滤为“必须包含该 arc”。
  - label 部分约化成本已纳入客户、ARCC、truck-arc branch、drone-dispatch branch 的对偶贡献，避免加割后用不一致 reduced cost 做支配。
  - 对当前 40 客户以内算例，label 覆盖集合使用 `long` 位掩码；`is covered`、集合并、支配中的子集判断分别用 `&`、`|`、`& ~` 完成，避免 `BitSet.clone()/andNot()` 的反复对象分配。
  - `--price-pool M` 可先收集 `M * --cols` 个候选负约化成本列，再按真实 reduced cost 选前 `--cols` 个，减少“先遇到的列”导致的列池偏差。
  - 参考 `BPC-CRP-SPP电缆布线` 的写法，把 label 改成父指针链式结构，只有在确实需要输出负约化成本列时才回溯重建 truck path 和 drone schedule，避免每次扩展都复制整条路径。
  - 参考 `VRPTW_BPC3` 的实现风格，把 forbidden truck/drone 关系一次性展开成布尔矩阵/位掩码，减少 pricing 热路径上的字符串解析和集合查找。
  - pricing bucket 改成 `List<Label>[]` 数组，dominated label 删除改为手写写指针循环，避免 `HashMap` / `removeIf` 的额外分配和 lambda 开销。
  - drone schedule 的客户对偶项和 cut 交互项都在 `PricingContext` 中按 schedule 缓存，单轮 pricing 内同一个 schedule 只算一次。
  - drone schedule 额外维护按 `latestStart` 降序的视图，pricing 对每个 label 的 arrival time 先二分找到可启动前缀，再用 `customerMask` 做冲突检查，减少无效 schedule 扫描。
  - 当前默认仍是手写 fused labeling，不是 BaPCod/bucket-arc elimination 的完整工业实现；`--split-pricing` 则是向论文图语义更靠近的一条实验路径。

- `ColumnGeneration.java`, `DualValues.java`
  - 保留论文 Section 4.1 风格的三阶段 column generation 钩子；当前默认 stage caps 已对齐到论文的 `30/30/150`（`stage1=30`, `stage2=30`, final stage = `--cols`, 默认 `150`），也可以用 `--stage1-cols` / `--stage2-cols` 显式覆盖。
  - 增加可选 `--stabilization` 平滑对偶 pricing。实现会用 trial signature 集合，并只接受真实 reduced cost 仍为负的列；若没有接受列，则回到真实对偶 pricing，保证 proof 逻辑不被平滑对偶替代。
  - 增加可选 `--inspection` route inspection pool。pricing 会返回未加入 master 的候选池，inspection 模式可在后续迭代按当前真实 reduced cost 检查这些候选。Cardiff25_01 当前测试中该模式较差，因此默认关闭。
  - 修复 `--price-pool` 签名污染：候选列只有真正加入 master 时才写入全局 signature set，避免未加入的候选永久无法进入列池。
  - 增加 `--exact` 模式：关闭三阶段 pricing、SPR、schedule/neighborhood/label/bucket 截断，供完整证明实验使用；默认 benchmark 不启用，因为 25 客户上耗时明显更高。
  - 当前 Cardiff25_01 benchmark 下，默认关闭平滑对偶，保留三阶段定价。
  - `PricingResult.pool` 保存 pricing 中枚举到但未加入 master 的候选列；`--inspection` 会用当前真实对偶重新计算 reduced cost，若找到负列则直接加入 master，否则再调用 pricing。
  - 当 pricing 能在当前轮完整枚举 improving routes，且总候选数不超过 inspection threshold（当前沿用 `inspectionPoolLimit=5000`）时，`ColumnGeneration` 会把整批枚举到的 improving routes 都注入 master，而不是只保留前 `--cols` 条。这更接近论文中“若 improving routes 总数较小，则把所有 routes 加入 RMP 再交给 MIP”的 route-enumeration-by-inspection 逻辑。
  - `pricingProven` 只会由最终 proof pass 置真：要么 Gurobi LP-proof fallback 对所有 drone count 证明 reduced cost 非负，要么完整 label proof 没有中断、没有 schedule/neighborhood/label/bucket 截断、没有 bucket trim。否则输出 `Dual bound: not proven`。
  - `ColumnGeneration` 会在 node 时间接近耗尽时预留一段 final-proof reserve，优先把剩余时间留给 proof pricing，而不是继续消耗在 capped regular pricing 上。root-only 输出因此可以区分“已证明的 root dual bound”与“integer gap 仍未闭合”。
  - reserve proof 若证明当前 pricing 无负列，但 ARCC/SR cut 仍有 violation，则继续加 cut 并回到 CG；避免在 cut closure 前返回弱 dual bound。
  - 当 capped regular pricing 在第 4 轮后触发 `timeInterrupted`，或第 6 轮后明显受 `schedule cap` / `bucket trim` 影响且只返回少量列时，会提前触发 proof-mode pricing，避免把节点时间全部耗在低产出的截断定价轮次上。
  - 默认启用 Gurobi LP-proof pricing fallback：先求定价 MIP 的 LP 松弛，若每个 drone count 的松弛最优 reduced cost 均非负，则可安全证明不存在负整数列；subset-row cut 的线性化系数也已纳入该 proof model。若松弛为负或超时，则回到手写 label proof。`--mip-proof-integer` 才会求整数 MIP。
  - proof-mode label pricing 关闭 schedule/bucket/label 截断；若 LP-proof fallback 超时或松弛值为负，则回退到该完整 label proof。
  - 内部 MIP pricing precheck 已测试但默认关闭：它曾在 `Cardiff25_01` 上产生 premature proof，不能作为当前证明链的一部分。安全证明仍只来自 final proof pricing / LP-proof fallback / 完整 label proof。

- `SubsetRowCut.java`, `SubsetRowCutSeparator.java`
  - 增加可选 `--r1c` subset-row rank-one cuts：默认分离 3/5 客户奇数集合，形式为 `sum floor(|r intersect S| / 2) lambda_r <= floor(|S| / 2)`；`--sr-size` 可调最大奇数集合大小。
  - 2026-05-07 起，`--r1c` 分离器开始尝试一小组 small-support weighted rank-one templates：在 size `<= 5` 的客户集合上，除原始 `1/2` subset-row 外，还会测试若干 `1/3`、`2/3` 权重组合。它们仍是 robust `floor(sum rho_i h_i)` 型 R1C，而不是论文中的完整 lm-R1C，但比纯 subset-row 更接近论文 cut family。
  - 新增 `--lm-r1c`：在 `--r1c` 基础上启用 limited-memory 风格路径状态。pricing label 会维护每个 weighted rank-one cut 的 residue，并在扩展时累计 `alpha(C,M,rho,P)` 的增量，再更新 residue。当前实现仍是 small-support 近似，但路径记忆已经接入定价主循环、master reduced-cost 重算和 proof pricing。
  - 2026-05-07 本轮继续推进 `--lm-r1c`：路径状态不再只看单点是否在 memory set，而是使用 `(prev, cur)` arc 是否都在 memory set `M` 来决定是否保留记忆；若路径离开 `M`，residue 会重置。这让实现从 `M = C` 的弱近似进一步接近论文 Algorithm 2 的“leave M then forget history”语义。
  - lm-R1C separator 现在默认以 full-memory 违约量为目标来缩减 `M`，不再默认接受 `85%` retention 的近似阈值；`subsetRowMemoryRetention` 仍保留为内部兼容参数，但 paper-faithful mainline 默认是 `1.0`。
  - `--lm-r1c` 模式下，odd `1/2` subset-row family 现在也会走同一条 limited-memory `M` 搜索路径，不再作为 plain robust SR cut 直接注入。这样该模式下的整个 rank-one family 都统一回到 `alpha(C,M,rho,P)` 风格。
  - separator 端不再只做 `M = V` 后的首次保-violation 贪删，也不再只试 `C + top1/top2`。现在会先根据当前 LP 解给 `M \\ C` 候选客户打分，生成一批 prefix/pair memory seeds，然后做 prune 和少量 swap 局部搜索；对较小的候选 extra 集，还会在 `top-ranked extras + incumbent extras` 上做一次受限精确搜索，进一步逼近“minimal memory set”。该 exact memory-search 的 universe 上限现在也同步抬到 `11`，与 restricted exact support separation 的 top pool 口径一致；同时 exact memory-search 已改成按 extra-memory cardinality 逐层枚举，并且只枚举到当前 incumbent 的 extra-memory 大小为止，不再平铺更大的 cardinality 层。这让“找最小 memory set”的实现语义更接近论文表述，也避免了无意义的搜索层数。
  - 在 `--lm-r1c` 模式下，separator 现在还会额外尝试一小组 larger-support family：基于 LP 覆盖分数选出一个很小的 top-ranked customer pool（当前为 top 11），并在 pool 足够小时对其中 support subset 做受限精确枚举，把 support 从默认的 size-5 再抬到 size-11；pool 太大时则回退到原先的滑动窗口启发式。除 odd `1/2` subset-row 外，还会测试一小组 weighted templates，包括 uniform 模板以及少量 single-pivot / double-pivot mixed 模板（例如大多数客户取 `1/3`，1 或 2 个 pivot 客户取 `2/3`），现在已经补到 denominator-11。除此之外，小 support exact top-pool family 现在不再只靠 hand-picked templates：support size 4 会对 denominator 3/4 做一次受控的系统 weighted-family 枚举，support size 5 会对 denominator 3/4 做系统枚举，support size 6 会对 denominator 3 做系统枚举。所有这些候选继续走同一条 limited-memory `M` 搜索。它还远不是 unrestricted support separation，但比之前严格卡在 size-5 更接近论文。
  - 扩大的 exact-top-pool family 现在会在“本轮一旦见到某个 key 就立刻登记”这一层做同轮去重，避免同一个 cut key 因 support / weight / memory 搜索路径不同而被反复评估或在候选列表里重复堆积。
  - lm-R1C 的 label dominance 已按 residue 的安全方向修正：更小的 residue 表示未来更不容易额外增加 `alpha`，因此只有 residue 分量不更大的 label 才允许支配另一个 label。此前相反方向虽然更激进，但不符合 `alpha(C,M,rho,P)` 的单调性。
  - Master、label pricing 和 Gurobi LP-proof pricing 都计入该 cut 的精确 route 系数/对偶；label pricing 使用新增覆盖前后的 `floor(count/2)` 差值更新 reduced cost。
  - separator 枚举候选并按 violation 降序选 cut，避免原先字典序加入弱 cut 拖长 CG。可用 `--sr-cuts`、`--sr-per-customer`、`--sr-total`、`--sr-size`、`--sr-min-viol` 调参。
  - `--r1c` 当前对 `Cardiff25_01` 至 `Cardiff25_04` 是证明型配置；默认仍关闭，以保持基线 benchmark 与无 R1C full-tree 行为兼容。

- `ArccSeparator.java`, `AdaptedRoundedCapacityCut.java`
  - 对应论文 Section 4.2.1 的 adapted rounded capacity cuts。
  - 使用贪心分离，最多生成 `arccMaxCutsPerRound` 条。
  - 当前默认按论文 Eq. (12) 使用 `ceil(sum q_i / q_1^d)` 作为右端项；兼容开关 `--arcc-rhs-q` 可切回旧的 `ceil(sum q_i / Q)` 路径做历史对照。

- `BranchCutAndPrice.java`
  - 对应论文 Section 4.3。
  - 分支对象已扩展为：车辆数、无人机数、每个 drone level 的车辆数 `u^d`、truck arc、drone dispatch。
  - 当前分支选择器使用三阶段 strong branching 近似：
    - phase 1：结合历史分数与各类对象的 fractionality，平衡抽取候选；
    - phase 2：在继承父节点 route pool 和已有 cuts 的前提下，仅重解 restricted master，不做 column generation；
    - phase 3：对 phase 2 幸存候选做短时 heuristic CG 评估，且不生成新的 cuts；
    - 最终以 product-rule 风格评分选分支对象。
  - truck arc branching 使用 reference 中的 directed `gamma_ij` 语义；master 分支系数、pricing 对偶项和 forbidden 预过滤都只作用于 `i -> j`。
  - 左分支 `arc <= 0` 通过 master 行和 pricing forbidden 预过滤同时生效；右分支 `arc >= 1` 只作为 master 行生效，pricing 仍允许生成不含该 arc 的其它路线列。
  - 子节点继承父节点 CG 已生成的 route pool 作为 warm start，对齐 reference 中 `existingRoutes = cgResult.solver.getRoutes()` 的处理。

- `HeuristicColumnPool.java`
  - 辅助 primal heuristic。
  - 生成 deadline、nearest-neighbor、deterministic random truck routes，并尝试将 truck customers 转为 drone schedules。
  - 参考 `reference\2EVRPD` 的 cheapest-insertion 思路，新增 reachability-priority insertion：先选择可作为 drone hub 覆盖更多未服务客户的 truck stop，再在该 hub 上选 DP schedule。它只使用实例数据和 schedule DP，不读取或注入 `25route.txt`。
  - 用于补强受限主问题的初始列池。

- `RouteRefiner.java`, `RouteOptimizer.java`, `ExactRouteSearch.java`, `SolutionImprover.java`
  - 辅助路线和 incumbent 改进。
  - `RouteRefiner` 做固定 drone schedules 下的 truck 2-opt/relocate。
  - `ExactRouteSearch` 对最多 11 个客户的小集合做精确单路线 DP。
  - `SolutionImprover` 提供 cross-route incumbent local search，默认仍关闭，可用 `--improve-solution` 打开；`--deep-improve-solution` 有预算保护。
  - 另有一个默认开启的轻量 route-elimination improver，会尝试把一条 incumbent 路线并入另一条路线，再重新优化合并后的客户集合；它不导入参考解，只用于改善当前可行解。
  - incumbent repair 使用整体 `--time` 派生的 wall-clock deadline；`--improve-solution` 模式额外预留长 route-optimizer 调用缓冲，避免修复阶段突破总时间。
  - 初始 incumbent 改进只更新上界，不再把改进器路线注入初始列池，避免在时间受限 CG 中扰动对偶路径并导致最终可行解变差。

## 参考实现使用情况

- 参考 `G:\optbp\reference\2EVRPD`：
  - 数据格式解析、能耗矩阵、route column、RMP/CG/B&P 架构。
  - 初始列/启发式 pricing 中“先插入 hub，再把可达客户分配给 drone”的结构；当前实现只迁移通用规则，不导入任何已知解。

- 参考 `G:\optbp\reference\VRPTW_BPC3` 与 `G:\optbp\vrptw.md`：
  - route-column master、pricing label、branch-on-arc 的组织方式。

- 参考 `G:\optbp\reference\BPC-CRP-SPP电缆布线` 与 `G:\optbp\电缆布线.md`：
  - 手写 BPC 主循环、列池、cut pool、branch node 管理方式。

- 参考 `G:\optbp\code`：
  - 本机 Java 求解器编译/运行脚本风格。
  - 本实现改用 Gurobi，而不是 CPLEX。

## 当前验证结果

已实际编译通过：

```bat
build.bat
```

小实例精确复现：

```bat
run.bat 2E-VRP-D_instances\10_and_15_customers\Cardiff10_01.txt --time 180 --node-time 120 --pricing-time 60 --cols 120 --labels 1000000 --bucket 200 --max-neighborhood 10 --quiet
```

结果：

```text
Primal bound: 1223.616667
Dual bound:   1223.616667
Gap:          0.0000%
```

论文附录 Table 11 对应值：`1223.62`。

小实例精确复现：

```bat
run.bat 2E-VRP-D_instances\10_and_15_customers\Cardiff15_01.txt --time 240 --node-time 180 --pricing-time 60 --cols 180 --labels 1000000 --bucket 240 --max-neighborhood 12 --quiet
```

结果：

```text
Primal bound: 1332.000000
Dual bound:   1332.000000
Gap:          0.0000%
```

论文附录 Table 11 对应值：`1332.00`。

25 客户当前默认 root-only benchmark 结果：

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_01.txt --root-only --time 180 --node-time 130 --pricing-time 20 --cols 160 --price-pool 3 --labels 500000 --bucket 140 --scheds 300 --max-neighborhood 14 --heur-cols 5000 --quiet
```

结果：

```text
Primal bound: 2239.483333
Dual bound:   not proven
```

论文附录 Table 11 对应最优值：`2233.87`。当前默认 root-only 仍是高质量 primal；开启 `--r1c` 后可直接证明到论文值：

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_01.txt --root-only --time 240 --node-time 180 --pricing-time 30 --cols 180 --price-pool 3 --labels 1000000 --bucket 240 --scheds 300 --max-neighborhood 16 --heur-cols 5000 --r1c --quiet --pricing-stats
```

```text
Primal bound: 2233.866667
Dual bound:   2233.866667
Gap:          0.0000%
```

关键 25 客户回归：

| Instance | Primal bound | Dual bound | Elapsed | Notes |
| --- | ---: | --- | ---: | --- |
| `Cardiff25_01.txt` | `2233.866667` | `2233.866667` | `156.21s` | `--r1c` root-only 证明到论文最优值 |
| `Cardiff25_02.txt` | `1979.950000` | `1979.950000` | `80.06s` | full/tree proof run with `--r1c`，1 node 证明 0 gap；论文最优值 `1979.95` |
| `Cardiff25_03.txt` | `2389.700000` | `2389.700000` | `86.86s` | `--r1c` root-only 证明到论文最优值 |
| `Cardiff25_04.txt` | `2797.633333` | `2797.633333` | `221.44s` | `--r1c` root-only 证明到论文最优值 |

`Cardiff25_04` full-tree 诊断：

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_04.txt --time 900 --node-time 220 --pricing-time 30 --cols 180 --price-pool 3 --labels 1000000 --bucket 240 --scheds 300 --max-neighborhood 16 --heur-cols 5000 --r1c --quiet
```

该诊断来自 triple-only SR cut 版本：`Nodes = 6`，`Elapsed = 1028.15s`，`Best processed bound = 2712.358333`，`Finished tree = false`。当前 odd SR cut size 5 + reserve-proof cut-flow 修复后，`Cardiff25_04` root-only 已证明 0 gap。

`benchmark25.ps1` 的 180 秒 root-only 历史基线：

| Instance | Primal bound | Dual bound | Elapsed | TimedOut | Schedules | sprPruned |
| --- | ---: | --- | ---: | --- | ---: | ---: |
| `Cardiff25_01.txt` | `2239.483333` | not proven | `30.99s` | `False` | `2747` | `100` |
| `Cardiff25_02.txt` | `1979.950000` | not proven | `19.80s` | `False` | `2890` | `123` |
| `Cardiff25_03.txt` | `2389.700000` | not proven | `13.26s` | `False` | `908` | `40` |

完整 BCP 若定价中断，现在会正确报告 `Dual bound: not proven`，不会把未证明的 incumbent 当成 0 gap。

## 当前边界

该实现已经复现了论文的主要数学结构和算法流程，但还不是论文中 BaPCod/C++ 级别的完整性能：

- Cardiff10_01 与 Cardiff15_01 可以在上面列出的参数下证明最优。
- `Cardiff25_01`、`Cardiff25_02`、`Cardiff25_03`、`Cardiff25_04` 已证明到论文 Table 11 最优值；`Cardiff25_05`、`06`、`07`、`08`、`09`、`10`、`11`、`13`、`15`、`16`、`17`、`18`、`19`、`20` 当前也已对齐论文值。2026-05-07 继续补强 mixed SPR 主线后，`Cardiff25_12` 也可在 root-only `--r1c` 路径上证明到 `Primal/Dual = 4775.933333`。`Cardiff25_14` 在修正 SPR launch-duration 比较式后可找到论文 incumbent `2530.683333`，但当前 paper-default ARCC 主线仍需要再单独复核。
- 已实现一个可选的 smoothed-dual heuristic pricing (`--stabilization`) 和 odd subset-row R1C (`--r1c`, 默认最大 size 5)；R1C 已与 pricing proof 一起联动，但仍只是论文 BaPCod 中 lm-R1Cs 的一个严格子集。bucket-arc elimination 与 route enumeration by inspection 仍未完整实现。
  - ARCC 已实现；当前默认按论文 Eq. (12) 使用 `ceil(sum q_i / q_1^d)`。此前一度切到 `ceil(sum q_i / Q)` 兼容路径来核对 25 客户结果，现在保留为可选开关 `--arcc-rhs-q`，但主线复现以论文公式为准。
  - SPR replacement criterion 已进一步主线化：默认对 `|K| <= 8` 使用 exact mixed truck+drone partial-route DP，对 `8 < |K| <= 12` 使用“launch 点一趟 drone schedule + truck-only residual route”的 hybrid 近似，再往上才退回 deadline-safe 的 truck-only sufficient test。
- Route-elimination incumbent repair 已默认开启，能把 singleton / small-route 解合并回更优的 multi-customer route；它修复了 Cardiff25_02 的 3.666667 primal 缺口。Dual 证明由 final proof pricing / LP-proof fallback 给出。
- 最新回归：
  - `Cardiff10_01.txt`：`Primal/Dual 1223.616667`，`Elapsed 12.55s`
  - `Cardiff15_01.txt`：`Primal/Dual 1332.000000`，`Elapsed 0.95s`
  - `Cardiff25_01.txt`：`Primal/Dual 2233.866667`（`--r1c` root-only），`Elapsed 156.21s`
  - `Cardiff25_02.txt`：`Primal/Dual 1979.950000`，`Elapsed 80.06s`，`Gap 0.0000%`；论文 Table 11 最优值 `1979.95`
  - `Cardiff25_03.txt`：`Primal/Dual 2389.700000`（`--r1c` root-only），`Elapsed 86.86s`
  - `Cardiff25_04.txt`：`Primal/Dual 2797.633333`（`--r1c` root-only），`Elapsed 221.44s`
  - `Cardiff25_05.txt`：`Primal/Dual 2062.966667`，`Elapsed 64.65s`
  - `Cardiff25_06.txt`：`Primal/Dual 2075.483333`，`Elapsed 25.19s`
  - `Cardiff25_07.txt`：`Primal/Dual 2112.600000`，`Elapsed 74.51s`
  - `Cardiff25_08.txt`：`Primal/Dual 2605.483333`，`Elapsed 34.02s`
  - `Cardiff25_09.txt`：`Primal/Dual 2055.216667`，`Elapsed 255.82s`
  - `Cardiff25_10.txt`：`Primal/Dual 2217.116667`，`Elapsed 537.92s`
  - `Cardiff25_11.txt`：`Primal/Dual 2051.116667`，`Elapsed 90.26s`
  - `Cardiff25_12.txt`：在 ARCC 修正后，full-tree 到 `Nodes 2`、`Best processed bound 4638.181485`，但 `Primal 4900.533333` 仍未闭合；`--spr-exact-customers 7` 可把 schedule 数降到 `1569`、`sprPruned=115`，但 root-only 仍在 `675.62s` 时因 node time limit 未证明。
  - `Cardiff25_13.txt`：`Primal/Dual 2248.633333`，`Elapsed 175.35s`
  - `Cardiff25_14.txt`：修正 SPR launch-duration 比较式与 ARCC 右端分母后，`Primal/Dual 2530.683333`，`Elapsed 629.58s`
  - `Cardiff25_15.txt`：`Primal/Dual 2871.600000`，`Elapsed 58.83s`
  - `Cardiff25_16.txt`：`Primal/Dual 2503.266667`，`Elapsed 63.73s`
  - `Cardiff25_17.txt`：`Primal/Dual 2275.833333`，`Elapsed 42.44s`
  - `Cardiff25_18.txt`：`Primal/Dual 2167.900000`，`Elapsed 43.30s`
  - `Cardiff25_19.txt`：`Primal/Dual 2257.800000`，`Elapsed 153.26s`
  - `Cardiff25_20.txt`：`Primal/Dual 2816.633333`，`Elapsed 206.07s`
  - `benchmark25.ps1` 默认保持 `-MaxTime 180 -NodeTime 130 -PricingTime 20`；旧 `benchmark_logs_180s_v16` 中的 `Cardiff25_02` 记录来自数据修正前，不再作为该实例基线。

继续优化应优先做：

1. 收尾 `Cardiff25_12`：它仍是当前 25 客户唯一未闭合实例。
2. 为 `PricingSolver` 增加 bucket graph 和更强 dominance。
3. 完整实现论文中 truck+drone 混合 partial route 的 SPR criterion，并决定是否替换默认的 truck-only sufficient path。
4. 为 `Cardiff25_12` 引入更接近论文的割与定价强化，例如完整 lm-R1C / 更强 bucket-arc elimination。
5. 做 route enumeration by inspection，用已知可改善 route pool 直接结束 pricing。
