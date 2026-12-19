# Candidate C strategy1 全片相对保真度评估（参照 BF16）

评估对象为冻结模型 BF16 `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88` 与 Candidate C strategy1 `60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a`。源视频共 1684 帧，索引 0–1683，分辨率 640×480，24 FPS。全部 1684 帧均在板端完成两侧采集并通过输入验收；评分使用冻结 `score_full_video.py` 原 CLI，真实退出码为 0。本报告衡量 Candidate C strategy1 相对 BF16 的固定参考保真度；推理链路未连接相机和 ToF，以下位置、方向和姿态差值均为两模型之间的相对量，不替代实物场景下的绝对精度或传感器精度。

## 结论摘要

- 1684 帧中，两侧 selected 为同一正 IoU 关联目标的帧为 **1649/1684，97.9216%**。
- 冻结输出实际字段 `both_valid_unique_denominator=1684`；该分母上的 selected 同目标率同为 **97.9216%**。剩余 1571 帧为 **1539/1571，97.9631%**，`both_valid_unique_denominator=1571`。
- 同 selected 目标的 1649 对中，PnP 全部有效。Camera LOS 方向差均值 **0.09538073°**、p95 **0.19867272°**、最大 **0.34053210°**；tvec 向量差的二范数 `tvec_norm_delta_m = ||tc−tr||₂` 均值 **0.01802984 m**、p95 **0.04078028 m**、最大 **0.09639510 m**。
- 同 selected 目标的装甲 SO(3) 姿态差均值 **33.200163°**、p95 **79.751405°**、最大 **83.909891°**。该项来自重复 IPPE 诊断旋转，不是生产 API 的旋转输出。LOS/位置差很小而 SO(3) 很大与平面 PnP 多解/对称解歧义相容；尚未逐对验证原因，SO(3) 不作为瞄准误差。
- 全部关联检测对共 4122 对。检测 confidence 绝对差均值 **0.00921788**、p95 **0.0234375**、最大 **0.16015625**；四角点逐角 Euclidean 差共 16,488 个，均值 **1.308885 px**、p95 **2.828427 px**、最大 **6.324555 px**、RMS **1.771815 px**。
- 35 帧的 selected 目标不同。其中 20 帧两侧均发生严格分数次序反转；15 帧至少一侧出现分数打平后次序变化。35 帧都有可关联的替代目标，不能简单称为 35 次分类错误。
- 两侧共 4 个未关联检测：BF16 2 个、Candidate C strategy1 2 个，均非 selected，且在另一侧不存在相同 class/color 的正 IoU 检测。未关联检测不进入几何误差统计。

## 数据口径

已知子集合计 113 帧且互不重叠：calibration 64 帧、fixed7 7 帧、development14 14 帧、prior_evaluation14 14 帧、new_evaluation14 14 帧。其余 1571 帧单列为 remainder。已知子集状态只表示相对历史参考的固定分组，余下帧不能表述为“从未参与训练”。

selected 比较要求两侧各自得到唯一 class/color/size 选择。检测关联按同 class/color、正 IoU、一对一规则建立。PnP、LOS、score 和 keypoint 指标只在对应关联对象上计算；selected 换目标时，不把两个不同目标的几何差混入同目标统计。

冻结 scorer 对有效 tvec 对定义 `delta = tc−tr`，因此 `tvec_norm_delta_m = ||tc−tr||₂`，而非 `| ||tc||₂−||tr||₂ |`。深度差 `depth_delta_m = |tc,z−tr,z|`；参考 range `reference_range_m = ||tr||₂` 和相对 range 单独统计。

板端回执确认两侧均为 `source_kind=board`、stdout/stderr EOF、真实 exit 0、`source_identity_match=true`、进度 1684/1684。每侧有 1684 个 529,200-byte raw 和 1684 个 helper，独立逐文件复核的 3368 个文件尺寸与 SHA-256 均零差。两侧实例均使用 OpenCV 4.9.0。

## 全片与剩余帧主表

| 组 | 帧数 | 同 selected | 全帧分母率 | `both_valid_unique_denominator` | 分母内率 | 不同 selected | BF16/候选/匹配检测 | 未关联 BF16/候选 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 全片 | 1684 | 1649 | 97.9216% | 1684 | 97.9216% | 35 | 4124/4124/4122 | 2/2 |
| remainder | 1571 | 1539 | 97.9631% | 1571 | 97.9631% | 32 | 3851/3850/3849 | 2/1 |

全片 selected 结果类别计数如下。两个比率使用冻结 aggregate 的 `both_valid_unique_denominator` 字段。

| selected 结果类别 | 全片 | remainder |
|---|---:|---:|
| `same_associated_selected` | 1649 | 1539 |
| `different_selected` | 35 | 32 |
| `incomplete_artifacts` | 0 | 0 |
| `both_no_target` | 0 | 0 |
| `one_side_no_target` | 0 | 0 |
| `both_missing_selected` | 0 | 0 |
| `anomalous_selected` | 0 | 0 |
| `missing_selected_fields` | 0 | 0 |
| `ambiguous_identity` | 0 | 0 |
| `both_invalid` | 0 | 0 |
| `one_side_invalid` | 0 | 0 |
| `same_identity_association_unconfirmed` | 0 | 0 |
| `other_unresolved` | 0 | 0 |

![selected LOS 与位置向量差随帧分布](../figures/selected_los_tvec_by_frame.png)

![selected LOS 与位置向量差直方图](../figures/selected_los_tvec_histograms.png)

图中位置向量差纵轴/横轴为 tvec 向量差的二范数 `||tc−tr||₂`（m），与 range、depth 分开表示。

## 分组结果

| 组 | 帧数 | 同 selected | 全帧分母率 | `both_valid_unique_denominator` | 分母内率 | 不同 selected | BF16/候选/匹配检测 | 未关联 BF16/候选 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| calibration | 64 | 62 | 96.8750% | 64 | 96.8750% | 2 | 149/150/149 | 0/1 |
| fixed7 | 7 | 7 | 100.0000% | 7 | 100.0000% | 0 | 20/20/20 | 0/0 |
| development14 | 14 | 14 | 100.0000% | 14 | 100.0000% | 0 | 38/38/38 | 0/0 |
| prior_evaluation14 | 14 | 14 | 100.0000% | 14 | 100.0000% | 0 | 32/32/32 | 0/0 |
| new_evaluation14 | 14 | 13 | 92.8571% | 14 | 92.8571% | 1 | 34/34/34 | 0/0 |
| remainder | 1571 | 1539 | 97.9631% | 1571 | 97.9631% | 32 | 3851/3850/3849 | 2/1 |
| 全片 | 1684 | 1649 | 97.9216% | 1684 | 97.9216% | 35 | 4124/4124/4122 | 2/2 |

![分组 selected 同目标率与 PnP p95](../figures/group_selected_summary.png)

分组图三个 panel 分别使用百分比、Camera LOS 角度和位置向量差三种独立单位与纵轴。

### 全部关联检测的 PnP

下表均为唯一一对一正 IoU 关联对的有效 PnP。数值顺序为均值 / p95 / 最大值。

冻结评分缺失帧为 0、失败帧为 0。4122 个关联对的 PnP 均有效且非有限计数为 0；同 selected 的 1649 对亦全部有效且非有限计数为 0。其余 35 对属于 selected 换目标，按定义标为 `not_eligible`，不计作无效 PnP。

| 组 | 有效关联 PnP | Camera LOS（°） | tvec 向量差 `‖tc−tr‖₂`（m） | 装甲 SO(3)（°） |
|---|---:|---:|---:|---:|
| calibration | 149 | 0.09850082 / 0.19927257 / 0.24489497 | 0.03871357 / 0.13671692 / 0.28492442 | 43.363074 / 149.278992 / 153.827867 |
| fixed7 | 20 | 0.09654283 / 0.23948408 / 0.25722876 | 0.04353271 / 0.16247806 / 0.25941129 | 31.837077 / 78.999993 / 151.164262 |
| development14 | 38 | 0.11443130 / 0.20070636 / 0.21360982 | 0.04301232 / 0.14908138 / 0.17116739 | 35.130184 / 110.151294 / 111.614981 |
| prior_evaluation14 | 32 | 0.11006002 / 0.22015691 / 0.34144368 | 0.03884758 / 0.14618028 / 0.14750099 | 37.033402 / 129.007741 / 150.701159 |
| new_evaluation14 | 34 | 0.12090509 / 0.22643546 / 0.24436735 | 0.04541078 / 0.14750099 / 0.24947022 | 37.588135 / 111.614981 / 113.313722 |
| remainder | 3849 | 0.10348635 / 0.20250962 / 0.53099018 | 0.04204937 / 0.14750099 / 0.38607600 | 37.997160 / 113.314170 / 151.723067 |
| 全片 | 4122 | 0.10356805 / 0.20315982 / 0.53099018 | 0.04194774 / 0.14750099 / 0.38607600 | 38.123949 / 113.816259 / 153.827867 |

### selected 同目标的 PnP

selected 不同目标的 35 帧标为 `not_eligible`，不进入下表。数值顺序为均值 / p95 / 最大值。SO(3) 与 LOS、位置向量差分别解释。

| 组 | 有效 selected PnP | Camera LOS（°） | tvec 向量差 `‖tc−tr‖₂`（m） | 装甲 SO(3)（°） |
|---|---:|---:|---:|---:|
| calibration | 62 | 0.09308559 / 0.19829149 / 0.22692272 | 0.01485015 / 0.03905035 / 0.04267363 | 35.372349 / 79.751405 / 80.566795 |
| fixed7 | 7 | 0.09311211 / 0.15104186 / 0.16473453 | 0.01806956 / 0.03402488 / 0.03583261 | 34.686079 / 74.379379 / 75.201874 |
| development14 | 14 | 0.12190398 / 0.21304643 / 0.21360982 | 0.02026457 / 0.04078028 / 0.04078028 | 34.674622 / 78.117182 / 79.748413 |
| prior_evaluation14 | 14 | 0.09824185 / 0.16399300 / 0.16473453 | 0.01843503 / 0.03648865 / 0.04078028 | 19.355814 / 68.252434 / 72.956386 |
| new_evaluation14 | 13 | 0.08800765 / 0.16405004 / 0.16473453 | 0.02198512 / 0.06300405 / 0.09444410 | 30.727522 / 75.726854 / 78.893633 |
| remainder | 1539 | 0.09527848 / 0.19672469 / 0.34053210 | 0.01810033 / 0.04078028 / 0.09639510 | 33.239309 / 79.751405 / 83.909891 |
| 全片 | 1649 | 0.09538073 / 0.19867272 / 0.34053210 | 0.01802984 / 0.04078028 / 0.09639510 | 33.200163 / 79.751405 / 83.909891 |

### selected 同目标的检测分数与关键点

关键点统计采用四角点逐角 Euclidean 距离；全片关联分母为 `4122×4=16,488`，selected 分母为 `1649×4=6,596`，两者非有限计数均为 0，selected score 观测数为 1649。全片 selected 的每对四角最大距离另外统计为 1649 个，均值 **2.270782 px**、p95 **2.828427 px**、最大 **4.472136 px**。

| 组 | 全部关联 score Δ 均值/p95/max | 全部关联关键点均值/p95/max（px） | selected score Δ 均值/p95/max | selected 关键点均值/p95/max（px） |
|---|---:|---:|---:|---:|
| calibration | 0.00959522 / 0.02343750 / 0.05468750 | 1.211178 / 2.828427 / 4.472136 | 0.00711946 / 0.01542969 / 0.01562500 | 1.145792 / 2.828427 / 4.472136 |
| fixed7 | 0.00917969 / 0.02382813 / 0.03125000 | 1.211381 / 2.910613 / 4.472136 | 0.00558036 / 0.00781250 / 0.00781250 | 1.111750 / 2.621101 / 2.828427 |
| development14 | 0.00781250 / 0.01679687 / 0.02343750 | 1.453434 / 2.828427 / 4.472136 | 0.00558036 / 0.01171875 / 0.01171875 | 1.261073 / 2.828427 / 2.828427 |
| prior_evaluation14 | 0.00695801 / 0.01347656 / 0.01562500 | 1.396500 / 2.828427 / 4.472136 | 0.00530134 / 0.00917969 / 0.01171875 | 1.195668 / 2.384158 / 2.828427 |
| new_evaluation14 | 0.01091452 / 0.01699219 / 0.13671875 | 1.524158 / 3.121320 / 5.656854 | 0.00480769 / 0.00781250 / 0.00781250 | 1.378438 / 3.355635 / 4.000000 |
| remainder | 0.00922115 / 0.02343750 / 0.16015625 | 1.309117 / 2.828427 / 6.324555 | 0.00675662 / 0.01562500 / 0.01953125 | 1.188649 / 2.828427 / 4.472136 |
| 全片 | 0.00921788 / 0.02343750 / 0.16015625 | 1.308885 / 2.828427 / 6.324555 | 0.00672756 / 0.01562500 / 0.01953125 | 1.188882 / 2.828427 / 4.472136 |

## 35 帧 selected 换目标分析

35 帧均有替代目标可关联，未出现 selected 等价目标缺失。20 帧在两个模型上都表现为严格分数次序反转：BF16 选中的目标分数高于替代目标，而 Candidate C strategy1 选中的另一个目标分数更高。严格反转帧中，BF16 分差为 **0.00390625–0.01562500**，Candidate C strategy1 分差为 **0.00390625–0.01171875**，均属于接近的候选竞争。

15 帧为至少一侧分数相等的次序变化：Candidate C strategy1 侧打平 13 帧，BF16 侧打平 3 帧，其中 1 帧两侧同时打平。所有 35 帧中，两侧 selected 的 rank 都是 0，对应替代目标的 rank 都是 1；打平帧的顺序变化来自既有稳定排序规则。逐帧完整对象、四角、PnP 与分数保存在分析 JSON。

记 `sel/eq` 分别为某侧 selected 分数和该侧相当于另一侧 selected 的替代目标分数。下表每格第二项为 rank；35 帧均满足 R `0/1`、C `0/1`。

| 帧 | 判定 | BF16 sel/eq | Candidate C strategy1 sel/eq |
|---:|---|---|---|
| 945 | 打平 | c4 0.95703125 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94531250 r1 |
| 985 | 打平 | c3 0.91406250 r0 / c1 0.91406250 r1 | c1 0.91015625 r0 / c3 0.89062500 r1 |
| 986 | 打平 | c4 0.94531250 r0 / c3 0.94140625 r1 | c3 0.93359375 r0 / c4 0.93359375 r1 |
| 989 | 严格反转 | c4 0.95703125 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94140625 r1 |
| 990 | 严格反转 | c4 0.95703125 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94140625 r1 |
| 991 | 严格反转 | c4 0.95703125 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94140625 r1 |
| 993 | 打平 | c4 0.95703125 r0 / c3 0.94921875 r1 | c3 0.94140625 r0 / c4 0.94140625 r1 |
| 994 | 严格反转 | c4 0.95703125 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94140625 r1 |
| 995 | 严格反转 | c4 0.96093750 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94140625 r1 |
| 997 | 严格反转 | c4 0.96093750 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94140625 r1 |
| 998 | 打平 | c4 0.95703125 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94531250 r1 |
| 999 | 严格反转 | c4 0.95703125 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94140625 r1 |
| 1001 | 打平 | c4 0.95703125 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94531250 r1 |
| 1002 | 打平 | c4 0.95703125 r0 / c3 0.95312500 r1 | c3 0.94140625 r0 / c4 0.94140625 r1 |
| 1010 | 打平 | c4 0.95703125 r0 / c3 0.94921875 r1 | c3 0.94140625 r0 / c4 0.94140625 r1 |
| 1013 | 严格反转 | c3 0.92578125 r0 / c1 0.91796875 r1 | c1 0.91406250 r0 / c3 0.91015625 r1 |
| 1080 | 打平 | c4 0.95703125 r0 / c3 0.95312500 r1 | c3 0.93750000 r0 / c4 0.93750000 r1 |
| 1084 | 打平 | c4 0.94140625 r0 / c3 0.93750000 r1 | c3 0.93750000 r0 / c4 0.93750000 r1 |
| 1194 | 严格反转 | c4 0.96093750 r0 / c3 0.95312500 r1 | c3 0.94921875 r0 / c4 0.94140625 r1 |
| 1195 | 严格反转 | c4 0.96093750 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94140625 r1 |
| 1197 | 严格反转 | c4 0.96093750 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94140625 r1 |
| 1199 | 严格反转 | c4 0.95703125 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94140625 r1 |
| 1200 | 严格反转 | c4 0.95703125 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94140625 r1 |
| 1201 | 严格反转 | c4 0.95703125 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94140625 r1 |
| 1207 | 严格反转 | c4 0.95703125 r0 / c3 0.95312500 r1 | c3 0.94531250 r0 / c4 0.94140625 r1 |
| 1223 | 打平 | c3 0.95312500 r0 / c4 0.95312500 r1 | c4 0.94140625 r0 / c3 0.93750000 r1 |
| 1225 | 打平 | c4 0.95312500 r0 / c3 0.94921875 r1 | c3 0.93750000 r0 / c4 0.93750000 r1 |
| 1277 | 打平 | c4 0.94140625 r0 / c3 0.93359375 r1 | c3 0.93359375 r0 / c4 0.93359375 r1 |
| 1288 | 打平 | c4 0.94140625 r0 / c3 0.93359375 r1 | c3 0.93359375 r0 / c4 0.93359375 r1 |
| 1299 | 严格反转 | c3 0.94531250 r0 / c4 0.93750000 r1 | c4 0.94140625 r0 / c3 0.92968750 r1 |
| 1337 | 严格反转 | c4 0.94531250 r0 / c3 0.94140625 r1 | c3 0.94140625 r0 / c4 0.93750000 r1 |
| 1360 | 严格反转 | c4 0.95312500 r0 / c3 0.93750000 r1 | c3 0.94140625 r0 / c4 0.93750000 r1 |
| 1362 | 严格反转 | c4 0.94921875 r0 / c3 0.94140625 r1 | c3 0.94140625 r0 / c4 0.93359375 r1 |
| 1363 | 严格反转 | c4 0.95312500 r0 / c3 0.94140625 r1 | c3 0.94140625 r0 / c4 0.93750000 r1 |
| 1458 | 打平 | c3 0.94531250 r0 / c4 0.94531250 r1 | c4 0.93359375 r0 / c3 0.93359375 r1 |

35 帧形成 23 个连续段，最长段长 3 帧。长度大于 1 的段为 985–986、989–991、993–995、997–999、1001–1002、1194–1195、1199–1201、1362–1363；其余段均为单帧。分组上，calibration 2 帧（993、1337），new_evaluation14 1 帧（1080），remainder 32 帧。

![换目标帧分析](../figures/target_change_events.png)

## 未关联检测定位

| 帧 | 侧 | rank | class/color | score | bbox `[x,y,w,h]` | PnP | 同 class/color 最大 IoU |
|---|---:|---:|---|---:|---|---|---:|
| 947 | BF16 | 2 | 4/0 | 0.56640625 | `[195,326,56,17]` | 有效 | 0 |
| 1240 | Candidate C strategy1 | 2 | 0/0 | 0.56640625 | `[576,314,33,37]` | 有效 | 0 |
| 1332 | BF16 | 2 | 3/0 | 0.71093750 | `[152,322,61,25]` | 有效 | 0 |
| 1459 | Candidate C strategy1 | 2 | 4/0 | 0.50000000 | `[253,324,52,19]` | 有效 | 0 |

这 4 个检测均非 selected。另一侧没有任何相同 class/color 检测形成正 IoU，因而未通过关联条件；也不存在“正 IoU 但落在阈值边缘”的同身份候选。calibration 中 Candidate C strategy1 的未关联检测位于帧 1240；其余三处位于 remainder。

## 最差帧与代表图

| 范围 | 指标 | 最差帧 | 数值 | 同帧其他信息 |
|---|---|---:|---:|---|
| selected 同目标 | Camera LOS | 878 | 0.34053210° | `‖tc−tr‖₂` 0.03249858 m |
| selected 同目标 | tvec 向量差 `‖tc−tr‖₂` | 863 | 0.09639510 m | LOS 0.06281909° |
| selected 同目标 | SO(3) | 471 | 83.909891° | LOS 0.15350339°；与平面 PnP 多解/对称解歧义相容，尚未逐对验证原因 |
| 全部关联 | Camera LOS，rank 2/2 | 840 | 0.53099018° | `‖tc−tr‖₂` 0.02745094 m |
| 全部关联 | tvec 向量差 `‖tc−tr‖₂`，rank 1/1 | 1471 | 0.38607600 m | LOS 0.06103278° |
| 全部关联 | SO(3)，rank 2/2 | 584 | 153.827867° | 独立于 LOS、位置向量差解读 |
| 全部关联 | score 绝对差，rank 2/2 | 1225 | 0.16015625 | keypoint Euclidean 0 px |
| 全部关联 | 四角关键点，rank 2/2 | 843 | 6.324555 px | 最大单坐标差为 corner 1 x = 6 px |
| 裸张量 | keypoint 最大绝对坐标差 | 820 | 98.5 | 不是检测或 PnP 角点误差 |
| 裸张量 | color 最大绝对坐标差 | 1070 | 0.763671875 | 相对 BF16 原始特征 |
| 裸张量 | class 最大绝对坐标差 | 361 | 0.729492188 | 相对 BF16 原始特征 |

以下叠加图直接使用 640×480 原始 RGB 和两侧板端 helper。红线为 BF16，青色为 Candidate C strategy1；换目标帧高亮各自 selected，关键点最大帧高亮实际 worst 关联对的双侧 rank 2 检测及四角点。

![帧 1080：selected 由 class 4 变为 class 3](../figures/overlay_frame_001080.png)

![帧 878：selected 最大 LOS 差](../figures/overlay_frame_000878.png)

![帧 863：selected 最大位置向量差 ‖tc−tr‖₂](../figures/overlay_frame_000863.png)

![帧 843：全部关联检测最大关键点差，双侧 rank 2](../figures/overlay_frame_000843_associated_keypoint.png)

帧 843 的高亮对象是双侧 rank 2、class 1、color 0、size 1 的关联对，并非 selected；两侧 selected 都是 rank 0、class 3。最大差位于 corner 1：候选相对 BF16 的 dx=-6 px、dy=+2 px，Euclidean 距离为 **6.324555 px**。图中的固定注释框和局部放大同时给出四角坐标、dx、dy 和距离。

## 原始张量保真度

每个特征行 6300 个值。逐帧颜色 4 行、类别 9 行、关键点 8 行，共 21 行、132,300 个值；1684 帧合计 222,793,200 个值。

| 特征区 | 每帧行数 | 1684 帧值数 | 平均绝对差 | 最大绝对差 | 最大帧 | 非有限值 |
|---|---:|---:|---:|---:|---:|---:|
| color | 0–3（4 行） | 42,436,800 | 0.000036884991 | 0.763671875 | 1070 | 0 |
| class | 4–12（9 行） | 95,482,800 | 0.000004113312 | 0.729492188 | 361 | 0 |
| keypoint | 13–20（8 行） | 84,873,600 | 2.668240369 | 98.5 | 820 | 0 |
| 全部 | 21 行 | 222,793,200 | — | — | — | 0 |

全部裸张量中，位模式完全相同的值为 **33,347,239 / 222,793,200，14.9678%**；其余值存在至少一个 bit 差异。该指标衡量原始特征保真度，不单独表示检测精度。

## 28 个 frame-side 的板端 OpenCV 4.9 兼容性

new_evaluation14 固定帧为 0、26、280、320、680、720、822、862、1080、1120、1380、1420、1580、1620。两模型共 28 个 frame-side，涉及 28 个 raw/helper 文件对和 112 个物理文件；新旧证据均为板端 OpenCV 4.9.0。

| 检查项 | 结果 |
|---|---:|
| raw SHA-256 相同 | 28/28 |
| raw float32 位模式相同 | 28/28 |
| float32 位差总数 | 0 |
| `detections` 数值、顺序、PnP 字段完全相同 | 28/28 |
| selected 旧字段共同部分完全相同 | 28/28 |
| 语义兼容检查通过 | 28/28 |
| selected PnP corners 与生产排序对应项一致 | 28/28 |

新 helper 的整个 JSON SHA-256 在 28/28 个文件上都不同，原因是 tensor/source 路径和运行元信息不同，且新 selected 增加了 `corners_px` 与 `pose_fields_match_ranked_detection`。旧 selected 字段没有缺失。新 `selected.corners_px` 的正确对照是 `detections[selected.detection_rank].pnp.corners_px`，不是原始 `detection.points` 张量顺序；按生产 PnP 绑定检查为 28/28。旧 14 帧证据未修改。

## 旧 14 帧复现对照

旧板端参考 `board/sessions/20261102T113950-724336ff` 记录 34/34 检测关联、14 对双方 PnP 有效、13 帧 same selected、1 帧换目标。新全片 new_evaluation14 得到相同的 34/34 关联和 13/14 same selected；换目标帧同为 1080，BF16 为 class 4，Candidate C strategy1 为 class 3。

| 旧 14 帧参考 | 数值 | 新全片 new_evaluation14 |
|---|---:|---:|
| 同目标 selected LOS 均值 | 0.088008° | 0.08800765° |
| 同目标 selected LOS p95 | 0.164050° | 0.16405004° |
| 同目标 selected LOS 最大 | 0.164735° | 0.16473453° |
| 同目标 selected `‖tc−tr‖₂` 均值 | 0.021985 m | 0.02198512 m |
| 同目标 selected `‖tc−tr‖₂` p95 | 0.063004 m | 0.06300405 m |
| 同目标 selected `‖tc−tr‖₂` 最大 | 0.094444 m | 0.09444410 m |

这组数字用于核对同一固定片段、同一输入下的复现一致性。

## 性能证据

既有 Candidate C strategy1 性能来自固定七张 PPM 以及 pose、terrain、camera 回放配置：camera 30 Hz、ToF 每路 15 Hz、`frames_preload=1`、`pipeline_slots=1`。每组按 ABBAAB 执行三次独立 20 秒。完成视觉结果的 FPS 均值为 **26.316516**，范围 **26.199861–26.399829**；forward 均值 **33.24498 ms**，CPU **18.5893%**，peak RSS **54802.7 KiB**。

来源为 `docs/research-20261102/npu-aim/compiler-scheduling-followup.md`，SHA-256 `277f2f5cae6d8cbe051eccc05c1eb3d8ecb3633623ac38039062e31eb69c84c6`。

该结果不包含 NAC1 全片采集中的 SSH 回压、fsync 和 OpenCV helper 输出开销，采集耗时不能作为新的 26 FPS 吞吐复测。相机和 ToF 均未接入，性能与精度解释只适用于固定回放输入。

## 历史失败与 240 帧资源诊断

| 证据 | 事实 | 解释边界 |
|---|---|---|
| 第一次全片 `20261102T122443-63d77a2f` | BF16 runner 真实 exit 135，stderr 为 `Bus error` | 直接记录到的首次 full-run 失败 |
| 第二次长跑 `20261102T053307-4c094c41` | 999 个 `frame_end`（0–998），帧 999 停在 `output_open_begin`；exit 不可得 | 不能称为已证明的第二次 SIGBUS |
| 重启后保全 `20261102T212517-reboot-recovery` | 606 个旧 raw；595 个正常，529,200 bytes/个；11 个 0-byte；缺少 606–1683 | 空文件只作为观测数据，不能归因原 SIGBUS 或作为根因 |
| 240 帧诊断 `20261102T213555-240frame-run` | 240/240 输出，runner exit 0；261 个下载文件复检零差 | 该短跑已完成，未推导原崩溃根因 |
| 240 帧 FD/mapping | FD 帧 20/220 为 10/10；soft/hard 1024/4096；file-nr 237/237；maps 34/34；匿名映射跨度 +925,696 B；VmSize 两端均 20,396 KiB | 两时点外部采样非原子，不能称已排除所有资源或映射问题 |

240 帧诊断没有覆盖完整 1684 帧，也没有逐帧跟踪 FD 或映射增长，因此不能据此宣称泄漏已排除。历史 `precision_pass=false` 作为独立的旧记录保留。

## 限制与验收状态

- 无人工 GT；唯一 class/color/size selected 和正 IoU 一对一关联是相对比较规则。相机和 ToF 未接入，不能据此宣称实物场景的 PnP、瞄准方向或传感器精度通过。
- SO(3) 是不可用于瞄准精度的诊断旋转量；其大角度差与平面 PnP 多解/对称解歧义相容，尚未逐对验证原因，也不并入 LOS 或位置向量差。
- 余下 1571 帧是“不在五个已列子集内”，不能据此推断其训练使用情况。
- 当前验收字段为 `precision_pass=null`、`precision_status=not_assessed`、`absolute_gate=null`、`absolute_accuracy_claim=false`。

## 复现路径与证据

冻结评分命令如下，未指定 label 时使用 scorer 默认的 `baseline_bf16` 与 `candidate_c_strategy1`，未指定 `--only-group` 时覆盖全部 1684 帧：

```powershell
$ErrorActionPreference = 'Stop'
$PSDefaultParameterValues['*:Encoding'] = 'utf8'
$python = 'C:\Users\liu\AppData\Local\hermes\hermes-agent\venv\Scripts\python.exe'
$arguments = @(
  'D:\Robomaster code\drone\work\npu-aim-fps-20261102\candidate-c-accuracy-acceptance\scoring\score_full_video.py'
  '--manifest'
  'D:\Robomaster code\drone\work\npu-aim-fps-20261102\candidate-c-accuracy-acceptance\data\full-video-manifest.json'
  '--results-root'
  'D:\Robomaster code\drone\work\npu-aim-fps-20261102\stream-capture\board-sessions\20261102T215524-full-video\results'
  '--output-dir'
  'D:\Robomaster code\drone\work\npu-aim-fps-20261102\candidate-c-accuracy-acceptance\full-video-final-review\reproduction-score'
)
& $python @arguments
$scoreExit = $LASTEXITCODE
if ($scoreExit -ne 0) {
  throw "score_full_video.py failed with exit $scoreExit"
}
```

原始评分输出为 `work/npu-aim-fps-20261102/candidate-c-accuracy-acceptance/full-video-final-review/scoring/20261102T222957-all1684-frozen`；复现写独立目录。原始评分命令真实退出码为 0。scorer 仅依赖 Python 标准库与 NumPy；评分运行环境为 Python 3.12.10、NumPy 2.5.2。冻结实现中 `delta = tc−tr`，`tvec_norm_delta_m = ||delta||₂`、`depth_delta_m = |delta.z|`、`reference_range_m = ||tr||₂`。

评分使用的 PnP 与 selected 参数来自包内固定配置 [npu-vision.json](../evidence/frozen/config/npu-vision.json)，原始运行路径为 `work/npu-aim-fps-20261101/phase3/runs/model-pair-sync-v2/npu-vision.json`，SHA-256 为 `485ab561d72dc8ae75aabeb8beec09e69fd3eee6c375b7bb8aaa16017df2a729`。相机内参为 `fx=520.0, fy=515.0, cx=319.5, cy=239.5`，畸变系数为 `[-0.275, 0.115, 0.0013, -0.0008, -0.021]`。

小装甲模型点为 `(-0.058, +0.0275, 0)`、`(-0.058, -0.0275, 0)`、`(+0.058, -0.0275, 0)`、`(+0.058, +0.0275, 0)` m，对应宽 116 mm、高 55 mm；大装甲为宽 200 mm、高 55 mm，其中宽度是配置中明确标注的占位量。对象坐标为板心原点、x 向右、y 向下、z=0 装甲平面，点序为左下、左上、右上、右下。NPU 张量点序为左上、左下、右下、右上，PnP 前以 `[1,0,3,2]` 重排。相机到车体系使用配置中的示例旋转矩阵 `[[0,0,1],[-1,0,0],[0,-1,0]]` 和平移 `[0.052,0,0]` m。以上是固定基准假设，不是实机标定。

PnP 调用 `cv::solvePnPGeneric(..., cv::SOLVEPNP_IPPE)`，保留所有对象点正深度且重投影 RMS 最小的解。生产 selected 规则为 score threshold `0.5`、NMS IoU threshold `0.2`、`my_color=2`（同时保留红蓝两队颜色）、未配置 `allowed_class_ids`；检测按分数降序稳定排序，首个 PnP 有效的可用检测成为 selected。helper 以 `detections[selected.detection_rank]` 对 selected 的 class/color/size/score、PnP 和 `corners_px` 做位级绑定校验；scorer 另以唯一 class/color/size 和同 class/color 正 IoU 一对一关联判定 selected 是否指向同一目标。

| 内容 | 路径 | SHA-256 |
|---|---|---|
| 冻结评分 aggregate | [aggregate.json](../evidence/scoring/aggregate.json) | `d4fffad79066191df685d966d3d2af81c8c5d279d0d1d1a7a0e2d9a46e3a32d8` |
| 详细分析 | [full-video-analysis.json](../evidence/analysis/full-video-analysis.json) | `7374e986f837e94e6f30386ed1aebff644d4ac553fdc79db1dc6c0425cd05218` |
| 分析摘要 | [full-video-analysis-summary.json](../evidence/analysis/full-video-analysis-summary.json) | `bca37c832f1010a4735a471175bdaaac20c2710f1468042e9bdc058a975611c3` |
| 28 frame-side parity v1 | [new-evaluation14-board-parity.json](../evidence/parity/new-evaluation14-board-parity.json) | `df000c0cef469922c8de3a9d0f07023aab2733951a6592e8686608ec48346dff` |
| selected 生产 corners 绑定 v2 | [new-evaluation14-production-corner-binding-v2.json](../evidence/parity/new-evaluation14-production-corner-binding-v2.json) | `edfe4bf0ecec4597486b63395c384c346efbde10b4ab005aac3e79c8399596e7` |
| BF16 采集 host receipt | [baseline host receipt](../evidence/capture/baseline_bf16.20261102T215524-baseline.host-receipt.json) | `09e926ea7ba3e699e58de1485f7b7cfc9995024576c8b8a3d3051560d3a3bbd1` |
| Candidate C 采集 host receipt | [candidate host receipt](../evidence/capture/candidate_c_strategy1.20261102T215524-candidate.host-receipt.json) | `a1d882f6f232e5f692eb5408d094cc4b9c8b5f6ae457d9438f98ba11c58f0a69` |
| 评分真实退出码 | [runner.exit.txt](../evidence/scoring/runner.exit.txt) | 内容为 `0` |

冻结输入 SHA-256：

| 文件 | SHA-256 |
|---|---|
| [full-video-manifest.json](../evidence/frozen/data/full-video-manifest.json) | `cb24949a0311f7488c9dcd0c8800abe4d28cef587b3d967177b880781f27e16a` |
| [full-video-protocol.json](../evidence/frozen/protocol/full-video-protocol.json) | `b03bff8997ac1abfb8242c329c9e47fc167e13e008f9654b746f4598d5c47892` |
| [CONTRACT.md](../evidence/frozen/protocol/CONTRACT.md) | `5085d3e36235defbcadc969d1481cbd8e3cbafc9e25a74d8660f432307927814` |
| [score_full_video.py](../evidence/frozen/scoring/score_full_video.py) | `c7d7217e8a30dea4a10100e5b481bc6dbd961176135083aa77e31d0d9f535077` |

固定 PnP、生产 selected 与 helper 绑定来源（包内证据或原始运行路径）：

| 文件 | SHA-256 |
|---|---|
| [npu-vision.json](../evidence/frozen/config/npu-vision.json) | `485ab561d72dc8ae75aabeb8beec09e69fd3eee6c375b7bb8aaa16017df2a729` |
| 原始运行路径（包外）`simulation/companion/src/rm_auto_aim.cpp` | `8786d9e69482c17ec44c4c0e867725016b15d99101e061617f13d68298059b33` |
| 原始运行路径（包外）`simulation/companion/src/npu_vision.cpp` | `f9aa77ecd7b4e95857c30372d7971a1f297cdd2701faacdc6ae1d82aafc47c88` |
| 原始运行路径（包外）`work/npu-aim-fps-20261102/candidate-c-accuracy-acceptance/board/full-video/collector/raw_acceptance_helper_batch.cpp` | `697d0c06705078a7eb095b55103bc99ab60a0943a25455493503d976d711a510` |
| 原始运行路径（包外）`work/npu-aim-fps-20261102/candidate-c-accuracy-acceptance/board/full-video/sigbus-diagnostic/source/npu_armor_decode.hpp` | `7408637ffa700fead9f8c71a589ff4ab76f0fd08eea36ca0a2de33eb3a32241d` |
| 原始运行路径（包外）`work/npu-aim-fps-20261102/candidate-c-accuracy-acceptance/board/full-video/sigbus-diagnostic/source/npu_armor_decode.cpp` | `bef4b9b233ed12c41c8996edcd0f71cfb242339e7f2a040c15e78282c211f6b0` |

图表 PNG 均保留同名的可导出 PDF：

| 图 | PNG |
|---|---|
| selected LOS/位置向量差随帧 | `figures/selected_los_tvec_by_frame.png` |
| selected LOS/位置向量差直方图 | `figures/selected_los_tvec_histograms.png` |
| 分组 selected 汇总 | `figures/group_selected_summary.png` |
| 35 帧换目标事件 | `figures/target_change_events.png` |
| 帧 1080 换目标 | `figures/overlay_frame_001080.png` |
| 帧 878 最大 selected LOS | `figures/overlay_frame_000878.png` |
| 帧 863 最大 selected 位置向量差 | `figures/overlay_frame_000863.png` |
| 帧 843 最大关联关键点差 | `figures/overlay_frame_000843_associated_keypoint.png` |
