# 第一阶段第四轮复验交付（清单 `d7d479a`）

本轮只改牵手输入、记录与回放；行走、速度、App、遥控器、表情编排一行未动。
**没有连机器人、没有部署、没有执行任何动作脚本。**

- 复验基线：`d7d479ab74e18a055afc2e796f5750dfbc87ceac`
- 离线回归：`python -B -m pytest -q tests -p no:cacheprovider` → **95 passed**
- 清单附录 11 项：基线 **4 过 7 败** → 修复后 **11 过**
- 本轮补充的 17 项边界用例：基线 **3 过 14 败** → 修复后 **17 过**

（下列行号按基线 `d7d479a` 标注，修复后行号已变。）

## 一、三个优先修复项

### 1. `holding:0` 被当成牵手（`arm_look.py:266–291`）

旧代码只判 `holding is False`，数字 `0` 既不是 `False` 也不是 `None`，
于是落进"默认已牵手"分支：20 条 `{"side":"left","holding":0}` 直接凑满
样本，3.5 秒时自主抬肩误转 1 次。

现在 `holding` / `valid` 必须是 **JSON 布尔**：`0`、`1`、`"false"`、`"true"`、
`null`、`""`、`[]` 全部记 `bad` 并跳过整行，既不当牵手也不当松手。
修复后同场景触发 **0** 次。

### 2. `valid:false` 被松手抢先（`arm_look.py:266–291`）

旧顺序是先判 `release / holding:false` 再判失效，`{"valid":false,"holding":false}`
于是被当成松手，锁被解开，恢复后又转了一次（3.5s、10.4s 各一次）。

现在失效优先：`valid:false`（或 `event:"invalid"`）先行，撤销该侧确认、清样本、
状态转**未知**，锁定保持；只有 `holding:false` / `release` 才是松手。
`side` 写了但写错（如 `center`）记 `bad`，**不会**退化成"两侧松手"。

### 3. 合法松手被"Unix 秒 vs 单调秒"误拒（`guard.py:384–408`）

旧 `_seq_ok` 用 `now if t_src is None else t_src` 比较同一个 `last_time`：
上一轮的来源墙钟（1.765e9）和这次松手的本地单调时间（0.4）直接比大小，
松手永远被判成乱序 → 两轮牵手只转 1 次。

现在**两类时间刻度分开记、分开比**（`last_time` 本地 / `last_src_time` 来源），
序号仍然全局严格递增。松手只带 `seq` 不带 `t` 也合法；回位 + 冷却后再牵累计 2 次。

## 二、记录与回放

### 2.1 延迟到达不再被提前使用

旧做法把"到达时间减样本年龄"算出的采样时刻当 `t_mono` 落盘，而 `t_mono`
同时又被回放当作到达时间和 NOW：3.1/3.2/3.3 采的样本 3.6/3.7/3.8 才到，
实时 0 次、回放却 1 次。

现在三条路径（`--record` 主程序、`collect.py` 采集器）都分开写：

| 字段 | 含义 | 用在哪 |
| --- | --- | --- |
| `t_mono` | 实际读到该行的到达时刻 | 回放排序、NOW |
| `t_sample` | 判定用的采样时刻（到达 − 样本年龄） | 新鲜度、持续计时 |
| `t_src` | 来源端墙钟 | 验新（严格前进）、超前/过期判断 |

`collect.py` 之前完全没写 `t_src`，已补；`--hold-clock-skew` 5.0 → 1.0，
与实时一致。回放按到达顺序喂入、按采样时刻算新鲜度、按来源时间验新；
倒序 / 重复 / 超前样本的判定与实时走同一套 `_seq_ok`。

附录 `test_delayed_file_roundtrip` 的期望值现在成立：
到达 `[3.6, 3.7, 3.8]`，实时 0 次、回放 0 次；正例（持续牵手）回放仍按时同侧触发 1 次。

### 2.2 检测与动作调用分开统计

旧报告只用检测结果打分：第一次会话派发 1 次、抑制 1 次，两个场景都判"成功"。

现在 `Session` 在派发 / 忙碌抑制 / 动作结束时各写一行
（`kind=dispatch|suppress|action_result`），回放报告新增 `dispatch` 段：

- `detected` 检测命中次数（与旧口径一致，保留）
- `dispatched` 真正派发、`suppressed` 因忙碌被抑制（仍不补播）
- `action_ok` / `action_failed` / `action_unknown`
- 纯采集文件没有任何 `dispatch` 记录 → `unknown=true`，**不把检测当成派发**

## 三、前后对照

同一份用例分别对 `d7d479a` 导出快照与本仓库运行：

```bash
git archive --format=tar -o old.tar d7d479a && mkdir old && tar -xf old.tar -C old
cp tests/test_phase1_file_edges.py tests/test_phase1_round4.py old/tests/
cd old && python -B -m pytest -q tests/test_phase1_file_edges.py tests/test_phase1_round4.py
cd .. && python -B -m pytest -q tests/test_phase1_file_edges.py tests/test_phase1_round4.py
```

| 场景 | 基线 | 修复后 |
| --- | --- | --- |
| `{"holding":0}` 连续 20 条 | 触发 1 次（误转） | 0 次，`bad` +20 |
| `valid:false` + `holding:false` 恢复 | 2 次 | 1 次（失效不解锁） |
| 只带 `seq` 的松手 → 再牵 | 1 次（松手被拒） | 2 次 |
| 非法侧别 `side:"center"` 的 release | 两侧都松 | 坏行，两侧仍牵住 |
| 延迟 0.5s 的 3 条样本 | 实时 0 / 回放 1 | 实时 0 / 回放 0 |
| 主程序 `--record` 的到达时间 | 3.1/3.2/3.3 | 3.6/3.7/3.8（采样 3.1/3.2/3.3 另存） |
| `collect.py` 的 `t_src` | 缺失 | 已写 |
| 两次派发（一次被忙碌抑制） | 两个场景都判成功 | 检测 2 / 派发 1 / 抑制 1 |
| 纯采集文件 | 检测当成功 | `dispatch.unknown=true`，未评分 |

## 四、复现命令

```bash
python -B -m pytest -q tests -p no:cacheprovider
python -B arm_look/repro_compare.py      # 上一轮 9 场景，本轮无回归
python -B arm_look/repro_round3.py       # 第三轮 10 场景，本轮无回归
```

## 五、三个结论，别混着说

1. **离线模拟通过**：95 项测试 + 两份复现脚本全绿，上面所有前后对照都是
   10 Hz 模拟输入的结果，不含真机数据。
2. **真实信号仍未接入**：严格模式依赖 `--hold-file`。Q1 能否持续提供"哪侧被牵 /
   信号是否有效 / 何时松手"**没有验证过**；不接这个桥时真牵手也不会转头
   （启动日志会打印 `STRICT_SILENT`）。自主动作的起止事件也还没接进 `ActionGate`。
   **本轮不做自动降级到角度模式。**
3. **真机验收未做**：本轮按要求不连板、不部署、不跑动作脚本。

## 六、下一步（现场只读优先）

只读采集、人工标注，先看原始信号能不能区分六种场景：

| 场景 | 标注 | 通过标准 |
| --- | --- | --- |
| 无人牵 | `expect none` | 0 次触发 |
| 无声挥手 | `expect none` | 0 次 |
| 讲话摆臂 | `expect none` | 0 次 |
| 左牵 | `hold_mark left` | 1 次、同侧、延迟可测 |
| 右牵 | `hold_mark right` | 1 次、同侧 |
| 松手再牵 | 两次 `hold_mark` | 2 次，无重复 |

**不能作为外力牵手证据**：动作编号、随行模式、肩角、人工标签本身。
