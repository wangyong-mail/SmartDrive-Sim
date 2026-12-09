# 任务2 · 跟驰 IDM（任俊霖）

## 角色目标
让智能车在同车道内安全、平滑地跟随前车，保持期望间距，不追尾。

## 负责文件
- `include/IDM.h`、`src/IDM.cpp`（骨架已含可运行基线，你负责验证、加固、扩展）

## 你能用的接口
```cpp
double Vehicle::rearX() const;                 // 前车车尾位置
Vehicle* Road::leaderInLane(int lane,double x);// 取同车道前车
```

## 分步操作

1. **先读懂公式**（IDM 加速度）：

   `a = a_max [1 − (v/v0)^δ − (s*/s)^2]`

   期望动态间距：`s* = s0 + v·T + v·Δv/(2√(a_max·b))`
   - `v` 自车速度，`v0` 期望速度，`Δv = v − v_leader`，`s` 实际间距，`s0` 静止间距，`T` 车头时距，`b` 舒适减速度。
2. **对照基线逐行核对** `src/IDM.cpp`：开阔道路（leader 为空）只保留自由项；有前车时间距取 `leader.rearX() - ego.x` 并做最小值保护。
3. **补边界与风格**：
   - 间距极小时强制大减速（防止追尾）；速度不允许积分成负值。
   - 增加 2–3 套参数（激进/普通/保守，改 `T`、`s0`、`a`、`b`、`bMax`），在报告里对比。
4. **写测试**（配合任务6）：静止前车、匀速前车、前车急刹三种场景，验证间距收敛到 s* 且不碰撞。

## 驾驶风格参数（issue #24）

> 本次改动分支：`feat/idm-styles`（从最新 `origin/main` 切出，未直接改 `main`）；原 `feat/idm` 分支保留。

| 风格 | 工厂函数 | `T` (s) | `s0` (m) | `a` (m/s²) | `b` (m/s²) | `bMax` (m/s²) | 特点 |
|---|---|---|---|---|---|---|---|
| 普通 | `IDMParams{}` | 1.5 | 2.0 | 1.5 | 2.0 | 12.0 | 基线默认值 |
| 保守 | `idmConservative()` | 1.8 | 2.5 | 1.2 | 1.8 | 8.0 | 车头时距和静止间距更大，紧急制动上限更低 |
| 激进 | `idmAggressive()` | 1.2 | 1.5 | 2.0 | 2.2 | 12.0 | 跟车更近，加速响应更猛，允许更强制动 |

设置理由：
- `T`、`s0` 决定稳态跟驰距离：保守型取大值，激进型取小值。
- `a`、`b` 决定舒适性：保守型降低最大加速度和舒适减速度，激进型提高。
- `bMax` 是紧急制动减速度上限（取正值，代码内按 `-|bMax|` 限幅）：保守型 8.0 限制极端情况下的减速度幅值，激进型 12.0 允许更强制动。它只在制动需求超过该上限时触发（如极小间距、大速度差），日常跟驰主要由 `T`、`s0`、`b` 决定。
- 两套预设只改参数、不改 IDM 公式；对比测试见 `tests/test_main.cpp` 的 `testIdmDrivingStyles()`。

## 参考资料
- Treiber 等 IDM 原始论文（2000）
- HighwayEnv `highway_env/vehicle/behavior.py` 中 IDM 实现（MIT，可对照翻译）
- 链接见 `docs/参考资料.md`

## 自测
- 自车逼近慢前车时先减速、最终在约 `s0 + v·T` 间距稳定跟随；前车开走后能重新加速到 v0。

## 验收标准
- [ ] 公式与代码一一对应，参数含义有注释
- [ ] 三种典型场景无碰撞、无负速度
- [ ] 输出 CSV 的 `a`、`gap` 列变化合理
- [x] 提供至少 2 套驾驶风格参数（`idmConservative()` / `idmAggressive()`，另有默认普通参数）

## 时间节点
D1 读公式/环境 → D2 完成加固与扩展 → D3 配合集成 → D4 出对比图。

---

## Git 操作速查（照着敲，不用理解原理）

> 你的开发分支：**`feat/idm`**。完整原理见 [Git 协作标准流程](../00_Git协作标准流程.md)，下面只给要敲的命令。

### ① 第一次：克隆 + 建自己的分支（只做一次）

```powershell
# 在你想放代码的文件夹里打开 PowerShell
git clone https://github.com/wangyong-mail/SmartDrive-Sim.git
cd SmartDrive-Sim

# 基于最新主干，创建并切换到你的分支
git checkout main
git pull origin main
git checkout -b feat/idm
```

### ② 每天开工：先同步别人的最新代码

```powershell
git checkout main
git pull origin main
git checkout feat/idm
git merge main
```

### ③ 写完代码：提交 + 推送（可重复多次）

```powershell
git status                                          # 确认改了哪些文件
git add src/IDM.cpp include/IDM.h                   # 只加自己负责的文件
git commit -m "feat(IDM): 这里写你这次做了什么"
git push -u origin feat/idm                         # 第一次推送；以后直接 git push
```

### ④ 做完一个模块：在网页发 Pull Request

仓库网页点 **Compare & pull request** → base 选 `main`、compare 选 `feat/idm` → 写改动说明 → **Create pull request**，通知组长合并。

### 卡住了怎么办

- 推送被拒（rejected）：先 `git pull` 再 `git push`。
- 出现 CONFLICT：打开冲突文件，和对应同学确认后保留正确内容，删掉 `<<<<` / `====` / `>>>>` 标记，再 `git add 文件; git commit`。
- 改错分支或想撤销：先在群里问，别自己乱敲 `reset --hard`。
