# 原版插桩工具（类遮蔽，不改 jar 本体）

用于读取原版**运行时的内部判据**（`gap2pred` / `havePredVehicle` / `predVehicle`），
这些字段**官方 socket 协议不暴露**（见 `README.md`「第 5 轮」5.7），所以只能插桩。

原理：jar 是 Spring Boot fat jar（class 版本 52 = Java 8，自带 `jre\bin\javaw.exe`）。
把 `KraussModelImpl`（`followSpeed` 的入口，能同时看到 `gap2pred` / `predSpeed` /
`veh.getPredVehicle()`）从反编译源重新编译成 class，放在 `-cp` 最前面；
Spring Boot 的类加载器是 parent-first，所以会加载这份被遮蔽的类。**jar 文件本体一个字节都不动。**

## 重建（3 步）

```powershell
$opt = "D:\Desktop\ai-course"
# 1) 解包 jar 到临时目录（约 380 MB；用完即删）
Add-Type -AssemblyName System.IO.Compression.FileSystem
[System.IO.Compression.ZipFile]::ExtractToDirectory("$opt\simapp-socket.jar", "$opt\_jar_x")

# 2) 编译遮蔽类（注意 -proc:none：jar 里的 lombok 对 JDK21 会炸）
$javac = "C:\Program Files\Eclipse Adoptium\jdk-21.0.12.101-hotspot\bin\javac.exe"
$cp = "$opt\_jar_x\BOOT-INF\classes;$opt\_jar_x\BOOT-INF\lib\*;$opt\jre\lib\ext\jfxrt.jar"
& $javac -proc:none -source 1.8 -target 1.8 -nowarn -encoding UTF-8 -cp $cp -d out `
  "src\com\nj\simapp\simulation\car\cfmodels\Impl\KraussModelImpl.java"

# 3) 启动（用自带 JRE 1.8；探针打到 stdout）
$cp2 = "$PWD\out;$opt\_jar_x\BOOT-INF\classes;$opt\_jar_x\BOOT-INF\lib\*"
Start-Process "$opt\jre\bin\javaw.exe" -ArgumentList @(
  "-Dfile.encoding=UTF-8","-Djava.awt.headless=false","-cp",$cp2,
  "com.nj.simapp.runner.AppLauncher") -WorkingDirectory $opt `
  -RedirectStandardOutput probe.log -WindowStyle Hidden
```

然后 `python tools/orig_probe.py --net <路网.xml> --out <dir> --end 1250` 驱动仿真，
`[GB] ...` 行就是探针输出。

## 反编译源的两个必要修补（CFR 残留）

`KraussModelImpl.java` 原样编译不过，需：
1. 删掉 `void decel;` / `void veh;` 两行（CFR 的类型占位）；
2. 在 `stopSpeed` 里补 `double decel = d;`，在 `maxNextSpeed` 里补 `VehicleDto veh = vehicleDto;`
   （CFR 把这两个变量声明丢了，但函数体里在用）。

当前 `src/` 里那份已经修补并带探针：**触发面 = `isTransfer && gap2pred < 20`**（批次 63 / ADR-7 从旧的
`speed < 0.3 && gap2pred < 8` 放宽——旧条件只能看到**已经停下**的车，看不到「压到 0 之前」的几步），
每条打一行 `[ZIP]`：

```text
[ZIP] t=<仿真时刻> id= edge= lane= trPos= tPR= speed= gap= predSpd= vsafe= vmin= out= nextSpeed= caller= cls= pred=
```

- `caller` 区分调用来源：`zipperMergeVehicles`（合流约束，第二手）vs `followSpeed`（`CalculateSpeed` 的同车道跟驰）；
- `vmin` 是 `minNextSpeedEmergency`（`speed − emergencyDecel·dt` 的地板），`out` 是本函数的返回值，
  `nextSpeed` 是**施加前**车上的值（zip 再取 `min`）；
- `cls` 是车型类名（决定是否命中「`自动驾驶` + 小缺口 ⇒ 直接返回 `predSpeed`」那条特判分支）。

## 已用它得到的结论

### 2026-11-25（旧触发面）

原版连接器里的「1 s 停车」= **`VehicleFollower.zipperMergeVehicles`**：

- 判据：`gap2pred = self.transferPosRe − pred.transferPosRe − 半车长 − 5.0`，其中 pred 是
  合流队列里前一辆（可来自**另一条**连接器）；
- 实测对拍（同一时刻从轨迹反查另一股前车，与探针值逐位吻合）：

  | 时刻 | 本车 tPR | 另一股前车 tPR | `tPR差−5−5` | 探针 `gap2pred` | 前车速度 | 探针 `predSpd` |
  |---|---|---|---|---|---|---|
  | 1121.8 | 26.12 | 16.55 | −0.43 | **−0.4339** | 8.63 | **8.627** |
  | 1121.9 | 26.12 | 15.62 | 0.50 | **0.4988** | 9.33 | **9.327** |
  | 1122.0 | 26.12 | 14.66 | 1.46 | **1.4559** | 9.57 | **9.570** |

- 佐证：把本实现的 zipper 跟车余量调到原版口径（`LS_ZIP_KRAUSS_EXTRA=0`，要求 7.5 m）
  → 停车从 384 塌到 **18**；说明停车确实全部由 zipper 产生。

注意 `tailscale`：探针里 `veh.getPredVehicle()` 与传入的 `predSpeed` 常常**不是同一辆车**——
因为 `zipperMergeVehicles` 用局部变量 `predVeh` 再调一次 `followSpeed`，覆盖 `nextSpeed`。
这也是「按 `getPredVehicle()` 反推永远对不上」的原因。

### 2026-12-14（批次 63 / T-63A，新触发面）

会话 `runs/b63_probe2.log`（1200 s，2150 行；判读脚本 `.scratch/batch63-td139/analyze_zip.py`）：

- **`out − speed` 恒为 −0.800**（p10/p50/p90；负缺口子集 92% 命中 `out == vmin`）⇒ 原版合流
  **每帧只按地板减 0.8 m/s**，`out == 0` 只出现在 `speed ≤ 0.79` 的收尾步 ⇒ **没有一步突降**；
- **`out < 施加前的 nextSpeed` 占 96%** ⇒ 合流约束恒在 `CalculateSpeed` 之后生效；
- 17 条停驶序列全为地板磨（`2.14→1.34→0.54→0.00`，`out` 恰为 `vmin`）；
- 车型类名 100% `家用小轿车` ⇒ `自动驾驶` 特判分支不适用；
- ⇒ 与本实现 `follow_speed_with_extra` 的 `vmin` 地板 + `cap_zip` 的 `min` 语义**逐条一致**
  （结论：差异不在规则，在「前向 peer 速度」——见 `DEV_LOG.md`〈批次 63〉）。

**规程坑**：同一 jar 进程的**第二次 `start` 不重置 `endTime`** ⇒ 仿真静默停在第一次跑的时长
（`simulationStep` 照常返回、`getAllVehiclesInfo` 返空）。要跑更长必须重启进程，见 `AGENTS.md` §6。
