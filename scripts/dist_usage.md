# liikesim-rs 使用说明（Windows · socket 服务版）

`liikesim-rs.exe` 是 LiikeSim 微观交通仿真器的 **Rust 重写**：当前交付形态是
**TCP socket 服务**（单行 JSON 协议，默认端口 7000），没有内置窗口/按钮，
由训练程序 `训练程序/main.py` 或任何实现了该协议的客户端来驱动。

> 当前发行包以服务端形态运行：原版 jar 的职责是「在 7000 端口应答命令」，
> 你把本 exe 起起来，训练程序照旧跑，用法和原版完全一样。GUI 不再作为项目排除项，
> 后续可按需在服务端之上提供图形界面。

---

## 一、包内文件

| 路径 | 说明 |
|---|---|
| `liikesim-rs.exe` | 服务端主程序（本包唯一必需的可执行文件） |
| `scripts/start_sim.vbs` | 可选：无控制台黑窗后台启动（写日志到 `runs\server_<端口>.log`） |
| `scripts/stop_sim.vbs` | 可选：停止后台服务（按进程名 `liikesim-rs.exe` 结束） |
| `使用说明.md` | 本文件 |
| `BUILD_INFO.txt` / `SHA256SUMS.txt` | 构建信息与文件校验和 |
| `docs/` | 完整文档（README、验收与已知差异、技术说明、socket 协议表） |

运行要求：Windows 64 位。服务端本身不依赖 Java / Python；配合训练程序使用时，
仍需要原有的训练程序环境（Python 3.8 venv 等）。若提示缺少 `VCRUNTIME140.dll`，
安装 Microsoft Visual C++ 2015–2022 x64 运行库即可。

> 文档里的 `<RS>` 是**外部逆向事实源**的逻辑根目录（开发机上本仓库外的一个本地目录），
> 它不在本仓库、也不随本包分发；复核「原版源码事实」类引用需另行获取该事实源，映射与锚点见
> `docs/wiki/reverse-map.md` 与 `docs/PROJECT_REFERENCE.md` §7。行为层验收不依赖它即可复验。

---

## 二、怎么用（三种方式）

### 方式 1：配合训练程序使用（标准用法，和原版 jar 一致）

**第 1 步**：起服务（任选其一）

```powershell
# A. 前台运行（推荐首次使用：终端里能直接看到日志）
.\liikesim-rs.exe serve --net "<路网.xml>" --dt 0.1 --port 7000

# B. 无窗后台运行（不弹控制台；日志在 scripts\..\runs\server_7000.log）
cscript //nologo scripts\start_sim.vbs "<路网.xml>" 7000
```

看到 `[liikesim-rs] listening on 127.0.0.1:7000` 即启动成功（服务只监听本机回环地址）。
路网文件沿用训练程序 `roadNet\` 下的 XML 路径即可。

**第 2 步**：另开一个终端，按原版的方式运行训练程序（参数不变）

```powershell
python main.py --mode baseline --net "<路网.xml>" --baseline_speed_limit 108 `
  --max_sim_time 3600 --preheat 180 --ctr_period 30 `
  --simulator_dir <你原来的软件目录，里面有 simapp-socket.jar> --output <输出目录>
```

说明：训练程序启动时只**检查** `--simulator_dir` 下 `simapp-socket.jar` 是否存在，并不会去启动它；
真正响应请求的是你刚才启动的 `liikesim-rs.exe`。所以保持原来的目录参数即可，不用删 jar。

**第 3 步**：结束仿真

- 方式 A：在服务终端按 `Ctrl+C`；
- 方式 B：`cscript //nologo scripts\stop_sim.vbs`（或 `taskkill /F /IM liikesim-rs.exe`）。

> 服务是单客户端串行的：同一时刻只服务一个连接。确认 7000 端口没有旧进程占用
> （`netstat -ano | findstr :7000` 无 `LISTENING`）。

### 方式 2：只做自检（不接训练程序）

```powershell
# 解析诊断：打印路网的路段/连接器/入口/采集点数量
.\liikesim-rs.exe diag "<路网.xml>"

# 启服后发一条协议命令探活（另开终端）
$c = New-Object Net.Sockets.TcpClient('127.0.0.1', 7000)
$w = New-Object IO.StreamWriter($c.GetStream()); $r = New-Object IO.StreamReader($c.GetStream())
$w.WriteLine('{"clientRequestFunction":"getSimulationTime","clientRequestParameter":{}}'); $w.Flush()
$r.ReadLine()
$c.Close()
```

### 方式 3：自己写客户端驱动

协议 = TCP 单行 JSON：`{"clientRequestFunction": ..., "clientRequestParameter": {...}}\n`，
一行一条、逐条应答。已实现 68 条命令（车辆 / 信号 / 路段 / 车道 / 检测器 / 障碍物 /
行人 / 非机动车 / 结果族），明细见 `docs/wiki/socket-api.md`。

---

## 三、纯服务形态下怎么用？

| 你想做的事 | 在 socket 服务版里怎么做 |
|---|---|
| 启动 / 停止仿真 | 命令行起停 `liikesim-rs.exe serve`（或 `scripts\*.vbs` 无窗版） |
| 控制仿真（初始化、步进、改信号、调速度…） | 由训练程序（或你的客户端）通过 socket 命令完成，与原版一致 |
| 看仿真结果 | 服务端结果文件默认落盘 `C:\simfiles\`，可用 `--result-dir <目录>` 改为其它目录；训练程序的图表/回合数据仍写它自己的 `--output` 目录 |
| 看仿真运行状态 | 前台终端的启动/连接日志；后台模式看 `runs\server_<端口>.log` |
| 改路网 | 本包暂不含原版 JavaFX 路网/收费站编辑器（GUI 不再作为排除项）；路网 XML 沿用训练程序 `roadNet\` 下的文件 |
| 查路网是否解析正常 | `liikesim-rs.exe diag <路网.xml>` |

---

## 四、CLI 参数（`serve` 子命令）

| 参数 | 默认 | 说明 |
|---|---|---|
| `--net <路网.xml>` | 必填 | 路网文件（训练程序 `roadNet\` 下的 XML） |
| `--dt <秒>` | `0.1` | 仿真步长，须为正的合法值 |
| `--port <端口>` | `7000` | 监听端口（仅 127.0.0.1）；`0` = 由系统分配 |
| `--result-dir <目录>` | `C:\simfiles\` | 结果文件落盘根目录（只影响本进程） |

参数写法：`--参数 值`（空格分隔）。**不支持** `--port=7000` 这种等号写法；值不能以 `--` 开头；
非法值会报错并以退出码 2 退出，不会静默回退到默认值（避免"以为改了其实没改"）。

---

## 五、常见问题

- **启动失败: 读取路网失败** → `--net` 路径不对或文件不是合法路网 XML（请用训练程序 `roadNet\` 下的原始文件）。
- **端口被占用** → 先停旧服务（`scripts\stop_sim.vbs`），或换一个端口，训练程序侧连接参数同步改。
- **训练程序连不上 7000** → 必须先启动 `liikesim-rs.exe serve` 再跑训练程序；确认提示行是 `listening on 127.0.0.1:7000`。
- **缺少 VCRUNTIME140.dll** → 安装 VC++ 2015–2022 x64 运行库。
- **范围说明** → 当前尚未包含原版 JavaFX GUI（含收费站编辑器「应急车道」勾选；GUI 不再作为排除项，后续按需演进）；默认标定只针对
  highM 路网，其它路网需自行验证。验收状态与已知差异见 `docs/PROJECT_REFERENCE.md`。

---

## 六、文档索引

| 文档 | 内容 |
|---|---|
| `docs/README.md` | 项目定位、性能、快速开始 |
| `docs/PROJECT_REFERENCE.md` | 验收标准与状态、标定取舍、已知差异 |
| `docs/CODE_WIKI.md` | 模块、接口、环境变量开关、工具、数据格式 |
| `docs/wiki/socket-api.md` | 68 条 socket 命令明细 |
| `docs/wiki/reverse-map.md` | 逆向结论 ↔ 实现对应表；`<RS>` 逻辑前缀的映射说明 |