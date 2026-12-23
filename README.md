# 激光仿形自动喷涂系统

基于 PySide6 的控制中心，负责激光采集、点云处理、运动规划、PLC 通讯与点云保存。根目录唯一 Python 启动文件为 `main.py`。

三种策略的共用底座操作、联锁和停启流程见[底座控制](README_DEVELOPER.md#33-底座控制)。底座直接读取现有生产队列，不额外采样。

## SDK v0.2.4（2026-12-03）

- 完整工件模式增加整云柜体分区。将 `ProcessConfig.toml` 的 `find_boundary_type` 设为 `3` 后，由 `DataProcessingProcess` 直接调用整云算法。默认仍为 `2`。
- 整云模式按 X/Y/Z 尺寸判断柜体，识别外框、内框和挂具。绘制共用 `BlockData`，挂具可携带独立的 X 边界。
- 激光状态和各激光遮挡点数通过独立状态队列发送给 PLC 进程，状态更新不占用点云处理队列。
- 点云文件名使用 `combined_YYYYMMDD_HHMMSS.txt` 等方向前缀和秒级时间戳。同秒出现重名时，该工件的所有方向改用唯一的保存任务 ID 为后缀。
- `SDK_API_VERSION` 仍为 `1`。升级时成对替换 SDK 二进制、类型声明和开放控制代码，保留现场 PLC 报文和配置。

## SDK v0.2.3（2026-12-02）

- 控制中心迁移到 PySide6，沿用现有布局、主题、设备操作和 OpenGL 点云视图。
- 依据 `requirements.txt` 更新运行环境。SDK Python 接口版本仍为 `1`。

## SDK v0.2.2（2026-11-30）

- 逐帧队列在入队、滑出、TXT 回填和清空时更新非空帧计数。粉房清理判断和工件状态共用查询结果，避免每轮遍历队列中的坐标。
- TCP 首次连接和重连后先发完整帧，随后读 PLC 反馈。每轮只发送一帧，PLC 程序需在收到完整帧后返回反馈。

## 当前版本与采集更新

本仓库源码中的 `acquisition_sdk.__version__` 为 `0.2.4`，`SDK_API_VERSION` 为 `1`。各项目使用自己的 PLC 报文，本仓库使用下文的 510 字节协议。

- v0.2.1 增加 `[queue_limits]` 队列容量配置，修复 TXT 回放的首帧、重连、空帧合并及位置对齐，并防止实时逐帧采集留存旧 FIFO 的点云。
- 保留完整 PLC 轴状态日志及现有轮转。可用 `tools/monitor_runtime.py` 离线查看使用方法，并在现场采集运行进程的内存报告。设备长跑仍待现场验证。

- 按 `SystemConfig.toml` 的方向分组采集。逐帧模式下，底座控制检查所有启用方向的帧队列。启动和清空后队列预填全零帧，调整前请核实现场无工件。
- 底部激光每轮采集一次。同一原点按 `combined_*` 滤波并输出 `down`，独立原点在同一个底部坐标系下使用 `left_down_*`、`right_down_*` 两组窗口输出左右底。
- 实时逐帧按方向分别建帧和入队。左右底共用覆盖两组滤波窗口的 X 轴分层范围，建帧、清空与补帧的层数一致。TXT 回放兼容左右底文件和旧 `down_` 文件。
- 采集进程按激光 ID 汇总近距离点数。PLC 通信进程以 `radius_num` 判断遮挡，设备故障和断连优先，并通过 `LidarList` 发出各台点数。

面向项目开发人员、不依赖内部docs/tools/tests的交付指南见 [README_DEVELOPER.md](README_DEVELOPER.md)。使用 `python tools/package_sdk.py --developer --minimal-stub` 生成含该指南及上层所用接口精简声明的开发交付包；包内指南文件名为README.md。

## 内部一键交付

双击根目录 `release_sdk.cmd`，或执行 `py -3.11 tools/release_sdk.py`。默认重新编译SDK，按精简规则打包，并自动解压核对哈希、二进制导入、公开报文、Windows子进程和部署自检。需要本机已安装Python3.11 x64、项目依赖、Nuitka及Visual Studio x64 C++工具链；不自动安装或升级环境。

输出在 `output/releases/时间戳/`，只把其中的ZIP交给开发人员，不交付整个时间戳目录。每次生成独立目录，不覆盖历史发布；验收失败不会标记成功。验收为离线自检，不连接雷达/PLC，不代替现场验收。

文件哈希清单以ZIP同名的`.manifest.json`保存在内部输出目录，校验时使用，不放入交付ZIP，开发人员无需该文件。


若仅更新开放代码/配置/README，且确定私有代码与版本都未变化，可显式执行 `py -3.11 tools/release_sdk.py --reuse-binary`，复用output/sdk-full中的原二进制。私有代码或SDK版本改变时必须使用默认重编路径，禁止复用旧二进制。

当前22个允许交付接口及类方法集合固定在 `tools/sdk_public_api.json`；上层新增白名单外的SDK导入会使打包失败，不会自动扩大声明。类方法仅按已批准集合声明，新增方法调用需要维护方同步审查契约。类型依赖保留为下划线辅助声明，数据字段和构造函数按类型需要保留。该约束针对交付声明，不删除pyd运行时原有导出。内部完整声明生成仅供维护验证，打包命令默认固定使用开发指南及精简声明。

## 快速开始

在项目根目录执行，使用安装了项目依赖的 Python 3.11：

```powershell
python -m pip install -r requirements.txt
python main.py
```

常用命令：

| 用途 | 命令 |
| --- | --- |
| 正常启动 | `python main.py` |
| 空场界面预览，不启动硬件进程 | `python -m model.runtime.qt_preview` |
| 只读部署自检，不启动界面和硬件进程 | `python main.py --check-deployment` |
| 编译私有SDK为扩展（仅内部维护） | `python tools/build_sdk.py` |
| 全量自动测试 | `python -m unittest discover -s tests -v` |
| 点云保存专项测试 | `python tests/run_saving_tests.py` |
| 代码规范检查，需安装 flake8 | `python -m flake8 --config=.flake8` |

源码启动会先定位项目根目录，再加载 `model/tomls`。冻结应用使用可执行文件所在目录。文件位置和工作目录的处理位于 `model/runtime/app_bootstrap.py`。

### 用 PowerShell 启动和查看实时日志

从 Windows 开始菜单打开独立的 PowerShell 窗口，进入项目根目录并启动软件。将示例路径替换为实际项目路径，使用已安装项目依赖的 Python 3.11。

```powershell
Set-Location 'D:\Code\Lab_Auto_NewNO2'
python .\main.py
```

软件启动并开始写日志后，再打开一个独立的 PowerShell 窗口。以下命令选取最近修改的 `.log` 文件，先显示末尾 50 行，再跟踪新增内容。

```powershell
Set-Location 'D:\Code\Lab_Auto_NewNO2'
$log = Get-ChildItem -LiteralPath '.\data\logs' -Filter '*.log' -File |
    Sort-Object LastWriteTime -Descending |
    Select-Object -First 1
if ($log) {
    Write-Host "正在查看 $($log.Name)"
    Get-Content -LiteralPath $log.FullName -Encoding UTF8 -Tail 50 -Wait
} else {
    Write-Host '尚未找到日志文件，请等软件开始写入后重试。'
}
```

在**查看日志的窗口**按 `Ctrl+C` 只会停止查看。软件重启或日志轮转后，重新执行查看命令以选取新的日志文件。

VS Code 可以打开已停止写入的历史日志。实时日志请用上面的 PowerShell 命令查看。即使用独立 PowerShell 启动软件，VS Code 1.148.0 打开持续写入的日志仍可能因窗口渲染进程内存不足（OOM）而退出，切换为纯文本也曾复现。

## 开发运行方式与采集策略

两者是不同的设置：`CONTROL_TYPE` 决定数据来源和调试方式，`strategy_name` 决定采数、处理及运动规划策略。

在 `main.py` 顶部设置开发运行方式，下面的路径仅为示例：

```python
CONTROL_TYPE = 2  # 1=TXT显示并联调PLC，2=实时采数与运动，3=只导入TXT画图
DATA_PATH = r"D:\draw_points\sample"
DATA_NAME = None
```

| CONTROL_TYPE | 行为 |
| --- | --- |
| 1 | 从 TXT 回放数据，显示点云并联调 PLC；目前支持策略 1、2 |
| 2 | 实时采集和运动；正常交付使用此方式 |
| 3 | 只导入 TXT 查看点云，设备配置只读，不启用 PLC、激光和保存进程 |

三种方式均等待人工点击界面启动按钮；方式 3 需点击“导入 TXT 点云”，启动软件不会自动导入。

方式 1、3 使用 `DATA_PATH` 和 `DATA_NAME`。方式 1 的目录回放中，`DATA_NAME=None` 时按自然文件名顺序处理数据集；指定名称时只处理对应数据集。同一原点回放用 `combined_` 点云给各方向建帧，独立原点回放读取 `left_`、`right_`、`left_upper_`、`right_upper_`、`left_down_` 和 `right_down_`。独立原点缺少某一路底部文件时，可用旧 `down_` 文件按该路窗口滤出数据。

方式 3 传入目录时，点击“导入 TXT 点云”后按数据集名称自然顺序绘图。可填写 `DATA_NAME` 只播放指定组。同一原点每 10 秒切换一组 `combined_*.txt`。独立原点每组按左、右顺序分开显示，每 5 秒切换一次。播完保留最后一幅。直接传入单个 TXT 时，只显示该文件。

采集策略由 `model/tomls/ModeConfig.toml` 的整数配置选择，修改后重启：

```toml
strategy_name = 1
```

| strategy_name | 内部名称 | 工作方式 | 设备配置文件 |
| --- | --- | --- | --- |
| 1 | `frame_by_frame` | 按 FIFO 逐帧采集、建帧并交给 PLC | `MachineConfig1.toml` |
| 2 | `complete_workpiece` | 采完整件点云，提取框体与挂具等特征，再进入分枪及运动规划 | `MachineConfig2.toml` |
| 3 | `continuous_bidirectional` | 连续往复采集，按整趟点云和工位状态处理 | `MachineConfig3.toml` |

TOML 中填写整数 `1/2/3`，内部模块之间使用策略名称字符串。更详细的开发入口和 TXT 规则见 [开发运行方式](docs/qt-developer-modes.md)。

策略 1 的内外顶/底分别由 `MotionInOutUpPlanning`、`MotionInOutDownPlanning` 规划，上下梁识别仍由独立数据处理功能块完成；两类设备共用 `frame_by_frame/InOutFramePlanningBase` 的等待和往复状态机。详细规则见 [横梁检测](docs/beam-detection.md)、[内外顶规划](docs/inout-up-planning.md)、[内外底规划](docs/inout-down-planning.md)。

## 当前界面

左侧依次为“实时控制、设备控制、设备配置、激光状态、底座控制”。切换页面不暂停点云预览数据处理。PLC 收发和激光采集周期由工作进程管理。

- **实时控制**：点云、启动/停止、任务摘要、设备联锁和最近 print 事件。链条运动速度来自 PLC 的 `ChainSpeed`，按 `mm/s × 0.06` 转成 `m/min`。仅完整工件策略显示“外框、内框、挂具”图层选项。
- **设备控制** 启动和 PLC 重连后默认为点动。先切换到“自动模式”，再打开“设备总使能”。需要自动喷涂时，按左右两列的单机开关选择参与自动规划的设备。关闭单台设备后关枪并回位。所有设备关闭且安全回位后才可关闭总使能，再切回点动。
- **清理模式** 在总使能开启、工件队列确认无数据且链条停稳后可开启。八台设备的 24 根 X 轴伸到各自最大限位，Y、R、Z 轴保持实测位置，喷枪关闭。关闭清理模式后，每根 X 轴与各自安全位的距离都不超过 `spray_pos_tolerance` 且反馈速度均为零时，界面显示“全部 X 轴收回完成，清理模式已关闭”。若中途出现工件数据或链条运动，系统中止清理并保持当前位置，排查后需手动关闭清理模式。
- **底座控制** 默认只读，显示当前位置、剩余行程和最近成功下发的 Z 轴速度。打开总使能后，在“设备控制”开启“设备底座调整”。全部 X 轴收回并停稳后，核对左右目标和联锁提示，再确认调整。调整完成后须安全停止并重新启动自动喷涂，才能再次操作链条和设备。
- **清理与底座调整互斥** 两者均暂停自动规划，关闭所有单机开关，退出后不恢复原有单机选择。两种模式下，上位机锁定链条控制权并强制停链，禁止运行、改速、换向或放弃控制权。清理退出时，锁定持续到全部 X 轴收回并停稳。正常退出后恢复进入前的手动链条控制权状态。
- **设备配置** 支持设备使能后编辑，切换设备保留各自未保存的输入。保存时按设置验证密码。逐帧模式在控制进程收到更新后的下一帧生效，完整工件模式从新入队工件开始生效。详见[运行中修改设备参数](README_DEVELOPER.md#34-运行中修改设备参数)。

点云默认从负 X 方向观察，Z 水平、Y 竖直，网格位于 X–Z 平面；点云按 X 值使用冷色渐变。完整工件的外框为绿色、内框为红色、挂具为亮黄色。界面采用 125% 的字体与控件尺寸设置，三维点大小和相机缩放不因该设置改变。

## 目录结构与职责

```text
main.py                              # 正式入口、开发方式设置、单实例保护
control/                             # 开放的控制代码
├─ ControlCenter.py                   # 启停、控制命令、运行状态
├─ PipelineRuntime.py                 # 创建与管理进程、队列、共享内存
├─ PlcCommunicationProcess.py         # PLC 收发、调用运动规划
├─ DataProcessWorker.py               # TXT 回放与 PLC 联调
└─ DataProcessingProcess.py           # 完整工件处理进程，调用私有算法
model/
├─ runtime/                          # 运行与启动辅助
│  ├─ ProcessHealthMonitor.py
│  ├─ ShutdownCoordinator.py
│  ├─ app_bootstrap.py
│  ├─ qt_main.py
│  ├─ qt_preview.py
│  └─ deployment_check.py
├─ telemetry/                        # 公共状态与队列收集，不依赖 Qt
│  ├─ UiState.py
│  └─ RuntimeStateCollector.py
├─ MovingFrameData.py                # 开放的项目 PLC 报文及协议常量
├─ motionplan/                       # 开放的运动规划与轴映射
│  └─ complete_workpiece/gun_distributors/  # 开放的分枪入口和项目规则
├─ tomls/                            # 开放配置
└─ utils/                            # 配置及公共工具
   ├─ ConfigurationService.py
   └─ MachineConfiguration.py
view/                             # Qt 界面、授权和 OpenGL 点云视图
├─ QtUiBridge.py                     # 一秒一次的 Qt 状态桥接
├─ MachineConfigSchema.py            # 参数名称及显示顺序
├─ main_window.py
└─ pages.py
```

旧 `model/plot` 已删除，当前绘图使用 `view/point_cloud_view.py`。旧根目录的 `qt_main.py`、`qt_preview.py`、`app_bootstrap.py`、`deployment_check.py` 已迁入 `model/runtime`，不再保留同名根目录兼容文件。

底层22个实现位于开发源码 `acquisition_sdk/_internal`，上层统一从 `acquisition_sdk` 导入。构建后以单个 `.pyd` 替代SDK源码包；原五个私有目录不再需要。配置仍在 `model/tomls`，其余公开工具仍在 `model/utils`。

调用关系为：Qt 界面 → `ControlCenter` → `PipelineRuntime` → 工作进程；工作进程通过状态队列和公共状态结构向界面反馈。参数显示规则放在 `view`，参数读写和范围校验放在 `model/utils`。详见 [模块目录说明](docs/module-layout.md)。

## 进程与通信

下表列出常用自动运行路径。数量不含 Qt 主进程，`CONTROL_TYPE=2` 按 `spray_mode=0` 的自动采集路径统计。

| 运行方式 | 工作进程 | 数量 |
| --- | --- | --- |
| 实时采集，策略 1、3 | 激光采集 + PLC + 点云保存 | 3 |
| 实时采集，策略 2 | 激光采集 + 点云处理 + PLC + 点云保存 | 4 |
| TXT 联调，策略 1 | TXT 回放 + PLC | 2 |
| TXT 联调，策略 2 | TXT 回放 + 点云处理 + PLC | 3 |
| 只看 TXT 点云 | TXT 导入 | 1 |

`PipelineRuntime` 负责创建资源和工作进程。主入口使用 Windows `spawn` 并调用 `freeze_support()`；不要在模块导入时直接启动子进程。

| 通道 | 用途 |
| --- | --- |
| `control_queue` | 界面控制、设备开关和配置更新发送给 PLC 进程 |
| `pulse_queue` | PLC 脉冲、FIFO 和链条运动状态发给采数/回放进程 |
| `raw_data_queue` | 逐帧结果、完整工件点云或激光反馈，消费者由策略决定 |
| `machine_data_queue` | 策略 2 将处理结果和激光遮挡点数传给 PLC 通信进程 |
| `viz_queue` | 点云和框体预览；容量为 2，界面端合并读取最新预览 |
| `ui_status_queue` | 设备通讯状态、链速、软件使能位与任务摘要 |
| `log_queue` | 子进程 print/stderr 收集；最近事件仅显示 print |
| 共享点云池 + 保存任务/ACK 队列 | 大点云保存、块描述传递及完成回收 |

**当前完整工件采数 → 数据处理仍使用普通队列传数组。** 保存链路的共享内存尚未复用于处理链路；不要把“保存使用共享内存”理解为所有点云传输都已零拷贝。

## 点云保存

保存进程独立于采数与 PLC，父进程创建共享内存池，采数进程写点云块，通过任务队列提交块描述。保存成功后返回 ACK，再回收对应块。

| ReadDataConfig.toml 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `point_cloud_save_block_mb` | 16 | 每块内存大小，MiB |
| `point_cloud_save_block_count` | 32 | 块数量，总池约 512 MiB |
| `point_cloud_save_format` | `txt` | 支持 `txt` / `npy` |
| `point_cloud_preview_voxel_mm` | 10 | 预览体素尺寸，0 不降采样 |
| `point_cloud_acquisition_stop_timeout_s` | 15 | 整数秒，等待采数封存退出 |
| `point_cloud_save_shutdown_timeout_s` | 120 | 整数秒，等待保存排空 |

池内使用 float64 XYZ，每点 24 字节；方向点云与 combined 分别占空间。缓冲耗尽会报错，不覆盖仍待保存的数据。

策略 1、2 的保存点云执行相对 Z 回绕修正并归零；策略 3 保留绝对 Z，按 Z/Y/X 排序。先写 `.part`，成功后改名，并生成 `.complete.json` 工件清单。清单中的 `incomplete` 表示未完整采集。关闭时先结束采数，再排空保存任务并清理共享资源。

预览降采样不降低保存点数。完整工件 `draw_type=2` 时由处理进程提供框体预览，保存进程不覆盖它。右原点转换用于预览对齐，源 TXT 不被修改。

## 配置文件

配置均位于 `model/tomls`，修改采集策略、设备布局等配置后重启软件。

| 文件 | 作用 |
| --- | --- |
| `ModeConfig.toml` | `strategy_name`、运行工艺模式及密码配置 |
| `SystemConfig.toml` | 左侧、右侧、左上、右上和底部激光分组 |
| `LidarConfig.toml` | 激光地址、安装方向、扫描角及坐标偏移 |
| `PlcConfig.toml` | PLC 网络与连接参数 |
| `ReadDataConfig.toml` | 点云过滤、原点、脉冲换算、FIFO、超时和保存参数 |
| `ProcessConfig.toml` | 特征提取、挂具识别及分区参数 |
| `MachineConfig1.toml` | 策略 1 的设备参数 |
| `MachineConfig2.toml` | 策略 2 的设备参数及适用设备的平板参数 |
| `MachineConfig3.toml` | 策略 3 的设备参数 |
| `SprayConfig.toml` | 运动容差和喷涂参数范围 |

配置集中在 `model/tomls/`。三个策略共用采集、处理和喷涂配置，设备参数由 `ModeConfig.toml` 选择对应的 `MachineConfig1/2/3.toml`。

`translate_data_origin=1` 使用同一原点。实时逐帧各方向在统一坐标系下按 `combined_*` 滤波，仍分别建帧。`translate_data_origin=2` 使用独立原点。底部激光由 `down_lidar_ids` 指定，只配置一个物理 ID，两路输出共用底部坐标系。左右窗口重叠时，同一点可进入两路。

`radius_threshold` 定义近距离点的半径上限，只统计 `0 < radius < radius_threshold` 的点。任一台激光的点数严格大于 `radius_num` 时判为遮挡。`down_scan_points_threshold` 用于判断底部扫描是否有效。

`pulse_to_mm` 表示每毫米脉冲数。链条实际速度来自报文 `ChainSpeed`，`lidar_scan_speed` 控制扫描和回零速度。

策略 1 的 SN 0～3 对应左侧内翻转轴、侧面云雀、顶底云雀、伺服二维，SN 4～7 按相同顺序对应右侧四台设备。显示哪些参数由 `view/MachineConfigSchema.py` 决定，保存沿用配置合并和参数范围校验，不删除未显示的配置项。

## PLC 报文字段

报文源码为 [MovingFrameData.py](model/MovingFrameData.py)。发送和接收均为 **510 字节**载荷，采用大端序。帧头和帧尾分别为四字节 `02` 和四字节 `03`。表中偏移从载荷第 0 字节开始。

发送字段顺序：

| 字段 | 类型 | 字节偏移 | 用途 |
| --- | --- | --- | --- |
| `Operate` | Int32 | 0 | bit0 总使能，bit1～8 为设备运动使能，bit14 为上位机选择的模式（0 点动，1 自动），bit15 为各轴清理模式 |
| `ChainControl` | Int16 | 4 | bit0 链条控制权，bit1 链条运行，bit2 链条正转 |
| `ChainSpeed` | Int16 | 6 | 链条速度 |
| `HeartBeat` | Int16 | 8 | 心跳 |
| `Status` | Int16 | 10 | bit0 表示粉房有工件数据 |
| `LidarList` | 9 × Int16 | 12 | 每台激光的 `OcclPointCount` |
| `AxisList` | 80 × AxisData | 30 | 每轴依次为 `Pos`、`Speed`、`Status`，各为 Int16 |

清理伸出时发送 `Operate = 0xC001`。退出清理、收回 X 轴时清除 bit15，发送 `0x4001`。底座调整也使用 `0x4001`。这些动作均保留自动模式和总使能，bit1～8 全部为 0。链条锁定期间，`ChainControl` 的 bit0 为 1、bit1 为 0，`ChainSpeed` 为 0。

接收字段依次为 `ChainPulse(Int32, 0)`、`ChainSpeed(Int16, 4)`、`HeartBeat(Int16, 6)`、`Status(Int16, 8)`、`Operate(Int16, 10)`、`LidarList(12)` 和 `AxisList(30)`。括号中的数字为字节偏移。实时控制页根据接收 `Status` 的 bit0 显示伺服正常或异常。接收 `Operate` 为保留字段。

发送端 `LidarList` 的第 1～9 槽对应激光 ID 1～9，未配置的槽为 0。采样失败时保留该槽最近一次有效点数，并在 PC 侧另行处理故障。写入有符号 Int16 字段时，上限为 32767。

## 私有模块构建与团队交付

构建入口为 [tools/build_sdk.py](tools/build_sdk.py)，生成固定名称的 `acquisition_sdk` 扩展。旧逐文件Cython构建入口已替换。

在项目根目录执行：

```powershell
python -m tools.build_sdk --inventory
python -m tools.build_sdk --developer-env
```

构建脚本调用本机Nuitka并核对精确清单，包含以下私有实现及SDK包初始化：

```text
acquisition_sdk/_internal/lidar        # 4
acquisition_sdk/_internal/plc          # 2
acquisition_sdk/_internal/dataprocess  # 7
acquisition_sdk/_internal/formats      # 4，包含 FrameQueueManager
acquisition_sdk/_internal/pointcloud   # 5，包含 PointsFileUtil
```

`control`、`view`、`model/motionplan`、`model/MovingFrameData.py`、全部开放分枪、其余公共工具和配置不编译。命令使用现有VS开发环境并禁用编译缓存，不自动下载工具；目标Python与Windows架构必须匹配。它生成SDK扩展，不生成整套软件EXE。

输出默认位于 `output/sdk-full`。开发目录保留SDK源码供维护；发布目录应只保留 `.pyd`、接口声明、开放上层和依赖，不能复制SDK私有源码或构建缓存。报文、分枪和公开工具修改后重启即可使用；私有实现修改后重新构建SDK。完整发布包和类型声明另行验收。

## 检查与已知事项

代码规范见 [AGENTS.md](AGENTS.md) 和 [.flake8](.flake8)。满足行长及其他检查规则的语句保持单行。类型检查使用项目实际 Python 环境。

核对清理和底座指令时，按 [MachineAxisMap.py](model/motionplan/motionutil/MachineAxisMap.py) 检查全部 80 个轴槽。`AxisList` 左侧内翻转轴占 0～4，侧面云雀占 5～29，顶底云雀占 30～36，伺服二维按 Y、X、R 占 37～39。右侧对应下标均加 40，伺服二维占 77～79。

旧项目的 xn_rotate、z_2d_lift 及激光运动轴映射已移除；本项目没有分配 PLC 激光运动轴，第三策略扫描轴流程需另行适配，不能沿用旧项目的 18–21 轴。旧部署测试仍依赖已不存在的配置字段；自动测试、部署自检都不能替代设备联调和 EXE 验收。

更多说明：[模块目录](docs/module-layout.md)、[开发运行方式](docs/qt-developer-modes.md)、[部署检查与验收](docs/qt-deployment.md)。
