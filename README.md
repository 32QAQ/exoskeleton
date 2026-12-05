# exoskeleton · 180 mm 双臂外骨骼

180 mm 外骨骼的代码与模型资料：包含人体联动网页、RDK X5 / SocketCAN 上位机、单臂与双臂 URDF、打印 STL、STEP 导轨，以及可独立打开的 SolidWorks 原生总装和零件。

本次整理日期：2026-12-06。最新实现支持两种展示：**实机编码器驱动人体与外骨骼模型**，以及**离线调整人体肩、肘、腕并观察外骨骼跟随**。

![180 mm 原生佩戴总装](cad/native_180mm/180mm_原生装配预览.png)

## 目录

| 目录 | 内容 |
| --- | --- |
| `viewer/` | Three.js 人体与外骨骼联动、只读实机数据代理、URDF、网格、人体骨架与离线测试 |
| `controller/` | RDK 电机工作台、S2 协议、SocketCAN、Python 控制层、C++ 减阻循环、部署模板与测试 |
| `cad/native_180mm/` | 1 个主总装、3 个电机子装配、46 个零件；附引用与尺寸检查记录 |
| `cad/print_180mm/` | 4 个打印 STL、180 mm 精确 STEP、打印说明与网格检查记录 |
| `docs/` | 打包清单、来源快照和本次验证结果 |
| `tools/model_build_history/` | 原工作区的模型生成脚本，供追溯建模方法 |

运行所需网页、Three.js 与模型已随仓库保存，不依赖 CDN，也无需 npm 安装。

## 先打开人体联动演示

需要 Python 3.10 或更新版本，以及支持 WebGL 的现代浏览器。在仓库根目录执行：

```bash
python viewer/serve.py
```

打开 <http://127.0.0.1:9076/>。如该端口已被占用，可运行 `python viewer/serve.py --port 9077`，然后打开相应地址。

无硬件时，点击 **离线预览 → 人体驱动**，调整肩外展、肩前抬、肘弯曲、腕屈伸，或点击“抬臂示意”“屈肘示意”。切到“电机驱动”可以反向查看人体示意姿态。双臂模式中，两侧角度独立；鼠标拖动旋转视角，滚轮缩放。

不要直接双击 `index.html`：浏览器读取模型需要本地 HTTP 服务。

## 接入真实外骨骼

数据链路为：**电机编码器 → RDK SocketCAN 工作台 → SSH 本地转发 → viewer → 人体与外骨骼模型**。

1. 在 RDK 上配置并启动 `controller/` 工作台。运行依赖 Python 3.10+ 标准库，实机需要 Linux SocketCAN；详见 [RDK 部署说明](controller/README_RDK.md)。`deploy/rdk.env` 默认 `HT_RDK_ALLOW_CONTROL=0`，允许先完成读取验证。
2. 在电脑建立到实际 RDK 地址的 SSH 转发。下例的 `RDK_HOST` 需替换为板卡地址：

   ```bash
   ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:18767:127.0.0.1:18765 sunrise@RDK_HOST
   ```

3. 打开 <http://127.0.0.1:18767/>，连接并扫描电机。
4. 启动 `viewer/serve.py`，在预览页选择 **实机跟随**。代理自动识别本机 18765 / 18767 上的真实 RDK 工作台，并读取工作台保存的方向、倍率及参考位。

| 关节 | 左臂电机 ID | 右臂电机 ID |
| --- | --- | --- |
| 肩轴 1 | 1 | 6 |
| 肩轴 2 | 2 | 7 |
| 肘 | 3 | 8 |
| 腕 | 4 | 9 |

实际映射以工作台配置为准；5 和 10 不参与上述模型。仓库中的 `controller/config/visualization.json` 是未写入现场零位的配置模板，现场参考位保存在 RDK。换设备时需要重新核对方向、外部传动倍率及零位，不能直接套用其他设备的参考。

**9076 人体预览是只读入口**：只代理 `/api/state` 和 `/api/visualization`，拒绝 POST，不启动运动、减阻或设零。工作台自身的 `/robot/` 页面包含固定减阻及电机零位写入等实机操作，两者用途不同，详见 [三维实机联动说明](controller/URDF三维联动说明.md)。

实机预览约每 100 ms 请求一次；这不是电机控制环频率。无效、过期或异常反馈会保持最近姿态并提示，恢复后继续跟随。滑台没有位置传感器，实机显示固定在 0 mm；离线“自动跟随”仅为几何估计。

### RDK 控制代码

工作台包含速度、位置、力矩、力位、固定摩擦补偿与停止/心跳机制。高频减阻在 RDK 的 C++ 进程内运行；构建命令在 `controller/` 下执行：

```bash
g++ -std=c++17 -O2 -Wall -Wextra -Werror -pthread native/drag_rt.cpp -o native/drag_rt
native/drag_rt --self-test
```

`controller/deploy/` 的 systemd 模板使用 `/home/sunrise/HighTorqueConsole_RDK`；部署时将 `controller/` 的内容放到该目录，或同步调整服务路径。现有设备升级应保留其配置与校准文件。详细操作和功能边界见 [RDK README](controller/README_RDK.md)、[关节准备与游戏接入](controller/左臂关节准备与游戏接入.md)。

## 打开 CAD、打印与 URDF

**SolidWorks：**完整克隆或解压后，用 SolidWorks 2026 打开：

```text
cad/native_180mm/SolidWorks_180mm/180mm_外骨骼佩戴总装.SLDASM
```

同目录的 50 个原生文件必须一起保留。原生总装是单左臂静态佩戴布局，使用固定组件定位，尚未建立完整运动配合；部分零件以独立实体保存，并非全部包含可编辑的参数化特征树。双臂和人体关节联动在网页与 URDF 中展示。部分装配树实例沿用旧名称，实际导轨文件为 `180_01_电机导轨180mm_独立实体.SLDPRT`，实体总长经检查为 180 mm。

**打印：**使用 `cad/print_180mm/` 下编号 01–04 的 STL，单位为毫米。导轨总长 180 mm、设计滑移行程 96 mm。请同时阅读 [打印说明](cad/print_180mm/打印说明.md)。`viewer/meshes_m/` 是以米为单位的显示网格，不能直接作为毫米打印文件。

**URDF：**`viewer/single_arm_180.urdf`、`viewer/dual_arm_180.urdf` 是可动关节版本，`*_fixed.urdf` 是固定版本。复制时同时保留 `meshes_m/`。`viewer/urdf/` 是 ROS 包路径版本，ROS 包文件、launch 和 RViz 配置也在 `viewer/` 中。

模型约定：X 向前、Y 向左、Z 向上，网格单位为米；每臂 4 个旋转关节、1 个被动滑台关节。URDF 为可视化和运动学检查而制作，未提供经测量的质量、惯量与实物关节限位。人体参考约 175 cm，肩半宽 240 mm，大臂 330 mm，小臂 280 mm。肘部原 URDF 佩戴零位约弯曲 69.277°，与垂臂零位不同。

人体蒙皮与角度映射用于示意，并非人体闭环约束或动力学仿真；大幅运动可能产生模型间隙、穿插。右臂来自镜像几何，不能仅凭可视化作为独立制造校核。

## 验证

Node.js 用于运行现有网页逻辑测试，Python / pytest 用于上位机离线测试。以下命令不需要连接实机：

```bash
node viewer/evidence/test_live_pose.mjs
node viewer/evidence/validate_human_follow.mjs
node --test controller/tests/arm_scope.test.mjs controller/tests/live_pose.test.mjs controller/tests/live_drag.test.mjs controller/tests/pose_calibration_ui.test.mjs controller/tests/free_drag_ui.test.cjs
python -m pip install "pytest>=7,<10"
python -m pytest controller/tests -q
python tools/verify_package.py
```

Linux 虚拟 CAN 集成测试需要独立的 vcan 环境，默认跳过。离线测试通过不代表实物承载、穿戴或力反馈效果已经验证。本次打包结果见 [发布检查记录](docs/packaging-validation.md)。

`tools/model_build_history/` 保存的是原工作区脚本，其中包含历史目录和外部依赖。它们用于追溯建模过程，不能直接在本仓库重建全部 CAD；本仓库已提供最终模型实体。详见该目录的 README。

## 资料与许可

沿用原仓库的 [MIT License](LICENSE)。Three.js 采用 MIT，人体原始模型来自 Quaternius / UMRAM-Bilkent，采用 CC0；第三方来源与随包许可见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。

本次提交保留代码、模型和必要的检查资料，排除运行日志、缓存、环境目录、实时采样包和登录凭据。历史说明中出现的局域网地址与目录描述原验证环境，部署到其他电脑时应按实际环境调整。
