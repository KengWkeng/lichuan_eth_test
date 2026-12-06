# lichuan_eth_test（lc402_igh）

基于 **IgH EtherCAT 主站** 的 **CiA 402** 伺服控制实验工程。默认对照设备为雷赛 **LC10E**（见仓库根目录 `ethinfo.txt` 的实验室扫描记录）。界面进程与实时周期进程分离，通过 POSIX 共享内存交换配置、指令与状态；CiA 402 状态机与总线协议解耦。

| 进程 / 库 | 作用 |
| --- | --- |
| `lc402_gui` | Qt6 人机界面：扫描选站、选 PDO、启停周期、下发目标与显示反馈 |
| `lc402_rt` | 实时周期：主站配置与收发、调用状态机；同二进制 `--scan` 做总线扫描 |
| `libcia402`（静态） | 与总线无关的 CiA 402 状态机 |
| `cia402_test` / `pdo_parse_test` | 无总线的单元测试可执行文件 |

## 文档入口

- **项目总文档（现行）**：[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)  
  进程划分、共享内存协议、状态机、周期路径、故障安全与源码对照以该文档为准。
- 根目录 `ARCHITECTURE.md` 仅为指向上述文档的短指针。
- 根目录 `ARCHITECTURE.html` 为历史渲染稿，**内容已过时**，请勿当作现行说明。

## 构建与运行（机器相关）

本仓库 `CMakeLists.txt` 要求：

- CMake ≥ 3.21，C11 / C++17
- 系统安装 `libethercat-dev`（查找 `ecrt.h`，常见于 `/usr/include`）
- Qt6 Widgets；若未设置 `CMAKE_PREFIX_PATH`，会尝试本机硬编码路径  
  `/home/liumj/Qt/6.12.0/gcc_64` 或 `/home/linuxcnc/Qt/6.12.0/gcc_64`

示意：

```bash
cmake -S . -B build
cmake --build build
# 需要主站设备节点与合适权限；周期进程在配置成功后尝试 SCHED_FIFO 80
./build/lc402_gui
```

仓库内**没有**完整部署脚本、CI 或 ESI XML。现场能否达到目标周期取决于内核、网卡与 IgH 版本，本文档不给出未实测的抖动或超时指标。

## 许可与范围

本仓库是实验/对照工程。架构说明只描述当前源码行为；统一测控平台的分库拆分讨论见总文档末尾「对统一架构的提示」，**不是**本仓库已实现的代码结构。
