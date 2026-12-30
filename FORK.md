# MCP_FreeCAD_MechDog — 薄壳 Fork 说明

本仓库是 **MechDog 体系**的开源第 4 星角仓库（**MIT 许可证，Clean-Room**），与 `CrossCAD-IR` 以及商业三端 `MCP_Solidworks_Mechdog` / `MCP_CREO_MechDog` / `MCP_CATIA_MechDog` 组成 **4 端星形跨核互通矩阵**（Parasolid / Granite / CGM / OpenCASCADE）。

## 上游底座

- **上游仓库**：[`neka-nat/freecad-mcp`](https://github.com/neka-nat/freecad-mcp)（MIT 许可证，保留原始 `LICENSE` 版权声明）
- **Fork 基线**：commit `771b7f10184c67bca6d1b1fad293408f0260dec7`（`v0.1.35`，2026-12-24）

## 边界划分

### 保留自上游（不重写底层桥接）
- `addon/FreeCADMCP/`：GUI Workbench、XML-RPC 服务、`gui_dispatch.py` Qt 主线程安全调度、`script_transaction.py` 原子事务回滚、`screencopy.py` 9 视角截图与空间评论锚点
- `src/freecad_mcp/freecad_client.py`：RPC 客户端与重试/超时/并发管理
- `src/freecad_mcp/headless.py`：独立 `FreeCADCmd` 无头沙箱子进程执行器（隔离 OCCT `SIGSEGV`）
- `src/freecad_mcp/http_transport.py`、`operations/`、上游 `tests/` 与跨平台 CI 框架

### MechDog 自研新增
- `freecad_server_info` MCP 元数据工具（声明 `profiles_supported`、`package_version`、`conformance_level` 与 `OpenCASCADE` 内核信息）
- `src/freecad_mcp/crosscad/`：`CrossCAD-IR` `L0–L4` 双向闭环模块
  - `adapter.py`：离线 `L1/L2` 黑盒校验与 FreeCAD 降级计划器（严禁导入 `FreeCAD`/`Part`，必报 `native_called: false`）
  - 后续里程碑：`compiler.py`（L3 原生 `.FCStd` 编译）、`exporter.py`（L3 逆向导出）、`baseline.py`（`final_reload` SI 基准提取）、`l4_edit.py`（L4 参数发现与守卫改参）
- 后续里程碑 `src/freecad_mcp/tools/`：结构化原生参数化建模工具（`PartDesign::Body` / `Sketcher` / `Assembly` + 数值自验）

## 合规声明

- 全仓严格保持 **MIT Clean-Room**，**严禁**迁入 `MCP_Solidworks_Mechdog` 中的任何 AGPL-3.0 源码。
- 保留上游 `LICENSE` 文件与版权声明：`Copyright (c) 2025 Shirokuma (k tanaka)`。
