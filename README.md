# MCP_FreeCAD_MechDog

> **MechDog 体系开源第 4 星角仓库（MIT Clean-Room）** — 基于 [`neka-nat/freecad-mcp`](https://github.com/neka-nat/freecad-mcp) 薄壳 Fork，补齐 [`CrossCAD-IR`](https://github.com/wudahua/CrossCAD-IR)（`L0–L4`）双向闭环与结构化参数化建模能力，与商业三端 `MCP_Solidworks_Mechdog` / `MCP_CREO_MechDog` / `MCP_CATIA_MechDog` 组成 **Parasolid / Granite / CGM / OpenCASCADE** 四核互通矩阵。
>
> 详见 [FORK.md](FORK.md)（上游基线与合规边界）与 [AGENTS.md](AGENTS.md)（`CrossCAD-IR §7.2` 异步协同协议）。

### CrossCAD-IR `L0–L4` 与结构化参数化建模（`v0.6.8` · 锁 `crosscad-ir v1.4.6`）

- **离线 `L1/L2` 黑盒适配器**（`58/58` 冻结样件，严禁导入 FreeCAD，必报 `native_called: false`，已在 `CrossCAD-IR` PR #100 置 `✅`）：
  ```bash
  python -m freecad_mcp.crosscad.adapter --level L1 --in ir.json --out result.json
  python -m freecad_mcp.crosscad.adapter --level L2 --in ir.json --out result.json
  ```
- **CrossCAD-IR 双向闭环 MCP 工具**（`26/26` 交接包 `L3 final_reload` 已在 PR #101 置 `✅`；`L4` Pilot #0–#3 `23/23` 已在 PR #104 合入，MVP-10 `9/10 + 1 GAP` 已提交 PR #105 冲刺 `L4 ✅ CERTIFIED`）：
  `freecad_server_info`、`freecad_execute_ir`（支持 JSON 字符串 / `dict` / 文件路径）、`freecad_inspect_editable_parameters`、`freecad_l4_edit_parameter`、`freecad_export_ir`、`freecad_verify_package`（离线 `crosscad-package/1` 整包门禁）、`freecad_dof_audit`（零 CAD 6-DOF 装配自由度审计）
  - 已修复同心圆内孔布尔面减、近 `360°` 旋转角吸附，补齐 L3 `helix` / `sweep`（含同心环与自动排序 `Spine`）/ `mirror` / `linear_pattern` / `surface_offset`。
- **结构化原生 `PartDesign` 参数化建模工具**（带命名约束草图、`kind`/`type` 兼容、`bspline`/`arc`、`body.Tip` 自动推进、临界圆角诊断与可选退避、OCCT 崩溃隔离、`Compound` 加权质心 + `face_type_census`、`transform_13` 装配与 `mates` 持久化）：
  `freecad_create_body`、`freecad_create_sketch`、`freecad_pad`（`length`/`up_to_next`）、`freecad_pocket`（`length`/`through_all`/`up_to_next`）、`freecad_revolve`（含 `cut=True` Groove）、`freecad_hole`、`freecad_fillet_chamfer`（含 `allow_critical_radius_backoff`）、`freecad_sweep_or_shell`（`pipe`/`sweep`/`thickness`）、`freecad_mirror`、`freecad_helix`、`freecad_export_model`、`freecad_measure_body`、`freecad_build_parametric_part`、`freecad_assemble_parts`
- **双版本 Windows CI 矩阵**：`FreeCAD 1.1.4` + `FreeCAD 26.3`（OCCT `8.0.2`）并行门禁。
- **Windows 升级提示**：运行 `uv sync --locked` 升级前，请先退出 MCP 客户端或停止常驻 `freecad-mcp.exe` 子进程（避免 Windows `os error 32` 可执行文件占用；也可改用 `python -m freecad_mcp.server` 启动）；同步 `addon/FreeCADMCP` 至 FreeCAD `Mod/` 目录后需**重启 FreeCAD** 使新插件版本生效。

---

## Upstream Base: FreeCAD MCP

<!-- mcp-name: io.github.neka-nat/freecad-mcp -->

<p align="left">
 <a href="https://www.star-history.com/neka-nat/freecad-mcp">
  <picture>
   <source media="(prefers-color-scheme: dark)" srcset="https://api.star-history.com/badge?repo=neka-nat/freecad-mcp&type=trending&theme=dark" />
   <source media="(prefers-color-scheme: light)" srcset="https://api.star-history.com/badge?repo=neka-nat/freecad-mcp&type=trending" />
   <img alt="GitHub Trending Repository of the Day" src="https://api.star-history.com/badge?repo=neka-nat/freecad-mcp&type=trending" />
  </picture>
 </a>
</p>

[![MseeP.ai Security Assessment Badge](https://mseep.net/pr/neka-nat-freecad-mcp-badge.png)](https://mseep.ai/app/neka-nat-freecad-mcp)

Control FreeCAD from Claude Desktop and other MCP clients. Create and edit models,
run Python scripts, inspect documents, and run FEM analyses.

## Demo

Design a flange:

![Designing a flange in FreeCAD](./assets/freecad_mcp4.gif)

See [more demos and examples](docs/examples.md) for a toy car, modelling from a
2D drawing, and agent integrations.

## Quick start

You need FreeCAD and [uv / uvx](https://docs.astral.sh/uv/guides/tools/).
FreeCAD MCP has two components: an addon running inside FreeCAD and an MCP server
launched by your client.

### 1. Install and start the FreeCAD addon

```bash
git clone https://github.com/neka-nat/freecad-mcp.git
cd freecad-mcp
```

Copy `addon/FreeCADMCP` into your [FreeCAD addon directory](docs/installation.md#addon-directory),
then restart FreeCAD. Select the **MCP Addon** workbench and click
**Start RPC Server** in the **FreeCAD MCP** toolbar.

See the [installation guide](docs/installation.md) for platform-specific commands
and screenshots.

### 2. Connect Claude Desktop

Add the following entry to `claude_desktop_config.json`:

```json
{
  "mcpServers": {
    "freecad": {
      "command": "uvx",
      "args": ["freecad-mcp"]
    }
  }
}
```

Restart Claude Desktop to load the configuration, keep FreeCAD open with its RPC
server running, and ask Claude to create a model. Connections use `localhost` by
default.

## Documentation

| Guide | Contents |
| --- | --- |
| [Installation](docs/installation.md) | Addon directories, setup screenshots, running from source |
| [Configuration](docs/configuration.md) | Auto-start, text feedback, remote connections, HTTP transport |
| [Restricted mode](docs/restricted-mode.md) | Opt-in typed CAD operations, document scope, and disabled Python tools |
| [Docker](docs/docker.md) | Running the MCP server in a container, client setup, networking |
| [Tools](docs/tools.md) | Available tools, screenshots, FEM analysis |
| [Code execution](docs/execution.md) | GUI execution, background jobs, headless scripts, timeout troubleshooting |
| [Demos and examples](docs/examples.md) | Design demos, FEM example, ADK and LangChain integrations |
| [Agent skill](skills/freecad-mcp/SKILL.md) | Modelling, verification, saving and error recovery |

## Contributors

<a href="https://github.com/neka-nat/freecad-mcp/graphs/contributors">
  <img src="https://contrib.rocks/image?repo=neka-nat/freecad-mcp" />
</a>

Made with [contrib.rocks](https://contrib.rocks).
