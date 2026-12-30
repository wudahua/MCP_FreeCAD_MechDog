# MCP_FreeCAD_MechDog

> **MechDog 体系开源第 4 星角仓库（MIT Clean-Room）** — 基于 [`neka-nat/freecad-mcp`](https://github.com/neka-nat/freecad-mcp) 薄壳 Fork，补齐 [`CrossCAD-IR`](https://github.com/wudahua/CrossCAD-IR)（`L0–L4`）双向闭环与结构化参数化建模能力，与商业三端 `MCP_Solidworks_Mechdog` / `MCP_CREO_MechDog` / `MCP_CATIA_MechDog` 组成 **Parasolid / Granite / CGM / OpenCASCADE** 四核互通矩阵。
>
> 详见 [FORK.md](FORK.md)（上游基线与合规边界）与 [AGENTS.md](AGENTS.md)（`CrossCAD-IR §7.2` 异步协同协议）。

### CrossCAD-IR 离线 `L1/L2` 黑盒适配器

```bash
# 纯离线校验与 FreeCAD 降级规划（严禁导入 FreeCAD，必报 native_called: false）
python -m freecad_mcp.crosscad.adapter --level L1 --in ir.json --out result.json
python -m freecad_mcp.crosscad.adapter --level L2 --in ir.json --out result.json
```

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
