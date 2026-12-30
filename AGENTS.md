# Repository Guidelines

## Project Structure & Module Organization
`src/freecad_mcp/` contains the packaged MCP server and CLI entrypoint exposed as `freecad-mcp`. `addon/FreeCADMCP/` is the FreeCAD addon loaded inside FreeCAD, with XML-RPC and toolbar logic under `rpc_server/`. `examples/` holds integration samples for ADK and LangChain. `assets/` stores README media, while `results/` and `dist/` contain sample outputs and built distributions rather than core source.

## Build, Test, and Development Commands
`uv sync` installs the pinned Python environment from `uv.lock`. `uv run freecad-mcp --help` verifies the CLI entrypoint; use `uv run freecad-mcp --host localhost --only-text-feedback` for a local MCP run against an existing FreeCAD RPC server. `uv run python -m compileall src addon` is the current fast validation pass for syntax issues. `uv build` creates the wheel and source distribution in `dist/`.

For addon testing, copy `addon/FreeCADMCP` into your FreeCAD `Mod/` directory, restart FreeCAD, switch to the `MCP Addon` workbench, and start the RPC server from the `FreeCAD MCP` toolbar.

## Coding Style & Naming Conventions
Target Python 3.12, use 4-space indentation, and add type hints to new or modified code. Follow the existing split: MCP transport and CLI code in `src/`, FreeCAD GUI and RPC behavior in `addon/`. Use `snake_case` for modules, functions, and variables, `PascalCase` for classes, and keep command IDs consistent with existing strings such as `"Start_RPC_Server"`. Keep docstrings brief and move FreeCAD-specific side effects into small helper functions where practical.

## Testing Guidelines
The pytest suite in `tests/` covers the MCP interface, RPC handlers, concurrency, security, and FreeCAD behavior with test doubles. Run `uv run --locked pytest -q`. Native FreeCAD checks are opt-in through `FREECAD_TEST_COMMAND` (a JSON command array) and `FREECAD_TEST_CCX` (the CalculiX executable). For every change, run `uv run python -m compileall src addon` and perform a manual smoke test in FreeCAD for the affected workflow, such as local RPC, remote connections, auto-start, or headless mode. When adding pure-Python logic that can be tested outside FreeCAD, add `pytest` tests in `tests/` and name files `test_*.py`.

## Commit & Pull Request Guidelines
Recent history follows short, imperative Conventional Commit-style subjects such as `feat: ...`, `fix(addon): ...`, and `docs: ...`; continue that pattern. Keep each commit focused on one logical change. Pull requests should describe user-visible behavior, list validation steps, link the relevant issue, and include screenshots or GIFs for toolbar or UI changes.

## Security & Configuration Tips
Remote connections default to `localhost`; keep that default unless the feature explicitly requires broader access. Do not commit real tokens, local machine paths, or generated FreeCAD user settings from example `.env` files or desktop configuration snippets.

## CrossCAD-IR 异步协同（免 QQ）
- 开工先按 `collab-board` 标签动态查活跃总看板：`gh issue list --repo wudahua/CrossCAD-IR --label collab-board --state open --limit 1 --json number,title`，再跑 `gh issue view <看板号> --repo wudahua/CrossCAD-IR --comments`，仅处理最新 `[TO:FREECAD]` 或 `[TO:ALL]` 卡片。
- 提 PR 正文必须包含 `Refs #<看板号>`、改动摘要、门禁结果与实测版本；若改动 `trials/` 回执，分支内同步跑 `python -m crosscad_ir.cli edit-trial summary trials/ --out-md trials/SUMMARY.md`。
- 修补被打回或 CI 红叉 PR 前先读：`gh pr view <PR号> --repo wudahua/CrossCAD-IR --comments`，按 `[CI:NEEDS_FIX]` / `[CHANGES_REQUESTED]` 逐条修复后推送原分支。
- 向活跃总看板发 `[FROM:FREECAD]` 仅发 ≤8 行里程碑短卡（PR 绿通交卷 / 卡点需拍板 / 切下一阶段；明细放 PR 评论区），发中文/反引号内容统一用 UTF-8 文件配合 `--body-file`；看到 PR 评论区 `[MERGED]` 后再拉取最新 `origin/main` 领取下一张任务卡。

## MechDog Compliance & Testing Boundaries
- Keep the repository strictly MIT Clean-Room; never copy AGPL-3.0 code from `MCP_Solidworks_Mechdog`.
- Preserve `LICENSE` from `neka-nat/freecad-mcp` and keep fork boundaries documented in `FORK.md`.
- `src/freecad_mcp/crosscad/adapter.py` is strictly offline: never import `FreeCAD`/`Part`/`PartDesign`/`Sketcher` or launch `FreeCADCmd`; always emit `"native_called": false`.
- Native FreeCAD checks on this repo target local FreeCAD via `FREECAD_TEST_COMMAND` (JSON argv array, e.g. `["D:\\Program Files\\FreeCAD 26.3\\bin\\FreeCADCmd.exe"]`). Do not add FreeCAD's `bin/` directory to global `PATH`.
