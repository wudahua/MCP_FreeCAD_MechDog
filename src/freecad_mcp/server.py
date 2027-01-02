import functools
import inspect
import logging
import xmlrpc.client
from contextlib import asynccontextmanager
from typing import Annotated, Any, AsyncIterator, Callable, Dict, Literal

import anyio
from pydantic import Field

try:
    # mcp 1.x
    from mcp.server.fastmcp import Context, FastMCP
except ImportError:
    # mcp 2.x moved mcp.server.fastmcp to mcp.server.mcpserver and renamed
    # FastMCP to MCPServer; the API surface used here is unchanged.
    from mcp.server.mcpserver import Context
    from mcp.server.mcpserver import MCPServer as FastMCP
from mcp.types import CallToolResult, ImageContent, TextContent

from .freecad_client import FreeCADConnection
from .http_transport import (
    DEFAULT_LISTEN_HOST,
    DEFAULT_LISTEN_PORT,
    UnsafeListenConfigError,
    parse_listen_host,
    parse_listen_port,
    run_http,
    validate_listen_config,
)
from .operations import (
    create_document_operation,
    create_object_operation,
    create_spatial_comment_operation,
    delete_object_operation,
    delete_spatial_comment_operation,
    edit_object_operation,
    execute_code_async_operation,
    execute_code_headless_operation,
    execute_code_operation,
    get_current_selection_anchor_operation,
    get_object_operation,
    get_objects_operation,
    get_parts_list_operation,
    get_async_status_operation,
    get_task_status_operation,
    get_rpc_status_operation,
    get_view_operation,
    insert_part_from_library_operation,
    list_documents_operation,
    list_spatial_comments_operation,
    propose_spatial_comment_resolution_operation,
    reload_document_operation,
    run_fem_analysis_operation,
)
from .prompt_text import ASSET_CREATION_STRATEGY
from .responses import ErrorResponse, ToolResponse
from .server_state import ServerState
from .version import __version__


logging.basicConfig(
    level=logging.WARNING, format="%(asctime)s - %(name)s - %(levelname)s - %(message)s"
)
logger = logging.getLogger("FreeCADMCPserver")
logger.setLevel(logging.INFO)

ViewName = Literal[
    "Isometric", "Front", "Top", "Right", "Back", "Left", "Bottom", "Dimetric", "Trimetric"
]
PositiveTimeout = Annotated[float, Field(strict=True, gt=0, allow_inf_nan=False)]
FemTimeout = Annotated[int, Field(strict=True, gt=0, le=2**31 - 1)]

state = ServerState()

RESTRICTED_TOOLS = frozenset({
    "execute_code", "execute_code_async", "execute_code_headless",
    "freecad_execute_ir", "freecad_inspect_editable_parameters",
    "freecad_l4_edit_parameter", "freecad_export_ir",
    "freecad_create_body", "freecad_create_sketch", "freecad_pad",
    "freecad_pocket", "freecad_revolve", "freecad_hole",
    "freecad_fillet_chamfer", "freecad_sweep_or_shell",
    "freecad_mirror", "freecad_helix", "freecad_export_model",
    "freecad_measure_body", "freecad_build_parametric_part",
    "freecad_assemble_parts",
    "run_fem_analysis", "reload_document", "insert_part_from_library",
    "get_parts_list", "get_async_status",
    "create_spatial_comment", "list_spatial_comments",
    "propose_spatial_comment_resolution", "delete_spatial_comment",
    "get_current_selection_anchor",
})
_registered_tool_functions: dict[str, Callable[..., Any]] = {}
_tools_restricted = False


def configure_restricted_mode(enabled: bool) -> None:
    """Configure discovery before serving; tool wrappers also enforce admission."""
    global _tools_restricted
    state.restricted_mode = enabled
    if enabled == _tools_restricted:
        return
    for name in RESTRICTED_TOOLS:
        if enabled:
            mcp.remove_tool(name)
        else:
            mcp.tool(structured_output=False)(_registered_tool_functions[name])
    _tools_restricted = enabled


@asynccontextmanager
async def server_lifespan(server: FastMCP) -> AsyncIterator[Dict[str, Any]]:
    try:
        logger.info("FreeCADMCP server starting up")
        # GUI RPC is optional for headless tools and tool discovery. Connect on
        # the first RPC-backed call instead of blocking MCP initialization.
        yield {}
    finally:
        if state.freecad_connection:
            logger.info("Disconnecting from FreeCAD on shutdown")
            state.freecad_connection.disconnect()
            state.freecad_connection = None
        logger.info("FreeCADMCP server shut down")


_mcp_kwargs: dict[str, Any] = {
    "instructions": "FreeCAD integration through the Model Context Protocol",
    "lifespan": server_lifespan,
}
if "version" in inspect.signature(FastMCP.__init__).parameters:
    _mcp_kwargs["version"] = __version__

mcp = FastMCP("MCP_FreeCAD_MechDog", **_mcp_kwargs)
_lowlevel = getattr(mcp, "_mcp_server", None) or getattr(mcp, "_lowlevel_server", None)
if _lowlevel is not None and hasattr(_lowlevel, "version"):
    _lowlevel.version = __version__


# RunVar gives each event loop its own limiters (including repeated SDK sessions).
_control_limiter: anyio.lowlevel.RunVar[anyio.CapacityLimiter] = anyio.lowlevel.RunVar(
    "freecad_control_limiter"
)
_heavy_limiter: anyio.lowlevel.RunVar[anyio.CapacityLimiter] = anyio.lowlevel.RunVar(
    "freecad_heavy_limiter"
)
_CONTROL_TOOLS = {"get_rpc_status", "get_task_status", "get_async_status"}
_HEAVY_TOOLS = {"execute_code", "execute_code_headless", "run_fem_analysis"}


def _tool_limiter(name: str) -> anyio.CapacityLimiter | None:
    """Reserve status capacity independently of long-running work."""
    if name in _CONTROL_TOOLS:
        slot = _control_limiter
    elif name in _HEAVY_TOOLS:
        slot = _heavy_limiter
    else:
        return None
    try:
        return slot.get()
    except LookupError:
        limiter = anyio.CapacityLimiter(4)
        slot.set(limiter)
        return limiter


async def _run_headless_tool(
    call: Callable[[], ToolResponse | CallToolResult], limiter: anyio.CapacityLimiter | None,
) -> ToolResponse | CallToolResult:
    """Signal subprocess cancellation, then join the worker before returning."""
    from threading import Event
    from .headless import cancellation_event

    cancel = Event()
    done = anyio.Event()
    result: ToolResponse | CallToolResult = []

    async def worker() -> None:
        nonlocal result
        try:
            result = await anyio.to_thread.run_sync(call, limiter=limiter)
        finally:
            done.set()

    token = cancellation_event.set(cancel)
    try:
        async with anyio.create_task_group() as tasks:
            tasks.start_soon(worker)
            try:
                await done.wait()
            finally:
                cancel.set()
    finally:
        cancellation_event.reset(token)
    return result


def tool(fn: Callable[..., ToolResponse]) -> Callable[..., ToolResponse | CallToolResult]:
    """Register ``fn`` as a tool whose next reply carries a pending version warning.

    A failure returned as an ``ErrorResponse`` is sent with ``isError`` set.
    """

    @functools.wraps(fn)
    def wrapper(*args: Any, **kwargs: Any) -> ToolResponse | CallToolResult:
        if state.restricted_mode and fn.__name__ in RESTRICTED_TOOLS:
            return CallToolResult(content=[TextContent(type="text", text=
                f"RESTRICTED_MODE: {fn.__name__} is disabled; no operation started.")], isError=True)
        response = fn(*args, **kwargs)
        is_error = isinstance(response, ErrorResponse)
        with state.lock:
            notice, state.version_notice = state.version_notice, None
        if notice:
            response = [TextContent(type="text", text=f"Warning: {notice}"), *response]
        if is_error:
            return CallToolResult(content=list(response), isError=True)
        return response

    @functools.wraps(fn)
    async def async_wrapper(*args: Any, **kwargs: Any) -> ToolResponse | CallToolResult:
        # SDK 1.x invokes synchronous tools on its event loop. Explicitly
        # offload on both SDK versions so status and cancellation stay usable.
        call = functools.partial(wrapper, *args, **kwargs)
        limiter = _tool_limiter(fn.__name__)
        if fn.__name__ == "execute_code_headless":
            return await _run_headless_tool(call, limiter)
        return await anyio.to_thread.run_sync(call, limiter=limiter)

    _registered_tool_functions[fn.__name__] = async_wrapper
    mcp.tool(structured_output=False)(async_wrapper)
    return wrapper


def get_freecad_connection() -> FreeCADConnection:
    current = state
    with current.lock:
        cached = current.freecad_connection
        if cached is not None:
            cached.restricted_mode = current.restricted_mode
    # Only initial callers wait for admission. A cached client remains usable
    # while another caller refreshes its compatibility information.
    if not current.connection_lock.acquire(blocking=cached is None):
        assert cached is not None
        return cached
    try:
        return _check_freecad_connection(current)
    finally:
        current.connection_lock.release()


def _check_freecad_connection(current: ServerState) -> FreeCADConnection:
    """Check the connection without holding the reply/state lock during I/O."""
    with current.lock:
        connection = current.freecad_connection
        host, token = current.rpc_host, current.auth_token
    if connection is None:
        connection = FreeCADConnection(host=host, port=9875, token=token)
        connection.restricted_mode = current.restricted_mode
        try:
            # ping() raises, rather than returning False, when nothing listens.
            reachable = connection.ping()
        except Exception as e:
            connection.disconnect()
            if isinstance(e, xmlrpc.client.ProtocolError) and e.errcode == 401:
                raise Exception(
                    "FreeCAD rejected the connection: the addon requires an auth "
                    "token, and none or a different one was given. Pass the token "
                    "set with 'Set Auth Token' in FreeCAD through the "
                    "FREECAD_MCP_TOKEN environment variable or --auth-token."
                ) from e
            raise Exception(
                f"Failed to connect to FreeCAD ({e}). Make sure the FreeCAD addon is running."
            ) from e
        if not reachable:
            logger.error("Failed to ping FreeCAD")
            connection.disconnect()
            raise Exception(
                "Failed to connect to FreeCAD. Make sure the FreeCAD addon is running."
            )
    notice = connection.check_addon_version()
    effective_notice = notice or getattr(connection, "package_version_notice", None)
    with current.lock:
        current.freecad_connection = connection
        if effective_notice != current.last_version_notice:
            current.version_notice = effective_notice
            current.last_version_notice = effective_notice
            if effective_notice:
                logger.warning(effective_notice)
    return connection


@tool
def create_document(ctx: Context, name: str) -> list[TextContent]:
    """Create a new document in FreeCAD.

    Args:
        name: The name of the document to create.

    Returns:
        A message indicating the success or failure of the document creation.

    Examples:
        If you want to create a document named "MyDocument", you can use the following data.
        ```json
        {
            "name": "MyDocument"
        }
        ```
    """
    return create_document_operation(get_freecad_connection(), name)


@tool
def create_object(
    ctx: Context,
    doc_name: str,
    obj_type: str,
    obj_name: str,
    analysis_name: str | None = None,
    obj_properties: dict[str, Any] | None = None,
    include_screenshot: bool = True,
    view_name: ViewName = "Isometric",
) -> list[TextContent | ImageContent]:
    """Create a new object in FreeCAD.

    ``obj_type`` must name a type registered in FreeCAD's C++ type system, such
    as "Part::", "PartDesign::" or "Fem::" types. A number of FreeCAD features
    are implemented in Python rather than C++ and so are not registered types;
    of those, these are supported here through dedicated factories. They accept
    the properties listed beside them (required for Draft factories):

        Part::Tube        InnerRadius, OuterRadius, Height (optional; defaults 2, 5, 10 mm)
        Draft::Circle     Radius
        Draft::Rectangle  Length, Height
        Draft::Polygon    FacesNumber, Radius
        Draft::Wire       Points (list of {x, y, z}), optional Closed

    Any other Python-implemented type (Draft::Point, Draft::Ellipse, ...) must
    be built with ``execute_code`` instead.

    Note that the Draft factories name objects themselves, so for those the
    returned object_name will differ from the requested obj_name, which is
    applied to the object's Label instead. Always use the returned name in
    later get_object/edit_object calls.

    Args:
        doc_name: The name of the document to create the object in.
        obj_type: The type of the object to create (e.g. 'Part::Box', 'Part::Cylinder', 'Part::Cut', 'PartDesign::Body', etc.).
        obj_name: The name of the object to create.
        obj_properties: The properties of the object to create.
        include_screenshot: Whether to return a screenshot of the model (default True).
            Set to False to save tokens when visual feedback is not needed,
            e.g. for intermediate steps in a longer sequence of changes.
        view_name: The view orientation of the returned screenshot (default "Isometric").
            Pick the view that best shows the change being made.

    Returns:
        A message indicating the success or failure of the object creation and a screenshot of the object.

    Examples:
        If you want to create a cylinder with a height of 30 and a radius of 10, you can use the following data.
        ```json
        {
            "doc_name": "MyCylinder",
            "obj_name": "Cylinder",
            "obj_type": "Part::Cylinder",
            "obj_properties": {
                "Height": 30,
                "Radius": 10,
                "Placement": {
                    "Base": {
                        "x": 10,
                        "y": 10,
                        "z": 0
                    },
                    "Rotation": {
                        "Axis": {
                            "x": 0,
                            "y": 0,
                            "z": 1
                        },
                        "Angle": 45
                    }
                },
                "ViewObject": {
                    "ShapeColor": [0.5, 0.5, 0.5, 1.0]
                }
            }
        }
        ```

        If you want to cut one solid out of another, create both solids first,
        then reference them by name as 'Base' and 'Tool'.
        ```json
        {
            "doc_name": "MyPart",
            "obj_name": "Cut",
            "obj_type": "Part::Cut",
            "obj_properties": {
                "Base": "Box",
                "Tool": "Cylinder"
            }
        }
        ```

        If you want to create a pipe with an outer diameter of 250, a 10 wall
        and a length of 500, you can use the following data.
        ```json
        {
            "doc_name": "MyPipe",
            "obj_name": "Pipe",
            "obj_type": "Part::Tube",
            "obj_properties": {
                "OuterRadius": 125,
                "InnerRadius": 115,
                "Height": 500
            }
        }
        ```

        If you want to create a FEM analysis, you can use the following data.
        ```json
        {
            "doc_name": "MyFEMAnalysis",
            "obj_name": "FemAnalysis",
            "obj_type": "Fem::AnalysisPython"
        }
        ```

        If you want to create a FEM constraint, you can use the following data.
        ```json
        {
            "doc_name": "MyFEMAnalysis",
            "obj_name": "FemConstraint",
            "obj_type": "Fem::ConstraintFixed",
            "analysis_name": "FemAnalysis",
            "obj_properties": {
                "References": [
                    {
                        "object_name": "MyObject",
                        "face": "Face1"
                    }
                ]
            }
        }
        ```

        If you want to create a FEM mechanical material, you can use the following data.
        ```json
        {
            "doc_name": "MyFEMAnalysis",
            "obj_name": "FemMechanicalMaterial",
            "obj_type": "Fem::MaterialCommon",
            "analysis_name": "FemAnalysis",
            "obj_properties": {
                "Material": {
                    "Name": "MyMaterial",
                    "Density": "7900 kg/m^3",
                    "YoungsModulus": "210 GPa",
                    "PoissonRatio": "0.3"
                }
            }
        }
        ```

        If you want to create a FEM mesh, you can use the following data.
        The `Shape` property is required (legacy `Part` is also accepted).
        On FreeCAD 1.x the size limits are `CharacteristicLengthMax/Min`;
        the legacy `ElementSizeMax/Min` keys are also accepted.
        ```json
        {
            "doc_name": "MyFEMAnalysis",
            "obj_name": "FemMesh",
            "obj_type": "Fem::FemMeshGmsh",
            "analysis_name": "FemAnalysis",
            "obj_properties": {
                "Shape": "MyObject",
                "CharacteristicLengthMax": 10,
                "CharacteristicLengthMin": 0.1
            }
        }
        ```
    """
    return create_object_operation(
        get_freecad_connection(),
        state.only_text_feedback,
        doc_name,
        obj_type,
        obj_name,
        analysis_name,
        obj_properties,
        include_screenshot,
        view_name,
    )


@tool
def edit_object(
    ctx: Context,
    doc_name: str,
    obj_name: str,
    obj_properties: dict[str, Any],
    include_screenshot: bool = True,
    view_name: ViewName = "Isometric",
) -> list[TextContent | ImageContent]:
    """Edit an object in FreeCAD.
    This tool is used when the `create_object` tool cannot handle the object creation.

    Args:
        doc_name: The name of the document to edit the object in.
        obj_name: The name of the object to edit.
        obj_properties: The properties of the object to edit.
        include_screenshot: Whether to return a screenshot of the model (default True).
            Set to False to save tokens when visual feedback is not needed,
            e.g. for intermediate steps in a longer sequence of changes.
        view_name: The view orientation of the returned screenshot (default "Isometric").
            Pick the view that best shows the change being made.

    Returns:
        A message indicating the success or failure of the object editing and a screenshot of the object.
    """
    return edit_object_operation(
        get_freecad_connection(),
        state.only_text_feedback,
        doc_name,
        obj_name,
        obj_properties,
        include_screenshot,
        view_name,
    )


@tool
def delete_object(
    ctx: Context,
    doc_name: str,
    obj_name: str,
    include_screenshot: bool = True,
    view_name: ViewName = "Isometric",
) -> list[TextContent | ImageContent]:
    """Delete an object in FreeCAD.

    Args:
        doc_name: The name of the document to delete the object from.
        obj_name: The name of the object to delete.
        include_screenshot: Whether to return a screenshot of the model (default True).
            Set to False to save tokens when visual feedback is not needed,
            e.g. for intermediate steps in a longer sequence of changes.
        view_name: The view orientation of the returned screenshot (default "Isometric").
            Pick the view that best shows the change being made.

    Returns:
        A message indicating the success or failure of the object deletion and a screenshot of the object.
    """
    return delete_object_operation(
        get_freecad_connection(),
        state.only_text_feedback,
        doc_name,
        obj_name,
        include_screenshot,
        view_name,
    )


@tool
def execute_code_async(ctx: Context, code: str) -> list[TextContent]:
    """Execute Python code in FreeCAD without waiting for completion.

    Use this ONLY for long-running background computations that do NOT touch the
    FreeCAD GUI or mutate the FreeCAD document tree directly.

    This tool runs the submitted code in a background thread and returns
    immediately. Because it does not run on FreeCAD's main GUI thread, the code
    must NOT directly call FreeCADGui APIs, manipulate the active view or
    selection, create or edit document objects, change object properties, call
    doc.recompute(), or save documents. FreeCAD documents and the Coin3D
    scenegraph are not thread-safe: writing to them from this thread races the
    GUI thread and can wedge FreeCAD's event loop, after which the RPC server
    stops responding entirely and FreeCAD must be restarted.

    Every document or view write must instead be handed to the GUI thread through
    the injected commit() helper:

        commit(fn, timeout=120) -> fn's return value

    Scripts share a live namespace. Saved functions can use commit() in later
    async calls; calling it from execute_code or a GUI callback raises immediately.
    Only one shared-namespace script is admitted at a time. Overlapping scripts
    return SCRIPT_BUSY without starting; status and document tools remain usable.

    commit() queues fn on the GUI thread, waits for it, and raises RuntimeError if
    dispatch fails or times out. Example:

        fused = base.fuse(addition).removeSplitter()   # slow, safe in background

        def apply():                                   # runs on the GUI thread
            obj.Shape = fused
            doc.recompute()

        commit(apply)

    For code that is not dominated by heavy geometry computation, use execute_code
    instead. execute_code runs entirely on the FreeCAD GUI thread and is the safe
    default for normal FreeCAD automation.

    Use execute_code_async only when the heavy part is long-running OCCT geometry
    (e.g. fuse/cut/loft on already-fetched shapes) or other CPU-bound computation
    that would exceed execute_code's 90 s GUI-thread budget.

    Typical usage pattern:
    1. Fetch shapes into module-level variables first (via execute_code).
    2. Run the heavy computation via execute_code_async.
    3. Apply the result inside commit(), or store it in a module-level Python
       variable (not in the FreeCAD document) for a later execute_code call.

    Performance note: boolean operations against shapes with many faces (e.g. a
    ribbed lid) are expensive. Fuse the additions together first, then apply a
    single boolean against the heavy shape, and avoid doc.recompute() unless the
    dependency graph really needs it.

    Args:
        code: Background-safe Python code to execute. Use commit(fn) for all
            document and view writes.

    Returns:
        A message with the job_id of the started background execution.
    """
    return execute_code_async_operation(get_freecad_connection(), code)


@tool
def execute_code_headless(ctx: Context, code: str, timeout: PositiveTimeout = 600) -> list[TextContent]:
    """Run a FreeCAD Python script in a separate headless `freecadcmd` process.

    Use this for OCCT work that can crash or block FreeCAD: helical threads
    (makeHelix + makePipeShell), lofts and sweeps, booleans with many or
    B-spline tools, long parametric rebuilds. A native OpenCascade crash
    here only kills the helper process; the GUI and its open documents
    survive, and the tool reports the crash signal and the script's output.

    The script runs on the MCP server machine, independently of --host, in a
    fresh process without GUI: import FreeCAD/Part
    yourself, open documents from disk (FreeCAD.openDocument(path)), save
    results with doc.save()/saveAs() or Shape.exportBrep(). Nothing from the
    execute_code namespace is available. Print progress to stdout; it is
    returned when the process ends. Preserve GUI edits before starting and
    prefer a separate output file. If the script updates an open file, use
    reload_document(doc_name) only when the GUI copy has no unsaved edits.

    Args:
        code: Complete Python script for freecadcmd.
        timeout: Positive finite seconds to wait before killing the process
            (default 600). Partial output is preserved on timeout.

    Returns:
        Exit status, crash/timeout diagnosis and the script's printed output.
    """
    return execute_code_headless_operation(state.freecadcmd, code, timeout)


@tool
def get_task_status(ctx: Context, task_id: str | None = None) -> list[TextContent]:
    """Poll a timed-out GUI operation without waiting for the GUI thread.

    Omit task_id to list pending work and the last 20 completed operations.
    A timed_out_running task can still mutate the document. Wait for its final
    result before retrying. History is in-memory and resets when FreeCAD exits;
    large result previews are capped at 65,536 serialized characters and marked
    result_truncated.
    """
    return get_task_status_operation(get_freecad_connection(), task_id)


@tool
def get_async_status(ctx: Context, job_id: str = "") -> list[TextContent]:
    """Report the state of background jobs started by execute_code_async.

    Does not use the FreeCAD GUI thread, so it answers even while a job runs.

    Args:
        job_id: The id returned by execute_code_async. Empty lists all running
            jobs and up to 20 recently completed jobs.

    Returns:
        For one job: its state (running/done/failed), the error and traceback
        when it failed. History is held in memory until FreeCAD exits.
    """
    return get_async_status_operation(get_freecad_connection(), job_id)


@tool
def execute_code(
    ctx: Context,
    code: str,
    include_screenshot: bool = True,
    view_name: ViewName = "Isometric",
    timeout: PositiveTimeout | None = None,
    rollback: bool = False,
) -> list[TextContent | ImageContent]:
    """Execute arbitrary Python code in FreeCAD.

    Args:
        code: The Python code to execute.
        include_screenshot: Whether to return a screenshot of the model (default True).
            Set to False to save tokens when the code does not change the model's
            appearance, e.g. analytical or computational scripts whose result is
            printed output, or intermediate steps in a longer sequence of changes.
        view_name: The view orientation of the returned screenshot (default "Isometric").
            Pick the view that best shows the change being made.
        timeout: Positive finite seconds for each of the queue and GUI execution
            budgets, overriding the 90 s default for this call (capped at 1800).
            Raise it for slow work that must
            run on the GUI thread, such as importing or exporting a large STEP
            assembly. Without it the call reports a timeout while the task keeps
            running; poll get_task_status using the returned task_id for the late result. Prefer
            execute_code_async for heavy pure-geometry work that touches neither
            the document nor the GUI.
        rollback: Run the code as one transaction in every open document
            (default False). On failure, attempt to restore undo-recorded
            changes. Manipulating transactions or undo history returns
            cleanup_incomplete; inspect before retrying. Variables, files,
            view settings and closed documents are not restored. Existing
            pending document transactions must be finished first.

    Returns:
        A message indicating the success or failure of the code execution, the output of the code execution, and a screenshot of the object.
    """
    return execute_code_operation(
        get_freecad_connection(),
        state.only_text_feedback,
        code,
        include_screenshot,
        view_name,
        timeout,
        rollback,
    )


@tool
def get_view(
    ctx: Context,
    view_name: ViewName,
    width: int | None = None,
    height: int | None = None,
    focus_object: str | None = None,
) -> list[ImageContent | TextContent]:
    """Get a screenshot of the active view.

    Args:
        view_name: The name of the view to get the screenshot of.
        The following views are available:
        - "Isometric"
        - "Front"
        - "Top"
        - "Right"
        - "Back"
        - "Left"
        - "Bottom"
        - "Dimetric"
        - "Trimetric"
        width: Requested width in pixels. With both dimensions omitted, the
            viewport is scaled to a maximum edge of 1024 pixels. If only one
            dimension is omitted, that dimension uses the viewport size.
        height: Requested height in pixels, following the same sizing rules.
        focus_object: The name of the object to focus on. If not specified, fits all objects in the view.

    Returns:
        A screenshot of the active view.
    """
    return get_view_operation(get_freecad_connection(), view_name, width, height, focus_object)


@tool
def insert_part_from_library(
    ctx: Context,
    relative_path: str,
    include_screenshot: bool = True,
    view_name: ViewName = "Isometric",
) -> list[TextContent | ImageContent]:
    """Insert a part from the parts library addon.

    Args:
        relative_path: The relative path of the part to insert.
        include_screenshot: Whether to return a screenshot of the model (default True).
            Set to False to save tokens when visual feedback is not needed,
            e.g. for intermediate steps in a longer sequence of changes.
        view_name: The view orientation of the returned screenshot (default "Isometric").
            Pick the view that best shows the change being made.

    Returns:
        A message indicating the success or failure of the part insertion and a screenshot of the object.
    """
    return insert_part_from_library_operation(
        get_freecad_connection(),
        state.only_text_feedback,
        relative_path,
        include_screenshot,
        view_name,
    )


@tool
def get_objects(
    ctx: Context,
    doc_name: str,
    include_screenshot: bool = True,
    view_name: ViewName = "Isometric",
) -> list[TextContent | ImageContent]:
    """Get all objects in a document.
    You can use this tool to get the objects in a document to see what you can check or edit.

    Args:
        doc_name: The name of the document to get the objects from.
        include_screenshot: Whether to return a screenshot of the document (default True).
            Set to False to save tokens when only the object data is needed.
        view_name: The view orientation of the returned screenshot (default "Isometric").

    Returns:
        A list of objects in the document and a screenshot of the document.
    """
    return get_objects_operation(
        get_freecad_connection(),
        state.only_text_feedback,
        doc_name,
        include_screenshot,
        view_name,
    )


@tool
def get_object(
    ctx: Context,
    doc_name: str,
    obj_name: str,
    include_screenshot: bool = True,
    view_name: ViewName = "Isometric",
) -> list[TextContent | ImageContent]:
    """Get an object from a document.
    You can use this tool to get the properties of an object to see what you can check or edit.

    Args:
        doc_name: The name of the document to get the object from.
        obj_name: The name of the object to get.
        include_screenshot: Whether to return a screenshot of the document (default True).
            Set to False to save tokens when only the object data is needed.
        view_name: The view orientation of the returned screenshot (default "Isometric").

    Returns:
        The object and a screenshot of the object.
    """
    return get_object_operation(
        get_freecad_connection(),
        state.only_text_feedback,
        doc_name,
        obj_name,
        include_screenshot,
        view_name,
    )


@tool
def get_parts_list(ctx: Context) -> list[TextContent]:
    """Get the list of parts in the parts library addon.
    """
    return get_parts_list_operation(get_freecad_connection())


@tool
def reload_document(ctx: Context, doc_name: str) -> list[TextContent]:
    """Reopen a clean document after an external change to its .FCStd file.

    Requires an addon with guarded reload support (protocol 8 or later).
    Unsaved changes, active edits, or an unknown GUI state block the reload.
    Preserve GUI edits in a separate file to avoid overwriting external work.
    Check both copies before retrying.

    Args:
        doc_name: The name of the open document to reload. Must match
            the name shown by ``list_documents``.

    Returns:
        A message confirming the document was reloaded, or describing
        the failure (document not loaded, no associated file, etc).
        FreeCAD names the reopened document after the file stem, which
        can differ from ``doc_name`` ("HandleConcept3D" saved as
        handle-concept-3d.FCStd reopens as handle_concept_3d); the reply
        names the document you should use from then on.

    Examples:
        ```json
        {
            "doc_name": "chassis"
        }
        ```
    """
    return reload_document_operation(get_freecad_connection(), doc_name)


@tool
def list_documents(ctx: Context) -> list[TextContent]:
    """Get the list of open documents in FreeCAD.

    Returns:
        A list of document names.
    """
    return list_documents_operation(get_freecad_connection())


@tool
def get_rpc_status(ctx: Context) -> list[TextContent]:
    """Get RPC and FreeCAD GUI-dispatch health.

    This tool does not use FreeCAD's GUI thread, so it remains available after
    a GUI operation times out. A ``stuck`` state identifies the operation that
    is still running and indicates that FreeCAD may need to be restarted.
    ``version_check`` is "ok", "package_version_mismatch", or a protocol
    update warning. ``protocol_version_check`` checks only the RPC protocol version.
    """
    return get_rpc_status_operation(get_freecad_connection())


@tool
def run_fem_analysis(
    ctx: Context,
    doc_name: str,
    analysis_name: str,
    timeout: FemTimeout = 600,
    include_screenshot: bool = True,
    view_name: ViewName = "Isometric",
) -> list[TextContent | ImageContent]:
    """Run the CalculiX solver on an existing Fem::FemAnalysis container and return summary results.

    Prerequisites in the document, all created with `create_object`:
    - A Part-derived solid (e.g. Part::Box, PartDesign::Body) acting as the geometry.
    - A Fem::AnalysisPython container.
    - A material: type "Fem::MaterialCommon" with analysis_name set (built with
      ObjectsFem.makeMaterialSolid) and its Material given as a dict with units,
      e.g. {"Name": "Steel", "YoungsModulus": "210 GPa", "PoissonRatio": "0.3",
      "Density": "7900 kg/m^3"}. A dict read from the material library can
      come back empty; give the values.
    - A mesh: type "Fem::FemMeshGmsh" with analysis_name, Shape (the geometry)
      and CharacteristicLengthMax / CharacteristicLengthMin; it is generated
      when created. A section needs several elements across its thickness,
      or bending stress comes out far too low.
    - At least one Fem::ConstraintFixed and one Fem::ConstraintForce (or
      ConstraintPressure) whose References are faces of the geometry.
    - Set Force with its unit, e.g. "1000 N": create_object/edit_object reject
      unitless values. In existing documents and execute_code, a plain number
      uses millinewtons, so Force = 1000 applies 1 N. The force acts along the
      normal of the loaded face unless Direction links an edge or face;
      Reversed flips it.

    A SolverCcxTools is auto-created if the analysis has none. The reply
    lists mechanical loads captured in the same GUI operation as the solve
    (in N and MPa, with faces and direction). A failed load read stops the solve.
    Direction can be set to {"object_name": "Beam", "edge": "Edge1"}.

    The solver runs synchronously on the FreeCAD GUI thread. Other document
    operations queue behind it; get_rpc_status and get_async_status remain available.

    Returns max von Mises stress (MPa), max/min displacement (mm), node count,
    and the working directory CalculiX wrote to. On failure, returns the
    prerequisite-check or solver error along with the working directory for
    triage.

    Args:
        doc_name: Name of the FreeCAD document.
        analysis_name: Name of the Fem::AnalysisPython object.
        timeout: Seconds to wait for the solver (default 600).
        include_screenshot: Whether to return a screenshot of the model (default True).
            Set to False to save tokens when only the numeric results are needed.
        view_name: The view orientation of the returned screenshot (default "Isometric").
    """
    return run_fem_analysis_operation(
        get_freecad_connection(),
        state.only_text_feedback,
        doc_name,
        analysis_name,
        timeout,
        include_screenshot,
        view_name,
    )


@tool
def create_spatial_comment(
    ctx: Context,
    doc_name: str,
    text: str,
    anchor: dict[str, Any] | None = None,
    kind: Literal["edit_request", "approval"] = "edit_request",
    author: str = "user",
    thread_id: str | None = None,
    capture_thumbnail: bool = False,
    include_screenshot: bool = True,
    view_name: ViewName = "Isometric",
) -> list[TextContent | ImageContent]:
    """Create spatial feedback in FreeCAD.

    If anchor is omitted, the current FreeCAD selection is used. Anchors may target
    a point, object, or subelement such as Face1/Edge2/Vertex3.

    Args:
        doc_name: Name of the FreeCAD document.
        text: Comment text.
        anchor: Optional explicit anchor; defaults to the current FreeCAD selection.
        kind: Comment kind, either "edit_request" or "approval".
        author: Comment author label.
        thread_id: Optional thread id for grouping related comments.
        capture_thumbnail: Store the current screenshot in the comment sidecar.
        include_screenshot: Whether to return a screenshot of the model.
        view_name: The view orientation of the returned/stored screenshot.
    """
    return create_spatial_comment_operation(
        get_freecad_connection(),
        state.only_text_feedback,
        doc_name,
        text,
        anchor,
        kind,
        author,
        thread_id,
        capture_thumbnail,
        include_screenshot,
        view_name,
    )


@tool
def list_spatial_comments(
    ctx: Context,
    doc_name: str,
    status: Literal["open", "resolution_proposed", "resolved"] | None = None,
    object_name: str | None = None,
    include_resolved: bool = False,
    thread_id: str | None = None,
) -> ToolResponse:
    """List spatial feedback comments for a FreeCAD document."""
    return list_spatial_comments_operation(
        get_freecad_connection(),
        doc_name,
        status,
        object_name,
        include_resolved,
        thread_id,
    )


@tool
def propose_spatial_comment_resolution(
    ctx: Context,
    doc_name: str,
    comment_id: str,
    resolution_note: str,
) -> ToolResponse:
    """Mark a comment as resolution_proposed. A user must confirm final resolution in FreeCAD."""
    return propose_spatial_comment_resolution_operation(
        get_freecad_connection(),
        doc_name,
        comment_id,
        resolution_note,
    )


@tool
def delete_spatial_comment(
    ctx: Context, doc_name: str, comment_id: str
) -> ToolResponse:
    """Delete a spatial feedback comment."""
    return delete_spatial_comment_operation(
        get_freecad_connection(), doc_name, comment_id
    )


@tool
def get_current_selection_anchor(ctx: Context, doc_name: str) -> ToolResponse:
    """Return the current FreeCAD selection as a reusable spatial comment anchor."""
    return get_current_selection_anchor_operation(get_freecad_connection(), doc_name)


def _detect_server_freecadcmd() -> list[str] | None:
    """Detect FreeCADCmd from explicit config, env, PATH/Flatpak, or standard Windows dirs."""
    import os
    from pathlib import Path
    from .headless import detect_freecadcmd, parse_command

    if state.freecadcmd:
        return state.freecadcmd
    env_cmd = os.environ.get("FREECAD_CMD")
    if env_cmd:
        return parse_command(env_cmd)
    detected = detect_freecadcmd()
    if detected:
        return detected
    if os.name == "nt":
        for root in (Path("D:/Program Files"), Path("C:/Program Files")):
            if not root.is_dir():
                continue
            for candidate in sorted(root.glob("FreeCAD*/bin/FreeCADCmd.exe"), reverse=True):
                if candidate.is_file():
                    return [str(candidate)]
    return None


def _read_bundled_addon_version() -> str | None:
    """Read `<version>` from bundled `addon/FreeCADMCP/package.xml` if present."""
    import re
    from pathlib import Path

    pkg_xml = Path(__file__).resolve().parents[2] / "addon" / "FreeCADMCP" / "package.xml"
    if not pkg_xml.is_file():
        return None
    m = re.search(r"<version>([^<]+)</version>", pkg_xml.read_text(encoding="utf-8"))
    return m.group(1).strip() if m else None


@tool
def freecad_server_info(ctx: Context) -> ToolResponse:
    """Return server metadata, supported CrossCAD-IR profiles, and conformance status."""
    import json
    from .crosscad.adapter import ADAPTER_NAME, CONFORMANCE_LEVEL, PROFILES_SUPPORTED
    from .version import PROTOCOL_VERSION

    try:
        import crosscad_ir
        crosscad_version = crosscad_ir.__version__
    except ImportError:
        crosscad_version = "not_installed"

    bundled_addon_version = _read_bundled_addon_version()
    connected_addon_version: str | None = None
    addon_version_match: bool | None = None
    addon_probe_status = "unreachable"
    conn = state.freecad_connection
    if conn is not None:
        try:
            rpc_status = conn.get_rpc_status()
            if isinstance(rpc_status, dict):
                raw_ver = rpc_status.get("addon_version")
                if raw_ver is not None:
                    connected_addon_version = str(raw_ver).strip() or None
                    addon_probe_status = "cached"
        except Exception:
            connected_addon_version = None
            addon_probe_status = "unreachable"
    else:
        probe = FreeCADConnection(
            host=state.rpc_host,
            port=9875,
            timeout=0.4,
            token=state.auth_token,
            restricted_mode=state.restricted_mode,
        )
        try:
            rpc_status = probe.get_rpc_status()
            if isinstance(rpc_status, dict):
                raw_ver = rpc_status.get("addon_version")
                if raw_ver is not None:
                    connected_addon_version = str(raw_ver).strip() or None
                    addon_probe_status = "connected"
        except Exception:
            connected_addon_version = None
            addon_probe_status = "unreachable"
        finally:
            probe.disconnect()
    if connected_addon_version is not None:
        addon_version_match = connected_addon_version == __version__

    payload = {
        "server": ADAPTER_NAME,
        "package_version": __version__,
        "protocol_version": PROTOCOL_VERSION,
        "bundled_addon_version": bundled_addon_version,
        "connected_addon_version": connected_addon_version,
        "addon_version_match": addon_version_match,
        "addon_probe_status": addon_probe_status,
        "upstream_base": "neka-nat/freecad-mcp@771b7f10",
        "license": "MIT",
        "cad_backend": "freecad",
        "geometry_kernel": "OpenCASCADE",
        "profiles_supported": list(PROFILES_SUPPORTED),
        "crosscad_ir_version": crosscad_version,
        "conformance_level": CONFORMANCE_LEVEL,
        "parametric_lowering_modes": {
            "partdesign": ["sketch(rectangle/circle, multi-contour)", "extrude(blind/through_all/through_all_both/mid_plane, both_sides)"],
            "sketch_intent_partdesign": ["sketch", "extrude", "fillet", "chamfer", "mirror"],
            "hybrid_brep": ["base_brep(STEP SHA-256 verified)", "Body.BaseFeature + live hole/feature"],
            "brep_fallback_note": (
                "Advanced extrude submodes (draft_angle, region_anchors, flip_side_to_cut, thin, end2/depth2) and "
                "complex circular_pattern / multi-body chains fall back to static brep mode."
            ),
        },
        "extrude_submode_support": {
            "standard_sketch_extrude": "supported_partdesign",
            "both_sides_through_all": "supported_partdesign",
            "draft_angle_with_draft_outward": "supported_brep",
            "region_anchors_layer1": "supported_brep",
            "flip_side_to_cut": "supported_brep_v15",
            "thin": "supported_brep_v15",
            "end2_depth2": "supported_brep_v15",
            "through_all_semantics": (
                "Single-sided along resolved sketch direction by default; pass both_sides=true "
                "or end='through_all_both' for symmetric through-all cuts/bosses."
            ),
        },
        "freecad_cmd_detected": _detect_server_freecadcmd(),
        "restricted_mode": state.restricted_mode,
    }
    return [TextContent(type="text", text=json.dumps(payload, ensure_ascii=False, indent=2))]


@tool
def freecad_execute_ir(
    ctx: Context,
    ir_json: str | dict[str, Any] | None = None,
    ir_file: str | None = None,
    output_fcstd: str | None = None,
    package_root: str | None = None,
    baseline_file: str | None = None,
    tier: str = "core_strict",
    timeout: PositiveTimeout = 120.0,
) -> ToolResponse:
    """Compile a CrossCAD-IR graph (str JSON, dict, or file path) into a native .FCStd with final_reload SI baseline.

    Standard ``sketch`` (single or multi-primitive ``rectangle``/``circle``, incl. concentric rings) +
    ``extrude`` (``blind``/``through_all``/``mid_plane``) on canonical ``front``/``top``/``right`` planes
    lowers to editable/exportable ``PartDesign::Body`` (``parametric_mode="partdesign"``).
    ``sketch_intent_partdesign`` lowers ``sketch/extrude/fillet/chamfer/mirror``.
    Advanced extrude submodes (``draft_angle``, ``region_anchors``, ``flip_side_to_cut``) and complex
    ``circular_pattern`` / multi-body chains fall back to static ``brep`` mode; check
    ``capability: {editable, exportable, fallback_reason}`` in the reply.
    When ``baseline_file`` is provided (or a sibling ``<key>.baseline.json`` exists for ``ir_file``),
    enforces fail-closed baseline comparison via ``crosscad_ir.baseline.compare``.
    """
    import json
    import tempfile
    from pathlib import Path
    from .crosscad.compiler import compile_ir_file, compile_ir_graph

    has_json = ir_json is not None and ir_json != ""
    has_file = ir_file is not None and ir_file != ""
    if not has_json and not has_file:
        return ErrorResponse([
            TextContent(
                type="text",
                text=json.dumps({
                    "ok": False,
                    "code": "IR_INVALID_INPUT",
                    "message": "Missing input: pass strictly one of ir_json or ir_file.",
                }),
            )
        ])
    if has_json and has_file:
        return ErrorResponse([
            TextContent(
                type="text",
                text=json.dumps({
                    "ok": False,
                    "code": "IR_INVALID_INPUT",
                    "message": "Conflicting inputs: pass strictly one of ir_json or ir_file, not both.",
                }),
            )
        ])

    cmd = _detect_server_freecadcmd()
    target = Path(output_fcstd) if output_fcstd else Path(tempfile.mkdtemp(prefix="fc_ir_")) / "model.FCStd"
    if has_file:
        res = compile_ir_file(
            Path(ir_file),
            target,
            package_root=Path(package_root) if package_root else None,
            freecadcmd=cmd,
            timeout=timeout,
            baseline_file=Path(baseline_file) if baseline_file else None,
            tier=tier,
        )
    else:
        if isinstance(ir_json, str):
            raw_text = ir_json.strip()
            try:
                graph = json.loads(raw_text)
            except json.JSONDecodeError as exc:
                looks_like_path = (
                    raw_text.lower().endswith(".json")
                    or (
                        not raw_text.startswith(("{", "["))
                        and ("\\" in raw_text or "/" in raw_text)
                    )
                    or (
                        len(raw_text) < 260
                        and "\n" not in raw_text
                        and not raw_text.startswith(("{", "["))
                        and Path(raw_text).is_file()
                    )
                )
                if looks_like_path:
                    return ErrorResponse([
                        TextContent(
                            type="text",
                            text=json.dumps({
                                "ok": False,
                                "code": "IR_INVALID_INPUT",
                                "message": (
                                    "ir_json expects a JSON object or inline JSON string, "
                                    "not a file path; pass ir_file=<path> instead."
                                ),
                            }),
                        )
                    ])
                return ErrorResponse([
                    TextContent(
                        type="text",
                        text=json.dumps({
                            "ok": False,
                            "code": "IR_INVALID_JSON",
                            "message": f"Invalid JSON passed to ir_json: {exc}",
                        }),
                    )
                ])
        else:
            graph = ir_json
        if not isinstance(graph, dict):
            return ErrorResponse([
                TextContent(
                    type="text",
                    text=json.dumps({
                        "ok": False,
                        "code": "IR_INVALID_INPUT",
                        "message": "ir_json must decode to a JSON object representing a CrossCAD-IR graph.",
                    }),
                )
            ])
        res = compile_ir_graph(
            graph,
            target,
            package_root=Path(package_root) if package_root else None,
            freecadcmd=cmd,
            timeout=timeout,
            baseline_file=Path(baseline_file) if baseline_file else None,
            tier=tier,
        )
    text = json.dumps(res, ensure_ascii=False, indent=2)
    if not res.get("ok"):
        return ErrorResponse([TextContent(type="text", text=text)])
    return [TextContent(type="text", text=text)]


@tool
def freecad_inspect_editable_parameters(
    ctx: Context,
    fcstd_path: str,
    timeout: PositiveTimeout = 60.0,
) -> ToolResponse:
    """List editable named constraints and driving dimensions in a saved .FCStd file."""
    import json
    from pathlib import Path
    from .crosscad.l4_edit import inspect_editable_parameters

    res = inspect_editable_parameters(Path(fcstd_path), freecadcmd=_detect_server_freecadcmd(), timeout=timeout)
    text = json.dumps(res, ensure_ascii=False, indent=2)
    if not res.get("ok"):
        return ErrorResponse([TextContent(type="text", text=text)])
    return [TextContent(type="text", text=text)]


@tool
def freecad_l4_edit_parameter(
    ctx: Context,
    fcstd_path: str,
    parameter: str,
    requested_value_m: float,
    expected_before_m: float | None = None,
    output_fcstd: str | None = None,
    timeout: PositiveTimeout = 120.0,
) -> ToolResponse:
    """Cold-start L4 edit with uniqueness/conflict guards and post-reload verification."""
    import json
    from pathlib import Path
    from .crosscad.l4_edit import l4_edit_parameter

    res = l4_edit_parameter(
        Path(fcstd_path),
        parameter,
        requested_value_m,
        expected_before_m=expected_before_m,
        output_fcstd=Path(output_fcstd) if output_fcstd else None,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    )
    text = json.dumps(res, ensure_ascii=False, indent=2)
    if not res.get("ok"):
        return ErrorResponse([TextContent(type="text", text=text)])
    return [TextContent(type="text", text=text)]


@tool
def freecad_export_ir(
    ctx: Context,
    fcstd_path: str,
    output_ir: str | None = None,
    timeout: PositiveTimeout = 60.0,
) -> ToolResponse:
    """Reverse-export a parametric .FCStd file to validated Layer 1 crosscad-ir/1.4."""
    import json
    from pathlib import Path
    from .crosscad.exporter import export_fcstd_to_ir

    res = export_fcstd_to_ir(
        Path(fcstd_path),
        out_ir=Path(output_ir) if output_ir else None,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    )
    text = json.dumps(res, ensure_ascii=False, indent=2)
    if not res.get("ok"):
        return ErrorResponse([TextContent(type="text", text=text)])
    return [TextContent(type="text", text=text)]


@tool
def freecad_verify_package(
    ctx: Context,
    package_dir: str,
    profile: str | None = None,
    strict_export: bool = True,
    strict_intent: bool = True,
    strict_fields: bool = True,
    check_dof: bool = True,
) -> ToolResponse:
    """Offline verify a crosscad-package/1 directory (schema, SHA-256, intent, fields, DOF)."""
    import json
    from .crosscad.package_gate import verify_crosscad_package

    res = verify_crosscad_package(
        package_dir,
        profile=profile,
        strict_export=strict_export,
        strict_intent=strict_intent,
        strict_fields=strict_fields,
        check_dof=check_dof,
    )
    text = json.dumps(res, ensure_ascii=False, indent=2)
    if not res.get("ok"):
        return ErrorResponse([TextContent(type="text", text=text)])
    return [TextContent(type="text", text=text)]


@tool
def freecad_dof_audit(
    ctx: Context,
    target_path: str,
    exclude_mates: list[str] | None = None,
    strict: bool = True,
) -> ToolResponse:
    """Zero-CAD offline 6-DOF instantaneous constraint and null-space audit for an assembly."""
    import json
    from .crosscad.package_gate import audit_crosscad_assembly_dof

    res = audit_crosscad_assembly_dof(
        target_path,
        exclude_mates=exclude_mates,
        strict=strict,
    )
    text = json.dumps(res, ensure_ascii=False, indent=2)
    if not res.get("ok"):
        return ErrorResponse([TextContent(type="text", text=text)])
    return [TextContent(type="text", text=text)]


def _parametric_reply(res: dict[str, Any]) -> ToolResponse:
    import json

    text = json.dumps(res, ensure_ascii=False, indent=2)
    if not res.get("ok"):
        return ErrorResponse([TextContent(type="text", text=text)])
    return [TextContent(type="text", text=text)]


@tool
def freecad_create_body(
    ctx: Context,
    fcstd_path: str,
    name: str = "Body",
    output_fcstd: str | None = None,
    timeout: PositiveTimeout = 60.0,
) -> ToolResponse:
    """Create a native PartDesign::Body in a .FCStd file with reloaded self-verification."""
    from pathlib import Path
    from .tools import create_body

    return _parametric_reply(create_body(
        Path(fcstd_path),
        name=name,
        output_fcstd=Path(output_fcstd) if output_fcstd else None,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    ))


@tool
def freecad_create_sketch(
    ctx: Context,
    fcstd_path: str,
    name: str,
    primitives: list[dict[str, Any]],
    body: str | None = None,
    plane: str = "XY_Plane",
    offset_mm: float = 0.0,
    face_near_mm: list[float] | None = None,
    output_fcstd: str | None = None,
    timeout: PositiveTimeout = 60.0,
) -> ToolResponse:
    """Create a constrained Sketcher::SketchObject on a datum plane or planar face anchor."""
    from pathlib import Path
    from .tools import create_sketch

    return _parametric_reply(create_sketch(
        Path(fcstd_path),
        name,
        primitives,
        body=body,
        plane=plane,
        offset_mm=offset_mm,
        face_near_mm=face_near_mm,
        output_fcstd=Path(output_fcstd) if output_fcstd else None,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    ))


@tool
def freecad_pad(
    ctx: Context,
    fcstd_path: str,
    sketch: str,
    length_mm: float | None = None,
    mode: str = "length",
    name: str = "Pad",
    body: str | None = None,
    symmetric: bool = False,
    reversed: bool = False,
    expect: dict[str, Any] | None = None,
    output_fcstd: str | None = None,
    timeout: PositiveTimeout = 60.0,
) -> ToolResponse:
    """Add a PartDesign::Pad feature (length or up_to_next) with reloaded numerical verification."""
    from pathlib import Path
    from .tools import pad

    return _parametric_reply(pad(
        Path(fcstd_path),
        sketch,
        length_mm,
        mode=mode,
        name=name,
        body=body,
        symmetric=symmetric,
        reversed=reversed,
        expect=expect,
        output_fcstd=Path(output_fcstd) if output_fcstd else None,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    ))


@tool
def freecad_pocket(
    ctx: Context,
    fcstd_path: str,
    sketch: str,
    mode: str = "length",
    length_mm: float | None = None,
    name: str = "Pocket",
    body: str | None = None,
    symmetric: bool = False,
    reversed: bool = False,
    expect: dict[str, Any] | None = None,
    output_fcstd: str | None = None,
    timeout: PositiveTimeout = 60.0,
) -> ToolResponse:
    """Add a PartDesign::Pocket cut (length or through_all) with reloaded verification."""
    from pathlib import Path
    from .tools import pocket

    return _parametric_reply(pocket(
        Path(fcstd_path),
        sketch,
        mode=mode,
        length_mm=length_mm,
        name=name,
        body=body,
        symmetric=symmetric,
        reversed=reversed,
        expect=expect,
        output_fcstd=Path(output_fcstd) if output_fcstd else None,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    ))


@tool
def freecad_revolve(
    ctx: Context,
    fcstd_path: str,
    sketch: str,
    axis: str = "V",
    angle_deg: float = 360.0,
    cut: bool = False,
    name: str = "Revolution",
    body: str | None = None,
    reversed: bool = False,
    expect: dict[str, Any] | None = None,
    output_fcstd: str | None = None,
    timeout: PositiveTimeout = 60.0,
) -> ToolResponse:
    """Add a PartDesign::Revolution or Groove (cut=True) feature with reloaded verification."""
    from pathlib import Path
    from .tools import revolve

    return _parametric_reply(revolve(
        Path(fcstd_path),
        sketch,
        axis=axis,
        angle_deg=angle_deg,
        cut=cut,
        name=name,
        body=body,
        reversed=reversed,
        expect=expect,
        output_fcstd=Path(output_fcstd) if output_fcstd else None,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    ))


@tool
def freecad_hole(
    ctx: Context,
    fcstd_path: str,
    sketch: str,
    diameter_mm: float,
    through: bool = True,
    depth_mm: float | None = None,
    counterbore_diameter_mm: float | None = None,
    counterbore_depth_mm: float | None = None,
    countersink_diameter_mm: float | None = None,
    countersink_angle_deg: float = 90.0,
    name: str = "Hole",
    body: str | None = None,
    reversed: bool = False,
    expect: dict[str, Any] | None = None,
    output_fcstd: str | None = None,
    timeout: PositiveTimeout = 60.0,
) -> ToolResponse:
    """Add a PartDesign::Hole (simple, counterbore, or countersink) with reloaded verification."""
    from pathlib import Path
    from .tools import hole

    return _parametric_reply(hole(
        Path(fcstd_path),
        sketch,
        diameter_mm,
        through=through,
        depth_mm=depth_mm,
        counterbore_diameter_mm=counterbore_diameter_mm,
        counterbore_depth_mm=counterbore_depth_mm,
        countersink_diameter_mm=countersink_diameter_mm,
        countersink_angle_deg=countersink_angle_deg,
        name=name,
        body=body,
        reversed=reversed,
        expect=expect,
        output_fcstd=Path(output_fcstd) if output_fcstd else None,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    ))


@tool
def freecad_fillet_chamfer(
    ctx: Context,
    fcstd_path: str,
    kind: Literal["fillet", "chamfer"],
    edge_near_mm: list[list[float]],
    size_mm: float,
    size2_mm: float | None = None,
    edge_kind: str | None = None,
    allow_critical_radius_backoff: bool = False,
    name: str | None = None,
    body: str | None = None,
    expect: dict[str, Any] | None = None,
    output_fcstd: str | None = None,
    timeout: PositiveTimeout = 60.0,
) -> ToolResponse:
    """Add a PartDesign::Fillet or Chamfer by 3D edge anchors; returns critical-radius diagnostics on failure."""
    from pathlib import Path
    from .tools import fillet_chamfer

    return _parametric_reply(fillet_chamfer(
        Path(fcstd_path),
        kind,
        edge_near_mm,
        size_mm,
        size2_mm=size2_mm,
        edge_kind=edge_kind,
        allow_critical_radius_backoff=allow_critical_radius_backoff,
        name=name,
        body=body,
        expect=expect,
        output_fcstd=Path(output_fcstd) if output_fcstd else None,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    ))


@tool
def freecad_sweep_or_shell(
    ctx: Context,
    fcstd_path: str,
    kind: Literal["pipe", "sweep", "thickness"],
    profile_sketch: str | None = None,
    spine_sketch: str | None = None,
    frenet: bool = False,
    solid: bool = True,
    boolean_op: str = "none",
    remove_face_near_mm: list[list[float]] | None = None,
    thickness_mm: float | None = None,
    inward: bool = True,
    name: str | None = None,
    body: str | None = None,
    expect: dict[str, Any] | None = None,
    output_fcstd: str | None = None,
    timeout: PositiveTimeout = 90.0,
) -> ToolResponse:
    """Add a PartDesign::AdditivePipe, Part::Sweep (helix/concentric ring supported), or Thickness shell."""
    from pathlib import Path
    from .tools import sweep_or_shell

    return _parametric_reply(sweep_or_shell(
        Path(fcstd_path),
        kind,
        profile_sketch=profile_sketch,
        spine_sketch=spine_sketch,
        frenet=frenet,
        solid=solid,
        boolean_op=boolean_op,
        remove_face_near_mm=remove_face_near_mm,
        thickness_mm=thickness_mm,
        inward=inward,
        name=name,
        body=body,
        expect=expect,
        output_fcstd=Path(output_fcstd) if output_fcstd else None,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    ))


@tool
def freecad_mirror(
    ctx: Context,
    fcstd_path: str,
    features: list[str] | None = None,
    plane: str = "XY_Plane",
    mode: str = "body",
    merge: bool = True,
    target_object: str | None = None,
    name: str = "Mirrored",
    body: str | None = None,
    expect: dict[str, Any] | None = None,
    output_fcstd: str | None = None,
    timeout: PositiveTimeout = 60.0,
) -> ToolResponse:
    """Mirror PartDesign features (advancing body.Tip) or a solid object across a datum plane."""
    from pathlib import Path
    from .tools import mirror

    return _parametric_reply(mirror(
        Path(fcstd_path),
        features=features,
        plane=plane,
        mode=mode,
        merge=merge,
        target_object=target_object,
        name=name,
        body=body,
        expect=expect,
        output_fcstd=Path(output_fcstd) if output_fcstd else None,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    ))


@tool
def freecad_helix(
    ctx: Context,
    fcstd_path: str,
    pitch_mm: float,
    height_mm: float,
    radius_mm: float,
    left_handed: bool = False,
    start_angle_deg: float = 0.0,
    origin_mm: list[float] | None = None,
    axis: list[float] | None = None,
    name: str = "Helix",
    output_fcstd: str | None = None,
    timeout: PositiveTimeout = 60.0,
) -> ToolResponse:
    """Create a native Part::Helix curve path with optional start angle, handedness, origin, and axis."""
    from pathlib import Path
    from .tools import helix

    return _parametric_reply(helix(
        Path(fcstd_path),
        pitch_mm,
        height_mm,
        radius_mm,
        left_handed=left_handed,
        start_angle_deg=start_angle_deg,
        origin_mm=origin_mm,
        axis=axis,
        name=name,
        output_fcstd=Path(output_fcstd) if output_fcstd else None,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    ))


@tool
def freecad_export_model(
    ctx: Context,
    fcstd_path: str,
    output_path: str,
    fmt: Literal["step", "stl"] = "step",
    body: str | None = None,
    timeout: PositiveTimeout = 60.0,
) -> ToolResponse:
    """Export a .FCStd Body or solid object to STEP or STL via isolated headless FreeCADCmd."""
    from pathlib import Path
    from .tools import export_model

    return _parametric_reply(export_model(
        Path(fcstd_path),
        Path(output_path),
        fmt=fmt,
        body=body,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    ))


@tool
def freecad_measure_body(
    ctx: Context,
    fcstd_path: str,
    body: str | None = None,
    expect: dict[str, Any] | None = None,
    baseline_path: str | None = None,
    tier: str = "core_strict",
    timeout: PositiveTimeout = 60.0,
) -> ToolResponse:
    """Measure volume, area, COM, optimal bbox, inertia, topology, and feature tree of a .FCStd body.

    When ``baseline_path`` is given, compares SI metrics via ``crosscad_ir.baseline.compare``
    (auto-flattening nested ``mass_properties`` from Layer 1 baselines).
    """
    from pathlib import Path
    from .tools import measure_body

    return _parametric_reply(measure_body(
        Path(fcstd_path),
        body=body,
        expect=expect,
        baseline_path=baseline_path,
        tier=tier,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    ))


@tool
def freecad_build_parametric_part(
    ctx: Context,
    fcstd_path: str,
    steps: list[dict[str, Any]],
    body: str | None = None,
    expect: dict[str, Any] | None = None,
    output_fcstd: str | None = None,
    dry_run: bool = False,
    timeout: PositiveTimeout = 120.0,
) -> ToolResponse:
    """Build a parametric part from structured steps with assertions and dry_run.

    Supported ops: create_body, create_sketch (kind/type: rectangle, circle, line, polyline,
    arc, arc_3point, slot, polygon, bspline), pad (length/up_to_next), pocket (length/through_all/up_to_next),
    revolve, groove, hole, fillet (allow_critical_radius_backoff), chamfer, pipe, sweep, helix, mirror,
    thickness, polar_pattern, linear_pattern, export_step, export_stl.
    """
    from pathlib import Path
    from .tools import build_parametric_part

    return _parametric_reply(build_parametric_part(
        Path(fcstd_path),
        steps,
        body=body,
        expect=expect,
        output_fcstd=Path(output_fcstd) if output_fcstd else None,
        dry_run=dry_run,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    ))


@tool
def freecad_assemble_parts(
    ctx: Context,
    output_fcstd: str,
    parts: list[dict[str, Any]],
    mates: list[dict[str, Any]] | None = None,
    clash_tol_mm3: float = 1e-3,
    transform_13_units: str = "mm",
    check_clashes: bool = True,
    wrap_in_part: bool = False,
    assembly_name: str = "Assembly",
    timeout: PositiveTimeout = 120.0,
) -> ToolResponse:
    """Assemble .FCStd parts using absolute placements (translation_mm/rotation_deg/rotation_rows, transform_13, or row-major transform_4x4 in mm or m via transform_13_units). Mates are stored as metadata only (not solved)."""
    from pathlib import Path
    from .tools import assemble_parts

    return _parametric_reply(assemble_parts(
        Path(output_fcstd),
        parts,
        mates=mates,
        clash_tol_mm3=clash_tol_mm3,
        transform_13_units=transform_13_units,
        check_clashes=check_clashes,
        wrap_in_part=wrap_in_part,
        assembly_name=assembly_name,
        freecadcmd=_detect_server_freecadcmd(),
        timeout=timeout,
    ))


@mcp.prompt()
def asset_creation_strategy() -> str:
    if state.restricted_mode:
        return ("Use create_document, create_object, edit_object and delete_object. "
                "Restricted mode permits only native Part::Box, Cylinder, Cone, Sphere and Torus "
                "with numeric dimensions, Label and structured Placement. Use only documents "
                "returned by list_documents. Python, file loading and solvers are unavailable.")
    return ASSET_CREATION_STRATEGY


def _validate_host(value: str) -> str:
    """Validate that *value* is a valid IP address or hostname.

    Used as the ``type`` callback for the ``--host`` argparse argument.
    Raises ``argparse.ArgumentTypeError`` on invalid input.
    """
    import argparse

    import validators

    if validators.ipv6(value):
        raise argparse.ArgumentTypeError("IPv6 is not supported by the addon listener; use IPv4 or a hostname resolving to IPv4")
    if validators.ipv4(value) or validators.hostname(value):
        return value
    raise argparse.ArgumentTypeError(
        f"Invalid host: '{value}'. Must be a valid IPv4 address or hostname."
    )


def main() -> None:
    """Run the MCP server"""
    import argparse
    import os

    parser = argparse.ArgumentParser()
    parser.add_argument("--version", action="version", version=f"freecad-mcp {__version__}")
    parser.add_argument("--restricted", action="store_true", help="Disable Python/headless/FEM and require an owner-configured restricted FreeCAD addon")
    parser.add_argument("--only-text-feedback", action="store_true", help="Only return text feedback")
    parser.add_argument("--host", type=_validate_host, default="localhost", help="Host address of the FreeCAD RPC server to connect to (default: localhost)")
    parser.add_argument(
        "--auth-token",
        default=None,
        help="Auth token the FreeCAD RPC server requires (falls back to the "
        "FREECAD_MCP_TOKEN environment variable, which is preferable because "
        "other users can read command-line arguments; omit if the addon has "
        "no token set)",
    )
    parser.add_argument("--freecadcmd", default=None, help="Command that starts headless FreeCAD for execute_code_headless, e.g. 'flatpak run --command=freecadcmd org.freecad.FreeCAD' (default: auto-detect PATH, then Flatpak)")
    parser.add_argument(
        "--transport",
        choices=["stdio", "streamable-http", "sse"],
        default="stdio",
        help="How MCP clients connect to this server (default: stdio). HTTP modes "
        "listen on loopback only unless --listen-host says otherwise.",
    )
    parser.add_argument("--listen-host", type=parse_listen_host, default=None, help=f"Address to listen on for HTTP transports (default: {DEFAULT_LISTEN_HOST}). A non-loopback address requires a listen token.")
    parser.add_argument("--listen-port", type=parse_listen_port, default=None, help=f"Port to listen on for HTTP transports (default: {DEFAULT_LISTEN_PORT})")
    parser.add_argument(
        "--listen-token",
        default=None,
        help="Bearer token HTTP clients must send (falls back to the "
        "FREECAD_MCP_LISTEN_TOKEN environment variable, which is preferable "
        "because other users can read command-line arguments). Required when "
        "listening on a non-loopback address.",
    )
    parser.add_argument(
        "--allowed-host",
        action="append",
        default=[],
        metavar="HOST[:PORT]",
        help="Extra Host header value to accept for HTTP transports (repeatable). "
        "Loopback names are always accepted.",
    )
    parser.add_argument(
        "--allow-insecure-remote",
        action="store_true",
        default=os.environ.get("FREECAD_MCP_ALLOW_INSECURE_REMOTE") == "1",
        help="Allow listening on a non-loopback address without a token. Intended "
        "for containers whose published port is restricted to the host's loopback "
        "(-p 127.0.0.1:PORT:PORT). Also enabled by FREECAD_MCP_ALLOW_INSECURE_REMOTE=1.",
    )
    args = parser.parse_args()
    restricted_env = os.environ.get("FREECAD_MCP_RESTRICTED", "0")
    if restricted_env not in {"0", "1"}:
        parser.error("FREECAD_MCP_RESTRICTED must be 0 or 1")
    configure_restricted_mode(args.restricted or restricted_env == "1")
    listen_token = args.listen_token or os.environ.get("FREECAD_MCP_LISTEN_TOKEN") or None
    if args.transport == "stdio":
        given = [
            flag
            for flag, value in (
                ("--listen-host", args.listen_host),
                ("--listen-port", args.listen_port),
                ("--listen-token", args.listen_token),
                ("--allowed-host", args.allowed_host),
                ("--allow-insecure-remote", args.allow_insecure_remote),
            )
            if value
        ]
        if given:
            parser.error(f"{', '.join(given)} only apply to --transport streamable-http or sse")
    listen_host = args.listen_host or DEFAULT_LISTEN_HOST
    listen_port = args.listen_port or DEFAULT_LISTEN_PORT
    if args.transport != "stdio":
        try:
            validate_listen_config(listen_host, listen_token, args.allow_insecure_remote)
        except UnsafeListenConfigError as e:
            parser.error(str(e))
    state.only_text_feedback = args.only_text_feedback
    state.rpc_host = args.host
    state.auth_token = args.auth_token or os.environ.get("FREECAD_MCP_TOKEN") or None
    from .headless import parse_command
    state.freecadcmd = parse_command(args.freecadcmd)
    logger.info(f"Only text feedback: {state.only_text_feedback}")
    logger.info(f"Connecting to FreeCAD RPC server at: {state.rpc_host}")
    if state.auth_token:
        logger.info("Auth token configured for RPC connection")
    if args.transport == "stdio":
        mcp.run()
    else:
        run_http(mcp, args.transport, listen_host, listen_port, listen_token, args.allowed_host, args.allow_insecure_remote)
