"""AST-based argparse option extractor for runnable robot scripts.

Inspects ``parser.add_argument(...)`` calls statically without importing target
scripts (so hardware modules are never touched during option discovery).
"""

from __future__ import annotations

import ast
from pathlib import Path
from typing import Any

MAP_STREET_SCRIPT = "scripts/map_street.py"
COLLECT_STREET_SCRIPT = "scripts/collect_street.py"
MAP_STREET_DEMO_OPTIONS = ("--scenario", "--budget", "--start-at-entrance")
MAP_STREET_LIVE_OPTIONS = ("--s1", "--s2", "--traverse", "--time-limit")

MAX_NARGS_COUNT = 8


def _resolve_ast_value(node: ast.AST, constants: dict[str, Any]) -> tuple[bool, Any]:
    """Safely evaluate simple literal/constant AST nodes."""
    if isinstance(node, ast.Constant):
        if isinstance(node.value, (str, int, float, bool)) or node.value is None:
            return True, node.value
        return False, None

    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.UAdd)):
        ok, val = _resolve_ast_value(node.operand, constants)
        if ok and isinstance(val, (int, float)) and not isinstance(val, bool):
            return True, (-val if isinstance(node.op, ast.USub) else +val)
        return False, None

    if isinstance(node, ast.Name):
        if node.id in constants:
            return True, constants[node.id]
        return False, None

    if isinstance(node, (ast.List, ast.Tuple, ast.Set)):
        items = []
        for elt in node.elts:
            ok, val = _resolve_ast_value(elt, constants)
            if not ok:
                return False, None
            items.append(val)
        return True, items

    if isinstance(node, ast.Dict):
        out = {}
        for k, v in zip(node.keys, node.values):
            if k is None:
                return False, None
            ok_k, vk = _resolve_ast_value(k, constants)
            ok_v, vv = _resolve_ast_value(v, constants)
            if not (ok_k and ok_v):
                return False, None
            out[vk] = vv
        return True, out

    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
        if node.func.id in ("list", "tuple", "sorted") and len(node.args) == 1 and not node.keywords:
            ok, val = _resolve_ast_value(node.args[0], constants)
            if ok and isinstance(val, (list, tuple, dict)):
                items = list(val.keys()) if isinstance(val, dict) else list(val)
                if node.func.id == "sorted":
                    try:
                        items = sorted(items)
                    except TypeError:
                        pass
                return True, items

    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
        if node.func.attr == "keys" and not node.args and not node.keywords:
            ok, val = _resolve_ast_value(node.func.value, constants)
            if ok and isinstance(val, dict):
                return True, list(val.keys())

    return False, None


def _collect_module_constants(tree: ast.Module) -> dict[str, Any]:
    """Collect simple module-level constant assignments for resolving choices/defaults."""
    constants: dict[str, Any] = {}
    for stmt in tree.body:
        if isinstance(stmt, ast.Assign) and len(stmt.targets) == 1:
            target = stmt.targets[0]
            if isinstance(target, ast.Name):
                ok, val = _resolve_ast_value(stmt.value, constants)
                if ok:
                    constants[target.id] = val
        elif isinstance(stmt, ast.AnnAssign) and stmt.value is not None:
            if isinstance(stmt.target, ast.Name):
                ok, val = _resolve_ast_value(stmt.value, constants)
                if ok:
                    constants[stmt.target.id] = val
    return constants


def _is_argparse_suppress(node: ast.AST) -> bool:
    return (
        isinstance(node, ast.Attribute)
        and node.attr == "SUPPRESS"
    ) or (
        isinstance(node, ast.Name)
        and node.id == "SUPPRESS"
    )


def _extract_option(call: ast.Call, constants: dict[str, Any]) -> dict[str, Any] | None:
    """Convert an ``add_argument(...)`` AST Call into a normalized option dict."""
    flags: list[str] = []
    for arg in call.args:
        ok, val = _resolve_ast_value(arg, constants)
        if ok and isinstance(val, str) and val.startswith("-"):
            flags.append(val)

    if not flags:
        return None

    long_flags = [f for f in flags if f.startswith("--")]
    primary_name = long_flags[0] if long_flags else flags[0]

    kw: dict[str, ast.AST] = {
        k.arg: k.value for k in call.keywords if k.arg is not None
    }

    action = None
    if "action" in kw:
        ok, val = _resolve_ast_value(kw["action"], constants)
        if ok and isinstance(val, str):
            action = val

    if action in ("help", "version"):
        return None

    kind = "text"
    number_type = ""
    choices: list[str] = []
    count = 1
    default: Any = None
    has_default = False

    if "default" in kw:
        if not _is_argparse_suppress(kw["default"]):
            ok, val = _resolve_ast_value(kw["default"], constants)
            if ok and not isinstance(val, dict):
                default = val
                has_default = True

    if action in ("store_true", "store_false", "count"):
        kind = "flag"
        count = 0
        if not has_default:
            default = True if action == "store_false" else False
    else:
        if "choices" in kw:
            ok, val = _resolve_ast_value(kw["choices"], constants)
            if ok and isinstance(val, (list, tuple)):
                choices = [str(item) for item in val]
                if choices:
                    kind = "choice"

        if kind != "choice" and "type" in kw:
            type_node = kw["type"]
            if isinstance(type_node, ast.Name) and type_node.id in ("int", "float"):
                kind = "number"
                number_type = type_node.id

        if "nargs" in kw:
            ok, val = _resolve_ast_value(kw["nargs"], constants)
            if ok and isinstance(val, int) and not isinstance(val, bool):
                if 1 <= val <= MAX_NARGS_COUNT:
                    count = val

    required = False
    if "required" in kw:
        ok, val = _resolve_ast_value(kw["required"], constants)
        if ok:
            required = bool(val)

    help_text = ""
    if "help" in kw and not _is_argparse_suppress(kw["help"]):
        ok, val = _resolve_ast_value(kw["help"], constants)
        if ok and isinstance(val, str):
            help_text = val

    metavar = ""
    if "metavar" in kw:
        ok, val = _resolve_ast_value(kw["metavar"], constants)
        if ok:
            if isinstance(val, str):
                metavar = val
            elif isinstance(val, list):
                metavar = [str(x) for x in val]

    dest = primary_name.lstrip("-").replace("-", "_")
    if "dest" in kw:
        ok, val = _resolve_ast_value(kw["dest"], constants)
        if ok and isinstance(val, str):
            dest = val

    return {
        "name": primary_name,
        "flags": flags,
        "dest": dest,
        "kind": kind,
        "choices": choices,
        "count": count,
        "default": default,
        "required": required,
        "help": help_text,
        "metavar": metavar,
        "number_type": number_type,
    }


def parse_script_options(script_path: Path | str) -> list[dict[str, Any]]:
    """Parse ``add_argument`` options from a Python script via AST."""
    path = Path(script_path)
    try:
        source = path.read_text(encoding="utf-8")
        tree = ast.parse(source, filename=str(path))
    except (OSError, SyntaxError, UnicodeDecodeError):
        return []

    constants = _collect_module_constants(tree)
    options: list[dict[str, Any]] = []
    seen_names: set[str] = set()

    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute)
            and node.func.attr == "add_argument"
        ):
            opt = _extract_option(node, constants)
            if opt is not None and opt["name"] not in seen_names:
                seen_names.add(opt["name"])
                options.append(opt)

    return options


def panel_options(
    script_rel: str,
    script_path: Path | str,
    simulate: bool = False,
) -> list[dict[str, Any]]:
    """Return UI-filtered script options for the given script and mode."""
    options = parse_script_options(script_path)
    if script_rel == COLLECT_STREET_SCRIPT:
        labels = {"--s1": "s1 · Left entrance point", "--s2": "s2 · Right entrance point",
                  "--d1": "d1 · Rear left at drop-off", "--d2": "d2 · Rear right at drop-off"}
        return [{**option, "label": labels[option["name"]]}
                if option["name"] in labels else option for option in options]
    if script_rel != MAP_STREET_SCRIPT:
        return options

    allowed = MAP_STREET_DEMO_OPTIONS if simulate else MAP_STREET_LIVE_OPTIONS
    by_name = {opt["name"]: opt for opt in options}
    labels = {"--s1": "s1 · Left entrance point", "--s2": "s2 · Right entrance point"}
    return [
        {**by_name[name], "label": labels[name]} if name in labels else by_name[name]
        for name in allowed if name in by_name
    ]
