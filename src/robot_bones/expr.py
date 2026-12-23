"""Safe arithmetic expressions for spec files, e.g. ``1.4 * thigh_len``."""

from __future__ import annotations

import ast
import math
import operator as op

_FUNCS = {
    "sin": math.sin,
    "cos": math.cos,
    "tan": math.tan,
    "atan2": math.atan2,
    "asin": math.asin,
    "acos": math.acos,
    "atan": math.atan,
    "sqrt": math.sqrt,
    "abs": abs,
    "min": min,
    "max": max,
    "radians": math.radians,
    "degrees": math.degrees,
    "hypot": math.hypot,
}
_CONSTS = {"pi": math.pi}
_BIN = {
    ast.Add: op.add,
    ast.Sub: op.sub,
    ast.Mult: op.mul,
    ast.Div: op.truediv,
    ast.Pow: op.pow,
    ast.Mod: op.mod,
    ast.FloorDiv: op.floordiv,
}
_UNARY = {ast.UAdd: op.pos, ast.USub: op.neg}


class ExprError(ValueError):
    pass


def _ev(node, env):
    if isinstance(node, ast.Constant):
        if isinstance(node.value, (int, float)) and not isinstance(node.value, bool):
            return float(node.value)
        raise ExprError(f"unsupported constant {node.value!r}")
    if isinstance(node, ast.Name):
        if node.id in env:
            return float(env[node.id])
        if node.id in _CONSTS:
            return _CONSTS[node.id]
        raise ExprError(f"unknown name '{node.id}'")
    if isinstance(node, ast.BinOp) and type(node.op) in _BIN:
        return _BIN[type(node.op)](_ev(node.left, env), _ev(node.right, env))
    if isinstance(node, ast.UnaryOp) and type(node.op) in _UNARY:
        return _UNARY[type(node.op)](_ev(node.operand, env))
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id in _FUNCS:
        if node.keywords:
            raise ExprError("keyword arguments are not supported")
        return float(_FUNCS[node.func.id](*[_ev(a, env) for a in node.args]))
    raise ExprError(f"unsupported expression element: {ast.dump(node)[:60]}")


def evaluate(expr, env) -> float:
    """Evaluate a number or an arithmetic expression string against ``env``."""
    if isinstance(expr, bool):
        raise ExprError("booleans are not numbers")
    if isinstance(expr, (int, float)):
        return float(expr)
    try:
        tree = ast.parse(str(expr), mode="eval")
    except SyntaxError as e:
        raise ExprError(f"cannot parse '{expr}': {e.msg}") from None
    try:
        return float(_ev(tree.body, env))
    except ExprError as e:
        raise ExprError(f"in '{expr}': {e}") from None


def evaluate_vec(v, env, n=3):
    if not isinstance(v, (list, tuple)) or len(v) != n:
        raise ExprError(f"expected a list of {n} numbers/expressions, got {v!r}")
    return [evaluate(x, env) for x in v]
