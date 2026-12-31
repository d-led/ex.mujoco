#!/usr/bin/env -S uv run --quiet --script
# /// script
# requires-python = ">=3.11"
# dependencies = ["libclang"]
# ///
"""MuJoCo's function declarations, as libclang reads them.

Prints one JSON document on stdout:

    {"functions": [
      {"name": "mj_forward", "variadic": false,
       "returns": {"spelling": "void", "canonical": "void"},
       "parameters": [
         {"name": "m", "spelling": "const mjModel *",
          "canonical": "const struct mjModel_ *", "array": null}]}]}

`spelling` is the type as the header writes it, `canonical` is what it means
once typedefs are resolved — `mjfLogHandler` is a `void (*)(const struct
mjLogMessage_ *)`, a `mjrRect` argument is a `struct mjrRect_` by value, a
`const mjtNum vec[3]` is a `const double[3]`. `array` is the extent of an
array-typed parameter, or null.

This is the scan that runs on a developer's machine. It reads the headers the
build fetched, and the output is merged into `c_src/api.json` by
`mix ex_mujoco.scan`; `mix ex_mujoco.gen` never runs it.
"""

import json
import os
import re
import subprocess
import sys
import tempfile

from clang import cindex
from clang.cindex import CursorKind, Index, TypeKind

FUNCTION_NAME = re.compile(r"^(mj|mjc|mjd|mjf|mjp|mjr|mjs|mju|mjv|mjui)_")
ARRAY_KINDS = (TypeKind.CONSTANTARRAY, TypeKind.INCOMPLETEARRAY, TypeKind.VARIABLEARRAY)


def output(*command):
    """What `command` prints, or None when it cannot be run."""
    try:
        result = subprocess.run(command, capture_output=True, text=True)
    except OSError:
        return None

    return result.stdout.strip() if result.returncode == 0 else None


def resource_dir():
    """A clang's own headers — `stdbool.h`, `stdarg.h` — which the wheel lacks.

    The libclang wheel ships the library and nothing else, so the builtin
    headers come from whatever clang this machine has installed.
    """
    candidates = [os.environ.get("LIBCLANG_RESOURCE_DIR")]
    candidates.append(output("clang", "-print-resource-dir"))

    for candidate in candidates:
        if candidate and os.path.exists(os.path.join(candidate, "include", "stdbool.h")):
            return candidate

    return None


def compile_args(include_dir):
    """The flags a C compiler needs to read `mujoco/mujoco.h` on this machine."""
    args = ["-x", "c", "-I", include_dir, "-w"]

    if sys.platform == "darwin":
        # The libclang wheel brings no C library headers; the SDK has them.
        sdk = output("xcrun", "--show-sdk-path")
        if sdk:
            args += ["-isysroot", sdk]

    builtin = resource_dir()
    if builtin:
        args += ["-resource-dir", builtin]

    return args


def type_fact(clang_type):
    array = None

    if clang_type.kind in ARRAY_KINDS:
        extent = clang_type.get_array_size()
        array = str(extent) if extent > 0 else None

    return {
        "spelling": clang_type.spelling,
        "canonical": clang_type.get_canonical().spelling,
        "array": array,
    }


def function_fact(cursor):
    return {
        "name": cursor.spelling,
        "variadic": cursor.type.is_function_variadic(),
        "returns": type_fact(cursor.type.get_result()),
        "parameters": [
            {"name": argument.spelling or None, **type_fact(argument.type)}
            for argument in cursor.get_arguments()
        ],
    }


def declarations(include_dir):
    with tempfile.NamedTemporaryFile("w", suffix=".c") as shim:
        shim.write("#include <mujoco/mujoco.h>\n")
        shim.flush()

        unit = Index.create().parse(
            shim.name,
            args=compile_args(include_dir),
            options=cindex.TranslationUnit.PARSE_SKIP_FUNCTION_BODIES,
        )

    errors = [
        str(diagnostic)
        for diagnostic in unit.diagnostics
        if diagnostic.severity >= cindex.Diagnostic.Error
    ]

    if errors:
        sys.exit(
            "clang could not read the headers:\n  " + "\n  ".join(errors[:10])
        )

    functions = {}

    for cursor in unit.cursor.get_children():
        if cursor.kind != CursorKind.FUNCTION_DECL or not cursor.location.file:
            continue
        if not FUNCTION_NAME.match(cursor.spelling):
            continue
        functions.setdefault(cursor.spelling, function_fact(cursor))

    return list(functions.values())


def main(argv):
    if len(argv) != 2:
        sys.exit("usage: scan_headers.py <mujoco-include-dir>")

    print(json.dumps({"functions": declarations(argv[1])}, indent=None))


if __name__ == "__main__":
    main(sys.argv)
