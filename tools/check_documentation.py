"""Fail when repository source declarations lack required documentation.

This lightweight coverage check deliberately verifies presence, not prose
quality. Python is parsed with the standard-library AST. Native C++ checks use
the repository's narrow declaration conventions rather than pretending that a
regular expression is a complete C++ parser.
"""

import ast
import pathlib
import re
import sys

REPOSITORY = pathlib.Path(__file__).resolve().parents[1]
PYTHON_ROOTS = (
    "python",
    "tests",
    "config/tests",
    "contracts/tests/python",
    "apps",
    "tools",
)
CPP_PUBLIC_ROOTS = (
    REPOSITORY / "controller/native/core/include",
    REPOSITORY / "hardware/beaglebone_blue/runtime/include",
)
CPP_TEST_ROOTS = (
    REPOSITORY / "controller/native/core/tests",
    REPOSITORY / "hardware/beaglebone_blue/runtime/tests",
)
CPP_TYPE = re.compile(r"^\s*(?:class|struct|enum class)\s+[A-Za-z_]\w*")
CPP_FUNCTION = re.compile(
    r"^(?: {4})?(?:static\s+)?(?:constexpr\s+)?(?:explicit\s+)?"
    r"(?:[A-Za-z_]\w*(?:::\w+)*(?:<[^;{}]+>)?(?:\s*[&*])?\s+)?"
    r"(?P<name>~?[A-Za-z_]\w*)\s*\("
)
CPP_TEST_FUNCTION = re.compile(
    r"^(?:[A-Za-z_]\w*(?:::\w+)*(?:[&*])?\s+)+([A-Za-z_]\w*)\s*\("
)


def _python_files():
    """Yield maintained Python sources while excluding generated build trees."""
    for relative_root in PYTHON_ROOTS:
        root = REPOSITORY / relative_root
        if root.is_file() and root.suffix == ".py":
            yield root
        elif root.exists():
            yield from root.rglob("*.py")


def _check_python(path):
    """Require module and public declaration docstrings using Python's AST."""
    errors = []
    tree = ast.parse(path.read_text(), filename=str(path))
    if ast.get_docstring(tree, clean=False) is None:
        errors.append(f"{path.relative_to(REPOSITORY)}:1: missing module docstring")
    for node in ast.walk(tree):
        if not isinstance(node, (ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            continue
        # Private helpers are exempt unless they are tests: test documentation
        # is required because the behavioral reason is rarely obvious from a
        # test name alone.
        if node.name.startswith("_") and not node.name.startswith("test_"):
            continue
        if ast.get_docstring(node, clean=False) is None:
            kind = "class" if isinstance(node, ast.ClassDef) else "function"
            errors.append(
                f"{path.relative_to(REPOSITORY)}:{node.lineno}: "
                f"public {kind} {node.name!r} lacks a docstring"
            )
    return errors


def _has_leading_cpp_comment(lines, index):
    """Return whether the closest preceding nonblank line is a C++ comment."""
    cursor = index - 1
    while cursor >= 0 and not lines[cursor].strip():
        cursor -= 1
    if cursor < 0:
        return False
    previous = lines[cursor].strip()
    return previous.startswith("//") or previous.endswith("*/")


def _check_cpp_types(path):
    """Require adjacent explanations for native-core types and API functions."""
    errors = []
    lines = path.read_text().splitlines()
    for index, line in enumerate(lines):
        if CPP_TYPE.match(line) and not _has_leading_cpp_comment(lines, index):
            errors.append(
                f"{path.relative_to(REPOSITORY)}:{index + 1}: "
                "C++ type lacks an adjacent leading comment"
            )
        function = CPP_FUNCTION.match(line)
        if (
            function
            and not line.lstrip().startswith("return ")
            and not line.lstrip().startswith("alignas(")
            and not function.group("name").startswith("~")
            and function.group("name") not in {"return", "static_assert"}
            and not _has_leading_cpp_comment(lines, index)
        ):
            errors.append(
                f"{path.relative_to(REPOSITORY)}:{index + 1}: C++ function "
                f"{function.group('name')!r} lacks an adjacent leading comment"
            )
    return errors


def _check_cpp_test_functions(path):
    """Require every free native-test function to explain its protected behavior."""
    errors = []
    lines = path.read_text().splitlines()
    for index, line in enumerate(lines):
        # Native tests use unindented free functions. Excluding indented lines
        # avoids interpreting control statements and method calls as functions.
        if line != line.lstrip():
            continue
        match = CPP_TEST_FUNCTION.match(line)
        if match and not _has_leading_cpp_comment(lines, index):
            errors.append(
                f"{path.relative_to(REPOSITORY)}:{index + 1}: native test/helper "
                f"{match.group(1)!r} lacks an adjacent leading comment"
            )
    return errors


def main():
    """Check documentation coverage and return a process-compatible status."""
    errors = []
    for path in sorted(set(_python_files())):
        errors.extend(_check_python(path))
    for root in CPP_PUBLIC_ROOTS:
        for path in sorted(root.rglob("*.hpp")):
            errors.extend(_check_cpp_types(path))
    for root in CPP_TEST_ROOTS:
        for path in sorted(root.rglob("*.cpp")):
            errors.extend(_check_cpp_test_functions(path))
    if errors:
        print("Documentation coverage check failed:", file=sys.stderr)
        for error in errors:
            print(f"  {error}", file=sys.stderr)
        return 1
    print("Documentation coverage check passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
