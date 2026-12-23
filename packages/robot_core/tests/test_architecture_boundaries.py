"""
ARCH-01: Layer 1 (`robot_core`) 静态架构依赖边界检查。

仅使用 Python 标准库 `ast` + `unittest`，递归扫描 `packages/robot_core/robot_core`
下全部 `.py` 文件（包含顶层以及函数、类方法、分支、异常处理等任意作用域内的静态
`import` 与 `from ... import ...`）：
  - 禁止新增任何顶层首段为 `studio`、`apps`、`projects`、`shared` 的静态依赖；
  - Studio 依赖允许列表已清空，禁止新增；
  - 按完整模块首段判断（不误报 `studio_*`、`shared_*` 等无关同名前缀或非首段同名模块）。
"""

from __future__ import annotations

import ast
import tempfile
import unittest
from dataclasses import dataclass
from pathlib import Path
from typing import FrozenSet, List, Optional, Sequence, Tuple


PACKAGE_ROOT: Path = Path(__file__).resolve().parents[1]
ROBOT_CORE_SOURCE_DIR: Path = PACKAGE_ROOT / "robot_core"
REPO_ROOT: Optional[Path] = (
    PACKAGE_ROOT.parents[1] if len(PACKAGE_ROOT.parents) >= 2 else None
)

FORBIDDEN_TOP_LEVEL_PACKAGES: FrozenSet[str] = frozenset(
    {
        "studio",
        "apps",
        "projects",
        "shared",
    }
)

# 迁移前历史 studio 依赖暂存上限（允许减少，禁止新增）。
# 格式：(相对于 packages/robot_core/robot_core 的 POSIX 路径, 完整模块名)
ALLOWED_LEGACY_STUDIO_IMPORTS: FrozenSet[Tuple[str, str]] = frozenset()


@dataclass(frozen=True)
class StaticImportRef:
    """单条静态导入 AST 扫描记录。"""

    rel_path: str
    lineno: int
    col_offset: int
    module: str
    statement_kind: str  # "import" | "from"

    @property
    def top_level(self) -> str:
        return self.module.split(".", 1)[0]

    @property
    def key(self) -> Tuple[str, str]:
        return (self.rel_path, self.module)


def iter_python_files(root: Path) -> List[Path]:
    """递归列出 root 下全部 .py 文件（跳过 __pycache__，按 POSIX 相对路径排序）。"""
    if not root.is_dir():
        raise FileNotFoundError(f"扫描目录不存在: {root}")
    files = [
        path
        for path in root.rglob("*.py")
        if path.is_file() and "__pycache__" not in path.relative_to(root).parts
    ]
    files.sort(key=lambda p: p.relative_to(root).as_posix())
    return files


def scan_source_imports(
    source: str,
    rel_path: str,
    filename: Optional[str] = None,
) -> List[StaticImportRef]:
    """使用 AST 扫描单个源码文本内所有静态绝对导入（包含函数/嵌套作用域内导入）。"""
    tree = ast.parse(source, filename=filename or rel_path)
    refs: List[StaticImportRef] = []

    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                module_name = alias.name.strip()
                if not module_name:
                    continue
                lineno = getattr(alias, "lineno", None) or node.lineno
                col = getattr(alias, "col_offset", None)
                col_offset = node.col_offset if col is None else col
                refs.append(
                    StaticImportRef(
                        rel_path=rel_path,
                        lineno=int(lineno),
                        col_offset=int(col_offset),
                        module=module_name,
                        statement_kind="import",
                    )
                )
        elif isinstance(node, ast.ImportFrom):
            # 相对导入（level > 0）始终解析在当前包内部，不属于外部顶层依赖。
            if node.level != 0 or not node.module:
                continue
            module_name = node.module.strip()
            if not module_name:
                continue
            refs.append(
                StaticImportRef(
                    rel_path=rel_path,
                    lineno=int(node.lineno),
                    col_offset=int(node.col_offset),
                    module=module_name,
                    statement_kind="from",
                )
            )

    refs.sort(
        key=lambda r: (
            r.rel_path,
            r.lineno,
            r.col_offset,
            r.module,
            r.statement_kind,
        )
    )
    return refs


def scan_directory_imports(root: Path) -> List[StaticImportRef]:
    """递归扫描目录下所有 .py 文件的静态绝对导入。"""
    all_refs: List[StaticImportRef] = []
    for py_file in iter_python_files(root):
        rel_path = py_file.relative_to(root).as_posix()
        source = py_file.read_text(encoding="utf-8-sig")
        all_refs.extend(
            scan_source_imports(source, rel_path=rel_path, filename=str(py_file))
        )
    return all_refs


def find_boundary_violations(
    root: Path,
    *,
    forbidden_top_levels: FrozenSet[str] = FORBIDDEN_TOP_LEVEL_PACKAGES,
    allowed_legacy: FrozenSet[Tuple[str, str]] = ALLOWED_LEGACY_STUDIO_IMPORTS,
) -> List[StaticImportRef]:
    """
    找出目录中所有违反边界约束的新增静态导入。

    规则：
      1. 仅检查完整顶层首段（`module.split(".", 1)[0]`）命中 `forbidden_top_levels` 的静态绝对导入；
      2. 若 `(rel_path, module)` 位于 `allowed_legacy` 暂存上限内则放行；
      3. `allowed_legacy` 中的条目允许在源码中被删减，不构成失败。
    """
    violations: List[StaticImportRef] = []
    for ref in scan_directory_imports(root):
        if ref.top_level not in forbidden_top_levels:
            continue
        if ref.key in allowed_legacy:
            continue
        violations.append(ref)
    return violations


def format_violations(
    violations: Sequence[StaticImportRef],
    root: Path,
    *,
    display_base: Optional[Path] = None,
) -> str:
    """格式化可定位路径与行号的违规报告。"""
    lines = [
        "检测到 robot_core 新增违禁静态依赖（禁止来自 apps/projects/shared/studio）："
    ]
    for ref in violations:
        abs_path = root / Path(ref.rel_path)
        display_path = ref.rel_path
        if display_base is not None:
            try:
                display_path = abs_path.relative_to(display_base).as_posix()
            except ValueError:
                display_path = ref.rel_path
        lines.append(
            f"  - {display_path}:{ref.lineno} [{ref.statement_kind}] "
            f"-> {ref.module} (top-level='{ref.top_level}')"
        )
    return "\n".join(lines)


class TestRobotCoreArchitectureBoundaries(unittest.TestCase):
    """校验真实 `packages/robot_core/robot_core` 源码树的静态依赖边界。"""

    def test_source_tree_exists_and_non_empty(self) -> None:
        self.assertTrue(
            ROBOT_CORE_SOURCE_DIR.is_dir(),
            f"未找到 robot_core 源码目录: {ROBOT_CORE_SOURCE_DIR}",
        )
        py_files = iter_python_files(ROBOT_CORE_SOURCE_DIR)
        rel_paths = {p.relative_to(ROBOT_CORE_SOURCE_DIR).as_posix() for p in py_files}
        self.assertGreater(len(rel_paths), 0, "robot_core 源码目录下未扫描到任何 .py 文件")
        self.assertIn("__init__.py", rel_paths)
        self.assertIn("platform.py", rel_paths)

    def test_allowlist_format_is_valid(self) -> None:
        for rel_path, module_name in ALLOWED_LEGACY_STUDIO_IMPORTS:
            self.assertNotIn("\\", rel_path, f"暂存上限应使用 POSIX 路径: {rel_path}")
            self.assertFalse(
                Path(rel_path).is_absolute(),
                f"暂存上限应为相对路径: {rel_path}",
            )
            self.assertTrue(rel_path.endswith(".py"), f"暂存上限应指向 .py 文件: {rel_path}")
            top_level = module_name.split(".", 1)[0]
            self.assertIn(
                top_level,
                FORBIDDEN_TOP_LEVEL_PACKAGES,
                f"暂存上限条目首段不属于受控顶层包: {(rel_path, module_name)}",
            )

    def test_no_new_forbidden_static_imports_in_robot_core(self) -> None:
        violations = find_boundary_violations(
            ROBOT_CORE_SOURCE_DIR,
            forbidden_top_levels=FORBIDDEN_TOP_LEVEL_PACKAGES,
            allowed_legacy=ALLOWED_LEGACY_STUDIO_IMPORTS,
        )
        self.assertEqual(
            violations,
            [],
            msg=format_violations(
                violations,
                ROBOT_CORE_SOURCE_DIR,
                display_base=REPO_ROOT,
            ),
        )


class TestArchitectureBoundaryScannerSynthetic(unittest.TestCase):
    """合成代码单测：覆盖函数内新依赖、无关同名前缀、已有依赖可删除与精确定位。"""

    def _write_file(self, root: Path, rel_path: str, content: str) -> Path:
        target = root / Path(rel_path)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(content, encoding="utf-8")
        return target

    def test_detects_new_function_level_and_nested_forbidden_imports(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._write_file(
                root,
                "core_mod.py",
                "\n".join(
                    [
                        "import os, shared",  # line 1
                        "",  # line 2
                        "def lazy_loader():",  # line 3
                        "    from studio.core.new_dep import Helper",  # line 4
                        "    return Helper",  # line 5
                        "",  # line 6
                        "async def async_loader():",  # line 7
                        "    import apps.studio.bridge as bridge",  # line 8
                        "    return bridge",  # line 9
                    ]
                )
                + "\n",
            )
            self._write_file(
                root,
                "adapters/nested/custom.py",
                "\n".join(
                    [
                        "class CustomAdapter:",  # line 1
                        "    def connect(self):",  # line 2
                        "        try:",  # line 3
                        "            from projects.grasp.utils import pick",  # line 4
                        "        except ImportError:",  # line 5
                        "            import shared.env_guard",  # line 6
                        "            return None",  # line 7
                        "        return pick",  # line 8
                    ]
                )
                + "\n",
            )

            violations = find_boundary_violations(
                root,
                forbidden_top_levels=FORBIDDEN_TOP_LEVEL_PACKAGES,
                allowed_legacy=frozenset(),
            )
            actual = [
                (v.rel_path, v.lineno, v.module, v.top_level, v.statement_kind)
                for v in violations
            ]
            expected = [
                ("adapters/nested/custom.py", 4, "projects.grasp.utils", "projects", "from"),
                ("adapters/nested/custom.py", 6, "shared.env_guard", "shared", "import"),
                ("core_mod.py", 1, "shared", "shared", "import"),
                ("core_mod.py", 4, "studio.core.new_dep", "studio", "from"),
                ("core_mod.py", 8, "apps.studio.bridge", "apps", "import"),
            ]
            self.assertEqual(actual, expected)

            report = format_violations(violations, root)
            self.assertIn("adapters/nested/custom.py:4", report)
            self.assertIn("adapters/nested/custom.py:6", report)
            self.assertIn("core_mod.py:1", report)
            self.assertIn("core_mod.py:4", report)
            self.assertIn("core_mod.py:8", report)

    def test_ignores_unrelated_same_prefix_non_top_level_and_relative_imports(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._write_file(
                root,
                "safe_mod.py",
                "\n".join(
                    [
                        "# from studio.core.safety_guard import SafetyGuard",
                        'DOC = "import shared.env_guard\\nfrom apps.studio import x"',
                        "import studio_tools",
                        "import studio2.runner",
                        "from studio_mock.camera import FakeCam",
                        "import apps_config",
                        "from appsync.client import SyncClient",
                        "import projects_meta",
                        "from projects_v2.registry import get_item",
                        "import shared_memory",
                        "from sharedlib.math_ops import clamp",
                        "import multiprocessing.shared_memory",
                        "from robot_core.shared.helpers import normalize",
                        "from thirdparty.studio.driver import Driver",
                        "from vendor.apps.client import Client",
                        "from external.projects.api import Endpoint",
                        "",
                        "def inside_fn():",
                        "    from . import studio",
                        "    from .shared import local_const",
                        "    from ..apps import internal_helper",
                        "    import studio_extra.submod",
                        "    return local_const, internal_helper, studio, studio_extra",
                    ]
                )
                + "\n",
            )

            violations = find_boundary_violations(
                root,
                forbidden_top_levels=FORBIDDEN_TOP_LEVEL_PACKAGES,
                allowed_legacy=frozenset(),
            )
            self.assertEqual(violations, [])

    def test_existing_legacy_dependencies_can_be_removed_without_failure(self) -> None:
        allowlist: FrozenSet[Tuple[str, str]] = frozenset(
            {
                ("adapters/alicia_m.py", "studio.core.safety_guard"),
                ("adapters/realsense_d405.py", "studio.drivers.realsense_d405"),
            }
        )

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._write_file(
                root,
                "adapters/alicia_m.py",
                "\n".join(
                    [
                        "def ensure():",
                        "    from studio.core.safety_guard import SafetyGuard",
                        "    return SafetyGuard",
                    ]
                )
                + "\n",
            )
            self._write_file(
                root,
                "adapters/realsense_d405.py",
                "\n".join(
                    [
                        "def connect():",
                        "    from studio.drivers.realsense_d405 import RealSenseD405Worker",
                        "    return RealSenseD405Worker",
                    ]
                )
                + "\n",
            )

            # 全部保留：符合暂存上限
            self.assertEqual(
                find_boundary_violations(root, allowed_legacy=allowlist),
                [],
            )

            # 删除其中 1 条已有依赖：允许减少
            self._write_file(
                root,
                "adapters/realsense_d405.py",
                "def connect():\n    return None\n",
            )
            self.assertEqual(
                find_boundary_violations(root, allowed_legacy=allowlist),
                [],
            )

            # 删除全部已有依赖：允许归零
            self._write_file(
                root,
                "adapters/alicia_m.py",
                "def ensure():\n    return None\n",
            )
            self.assertEqual(
                find_boundary_violations(root, allowed_legacy=allowlist),
                [],
            )

            # 同模块名若出现在未登记来源文件中，仍被判为新增违规
            self._write_file(
                root,
                "adapters/other_arm.py",
                "\n".join(
                    [
                        "def ensure():",  # line 1
                        "    from studio.core.safety_guard import SafetyGuard",  # line 2
                        "    return SafetyGuard",  # line 3
                    ]
                )
                + "\n",
            )
            violations = find_boundary_violations(root, allowed_legacy=allowlist)
            self.assertEqual(
                [(v.rel_path, v.lineno, v.module) for v in violations],
                [("adapters/other_arm.py", 2, "studio.core.safety_guard")],
            )

    def test_bare_forbidden_imports_are_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._write_file(
                root,
                "bare.py",
                "\n".join(
                    [
                        "import studio",  # line 1
                        "from studio import core",  # line 2
                        "import apps",  # line 3
                        "from projects import grasp",  # line 4
                        "from shared import env_guard",  # line 5
                    ]
                )
                + "\n",
            )
            violations = find_boundary_violations(
                root,
                forbidden_top_levels=FORBIDDEN_TOP_LEVEL_PACKAGES,
                allowed_legacy=frozenset(),
            )
            self.assertEqual(
                [(v.rel_path, v.lineno, v.module, v.top_level) for v in violations],
                [
                    ("bare.py", 1, "studio", "studio"),
                    ("bare.py", 2, "studio", "studio"),
                    ("bare.py", 3, "apps", "apps"),
                    ("bare.py", 4, "projects", "projects"),
                    ("bare.py", 5, "shared", "shared"),
                ],
            )


if __name__ == "__main__":
    unittest.main()
