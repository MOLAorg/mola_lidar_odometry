#!/usr/bin/env python3
"""Generate the MOLA-LO parameter reference from the pipeline YAML hooks.

Every user-facing knob of mola_lidar_odometry is exposed as a
``${MOLA_FOO|default}`` hook in the shipped pipeline files under ``pipelines/``
(and their blocks). This script:

* collects every hook with its YAML key path, default value, the comment block
  written above it, and the pipelines that (directly or through an imported
  block) expose it;
* renders an RST ``csv-table`` included by ``docs/mola_lo_pipelines.rst``;
* with ``--check``, verifies that the committed table is up to date, that every
  hook has a comment, and that every ``MOLA_*`` variable named in the docs still
  exists either as a pipeline hook or as a variable read by the code.

The script only uses the Python standard library, so the CI job needs no
additional packages.

Usage:
    python3 scripts/generate_param_reference.py           # rewrite the table
    python3 scripts/generate_param_reference.py --check   # CI mode
"""

from __future__ import annotations

import argparse
import csv
import io
import re
import sys
from collections import defaultdict
from pathlib import Path

HOOK_RE = re.compile(r"\$\{(MOLA_[A-Z0-9_]+)(?:\|([^}]*))?\}")
BLOCK_IMPORT_RE = re.compile(r"\$\{MOLA_LO_BLOCK_[A-Z0-9_]+(?:\|([^}]*))?\}")
VAR_RE = re.compile(r"\bMOLA_[A-Z0-9_]{2,}\b")

#: Environment variables documented as retired, so they are expected not to
#: exist in any pipeline or source file any more.
RETIRED_VARS = {
    "MOLA_CLOUD_DECIMATION_VOXEL_SIZE",
    "MOLA_LO_ROBUST_KERNEL_PARAM",
    "MOLA_SIGMA_MAX",  # historical name quoted in the NDT pipeline notes
}

#: Variables owned by the other MOLA packages on the hot path (mola,
#: mola_state_estimation, mola_kernel, mp2p_icp, MRPT), documented here but not
#: defined by this repository's pipelines or sources.
EXTERNAL_PREFIXES = (
    "MOLA_GUI_",
    "MOLA_ICP_",
    "MOLA_INITIAL_",
    "MOLA_INPUT_",
    "MOLA_LO_",
    "MOLA_MAP_TO_ODOM_",
    "MOLA_MAX_THREADS",
    "MOLA_NAVSTATE_",
    "MOLA_POINT_TIME_",
    "MOLA_PROFILER",
    "MOLA_PUBLISH_MAP_TO_ODOM",
    "MOLA_RELOCALIZATION_",
    "MOLA_SIMPLEMAP_",
    "MOLA_SMOOTHER_",
    "MOLA_STATE_",
    "MOLA_TF_",
    "MOLA_TIME_WARP",
    "MOLA_USE_FIXED_IMU_POSE",
)

#: Directories scanned when deciding whether a documented variable is read by
#: the code (as opposed to a pipeline hook).
SOURCE_DIRS = [
    "apps",
    "config",
    "eval",
    "mola-cli-launchs",
    "module",
    "pipelines",
    "ros2-launchs",
    "scripts",
    "state-estimator-params",
    "test",
]

GENERATED_FILE = "docs/mola_lo_param_reference_generated.rst"
BASELINE_FILE = "scripts/param_reference_missing_comments.txt"


class Hook:
    def __init__(self, var: str, default: str, file: str, line: int, key_path: str, comment: str):
        self.var = var
        self.default = default
        self.file = file
        self.line = line
        self.key_path = key_path
        self.comment = comment


def parse_hooks(path: Path, repo: Path) -> tuple[list["Hook"], list[Path]]:
    """Return (hooks, imported files) of one YAML file."""
    rel = path.relative_to(repo).as_posix()
    lines = path.read_text(encoding="utf-8").splitlines()

    hooks: list[Hook] = []
    imports: list[Path] = []
    # Stack of (indent, path, comment of that mapping key):
    stack: list[tuple[int, str, str]] = []
    pending_comments: list[str] = []

    def enclosing_comment() -> str:
        for _, _, comment in reversed(stack):
            if comment:
                return comment
        return ""

    for idx, raw in enumerate(lines):
        stripped = raw.strip()
        indent = len(raw) - len(raw.lstrip(" "))

        if not stripped:
            pending_comments = []
            continue
        if stripped.startswith("#"):
            pending_comments.append(stripped.lstrip("#").rstrip())
            continue

        comment = "\n".join(c for c in pending_comments if c)
        pending_comments = []

        if stripped.startswith("- "):
            content = stripped[2:].strip()
            parent_path = stack[-1][1] if stack else ""
            list_path = f"{parent_path}[]" if parent_path else "[]"
            key_match = re.match(r"([A-Za-z0-9_./-]+)\s*:\s*(.*)$", content)
            if key_match:
                key = key_match.group(1)
                value = key_match.group(2)
                key_path = f"{list_path}.{key}"
                stack.append((indent, key_path, comment))
            else:
                value = content
                key_path = list_path
                stack.append((indent, key_path, comment))
            hook_comment = comment or enclosing_comment()
        else:
            key_match = re.match(r"([A-Za-z0-9_./-]+)\s*:\s*(.*)$", stripped)
            if not key_match:
                continue
            key = key_match.group(1)
            value = key_match.group(2)
            while stack and indent <= stack[-1][0]:
                stack.pop()
            parent_path = stack[-1][1] if stack else ""
            key_path = f"{parent_path}.{key}" if parent_path else key
            stack.append((indent, key_path, comment))
            hook_comment = comment or enclosing_comment()

        # Block imports: $import entries typically carry a ${MOLA_LO_BLOCK_*|path}
        for m in BLOCK_IMPORT_RE.finditer(value):
            if m.group(1):
                imports.append((path.parent / m.group(1)).resolve())

        for m in HOOK_RE.finditer(value):
            var = m.group(1)
            default = (m.group(2) or "").strip()
            hooks.append(Hook(var, default, rel, idx + 1, key_path, hook_comment))

    return hooks, imports

def resolve_imports(path: Path, repo: Path, seen: set[Path]) -> list[Path]:
    path = path.resolve()
    if path in seen or not path.exists():
        return []
    seen.add(path)
    hooks, imports = parse_hooks(path, repo)
    del hooks  # only the import list is needed here
    result = [path]
    for imp in imports:
        result.extend(resolve_imports(imp, repo, seen))
    return result


def collect(repo: Path) -> tuple[dict[str, list[Hook]], dict[str, set[str]], list[str]]:
    """Group hooks by variable and return (hooks, pipelines per var, pipeline names)."""
    pipeline_dir = repo / "pipelines"
    pipeline_files = sorted(p for p in pipeline_dir.glob("*.yaml"))
    pipeline_names = [p.stem for p in pipeline_files]

    by_var: dict[str, list[Hook]] = defaultdict(list)
    used_by: dict[str, set[str]] = defaultdict(set)

    for pipeline in pipeline_files:
        for yaml_file in resolve_imports(pipeline, repo, set()):
            hooks, _ = parse_hooks(yaml_file, repo)
            for hook in hooks:
                if any(h.file == hook.file and h.line == hook.line for h in by_var[hook.var]):
                    used_by[hook.var].add(pipeline.stem)
                    continue
                by_var[hook.var].append(hook)
                used_by[hook.var].add(pipeline.stem)

    return by_var, used_by, pipeline_names


def one_line(text: str) -> str:
    return " ".join(part.strip() for part in text.splitlines() if part.strip())


def render(by_var: dict[str, list[Hook]], used_by: dict[str, set[str]],
           pipelines: list[str]) -> str:
    out = io.StringIO()
    out.write(
        ".. This file is generated by scripts/generate_param_reference.py.\n"
        ".. Do not edit it by hand: run the script after changing a pipeline.\n\n"
        ".. csv-table:: MOLA-LiDAR-odometry parameter hooks\n"
        '   :header: "Variable", "YAML key", "Default", "Pipelines", "Description"\n'
        "   :widths: 20, 24, 10, 18, 60\n\n"
    )

    rows = []
    for var in sorted(by_var):
        hooks = by_var[var]
        key_paths = sorted({h.key_path for h in hooks})
        defaults = sorted({h.default for h in hooks})
        comment = next((one_line(h.comment) for h in hooks if h.comment), "")
        if not comment and var.startswith("MOLA_LO_BLOCK_"):
            comment = "Pipeline block override, see the Pipeline blocks section."
        users = used_by.get(var, set())
        users_text = "all" if set(users) >= set(pipelines) else ", ".join(sorted(users))
        rows.append([
            var,
            "; ".join(key_paths),
            "; ".join(d if d else "(empty)" for d in defaults),
            users_text,
            comment,
        ])

    writer = csv.writer(out, lineterminator="\n", quoting=csv.QUOTE_ALL)
    for row in rows:
        writer.writerow(row)

    out.write("\n")
    return out.getvalue()


def collect_source_vars(repo: Path) -> set[str]:
    found: set[str] = set()
    for sub in SOURCE_DIRS:
        root = repo / sub
        if not root.exists():
            continue
        for path in root.rglob("*"):
            if not path.is_file():
                continue
            if path.suffix not in {".cpp", ".h", ".hpp", ".py", ".sh", ".yaml", ".yml", ".xml"}:
                continue
            try:
                text = path.read_text(encoding="utf-8", errors="ignore")
            except OSError:
                continue
            found.update(VAR_RE.findall(text))
    return found


def missing_comment_hooks(by_var: dict[str, list[Hook]]) -> list[str]:
    """Return the file::variable keys of hooks without any comment."""
    missing = []
    for var, hooks in by_var.items():
        if var.startswith("MOLA_LO_BLOCK_"):
            continue
        for hook in hooks:
            if not hook.comment:
                missing.append(f"{hook.file}::{var}")
    return sorted(set(missing))


def validate(repo: Path, by_var: dict[str, list[Hook]]) -> list[str]:
    errors: list[str] = []

    # 1) Every hook must be explained by a comment block. Existing gaps are
    #    listed in a baseline file so CI only rejects NEW undocumented hooks.
    baseline_path = repo / BASELINE_FILE
    baseline = set()
    if baseline_path.exists():
        baseline = {
            line.strip()
            for line in baseline_path.read_text(encoding="utf-8").splitlines()
            if line.strip() and not line.startswith("#")
        }
    missing = set(missing_comment_hooks(by_var))
    for key in sorted(missing - baseline):
        errors.append(f"{key}: hook has no comment block above it (and is not in the baseline)")
    for key in sorted(baseline - missing):
        errors.append(f"{key}: listed in {BASELINE_FILE} but now has a comment; update the baseline")

    # 2) Every MOLA_* variable named in the docs must still exist, either as a
    #    pipeline hook or as a variable read by the code.
    known = set(by_var) | collect_source_vars(repo) | RETIRED_VARS
    doc_vars: dict[str, list[str]] = defaultdict(list)
    for path in sorted((repo / "docs").glob("*.rst")):
        text = path.read_text(encoding="utf-8")
        for match in VAR_RE.finditer(text):
            var = match.group(0)
            if var.endswith("_"):
                # A prefix such as MOLA_LO_BLOCK_ used as a wildcard in prose.
                continue
            doc_vars[var].append(path.name)
    for var in sorted(doc_vars):
        if var in known or var.startswith(EXTERNAL_PREFIXES):
            continue
        files = ", ".join(sorted(set(doc_vars[var])))
        errors.append(f"docs/{files}: {var} is documented but no pipeline or source file defines it")

    return errors

def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=Path, default=Path(__file__).resolve().parent.parent)
    parser.add_argument("--check", action="store_true", help="verify instead of rewriting")
    parser.add_argument(
        "--update-baseline",
        action="store_true",
        help="rewrite the list of hooks that still need a comment",
    )
    args = parser.parse_args(argv)

    repo = args.repo_root.resolve()
    by_var, used_by, pipelines = collect(repo)
    rendered = render(by_var, used_by, pipelines)
    target = repo / GENERATED_FILE
    baseline_path = repo / BASELINE_FILE

    if args.update_baseline:
        missing = missing_comment_hooks(by_var)
        baseline_path.write_text(
            "# Hooks that still need a comment block above them.\n"
            "# Generated by scripts/generate_param_reference.py --update-baseline;\n"
            "# remove lines as comments are added, and never add new ones by hand.\n"
            + "\n".join(missing)
            + "\n",
            encoding="utf-8",
        )
        print(f"Wrote {baseline_path.relative_to(repo)} ({len(missing)} hooks)")

    errors = validate(repo, by_var)

    if args.check:
        if not target.exists():
            errors.append(f"{GENERATED_FILE} does not exist; run the script without --check")
        elif target.read_text(encoding="utf-8") != rendered:
            errors.append(f"{GENERATED_FILE} is out of date; run the script without --check")
    else:
        target.write_text(rendered, encoding="utf-8")
        print(f"Wrote {target.relative_to(repo)} ({len(by_var)} hooks, {len(pipelines)} pipelines)")

    if errors:
        for error in errors:
            print(f"ERROR: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))