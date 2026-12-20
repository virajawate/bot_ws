#!/usr/bin/env python3
"""
Build a single Markdown context bundle for AI assistants.

Run from anywhere:
    python3 scripts/build_ai_bundle.py

Output:
    BOT_WS_AI_CONTEXT.md

The bundle includes AI_CONTEXT.md plus text-based source/configuration files.
It deliberately excludes Git internals, build products, caches, and binary assets.
No third-party Python packages are required.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path

TEXT_SUFFIXES = {
    ".md", ".txt", ".py", ".pyi", ".c", ".cc", ".cpp", ".cxx",
    ".h", ".hh", ".hpp", ".hxx", ".xml", ".urdf", ".xacro",
    ".sdf", ".yaml", ".yml", ".json", ".toml", ".ini", ".cfg",
    ".rviz", ".launch", ".bash", ".sh", ".cmake", ".msg", ".srv",
    ".action", ".world", ".dae.xml",
}

SPECIAL_NAMES = {
    "CMakeLists.txt", "Makefile", "Dockerfile", ".gitignore",
    ".clang-format", ".clang-tidy",
}

EXCLUDED_DIRS = {
    ".git", ".github", ".idea", ".vscode", "__pycache__",
    "build", "install", "log", ".venv", "venv", "node_modules",
    "dist", "target",
}

DEFAULT_MAX_FILE_KB = 160
DEFAULT_MAX_TOTAL_MB = 2.0


def is_text_candidate(path: Path) -> bool:
    return path.name in SPECIAL_NAMES or path.suffix.lower() in TEXT_SUFFIXES


def iter_repository_files(root: Path):
    for current, dirs, files in os.walk(root):
        dirs[:] = sorted(d for d in dirs if d not in EXCLUDED_DIRS)
        current_path = Path(current)
        for filename in sorted(files):
            path = current_path / filename
            if path.name == "BOT_WS_AI_CONTEXT.md":
                continue
            if is_text_candidate(path):
                yield path


def read_text(path: Path) -> str:
    return path.read_text(encoding="utf-8", errors="replace")


def main() -> int:
    parser = argparse.ArgumentParser(description="Export bot_ws as one AI-readable Markdown file.")
    parser.add_argument("--output", default="BOT_WS_AI_CONTEXT.md", help="Output Markdown filename.")
    parser.add_argument("--max-file-kb", type=int, default=DEFAULT_MAX_FILE_KB,
                        help="Skip files larger than this size (default: 160 KB).")
    parser.add_argument("--max-total-mb", type=float, default=DEFAULT_MAX_TOTAL_MB,
                        help="Maximum approximate source text size to include (default: 2 MB).")
    args = parser.parse_args()

    root = Path(__file__).resolve().parent.parent
    output = (Path.cwd() / args.output).resolve()
    brief = root / "AI_CONTEXT.md"
    max_file_bytes = args.max_file_kb * 1024
    max_total_bytes = int(args.max_total_mb * 1024 * 1024)

    parts = [
        "# bot_ws — AI Context Bundle",
        "",
        f"> Generated from the working tree at: `{root}`",
        "> This is a point-in-time snapshot. Regenerate after changing code.",
        "> Source files are authoritative; comments and documentation can be stale.",
        "",
        "## How an AI assistant should use this bundle",
        "",
        "Use the project brief first, then inspect the included source/configuration "
        "snapshots relevant to the question. Do not invent interfaces or claim tests "
        "passed unless the bundle or user provides evidence. Distinguish implemented "
        "behavior from proposals. Cite repository-relative file paths in explanations.",
        "",
    ]

    if brief.exists():
        parts.extend(["---", "", "# Project brief: AI_CONTEXT.md", "", read_text(brief), ""])
    else:
        parts.extend([
            "## Warning",
            "",
            "AI_CONTEXT.md was not found. Add it to the repository for better project orientation.",
            "",
        ])

    files = list(iter_repository_files(root))
    included = []
    skipped = []
    total_bytes = 0

    for path in files:
        if path == brief:
            continue
        try:
            size = path.stat().st_size
            relative = path.relative_to(root).as_posix()
            if size > max_file_bytes:
                skipped.append((relative, f"larger than {args.max_file_kb} KB ({size} bytes)"))
                continue
            if total_bytes + size > max_total_bytes:
                skipped.append((relative, "total bundle size limit reached"))
                continue

            content = read_text(path)
            # Avoid accidental Markdown fence termination from source content.
            fence = "``````"
            suffix = path.suffix.lower().lstrip(".") or "text"
            parts.extend([
                "---",
                "",
                f"## File: `{relative}`",
                "",
                f"{fence}{suffix}",
                content.rstrip(),
                fence,
                "",
            ])
            included.append(relative)
            total_bytes += size
        except (OSError, UnicodeError) as exc:
            skipped.append((path.relative_to(root).as_posix(), f"read error: {exc}"))

    parts.extend([
        "---",
        "",
        "## Bundle manifest",
        "",
        f"- Included text files: {len(included)}",
        f"- Approximate included file bytes (excluding brief/headers): {total_bytes}",
        f"- Skipped files: {len(skipped)}",
        "",
        "### Included paths",
        "",
    ])
    parts.extend(f"- `{name}`" for name in included)

    if skipped:
        parts.extend(["", "### Skipped paths", ""])
        parts.extend(f"- `{name}` — {reason}" for name, reason in skipped)

    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text("\n".join(parts).rstrip() + "\n", encoding="utf-8")
    print(f"Created: {output}")
    print(f"Included {len(included)} files ({total_bytes / 1024:.1f} KiB of source text).")
    if skipped:
        print(f"Skipped {len(skipped)} files; see the bundle manifest.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
