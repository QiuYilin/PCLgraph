#!/usr/bin/env python3
"""Audit node candidates in an installed PCL tree.

This is a fast textual header scan, not the code generator. It finds PCL classes
with a public algorithm entry point, marks the ones already in the manifest, and
classifies the rest as likely auto-generatable / needs a hook / skipped.

The audit intentionally does not try to build a node from every match. A later
manifest entry still goes through libclang validation in generate.py.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

DEFAULT_MODULES = [
    "common",
    "2d",
    "features",
    "filters",
    "io",
    "keypoints",
    "ml",
    "people",
    "recognition",
    "registration",
    "sample_consensus",
    "segmentation",
    "stereo",
    "surface",
    "tracking",
]

ENTRY_METHODS = {
    "compute",
    "computeFeature",
    "computeTransformation",
    "computeModel",
    "computeModelCoefficients",
    "detectKeypoints",
    "filter",
    "applyFilter",
    "align",
    "segment",
    "extract",
    "process",
    "reconstruct",
    "performReconstruction",
    "train",
    "predict",
    "cluster",
    "read",
    "write",
    "load",
    "save",
    "update",
    "track",
    "match",
}

CONTROL_WORDS = {
    "if",
    "for",
    "while",
    "switch",
    "return",
    "sizeof",
    "alignof",
    "decltype",
    "static_assert",
    "throw",
    "catch",
    "new",
    "delete",
    "operator",
}

MULTI_INPUT_METHODS = {
    "setInputNormals",
    "setNormals",
    "setInputSource",
    "setInputTarget",
    "setSourceFeatures",
    "setTargetFeatures",
    "setSourceNormals",
    "setTargetNormals",
    "setIndices",
    "setCondition",
    "setModelCoefficients",
    "setModelType",
    "setHullCloud",
    "setHullIndices",
    "setCameraPose",
    "setRegionOfInterest",
}

HOOK_NAME_HINTS = (
    "ExtractIndices",
    "SamplingSurfaceNormal",
    "VoxelGridCovariance",
    "NormalRefinement",
)

SKIP_CLASS_NAMES = {
    "Filter",
    "FilterIndices",
    "Feature",
    "Keypoint",
    "Registration",
    "PCLBase",
    "Search",
    "KdTree",
    "PointRepresentation",
    "TransformationEstimation",
    "CorrespondenceEstimation",
    "CorrespondenceRejector",
    "PCLSurfaceBase",
    "Mesh",
    "ModelCoefficients",
    "SampleConsensusModel",
    "SacModel",
    "Tracker",
    "Coherence",
    "ParticleFilter",
    "ParticleFilterOMP",
    "StatsEstimator",
    "BranchEstimator",
}

SKIP_PREFIXES = (
    "SacModel",
    "SampleConsensusModel",
    "Correspondence",
    "Transformation",
    "Detail",
)

CLASS_RE = re.compile(
    r"(?<!enum\s)"
    r"(?P<kind>class|struct)\s+"
    r"(?:(?:[A-Z][A-Z0-9_]*)\s+)*"
    r"(?P<name>[A-Za-z_]\w*)\s*"
    r"(?:(?:final|sealed)\s*)?"
    r"(?P<inherit>:[^{;]*)?"
    r"\{",
    re.S,
)

MAX_BRIEF_CHARS = 240


@dataclass
class ClassInfo:
    module: str
    header: str
    qualified_name: str
    simple_name: str
    brief: str = ""
    bases: List[str] = None
    entry_methods: List[str] = None
    methods: List[str] = None
    template_parameters: int = 0
    abstract: bool = False
    line: int = 0
    status: str = "candidate-hook"
    reason: str = ""
    existing_type_id: str = ""

    def __post_init__(self) -> None:
        if self.bases is None:
            self.bases = []
        if self.entry_methods is None:
            self.entry_methods = []
        if self.methods is None:
            self.methods = []


def mask_code(text: str) -> str:
    """Blank comments and string/char bodies, preserving length and newlines."""
    chars = list(text)
    index = 0
    length = len(text)
    while index < length:
        char = text[index]
        if char == "/" and index + 1 < length and text[index + 1] == "/":
            end = text.find("\n", index)
            if end < 0:
                end = length
            for i in range(index, end):
                chars[i] = " "
            index = end
            continue
        if char == "/" and index + 1 < length and text[index + 1] == "*":
            end = text.find("*/", index + 2)
            end = length if end < 0 else end + 2
            for i in range(index, end):
                if chars[i] != "\n":
                    chars[i] = " "
            index = end
            continue
        if char in ("'", '"'):
            quote = char
            index += 1
            while index < length:
                if text[index] == "\\":
                    chars[index] = " "
                    if index + 1 < length:
                        chars[index + 1] = " "
                    index += 2
                    continue
                if text[index] == quote:
                    index += 1
                    break
                if text[index] != "\n":
                    chars[index] = " "
                index += 1
            continue
        index += 1
    return "".join(chars)


def matching_brace(masked: str, open_index: int) -> int:
    depth = 0
    for index in range(open_index, len(masked)):
        if masked[index] == "{":
            depth += 1
        elif masked[index] == "}":
            depth -= 1
            if depth == 0:
                return index
    return -1


def find_template_parameters(text: str, class_start: int) -> int:
    window_start = max(0, class_start - 3000)
    template_start = text.rfind("template", window_start, class_start)
    if template_start < 0:
        return 0
    open_index = text.find("<", template_start, class_start)
    if open_index < 0:
        return 0
    depth = 0
    commas = 0
    for index in range(open_index, class_start):
        char = text[index]
        if char == "<":
            depth += 1
        elif char == ">":
            depth -= 1
            if depth == 0:
                return commas + 1
        elif char == "," and depth == 1:
            commas += 1
    return 0


def brief_text(raw: str) -> str:
    text = raw.replace("/**", "").replace("*/", "")
    lines = []
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("*"):
            line = line[1:].strip()
        lines.append(line)
    collected = []
    active = False
    for line in lines:
        if not active:
            marker = line.find("\\brief")
            if marker < 0:
                marker = line.find("@brief")
            if marker < 0:
                continue
            active = True
            line = line[marker + len("\\brief") :].strip()
        if not line:
            if collected:
                break
            continue
        if line.startswith("\\") or line.startswith("@"):
            break
        collected.append(line)
    if not collected:
        for line in lines:
            if line and not line.startswith("\\") and not line.startswith("@"):
                collected.append(line)
                break
    text = " ".join(collected)
    text = re.sub(r"<[^>]+>", "", text)
    text = re.sub(r"[@\\][A-Za-z]+", "", text)
    text = re.sub(r"\s+", " ", text).strip()
    if len(text) > MAX_BRIEF_CHARS:
        text = text[: MAX_BRIEF_CHARS - 3].rstrip() + "..."
    return text


def find_brief(text: str, class_start: int) -> str:
    window = text[max(0, class_start - 5000) : class_start]
    matches = list(re.finditer(r"/\*\*(.*?)\*/", window, re.S))
    return brief_text(matches[-1].group(0)) if matches else ""


def parse_bases(inherit: Optional[str]) -> List[str]:
    if not inherit:
        return []
    text = inherit[1:]
    result = []
    depth = 0
    current = []
    for char in text:
        if char == "<":
            depth += 1
        elif char == ">":
            depth -= 1
        elif char == "," and depth == 0:
            value = "".join(current).strip()
            if value:
                result.append(re.sub(r"^(public|protected|private|virtual)\s+", "", value))
            current = []
            continue
        current.append(char)
    value = "".join(current).strip()
    if value:
        result.append(re.sub(r"^(public|protected|private|virtual)\s+", "", value))
    return result


def parse_header(path: Path, include_dir: Path, module: str,
                 manifest_by_class: Mapping[str, str]) -> List[ClassInfo]:
    try:
        text = path.read_text(encoding="utf-8", errors="ignore")
    except OSError:
        return []
    masked = mask_code(text)
    header = str(path.relative_to(include_dir)).replace("\\", "/")
    result = []
    seen = set()
    for match in CLASS_RE.finditer(masked):
        name = match.group("name")
        if name.startswith("_") or name in seen:
            continue
        # Skip forward declarations and declarations without an actual body.
        open_index = match.end() - 1
        close_index = matching_brace(masked, open_index)
        if close_index < 0:
            continue
        seen.add(name)
        body = masked[open_index + 1 : close_index]
        methods = sorted(
            {
                method
                for method in re.findall(r"\b([A-Za-z_]\w*)\s*\(", body)
                if method not in CONTROL_WORDS
            }
        )
        entry = sorted(method for method in methods if method in ENTRY_METHODS)
        abstract = bool(re.search(r"=\s*0\s*;", body))
        info = ClassInfo(
            module=module,
            header=header,
            qualified_name="pcl::" + name,
            simple_name=name,
            brief=find_brief(text, match.start()),
            bases=parse_bases(match.group("inherit")),
            entry_methods=entry,
            methods=methods,
            template_parameters=find_template_parameters(text, match.start()),
            abstract=abstract,
            line=text.count("\n", 0, match.start()) + 1,
        )
        classify(info, manifest_by_class)
        result.append(info)
    return result


def classify(info: ClassInfo, manifest_by_class: Mapping[str, str]) -> None:
    existing = manifest_by_class.get(info.simple_name, "")
    if existing:
        info.status = "implemented"
        info.existing_type_id = existing
        return
    if info.simple_name in SKIP_CLASS_NAMES or \
            info.simple_name.startswith(SKIP_PREFIXES):
        info.status = "skip"
        info.reason = "base/model/utility class"
        return
    if info.abstract:
        info.status = "skip"
        info.reason = "abstract class"
        return
    if not info.entry_methods:
        info.status = "skip"
        info.reason = "no public algorithm entry point"
        return
    if info.module == "filters":
        if any(method in MULTI_INPUT_METHODS for method in info.methods) or \
                info.simple_name in HOOK_NAME_HINTS:
            info.status = "candidate-hook"
            info.reason = "multi-input, model, or special-output filter"
        elif info.template_parameters == 0:
            info.status = "candidate-hook"
            info.reason = "fixed/specialized class; needs a hook"
        else:
            info.status = "candidate-auto"
            info.reason = "single-cloud filter; likely generated"
        return
    info.status = "candidate-hook"
    info.reason = "port/output semantics need a hook"


def load_manifest(path: Path) -> Mapping[str, str]:
    if not path.exists():
        return {}
    manifest = json.loads(path.read_text(encoding="utf-8"))
    result = {}
    for node in manifest.get("nodes", []):
        class_name = node.get("pcl", {}).get("class")
        if class_name:
            result[class_name.split("::")[-1]] = node["type_id"]
    return result


def discover(include_dir: Path, modules: Sequence[str],
             manifest_by_class: Mapping[str, str]) -> Dict:
    all_classes: List[ClassInfo] = []
    module_stats: Dict[str, Dict[str, int]] = {}
    for module in modules:
        module_dir = include_dir / "pcl" / module
        if not module_dir.exists():
            continue
        headers = sorted(module_dir.glob("*.h"))
        stats = {"headers": len(headers), "classes": 0, "candidates": 0}
        for header in headers:
            for info in parse_header(header, include_dir, module,
                                     manifest_by_class):
                stats["classes"] += 1
                if info.status.startswith("candidate"):
                    stats["candidates"] += 1
                all_classes.append(info)
        module_stats[module] = stats
    all_classes.sort(key=lambda item: (item.module, item.header, item.simple_name))
    return {
        "modules": module_stats,
        "classes": [info.__dict__ for info in all_classes],
    }


def markdown_report(result: Mapping) -> str:
    classes = result["classes"]
    counts: Dict[str, int] = {}
    for info in classes:
        counts[info["status"]] = counts.get(info["status"], 0) + 1
    lines = [
        "# PCL algorithm candidates",
        "",
        "Generated by `tools/pcl_import/discover.py`; do not edit by hand.",
        "This is a header-level audit list, not the node table. It scans public",
        "headers in selected PCL modules and keeps classes with an algorithm",
        "entry point (`filter`, `compute`, `computeFeature`, `align`, ...).",
        "",
        "## Summary",
        "",
        "| Status | Count |",
        "| --- | --- |",
    ]
    for status in ("implemented", "candidate-auto", "candidate-hook", "skip"):
        lines.append(f"| {status} | {counts.get(status, 0)} |")
    lines += [
        "",
        "| Module | Headers | Classes | Candidates |",
        "| --- | --- | --- | --- |",
    ]
    for module in DEFAULT_MODULES:
        stats = result["modules"].get(module)
        if stats:
            lines.append(
                f"| {module} | {stats['headers']} | {stats['classes']} | "
                f"{stats['candidates']} |"
            )
    lines += [
        "",
        "`candidate-auto` means a single-cloud filter whose parameters look",
        "describable by generated setters. `candidate-hook` needs a hook",
        "because ports, outputs, or runtime state are not inferable from the",
        "class name. `skip` marks bases, models, utilities, and classes without",
        "an entry point. Classes already represented by a manifest node are",
        "listed as `implemented`; function-only nodes (Reader, Writer, Merge,",
        "Convert, ...) have no PCL class and are not counted here.",
        "",
        "## Implemented",
        "",
        "| Module | Class | Type id | Header |",
        "| --- | --- | --- | --- |",
    ]
    for info in classes:
        if info["status"] != "implemented":
            continue
        lines.append(
            f"| {info['module']} | `{info['qualified_name']}` | "
            f"`{info['existing_type_id']}` | `{info['header']}` |"
        )
    lines += [
        "",
        "## Candidates that can likely be generated",
        "",
        "| Module | Class | Entry | Header | Brief |",
        "| --- | --- | --- | --- | --- |",
    ]
    for info in classes:
        if info["status"] != "candidate-auto":
            continue
        entry = ", ".join(info["entry_methods"])
        brief = (info["brief"] or "").replace("|", "\\|")
        lines.append(
            f"| {info['module']} | `{info['qualified_name']}` | `{entry}` | "
            f"`{info['header']}` | {brief} |"
        )
    lines += [
        "",
        "## Candidates that need a hook",
        "",
        "| Module | Class | Entry | Header |",
        "| --- | --- | --- | --- |",
    ]
    for info in classes:
        if info["status"] != "candidate-hook":
            continue
        entry = ", ".join(info["entry_methods"])
        lines.append(
            f"| {info['module']} | `{info['qualified_name']}` | `{entry}` | "
            f"`{info['header']}` |"
        )
    return "\n".join(lines) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    script_dir = Path(__file__).resolve().parent
    repo_root = script_dir.parents[1]
    parser.add_argument("--include-dir", type=Path, required=True)
    parser.add_argument("--manifest", type=Path,
                        default=script_dir / "manifest" / "pcl_nodes.json")
    parser.add_argument("--module", action="append", default=[])
    parser.add_argument("--out-json", type=Path,
                        default=script_dir / "candidates" /
                        "pcl_algorithm_candidates.json")
    parser.add_argument("--out-md", type=Path,
                        default=repo_root / "docs" /
                        "pcl-algorithm-candidates.md")
    args = parser.parse_args()

    modules = args.module or DEFAULT_MODULES
    manifest_by_class = load_manifest(args.manifest)
    result = discover(args.include_dir.resolve(), modules, manifest_by_class)
    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
        newline="\n",
    )
    args.out_md.parent.mkdir(parents=True, exist_ok=True)
    args.out_md.write_text(
        markdown_report(result),
        encoding="utf-8",
        newline="\n",
    )
    counts = {}
    for info in result["classes"]:
        counts[info["status"]] = counts.get(info["status"], 0) + 1
    print(json.dumps(counts, ensure_ascii=False, sort_keys=True))
    print(f"wrote {args.out_json}")
    print(f"wrote {args.out_md}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
