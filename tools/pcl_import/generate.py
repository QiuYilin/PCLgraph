#!/usr/bin/env python3
"""Generate the PCLgraph node table and node docs from a manifest.

Generation is deterministic: the committed outputs are compared byte-for-byte by
``--check``.  Class/setter validation and English descriptions use libclang; the
manifest can override either description when PCL has no useful ``\\brief``.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Mapping, Optional, Sequence, Tuple

PCL_XYZ_IDS = [
    "xyz",
    "xyzi",
    "xyzl",
    "xyzrgba",
    "xyzrgb",
    "xyzrgbl",
    "xyzlab",
    "xyzhsv",
    "interest",
    "xyznormal",
    "xyzrgbnormal",
    "xyzinormal",
    "xyzl_normal",
    "with_range",
    "with_viewpoint",
    "with_scale",
    "surfel",
    "dem",
]

ALL_TYPE_IDS = PCL_XYZ_IDS + ["normal", "fpfh_signature33"]

TYPE_CPP = {
    "xyz": "pcl::PointXYZ",
    "xyzi": "pcl::PointXYZI",
    "xyzl": "pcl::PointXYZL",
    "xyzrgba": "pcl::PointXYZRGBA",
    "xyzrgb": "pcl::PointXYZRGB",
    "xyzrgbl": "pcl::PointXYZRGBL",
    "xyzlab": "pcl::PointXYZLAB",
    "xyzhsv": "pcl::PointXYZHSV",
    "interest": "pcl::InterestPoint",
    "xyznormal": "pcl::PointNormal",
    "xyzrgbnormal": "pcl::PointXYZRGBNormal",
    "xyzinormal": "pcl::PointXYZINormal",
    "xyzl_normal": "pcl::PointXYZLNormal",
    "with_range": "pcl::PointWithRange",
    "with_viewpoint": "pcl::PointWithViewpoint",
    "with_scale": "pcl::PointWithScale",
    "surfel": "pcl::PointSurfel",
    "dem": "pcl::PointDEM",
    "normal": "pcl::Normal",
    "fpfh_signature33": "pcl::FPFHSignature33",
}

MODULE_ZH = {
    "io": "输入输出",
    "filters": "滤波",
    "features": "特征",
    "keypoints": "关键点",
    "registration": "配准",
    "segmentation": "分割",
    "surface": "表面",
    "tool": "工具",
}

TYPE_ID_MODULE = {
    "filters": "filter",
    "features": "features",
    "keypoints": "keypoints",
    "registration": "registration",
    "io": "io",
    "segmentation": "segmentation",
    "surface": "surface",
    "tool": "tool",
}

HOOK_NAMES = {
    "reader": "ComputeReader",
    "writer": "ComputeWriter",
    "concatenate_fields": "ComputeConcatenateFields",
    "merge": "ComputeMerge",
    "crop_box": "ComputeCropBox",
    "remove_nan": "ComputeRemoveNan",
    "shadow_points": "ComputeShadowPoints",
    "covariance_sampling": "ComputeCovarianceSampling",
    "normal_space_sampling": "ComputeNormalSpaceSampling",
    "sampling_surface_normal": "ComputeSamplingSurfaceNormal",
    "frustum_culling": "ComputeFrustumCulling",
    "voxel_grid_label": "ComputeVoxelGridLabel",
    "extract_indices": "ComputeExtractIndices",
    "project_inliers": "ComputeProjectInliers",
    "model_outlier_removal": "ComputeModelOutlierRemoval",
    "conditional_removal": "ComputeConditionalRemoval",
    "crop_hull": "ComputeCropHull",
    "normal_refinement": "ComputeNormalRefinement",
    "voxel_grid_covariance": "ComputeVoxelGridCovariance",
    "voxel_grid_occlusion_estimation": "ComputeVoxelGridOcclusionEstimation",
    "sac_segmentation": "ComputeSacSegmentation",
    "convex_hull": "ComputeConvexHull",
    "concave_hull": "ComputeConcaveHull",
    "sift": "ComputeSift",
    "iss_3d": "ComputeIssKeypoint3D",
    "harris_3d": "ComputeHarrisKeypoint3D",
    "normal_estimation": "ComputeNormalEstimation",
    "fpfh": "ComputeFpfh",
    "icp_point_to_point": "ComputeIcpPointToPoint",
    "ndt": "ComputeNdt",
    "sac_ia": "ComputeSacIa",
    "fpcs": "ComputeFpcs",
    "icp_point_to_plane": "ComputeIcpPointToPlane",
    "convert": "ComputePointCloudConvert",
    "transform_point_cloud": "ComputeTransformPointCloud",
    "calc_model_reso": "ComputeCalcModelReso",
    "euclidean_cluster_extraction": "ComputeEuclideanClusterExtraction",
    "point_count": "ComputePointCount",
    "axis_extent": "ComputeAxisExtent",
    "retention_ratio": "ComputeRetentionRatio",
}

MAX_DESCRIPTION_CHARS = 600


def cpp_str(text: str) -> str:
    return json.dumps(text, ensure_ascii=False)


def snake(text: str) -> str:
    return re.sub(r"[^0-9a-zA-Z]+", "_", text).strip("_").lower()


def class_snake(text: str) -> str:
    text = re.sub(r"(?<=[a-z0-9])(?=[A-Z])", "_", text)
    text = re.sub(r"(?<=[A-Z])(?=[A-Z][a-z])", "_", text)
    return snake(text)


def function_suffix(node: Mapping) -> str:
    return "".join(part.capitalize() for part in snake(node["type_id"]).split("_"))


def expand_point_types(value) -> List[str]:
    if value is None:
        return []
    if isinstance(value, str):
        if value == "all":
            return list(ALL_TYPE_IDS)
        if value == "pcl_xyz":
            return list(PCL_XYZ_IDS)
        raise SystemExit(f"unknown point_types group: {value}")
    result = list(value)
    for type_id in result:
        if type_id not in TYPE_CPP:
            raise SystemExit(f"unknown point type id: {type_id}")
    return result


def category_for(node: Mapping) -> Tuple[str, str]:
    module = node["module"]
    subcategory = node.get("subcategory", "")
    subcategory_zh = node.get("subcategory_zh", subcategory)
    if "category" in node:
        category = node["category"]
    elif subcategory:
        category = f"3D/{module}/{subcategory}"
    else:
        category = f"3D/{module}"
    if "category_zh" in node:
        category_zh = node["category_zh"]
    else:
        module_zh = MODULE_ZH.get(module, module)
        if subcategory_zh:
            category_zh = f"3D/{module_zh}/{subcategory_zh}"
        else:
            category_zh = f"3D/{module_zh}"
    return category, category_zh


def parse_port_rule(text: str) -> Tuple[str, str, str, int, str, bool]:
    """Return (kind, property, point_type, input_index, source, with_auto)."""
    if text.startswith("selected_all:"):
        return (
            "Selected",
            text.split(":", 1)[1],
            "",
            0,
            "All",
            False,
        )
    if text.startswith("selected_auto:"):
        return (
            "SelectedAuto",
            text.split(":", 1)[1],
            "",
            0,
            "All",
            True,
        )
    if text.startswith("selected:"):
        return (
            "Selected",
            text.split(":", 1)[1],
            "",
            0,
            "Algorithm",
            False,
        )
    if text.startswith("fixed:"):
        type_id = text.split(":", 1)[1]
        if type_id == "transform":
            return ("Transform", "", "", 0, "Algorithm", False)
        if type_id == "double":
            return ("Double", "", "", 0, "Algorithm", False)
        if type_id == "indices":
            return ("Indices", "", "", 0, "Algorithm", False)
        if type_id == "model_coefficients":
            return ("ModelCoefficients", "", "", 0, "Algorithm", False)
        if type_id == "polygon_mesh":
            return ("PolygonMesh", "", "", 0, "Algorithm", False)
        if type_id not in TYPE_CPP:
            raise SystemExit(f"unknown fixed point type: {type_id}")
        return ("Fixed", "", type_id, 0, "Algorithm", False)
    if text.startswith("same_as_input:"):
        return (
            "SameAsInput",
            "",
            "",
            int(text.split(":", 1)[1]),
            "Algorithm",
            False,
        )
    if text == "derived:normal":
        return ("DerivedNormal", "", "", 0, "Algorithm", False)
    if text == "derived:normal_fields":
        return ("DerivedNormalFields", "", "", 0, "Algorithm", False)
    raise SystemExit(f"unknown port type rule: {text}")


def rule_cpp(text: str) -> str:
    kind, prop, point_type, input_index, source, with_auto = parse_port_rule(text)
    return (
        "PortTypeRule{PortTypeRuleKind::%s, %s, %s, %u, "
        "PointTypeChoiceSource::%s, %s}"
        % (
            kind,
            cpp_str(prop),
            cpp_str(point_type),
            input_index,
            source,
            "true" if with_auto else "false",
        )
    )


def port_cpp(port: Mapping) -> str:
    selector = port.get("selector", "")
    return "PortSpec{%s, %s, %s, %s}" % (
        cpp_str(port["id"]),
        cpp_str(port.get("caption", port["id"])),
        rule_cpp(port["type"]),
        cpp_str(selector),
    )


def default_cpp(kind: str, value) -> str:
    if kind in ("int", "enum", "point_type", "all_point_type", "point_type_auto"):
        return "tg::PropertyValue(%d)" % int(value)
    if kind == "double":
        return "tg::PropertyValue(%s)" % repr(float(value))
    if kind == "bool":
        return "tg::PropertyValue(%s)" % ("true" if value else "false")
    if kind == "string":
        return "tg::PropertyValue(std::string(%s))" % cpp_str(str(value))
    raise SystemExit(f"unknown property kind: {kind}")


def hints_cpp(prop: Mapping) -> str:
    kind = prop["kind"]
    hints = prop.get("hints", {})
    if kind in ("point_type", "all_point_type", "point_type_auto"):
        return "tg::PropertyHints{}"
    if kind == "enum" or hints.get("choices"):
        choices = ", ".join(cpp_str(choice) for choice in hints.get("choices", []))
        return "pg::hooks::EnumHints({%s})" % choices
    if hints.get("editor") == "file":
        return "pg::hooks::FileHints()"
    if kind == "double":
        return "pg::hooks::NumericHints(tg::PropertyEditor::Double, %s, %s, %s, %d)" % (
            repr(float(hints.get("min", 0.0))),
            repr(float(hints.get("max", 0.0))),
            repr(float(hints.get("step", 0.0))),
            int(hints.get("decimals", -1)),
        )
    return "tg::PropertyHints{}"


def choices_cpp(prop: Mapping) -> Tuple[str, str]:
    kind = prop["kind"]
    if kind == "point_type":
        return "PointTypeChoiceSource::Algorithm", "false"
    if kind == "all_point_type":
        return "PointTypeChoiceSource::All", "false"
    if kind == "point_type_auto":
        return "PointTypeChoiceSource::All", "true"
    return "PointTypeChoiceSource::None", "false"


def property_cpp(prop: Mapping) -> str:
    choices, with_auto = choices_cpp(prop)
    return "PropertySpec{%s, %s, %s, %s, %s}" % (
        cpp_str(prop["name"]),
        default_cpp(prop["kind"], prop.get("default", 0)),
        hints_cpp(prop),
        choices,
        with_auto,
    )


def cast_expr(setter: Mapping) -> str:
    prop = setter["property"]
    cast = setter.get("cast", "identity")
    get_int = f'ctx.GetInt({cpp_str(prop)})'
    if cast == "float":
        return f"static_cast<float>(ctx.GetDouble({cpp_str(prop)}))"
    if cast == "double":
        return f"ctx.GetDouble({cpp_str(prop)})"
    if cast == "int":
        return get_int
    if cast == "unsigned":
        return f"static_cast<unsigned int>({get_int})"
    if cast == "unsigned_clamp0":
        return f"pg::hooks::ClampUnsigned({get_int}, 0)"
    if cast == "unsigned_min1":
        return f"pg::hooks::ClampUnsigned({get_int}, 1)"
    if cast == "size_t":
        return f"static_cast<std::size_t>(std::max(0, {get_int}))"
    if cast == "size_t_clamp_cloud":
        return (
            "static_cast<std::size_t>(std::min<std::size_t>("
            f"static_cast<std::size_t>(std::max(0, {get_int})), "
            "cloud->as<PointT>()->size()))"
        )
    if cast == "bool":
        return f"ctx.GetBool({cpp_str(prop)})"
    if cast == "string":
        return f"ctx.GetString({cpp_str(prop)})"
    if cast == "enum_string":
        values = ", ".join(cpp_str(v) for v in setter.get("values", []))
        return f"pg::hooks::EnumName({{{values}}}, {get_int})"
    if cast == "enum_int":
        return get_int
    raise SystemExit(f"unknown setter cast: {cast}")


def filter_compute_cpp(node: Mapping) -> str:
    pcl = node["pcl"]
    class_name = pcl["class"]
    point_types = expand_point_types(node.get("point_types"))
    if not point_types:
        raise SystemExit(f"{node['type_id']}: generated filter needs point_types")
    function = "ComputeFilter" + function_suffix(node)
    tags = ",\n                   ".join(
        "pg::hooks::TypeTag<%s>" % TYPE_CPP[type_id] for type_id in point_types
    )
    groups: Dict[str, Dict] = {}
    for prop in node.get("properties", []):
        setter = prop.get("setter")
        if not setter:
            continue
        method = setter["method"]
        group = groups.setdefault(
            method,
            {
                "args": [],
                "enabled_by": setter.get("enabled_by", ""),
            },
        )
        if group["enabled_by"] != setter.get("enabled_by", ""):
            raise SystemExit(
                f"{node['type_id']}: method {method} mixes enabled_by values"
            )
        group["args"].append(
            (int(setter.get("arg", 0)), cast_expr({**setter, "property": prop["name"]}))
        )

    config_lines: List[str] = []
    for method, group in groups.items():
        args = [expr for _, expr in sorted(group["args"], key=lambda pair: pair[0])]
        call = "        filter.%s(%s);" % (method, ", ".join(args))
        if group["enabled_by"]:
            config_lines.append(
                "        if (ctx.GetBool(%s)) {" % cpp_str(group["enabled_by"])
            )
            config_lines.append("    " + call)
            config_lines.append("        }")
        else:
            config_lines.append(call)
    config = "\n".join(config_lines)
    constructor_args = [
        cast_expr({"property": prop, **setter})
        for prop, setter in (
            (arg["property"], {k: v for k, v in arg.items() if k != "property"})
            for arg in node.get("constructor", [])
        )
    ]
    constructor = (
        f"{class_name}<PointT> filter({', '.join(constructor_args)});"
        if constructor_args
        else f"{class_name}<PointT> filter;"
    )
    organized_check = ""
    if node.get("requires_organized"):
        organized_check = """        if (cloud->as<PointT>() == nullptr ||
            cloud->as<PointT>()->height <= 1) {
          throw tg::NodeError(std::string(kLabel) +
                              ": input cloud must be organized");
        }
"""

    return f"""void {function}(PclComputeContext& ctx) {{
  constexpr char kLabel[] = {cpp_str(node["caption"])};
  const auto cloud = pg::hooks::RequireCloud(ctx, 0, kLabel);
  pg::hooks::RequireSelectedPointType(ctx, *cloud, kLabel);
  ctx.outputs[0] = pg::hooks::DispatchTags<
      {tags}>(
      *cloud, kLabel, [&](auto tag) {{
        using PointT = typename decltype(tag)::type;
        auto output = std::make_shared<pcl::PointCloud<PointT>>();
        {constructor}
        filter.setInputCloud(cloud->as<PointT>());
{organized_check}{config}
        filter.filter(*output);
        return pg::hooks::WrapCloud(
            std::shared_ptr<const void>(std::move(output)), cloud->desc());
      }});
}}
"""


@dataclass
class ClassInfo:
    brief: str = ""
    methods: Mapping[str, int] = None


class Validator:
    def __init__(self, include_dirs: Sequence[Path], skip: bool) -> None:
        self.include_dirs = list(include_dirs)
        self.skip = skip
        self.clang = None
        self.index = None
        self.tus: Dict[str, object] = {}
        self.classes: Dict[Tuple[str, str], Optional[ClassInfo]] = {}
        if skip:
            return
        try:
            import clang.cindex as clang  # type: ignore
        except ImportError as error:
            raise SystemExit(
                "libclang Python binding is required; install "
                "tools/pcl_import/requirements.txt or pass --skip-libclang"
            ) from error
        self.clang = clang
        self.index = clang.Index.create()

    def header_path(self, header: str) -> Path:
        for include_dir in self.include_dirs:
            candidate = include_dir / header
            if candidate.exists():
                return candidate
        raise SystemExit(
            f"header not found: {header}; pass --include-dir for the PCL install"
        )

    def translation_unit(self, header: str):
        key = str(header)
        if key in self.tus:
            return self.tus[key]
        clang = self.clang
        args = [
            "-x",
            "c++",
            "-std=c++17",
            "-fms-extensions",
            "-fms-compatibility",
            "-D_ALLOW_COMPILER_AND_STL_VERSION_MISMATCH",
            "-D_CRT_SECURE_NO_WARNINGS",
        ]
        for include_dir in self.include_dirs:
            args.append("-I" + str(include_dir))
        path = self.header_path(header)
        tu = self.index.parse(
            str(path),
            args=args,
            options=clang.TranslationUnit.PARSE_SKIP_FUNCTION_BODIES,
        )
        self.tus[key] = tu
        return tu

    def find_class(self, cursor, name: str):
        clang = self.clang
        wanted = {clang.CursorKind.CLASS_DECL, clang.CursorKind.CLASS_TEMPLATE}
        if cursor.kind in wanted and cursor.spelling == name:
            return cursor
        for child in cursor.get_children():
            found = self.find_class(child, name)
            if found is not None:
                return found
        return None

    def collect_methods(self, cursor, seen: set) -> Dict[str, int]:
        clang = self.clang
        if id(cursor) in seen:
            return {}
        seen.add(id(cursor))
        result: Dict[str, int] = {}
        for child in cursor.get_children():
            if child.kind == clang.CursorKind.CXX_METHOD:
                if child.access_specifier != clang.AccessSpecifier.PUBLIC:
                    continue
                try:
                    count = len(list(child.get_arguments()))
                except Exception:
                    count = 0
                result[child.spelling] = max(result.get(child.spelling, 0), count)
            elif child.kind == clang.CursorKind.CXX_BASE_SPECIFIER:
                base = child.get_definition() or child.referenced
                if base is not None:
                    for name, count in self.collect_methods(base, seen).items():
                        result[name] = max(result.get(name, 0), count)
        return result

    def info(self, header: str, class_name: str) -> Optional[ClassInfo]:
        if self.skip:
            return None
        key = (header, class_name)
        if key in self.classes:
            return self.classes[key]
        tu = self.translation_unit(header)
        simple = class_name.split("::")[-1]
        cursor = self.find_class(tu.cursor, simple)
        if cursor is None:
            self.classes[key] = None
            return None
        info = ClassInfo(
            brief=extract_brief(cursor.raw_comment or ""),
            methods=self.collect_methods(cursor, set()),
        )
        self.classes[key] = info
        return info

    def validate(self, node: Mapping) -> Optional[ClassInfo]:
        pcl = node.get("pcl", {})
        if not pcl.get("class"):
            return None
        info = self.info(pcl["header"], pcl["class"])
        if info is None:
            raise SystemExit(
                f"{node['type_id']}: class {pcl['class']} not found in "
                f"{pcl['header']}"
            )
        for prop in node.get("properties", []):
            setter = prop.get("setter")
            if not setter:
                continue
            method = setter["method"]
            arg = int(setter.get("arg", 0))
            count = info.methods.get(method)
            if count is None:
                raise SystemExit(
                    f"{node['type_id']}: setter {method} not found on "
                    f"{pcl['class']}"
                )
            if count <= arg:
                raise SystemExit(
                    f"{node['type_id']}: setter {method} has {count} "
                    f"argument(s), manifest uses index {arg}"
                )
        return info


def extract_brief(raw: str) -> str:
    text = raw.replace("/**", "").replace("*/", "")
    lines = []
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("*"):
            line = line[1:].strip()
        lines.append(line)

    collected: List[str] = []
    active = False
    for line in lines:
        if not active:
            index = line.find("\\brief")
            if index < 0:
                continue
            active = True
            line = line[index + len("\\brief") :].strip()
        if not line:
            if collected:
                break
            continue
        if line.startswith("\\"):
            break
        collected.append(line)
    if not collected:
        for line in lines:
            if not line or line.startswith("\\"):
                continue
            collected.append(line)
            break
    text = " ".join(collected)
    text = re.sub(r"<[^>]+>", "", text)
    text = re.sub(r"[@\\][A-Za-z]+", "", text)
    text = re.sub(r"\s+", " ", text).strip()
    if len(text) > MAX_DESCRIPTION_CHARS:
        text = text[: MAX_DESCRIPTION_CHARS - 3].rstrip() + "..."
    return text


def load_translations(path: Path) -> Mapping[str, str]:
    if not path.exists():
        return {}
    return json.loads(path.read_text(encoding="utf-8"))


def descriptor_cpp(node: Mapping, info: Optional[ClassInfo],
                   translations: Mapping[str, str]) -> str:
    category, category_zh = category_for(node)
    description_en = node.get("description_en") or (info.brief if info else "")
    if not description_en:
        description_en = node["caption"]
    description_zh = node.get("description_zh") or translations.get(
        node["type_id"], ""
    )
    url = node.get("documentation_url", "")
    function = "Make" + function_suffix(node) + "Desc"

    inputs = ",\n      ".join(port_cpp(port) for port in node.get("inputs", []))
    outputs = ",\n      ".join(port_cpp(port) for port in node.get("outputs", []))
    properties = ",\n      ".join(
        property_cpp(prop) for prop in node.get("properties", [])
    )
    point_types = ", ".join(cpp_str(type_id) for type_id in expand_point_types(
        node.get("point_types")
    ))

    compute = node["compute"]
    if compute.startswith("hook:"):
        hook = compute.split(":", 1)[1]
        if hook not in HOOK_NAMES:
            raise SystemExit(f"{node['type_id']}: unknown hook {hook}")
        compute_cpp = "&pg::hooks::" + HOOK_NAMES[hook]
    elif compute == "generated:filter":
        compute_cpp = "&ComputeFilter" + function_suffix(node)
    else:
        raise SystemExit(f"{node['type_id']}: unknown compute {compute}")

    auto_lines = ""
    if any("selected_auto:" in port["type"] for port in node.get("outputs", [])):
        auto_property = node.get("auto_path_property", "path")
        auto_lines = (
            f"\n  desc.auto_path_property = {cpp_str(auto_property)};"
            "\n  desc.resolve_auto = &pg::hooks::ResolveReaderPointType;"
        )

    return f"""PclNodeDesc {function}() {{
  PclNodeDesc desc;
  desc.type_id = {cpp_str(node["type_id"])};
  desc.caption = {cpp_str(node["caption"])};
  desc.category = {cpp_str(category)};
  desc.text.category_zh = {cpp_str(category_zh)};
  desc.text.description_en = {cpp_str(description_en)};
  desc.text.description_zh = {cpp_str(description_zh)};
  desc.text.documentation_url = {cpp_str(url)};
  desc.inputs = {{
      {inputs}
  }};
  desc.outputs = {{
      {outputs}
  }};
  desc.properties = {{
      {properties}
  }};
  desc.point_types = {{{point_types}}};
  desc.primary_point_type_property = {cpp_str(node.get("primary_point_type_property", ""))};
  desc.compute = {compute_cpp};{auto_lines}
  return desc;
}}
"""


def generate(manifest: Mapping, translations: Mapping[str, str],
             validator: Validator) -> Dict[str, str]:
    nodes = manifest.get("nodes", [])
    type_ids = [node["type_id"] for node in nodes]
    if len(type_ids) != len(set(type_ids)):
        raise SystemExit("duplicate type_id in manifest")
    for node in nodes:
        if node["compute"] != "generated:filter" or node.get("legacy_name"):
            continue
        class_name = node["pcl"]["class"].split("::")[-1]
        module = TYPE_ID_MODULE.get(node["module"], node["module"])
        expected = f"pcl.{module}.{class_snake(class_name)}"
        if node["type_id"] != expected:
            raise SystemExit(
                f"{node['type_id']}: generated filters must use the PCL class "
                f"name as type id ({expected})"
            )

    infos: Dict[str, Optional[ClassInfo]] = {}
    for node in nodes:
        infos[node["type_id"]] = validator.validate(node)

    generated_computes = [
        filter_compute_cpp(node)
        for node in nodes
        if node["compute"] == "generated:filter"
    ]

    includes = {
        node["pcl"]["header"]
        for node in nodes
        if node["compute"] == "generated:filter"
    }
    include_lines = "\n".join(
        "#include <%s>" % header for header in sorted(includes)
    )

    computes = "\n".join(generated_computes)
    makes = "\n".join(
        descriptor_cpp(node, infos[node["type_id"]], translations) for node in nodes
    )
    make_names = ",\n    ".join(
        "Make" + function_suffix(node) + "Desc()" for node in nodes
    )

    cpp = f"""// Generated by tools/pcl_import/generate.py from manifest/pcl_nodes.json.
// Do not edit by hand; run the generator instead.
#include "pclgraph/nodes/generated_node_table.hpp"

#include <algorithm>
#include <cstddef>
#include <deque>
#include <initializer_list>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "../hooks/helpers.hpp"
#include "../hooks/hooks.hpp"
{include_lines}

namespace pg {{
namespace {{

{computes}
{makes}
const std::deque<PclNodeDesc>& DescStorage() {{
  static const std::deque<PclNodeDesc> storage = {{
    {make_names}
  }};
  return storage;
}}

}}  // namespace

const std::vector<const PclNodeDesc*>& AllPclNodeDescs() {{
  static const std::vector<const PclNodeDesc*> descs = [] {{
    std::vector<const PclNodeDesc*> result;
    for (const PclNodeDesc& desc : DescStorage()) {{
      result.push_back(&desc);
    }}
    return result;
  }}();
  return descs;
}}

}}  // namespace pg
"""

    header = """// Generated by tools/pcl_import/generate.py from manifest/pcl_nodes.json.
// Do not edit by hand; run the generator instead.
#pragma once

#include <vector>

#include "pclgraph/nodes/node_descriptor.hpp"

namespace pg {

const std::vector<const PclNodeDesc*>& AllPclNodeDescs();

}  // namespace pg
"""

    docs_lines = [
        "# Generated node list",
        "",
        "Generated by `tools/pcl_import/generate.py`; do not edit by hand.",
        "",
        "Categories follow the PCL module directory",
        "(`io`, `filters`, `features`, `keypoints`, `registration`).",
        "The manifest can add a user-defined subcategory later without changing",
        "the PCL module.",
        "",
        "| Type id | Caption | Category | 中文分类 | 说明 |",
        "| --- | --- | --- | --- | --- |",
    ]
    for node in nodes:
        category, category_zh = category_for(node)
        info = infos[node["type_id"]]
        description_en = node.get("description_en") or (info.brief if info else "")
        if not description_en:
            description_en = node["caption"]
        description_zh = node.get("description_zh") or translations.get(
            node["type_id"], ""
        )
        description = description_zh or description_en
        description = description.replace("|", "\\|")
        docs_lines.append(
            f"| `{node['type_id']}` | {node['caption']} | {category} | "
            f"{category_zh} | {description} |"
        )
    docs = "\n".join(docs_lines) + "\n"

    return {
        "include/pclgraph/nodes/generated_node_table.hpp": header,
        "src/nodes/generated/generated_node_table.cpp": cpp,
        "docs/nodes.generated.md": docs,
    }


def write_outputs(root: Path, outputs: Mapping[str, str], check: bool) -> bool:
    if check:
        identical = True
        for relative, content in outputs.items():
            target = root / relative
            current = target.read_text(encoding="utf-8") if target.exists() else ""
            if current != content:
                print(f"drift: {relative}", file=sys.stderr)
                identical = False
        return identical
    for relative, content in outputs.items():
        target = root / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(content, encoding="utf-8", newline="\n")
        print(f"wrote {relative}")
    return True


def read_pcl_version(path: Optional[Path]) -> Optional[str]:
    if path is None:
        return None
    text = path.read_text(encoding="utf-8")
    match = re.search(r"set\(PACKAGE_VERSION\s+([^)]+)\)", text)
    return match.group(1).strip() if match else None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    script_dir = Path(__file__).resolve().parent
    repo_root = script_dir.parents[1]
    parser.add_argument("--manifest", type=Path,
                        default=script_dir / "manifest" / "pcl_nodes.json")
    parser.add_argument("--translations", type=Path,
                        default=script_dir / "translations" / "zh.json")
    parser.add_argument("--out", type=Path, default=repo_root)
    parser.add_argument("--include-dir", action="append", type=Path, default=[])
    parser.add_argument("--pcl-version", default=None)
    parser.add_argument("--pcl-config", type=Path, default=None)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--skip-libclang", action="store_true")
    args = parser.parse_args()

    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    expected_version = manifest.get("pcl_version")
    actual_version = args.pcl_version or read_pcl_version(args.pcl_config)
    if actual_version and expected_version and actual_version != expected_version:
        raise SystemExit(
            f"PCL version mismatch: manifest {expected_version}, found "
            f"{actual_version}"
        )

    include_dirs = list(args.include_dir)
    for include_dir in list(include_dirs):
        eigen = include_dir / "eigen3"
        if eigen.exists() and eigen not in include_dirs:
            include_dirs.append(eigen)
    validator = Validator(include_dirs, args.skip_libclang)
    translations = load_translations(args.translations)
    outputs = generate(manifest, translations, validator)
    if write_outputs(args.out, outputs, args.check):
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
