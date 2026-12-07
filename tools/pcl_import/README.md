# PCL node importer

`generate.py` owns the built-in PCL node table. The manifest is the hand-edited
part; generated C++ and docs must not be edited by hand.

## Inputs

- `manifest/pcl_nodes.json` — type ids, PCL module, ports, properties, point-type
  lists, setter mapping, compute family/hook, optional English overrides.
- `translations/zh.json` — Chinese descriptions keyed by `type_id`.
- PCL headers from the installed PCL (pinned to the manifest `pcl_version`).

## Outputs

- `include/pclgraph/nodes/generated_node_table.hpp`
- `src/nodes/generated/generated_node_table.cpp`
- `docs/nodes.generated.md`

`discover.py` is a separate audit pass. It scans public PCL module headers and
writes:

- `candidates/pcl_algorithm_candidates.json`
- `docs/pcl-algorithm-candidates.md`

## Run

```powershell
python -m pip install -r tools/pcl_import/requirements.txt
python tools/pcl_import/generate.py `
  --include-dir C:/vcpkg/installed/x64-windows/include `
  --pcl-version 1.15.1
python tools/pcl_import/generate.py `
  --include-dir C:/vcpkg/installed/x64-windows/include `
  --pcl-version 1.15.1 --check
python tools/pcl_import/discover.py `
  --include-dir C:/vcpkg/installed/x64-windows/include
```

Or configure CMake with `"-DPCLGRAPH_PCL_INCLUDE_DIR=..."` and
`"-DPCLGRAPH_PCL_VERSION=1.15.1"`, then build `pclgraph_generate` or
`pclgraph_generate_check`.

## Manifest rules

- `module` must be the PCL source directory: `io`, `filters`, `features`,
  `keypoints`, or `registration`. Non-PCL utility nodes use `tool`.
- Optional `subcategory` / `subcategory_zh` adds a user-defined second level:
  `3D/<module>/<subcategory>`. Leave them empty to follow PCL directly.
- `compute` is `generated:filter` for simple PCL filters or `hook:<name>` for
  multi-input/special logic implemented under `src/nodes/hooks/`.
- `point_types` accepts `all`, `pcl_xyz`, or an explicit list of point-type ids
  from `include/pclgraph/point_type.hpp`.
- `generated:filter` type ids must be derived from the PCL class name, e.g.
  `pcl::FastBilateralFilterOMP` -> `pcl.filter.fast_bilateral_filter_omp`.
  Do not add manual `serial`, `cpu`, or `old` suffixes. `legacy_name: true` is
  only for IDs that predate this rule and must stay stable.
- Property names, defaults, order, and point-type list order are compatibility
  contracts with saved projects. Do not rename or reorder them.
- A generated filter property with `setter` must name a public PCL method and
  argument index; the generator fails if libclang cannot find it.

## Validation

libclang parses only the manifest headers. If include paths are missing, the
generator fails instead of silently emitting a broken table. `--skip-libclang`
exists for offline manifest editing; it loses class/setter validation and brief
extraction.
