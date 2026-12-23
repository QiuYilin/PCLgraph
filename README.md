# PCLgraph

Version **0.1.0**.

PCLgraph is a 3D vision dataflow framework built on the [Point Cloud Library (PCL)](https://pointclouds.org/), with [taskgraph](https://github.com/QiuYilin/taskgraph) as the graph runtime and ImGui workbench. Every PCL algorithm is a typed node; point clouds travel between nodes as `pg::CloudData`; a graph is a first-order, single-assignment, acyclic term (taskgraph semantics), and one `run` computes its value.

The repository is named PCLgraph; the CMake project is `pclgraph` (targets `pclgraph::Core` / `pclgraph::Nodes`), and the C++ namespace is `pg`. Longer-term goals are in [docs/roadmap.md](docs/roadmap.md).

![PCL Demo: the Point Cloud Registration graph in the workbench](docs/images/pclgraph.gif)

## Why PCLgraph

PCL is a mature, widely used point-cloud library with a long history of contributed algorithms. In recent years its release cadence has been conservative, PCL 2.0 has not shipped, and much new work lives in separate research code rather than in the library.

PCL also relies heavily on templates: the point type is usually a compile-time choice. PCLgraph keeps the PCL instantiations inside the nodes and moves that choice to the graph edge, where a port type selector picks the concrete type. Trying an algorithm, wiring a pipeline, and comparing results no longer require writing a new template stack for every point type.

PCLgraph targets two groups: people learning point-cloud processing, who can build and inspect a pipeline visually, and researchers validating algorithms, who can drop a new method into a graph and compare it with existing nodes. Once built, changing the graph topology, parameters, or a supported point type does not require recompiling, so new combinations can be validated by editing the graph. It makes PCL algorithms easier to use, combine, and reuse.

## Modules

| Path | Target | Contents |
| --- | --- | --- |
| `include/pclgraph/` | — | Public headers: point types, algorithm registry, `CloudData` / `TransformData` / `DoubleData`, `PclAlgorithmNode`, generated node table. |
| `src/` | `pclgraph::Core` | Point-type registry and algorithm dispatch; depends on `taskgraph::Core` and `pcl_common`. |
| `src/nodes/` | `pclgraph::Nodes` | Generated node descriptors, `PclAlgorithmNode`, per-family compute hooks, and `RegisterPclNodes`. |
| `tools/pcl_import/` | — | Manifest -> descriptor table/docs generator (libclang validates PCL classes and setters). |
| `src/smoke.cpp` | `pclgraph_smoke` | Minimal consumer linking `pclgraph::Nodes`. |
| `examples/core/` | — | `pclgraph-core-example` (minimal Reader → VoxelGrid → Writer graph) and `pclgraph-custom-node-example`. |
| `examples/ui/` | — | `pclgraph-ui-example`: taskgraph ImGui workbench plus the single demo project (registration + four troubleshooting graphs). |
| `tests/` | `pclgraph_tests`, `pclgraph-filter-scene-check` | gtest suites for core and nodes, plus the 30-node `pcl.filter.*` coverage regression; the demo UI check lives in `examples/ui`. |

Layering: `pclgraph::Nodes` → `pclgraph::Core` → `taskgraph::Core`. The UI example additionally links `taskgraph::Ui` and `imgui-vtk`.

# Dependencies

C++17. Prefer [vcpkg](https://github.com/microsoft/vcpkg) for dependencies; custom ports come from the personal registry [QiuYilin/vcpkg-registry](https://github.com/QiuYilin/vcpkg-registry). taskgraph comes from the registry as `taskgraph[ui-imgui] >= 0.6.0` (ImGui frontend), which brings `hello-imgui` transitively as the workbench runner. taskflow must be **3.11.0** (the last release that builds as C++17; the builtin registry already defaults to 4.x). PCL comes from the vcpkg `pcl` port (Boost is transitive), and tests use `gtest`. The UI's 3D point-cloud view uses `imgui-vtk` from the registry, which brings VTK 9, gl3w, and glfw3 transitively.

The control-flow nodes (`StartNode`, `BranchNode`, `Compare`, `BoolAnd/Or/Not`, loops) consume `taskgraph/ControlFlow.hpp`, which the registry port ships from `0.6.0` on. For taskgraph development you can still build against a local checkout with `-DPCLGRAPH_TASKGRAPH_DIR=<taskgraph checkout>`; PCLgraph does not vendor or patch taskgraph sources.

Dependencies can be installed in classic mode or manifest mode.

## Classic mode

Copy the `registries` entry from [`.github/manifest/vcpkg-configuration.json`](.github/manifest/vcpkg-configuration.json) into `vcpkg-configuration.json` at the vcpkg root, add `default-registry` for your vcpkg checkout, and keep the personal registry's `baseline` from that file. `taskflow`, `imgui-vtk`, and `taskgraph` resolve from the personal registry; other ports stay on that checkout.

Base (core and its tests):

```powershell
C:\vcpkg\vcpkg.exe install taskflow spdlog nlohmann-json pcl gtest --triplet x64-windows
```

`PCLGRAPH_TASKGRAPH_UI=imgui` additionally needs:

```powershell
C:\vcpkg\vcpkg.exe install "imgui[docking-experimental,glfw-binding,opengl3-binding]" opengl imgui-node-editor imgui-vtk portable-file-dialogs "taskgraph[ui-imgui]" --triplet x64-windows
```

Classic mode installs packages into the vcpkg installed tree, and CMake finds them through the vcpkg toolchain. When switching between modes in the same build directory, delete it first: vcpkg does not allow changing `VCPKG_MANIFEST_MODE` inside one build tree.

## Manifest mode

Use [`.github/manifest/vcpkg.json`](.github/manifest/vcpkg.json) and [`.github/manifest/vcpkg-configuration.json`](.github/manifest/vcpkg-configuration.json) to install the same dependencies (including `taskgraph[ui-imgui]`) into the manifest tree:

```powershell
C:\vcpkg\vcpkg.exe install --x-manifest-root=.github/manifest --triplet x64-windows
```

Packages install into `.github/manifest/vcpkg_installed/` (ignored by Git); configure CMake with `-DVCPKG_MANIFEST_MODE=ON -DVCPKG_MANIFEST_DIR=.github/manifest`.

# Build

Configure with the vcpkg toolchain. The example below uses classic mode:

```powershell
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake -DVCPKG_TARGET_TRIPLET=x64-windows -DPCLGRAPH_TASKGRAPH_UI=imgui
cmake --build build --config Release
```

For manifest mode, add `-DVCPKG_MANIFEST_MODE=ON -DVCPKG_MANIFEST_DIR=.github/manifest` to the configure command. Executables land in `build/bin/<config>/`.

| Option | Values | Default | Meaning |
| --- | --- | --- | --- |
| `PCLGRAPH_BUILD_EXAMPLES` | `ON` / `OFF` | `ON` | Build the core examples, and `pclgraph-ui-example` when the UI is `imgui`. |
| `PCLGRAPH_TASKGRAPH_UI` | `imgui` / `qt` / `none` | `none` | Only `imgui` builds PCLgraph's UI example. |
| `PCLGRAPH_TASKGRAPH_DIR` | path | empty | Build against a local taskgraph source checkout instead of `find_package`. |
| `PCLGRAPH_DEMO_PCD` | file path | empty | Local `chef.pcd` for the UI demo; empty downloads the PCL sample at build time. |
| `PCLGRAPH_BUILD_DOCS` | `ON` / `OFF` | `OFF` | Generate API docs with Doxygen (`doc`). |
| `PCLGRAPH_PCL_INCLUDE_DIR` | path | empty | PCL include dir passed to `pclgraph_generate`. |
| `PCLGRAPH_PCL_VERSION` | string | empty | Expected PCL version for `pclgraph_generate`. |

PCLgraph currently has no install or export rules, so there is no `find_package(pclgraph)` yet; the examples link the in-tree targets.

## API docs

API docs are off by default. Configure with `-DPCLGRAPH_BUILD_DOCS=ON` (Doxygen required), then generate them with:

```powershell
cmake --build build --target doc
```

Output: `build/docs/html/index.html`. If CMake cannot find Doxygen, configure with `-DDOXYGEN_EXECUTABLE="C:/Program Files/doxygen/bin/doxygen.exe"` or add `C:\Program Files\doxygen\bin` to `PATH`.

# Tests

```powershell
ctest --test-dir build -C Release --output-on-failure
```

`pclgraph_tests` covers the point-type registry, `CloudData`, and algorithm dispatch, plus Reader inference, filters, `NormalEstimation` / `FPFH`, keypoints, `ICP` / `NDT` / `SAC-IA` / `FPCS`, strict type matching, the Reader → VoxelGrid → Writer graph, the four troubleshooting nodes (`Euclidean Cluster`, `Point Count`, `Axis Extent`, `Retention Ratio`), a `Point Count → Compare → Branch` run, and a load-only regression of `examples/ui/projects/demo/graphs/graph-000.json` (16 nodes, 21 data edges, 21 control edges). The UI example's `--check` opens the demo project without a window, runs all five graphs, verifies the keypoint count and alignment error, and asserts the four troubleshooting branch outcomes. `pclgraph-filter-scene-check` runs the synthetic 30-node filter coverage regression.

The test `PATH` uses the toolchain's `VCPKG_INSTALLED_DIR` and `VCPKG_TARGET_TRIPLET`: Debug loads `<triplet>/debug/bin`, and every other configuration loads `<triplet>/bin`. `ctest --test-dir build -C Release` then finds the PCL and gtest DLLs in the install tree that built the tests, whether that tree is the classic vcpkg install or a manifest root such as `.github/manifest/vcpkg_installed/`.

# Node generation

Built-in node ports, properties, descriptions, and point-type rules live in
`tools/pcl_import/manifest/pcl_nodes.json`. `generate.py` validates PCL classes
and setter signatures with libclang, extracts the English `\brief`, pulls Chinese
descriptions from `translations/zh.json`, and writes:

- `include/pclgraph/nodes/generated_node_table.hpp`
- `src/nodes/generated/generated_node_table.cpp`
- `docs/nodes.generated.md`

Categories follow PCL's module directories. A manifest node can add optional
`subcategory` / `subcategory_zh` (for example, splitting filters by purpose)
without changing its PCL module; the generator composes
`3D/<module>/<subcategory>`.

```powershell
python -m pip install -r tools/pcl_import/requirements.txt
cmake --build build --target pclgraph_generate
cmake --build build --target pclgraph_generate_check
cmake --build build --target pclgraph_discover_candidates
```

Pass `"-DPCLGRAPH_PCL_INCLUDE_DIR=C:/vcpkg/installed/x64-windows/include"` and
`"-DPCLGRAPH_PCL_VERSION=1.15.1"` when configuring. `pclgraph_generate_check`
compares generated content byte-for-byte and fails on drift; it is the local CI
equivalent while this repository has no workflow file.

`pclgraph_discover_candidates` refreshes
[`docs/pcl-algorithm-candidates.md`](docs/pcl-algorithm-candidates.md) and
`tools/pcl_import/candidates/pcl_algorithm_candidates.json`. The audit lists
every PCL class with an algorithm entry point, marks the ones already in the
manifest, and separates likely auto-generatable filters from nodes that need a
hook. It is a header-level scan; manifest entries are still validated by
libclang during generation.

The category backup from before the PCL-module switch is intentionally ignored:
`docs/node-categories.original.md`.

# Usage

## core

`examples/core/minimal/main.cpp` builds Reader → VoxelGrid → Writer and prints the point counts:

```cpp
tg::Controller project;
pg::RegisterPclNodes(project);
auto graph = project.createGraph();

auto reader = std::dynamic_pointer_cast<pg::PclAlgorithmNode>(
    project.createNode("pcl.io.reader"));
auto grid = std::dynamic_pointer_cast<pg::PclAlgorithmNode>(
    project.createNode("pcl.filter.voxel_grid"));
auto sink = std::dynamic_pointer_cast<pg::PclAlgorithmNode>(
    project.createNode("pcl.io.writer"));
graph->addNode(reader);
graph->addNode(grid);
graph->addNode(sink);

reader->SetPropertyValue("path", "points.pcd");
grid->SetPropertyValue("leaf_x", 2.0);
grid->SetPropertyValue("leaf_y", 2.0);
grid->SetPropertyValue("leaf_z", 2.0);
sink->SetPropertyValue("path", "downsampled.pcd");

graph->connect(reader->outputPort(0), grid->inputPort(0));
graph->connect(grid->outputPort(0), sink->inputPort(0));

if (const auto error = project.tryRun(*graph)) {
    std::cerr << "run failed: " << *error << '\n';
    return 1;
}
```

Built-in nodes are descriptors, not hand-written classes. Registration is required before `createNode(type_id)`, project loading, or building the workbench palette.

## core + ui

`examples/ui/main.cpp` registers PCL nodes, opens a project, and adds the point-cloud monitor to the taskgraph workbench:

```cpp
tg::Controller project;
pg::RegisterPclNodes(project);
project.openProject("projects/demo");

Ui ui(project, "pclgraph");
auto point_cloud = std::make_shared<PointCloudPanel>();
ui.AddMonitorView(point_cloud->MakeMonitorView());
ui.Run();
```

The workbench adds an editable **Node Catalog** seeded from the registered PCL categories, and a **Description** tab next to Properties with the selected kind's bilingual description and a per-node note saved in the project. The example passes `pclgraph` as the application name, so the session and Node Catalog live under PCLgraph's own user-config directory instead of sharing taskgraph's.

## Custom nodes

Derive from `pg::PclNodeBase`, declare `tg::In<pg::CloudData>` / `tg::Out<pg::CloudData>` ports, implement the port hooks and `compute()`, then register the type:

```cpp
class TranslateNode final : public pg::PclNodeBase {
 public:
  static constexpr const char* kTypeId = "custom.translate";
  struct InPort { tg::In<pg::CloudData> cloud; };
  struct OutPort { tg::Out<pg::CloudData> cloud; };

  TranslateNode()
      : inport{tg::In<pg::CloudData>{this, 0}},
        outport{tg::Out<pg::CloudData>{this, 0}} {
    setTypeId(kTypeId);
  }

  unsigned int nFixedPorts(tg::PortType) const override;
  tg::NodeDataType fixedDataType(tg::PortType, unsigned int) const override;
  const char* fixedPortId(tg::PortType, unsigned int) const override;
  const char* fixedPortCaption(tg::PortType, unsigned int) const override;
  void compute() override;
  // onSetInPortData / getOutPortData ...
  InPort inport;
  OutPort outport;
};

project.registerNodeType<TranslateNode>("Translate", "3D/tool");
```

See [docs/custom-nodes.md](docs/custom-nodes.md) for the full node, multi-point-type dispatch, and tests; `examples/core/custom-node` is the runnable version.

# Nodes

Point clouds travel through the graph as `pg::CloudData` (a type-erased handle plus a concrete point-type descriptor). Ports match point-type ids strictly; use the Convert node to change type, and register everything with `pg::RegisterPclNodes(tg::Controller&)`.

Point types follow PCL's precompiled point-type set, plus `pcl::Normal`. Reader infers the type; Writer matches its upstream. Type selectors live on the port.

Categories follow PCL's module directories (`3D/io`, `3D/filters`, `3D/features`, `3D/keypoints`, `3D/registration`); non-PCL utility nodes use `3D/tool`. The manifest supports an optional user-defined subcategory while keeping that PCL module as the primary directory.

See [docs/nodes.md](docs/nodes.md) for per-node type constraints and [docs/nodes.generated.md](docs/nodes.generated.md) for the generated node table.

# Examples

- `pclgraph-core-example`: builds Reader → VoxelGrid → Writer in code and prints the point counts before and after downsampling.
- `pclgraph-custom-node-example`: defines, registers, and runs a custom PCL node.
- `pclgraph-ui-example`: opens the single `examples/ui/projects/demo` project in the taskgraph ImGui workbench. It contains the registration pipeline (VoxelGrid, ISS3D, NormalEstimation, FPFH, SAC-IA, ICP) plus four troubleshooting graphs (ROI → cluster tolerance → voxel, hole vs. flyer denoising, thin-wall sampling, parameter-domain check) driven by `Branch` / `Compare` decisions. `--check` runs all five graphs without a window and validates the registration error and every branch outcome.
- `pclgraph-filter-scene-check`: headless 30-node `pcl.filter.*` coverage regression in `tests/filter_scene`; not a user-facing example.

See [docs/ui.md](docs/ui.md) for the UI.
