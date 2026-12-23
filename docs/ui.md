# UI

The `pclgraph-ui-example` runs the taskgraph ImGui workbench with the PCL nodes registered.

## Point Cloud

The example registers one monitor kind, `point-cloud`, titled **Point Cloud**. taskgraph owns the window, docking, and the source toolbar. Each window keeps its own camera and point size.

- **View > Monitor** opens one window when none is open, using this kind.
- **New Monitor**, on the title bar immediately to the right of **Help**, opens another independent window. The title stays **Point Cloud**.
- **Source** and **Follow Selection** come from taskgraph. Follow is on by default and tracks the canvas selection. **Source** pins one `graph / node / port` output.
- The content area is a VTK view of `CloudData` that has XYZ. **Fit** resets that window's camera. **...** changes that window's point size. The status line shows the point type and point count.
- The window starts floating and can be dragged into the dockspace.

## Output

The Output panel summarizes `CloudData` and `TransformData`, including the point type, point count, organized size and fields, and a transform's translation, angle, and axis.

## Graph and Node Description

The **Secondary Side Bar** holds two tabs: **Properties** and **Description**. The Description tab follows the current selection: a node shows its kind's caption, type ID, category, description, and a **Note** section in the active UI language; a graph (its Explorer row or graph tab) shows the graph name, a **Graph** line, and the graph-level remark in the same **Note** section. When a node kind has a documentation URL, an **Open Documentation** link appears. With no graph or node selected (or a connection selected) it shows `Select a graph or node to see its description.`; a kind no longer in the registry shows `Unknown node kind`. **View > Properties** and **View > Description** toggle the two tabs; closing both hides the side bar. Switching **Preferences > Language** between English and Chinese updates the built-in UI and the category and description text. PCLgraph nodes carry English and Chinese descriptions and currently set no documentation URL.

The **Note** section belongs to the selected node instance or the selected graph, not to its kind. **Edit** opens an input, **Save** writes the note into the project and marks it dirty, and **Cancel** or selecting another item discards the edit. Node notes travel with node copy/paste; a graph remark travels with whole-graph copy/cut/paste and undo. Both are saved in the project (graph JSON `remark`) and do not show on the canvas or in Explorer.

## Node Catalog

The activity bar's **Node Catalog** item opens a view in the **Primary Side Bar** with two panes: **Available** (the read-only registered kinds, grouped by category, with a filter) and **My Catalog** (an editable folder tree). The first launch seeds My Catalog from the registered categories, so PCLgraph's `3D/io`, `3D/filters`, `3D/features`, `3D/keypoints`, `3D/registration`, `3D/tool`, and `Flow` control nodes become folders in registration order. The example passes `pclgraph` as the application name, so the session, the catalog, and the description overrides live under `%APPDATA%/pclgraph/`; the catalog file is `%APPDATA%/pclgraph/node_catalog.json`. Removing an entry only affects new-node pickers, never the nodes already in an open project.

- Drag a row from **Available** into a folder or onto the root to add it; right-click and choose **Add to My Catalog** to add it to the selected folder. There is no double-click add.
- In **My Catalog**, right-click a folder or the root to create or delete folders, rename folders in place, and remove node entries. Drag folders and entries to reorder; dropping on the lower half of a folder row moves the item inside, the upper half inserts it before.
- Right-click a My Catalog node entry and choose **Edit Description** to override that kind's built-in description. The override is a single text used in both languages and is stored separately in `%APPDATA%/pclgraph/node_type_descriptions.json`; it applies to the Description tab, the Available / My Catalog hover text, and the Quick Pick hover panel, but is not written into the project. **Reset to Default** clears it.
- A `type_id` left in the catalog after its kind stops being registered stays visible as `type_id (Missing kind)` and cannot be selected; registering the kind again restores it.
- Every new-node entry point (Explorer **+ Node**, graph **New Node**, canvas **New Node**, and the editor's **Space** shortcut) uses My Catalog. The full registered list is only in the Node Catalog view.

## Projects and checks

`pclgraph-ui-example` opens the single `projects/demo` project next to the executable by default. `--project <dir>` opens another project directory instead.

The program reads `prepare.txt` from the chosen project root before opening it:

- `demo`: prepares both the registration demo (`source.pcd`, `target.pcd`) and the deterministic synthetic clouds (`roi-in.pcd`, `denoise-in.pcd`, `thin-wall-in.pcd`, `frame-a-in.pcd`, `frame-b-in.pcd`).
- `registration`: prepares only the registration demo (`source.pcd`, `target.pcd`).
- `troubleshooting`: generates only the synthetic clouds.
- Missing or other: skip preparation.

Graph wiring is created at load from port data types. The bundled project sets explicit Reader `point_type`, so the canvas shows the full wiring even before inputs are generated. A Reader left on `Auto` needs its input file to exist at load; a connection that cannot be created is logged and skipped, leaving nodes without wires.

`--check` runs without a window:

1. Prints each graph's node/connection count and checks that every `pcl.filter.*` node has an incoming connection. It then runs every graph and prints each output's `debugSummary()`; `DoubleData` also prints its value.
2. Runs the point-cloud-to-VTK conversion used by the Point Cloud view.
3. If the project has a Reader for `target.pcd` and a Writer for `aligned.pcd`, runs the ISS3D keypoint count and nearest-neighbor alignment checks. When registration data is unavailable, that graph is skipped and the remaining graphs still run.
4. If the project contains a `pcl.segmentation.euclidean_cluster_extraction` node, checks the four troubleshooting branch outcomes: coarse/tight cluster counts and `roi-tight.pcd`, SOR retention and `denoise-sor.pcd`, non-empty uniform sampling and `thin-wall-uniform.pcd`, and both frame retentions plus `frame-b-sor.pcd`.

The default `--check` validates the single demo project through `pclgraph_ui_demo_check`. The 30-node filter coverage remains a separate headless test (`pclgraph-filter-scene-check` in `tests/filter_scene`).
