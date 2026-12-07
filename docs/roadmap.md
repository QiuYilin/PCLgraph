# Roadmap

1. **PCL source → PCLgraph automation**: the generation pipeline is done. Built-in nodes come from `tools/pcl_import/manifest/pcl_nodes.json`; libclang validates classes/setters, code generation emits descriptors and filter compute, and `pclgraph_generate_check` detects drift.
2. **PCL algorithm coverage**: expand the manifest from the current 36 nodes to the full set of node-able PCL algorithms. `tools/pcl_import/discover.py` audits public headers and writes `docs/pcl-algorithm-candidates.md`, splitting classes into `implemented`, `candidate-auto`, `candidate-hook`, and `skip`. Next batches add candidates that need hooks family by family.
3. **DLL generation**: export a graph as a reusable DLL/library with a generated entry point, similar to Halcon's HDEVELOP workflow.
4. **Agent-generated pipelines**: let an agent turn a common point-cloud task into a valid graph (project JSON) of existing PCLgraph nodes, backed by type checks, sample data, and metrics so the generated combination can be verified. This needs a headless graph runner and metric nodes so the agent can execute and validate what it generates.

## Open decisions

- **Distribution model**: whether custom nodes ship as a separate plugin library, PCLgraph becomes a desktop application, or it stays a library like taskgraph is still undecided. Install/export and packaging follow that decision.
