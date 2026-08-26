# TensorFleet carrier B2.23 J802 acceptance fixture

This fixture was captured from immutable carrier B2.23 after moving only J802
to `(116.0 mm, 9.0 mm, 180 degrees)` on B.Cu. The top-level routing problem
declares 15 non-ground J802 connections and five D-PHY differential pairs.

The committed inputs are the unmodified post-processing problem and its source
SimpleRouteJson. Generated solver outputs are ignored because the acceptance
runner recreates them and writes a machine-readable report.

Expected SHA-256 values:

- `post-processing-input.json`:
  `66e254f7a49d9d89bd263177e44423e04b8b753c4939bb0e94c0c53476d56344`
- `router-input.simple-route.json`:
  `9f773aa69617f4f7429f1211568af81d58ba8c3806d81efc52a56327f1f46836`

Run the solver stage with exact Bun 1.4.0:

```sh
bun run scripts/run-b2-23-solver-acceptance.ts \
  fixtures/tensorfleet-b2.23-j802/post-processing-input.json \
  reports/b2-23-solver-acceptance.json
```

A solver-stage pass is necessary but not sufficient. The carrier repository
must then import the solver copper unchanged and pass KiCad DRC, connectivity,
endpoint, pair-skew, and release gates without a copper repair.
