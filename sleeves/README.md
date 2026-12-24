# Reproduce the lower-leg checks

These scripts are review tools, not part of the editor or its builds. Run them in Node 24 with **two trusted Humanoit checkouts**, each with its dependencies installed. They execute source from both directories. No timing file needs to be uploaded.

Compare `dev` at `31ebd492` with the performance patch. Run the commands from this folder, replacing the example directories:

```sh
node nearest-solids.mjs ../baseline ../candidate
node atlas-bench.mjs ../baseline ../candidate --exact --passes=6 > update.json
node atlas-bind.mjs ../baseline ../candidate --passes=10 > binding.json
```

- **Geometry only**: `nearest-solids` uses generated sheets and no packs. It compares all reported gaps and normals, in order, including ties, mirrored coordinates and refitted faces. The collapsed edge check is for the candidate alone. A mismatch stops the run.
- **Playback and scrub**: install the same local Epic body and lower-leg anatomy packs for both checkouts. `atlas-bench` uses Petite, the left leg, 45 parts, `FootRaise` and `FootKneel`. The timed region covers only the update. Inspect the held fit separately under `settle`. Two warm-up passes per launch order; skip the first five samples of each pass. `--exact` first compares output buffers and readouts in a separate process; omit it when comparing a change meant to alter those values.
- **Setup**: `atlas-bind` uses the same installed packs. It reports binding with the assets already in memory. The first and repeated bind have different costs. It does not time downloads, application startup or rendering.

The [animated fork comparison](../outlet-preview.gif) shows a separate geometric change on a synthetic tube. The degree label is a test hinge angle, not an ankle measurement.
