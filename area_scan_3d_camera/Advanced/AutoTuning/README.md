# AutoTuning Sample

This sample connects to a Mech-Eye Industrial 3D Camera, runs either the complete camera-side auto-tuning workflow or the exposure-only workflow with a selected ROI and exposure effect, reports the parameter group that contains the applied result, exports all parameter groups to `AutoTunedUserSets.json`, and captures one 3D frame with the applied result.

By default, the selected exposure, coding-mode, and post-processing parameters are atomically applied and persisted to the active user set. Run `AutoTuning --exposure-only` to adjust only the exposure parameters while preserving the coding mode and post-processing parameters.

`runAutoTuning()` returns an `ErrorStatus`, not a separate parameter object. After the call succeeds, the result is in the active user set printed by the sample. The exported JSON file contains all user sets; use the printed active user-set name to identify the auto-tuned result.

The Mech-Eye SDK and camera firmware must be from the same release. Upgrade the camera firmware before running this sample if the versions do not match.

Auto tuning is unavailable while Partition Projection is active (`Scan3DPartitionProjection` is true). Turn off Partition Projection and retry. `runAutoTuning()` then returns that reason in `ErrorStatus`. Query `getAutoTuningCapabilities()` first if you need to distinguish this from unsupported firmware.

## Build

Configure and build this directory with CMake after installing Mech-Eye SDK:

```bash
mkdir build
cd build
cmake ..
cmake --build . --config Release
```

Run full auto tuning:

```bash
AutoTuning
```

Run exposure-only tuning:

```bash
AutoTuning --exposure-only
```

> Note: this is the **one-shot** auto-tuning sample. To reproduce the interactive three-step
> Viewer wizard (reference image + ROI, exposure previews, post-processing preview), see
> `Advanced/InteractiveAutoTuning`, which uses `AutoTuningSession`.
