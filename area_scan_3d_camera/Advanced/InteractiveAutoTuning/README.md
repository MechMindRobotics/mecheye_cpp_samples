# InteractiveAutoTuning

This sample reproduces the complete three-step auto-tuning wizard of the Eye Viewer through the
interactive session API (`AutoTuningSession`):

## Build

Install a Mech-Eye SDK version that contains the interactive session API. Configure and build
this sample directory with CMake:

```bash
mkdir build
cd build
cmake ..
cmake --build . --config Release
```

Use camera firmware from the same release. The sample checks whether the connected firmware
supports the interactive session protocol before starting the workflow.

## Workflow

1. **Reference image**: `captureReference()` returns the dedicated reference frame. Draw the ROI
   on this exact frame; its coordinates (and `referenceId`) are only valid for it. Do not use a
   frame from `capture2D()`. The sample saves that exact frame as `AutoTuningReference.pgm`
   (monochrome) or `AutoTuningReference.ppm` (color). These are binary Netpbm images with 8-bit
   pixels; the PPM file stores RGB bytes even though the SDK returns BGR pixels.
2. **Exposure previews**: `generateExposurePreviews(referenceId, roi)` returns two real point
   clouds (`exposurePriority` and `speedPriority`) plus a `planId` for the generated plan.
3. **Editable post-processing preview** (full auto tuning only):
   `getPostProcessParameters(selection)` dynamically returns exactly the parameters supported by
   that model/effect. Submit the complete edited set to `generatePostProcessPreviewEx()`. The first
   preview acquires patterns; later edits of the same exposure candidate use device-side
   reprocessing. `resetPostProcessPreview()` restores the selected product preset. When a
   parameter has an alternative value, the sample previews that edit again after reset and
   applies the final edited canonical readback; otherwise it applies the reset preset.

Finally, `applyEx(selection, previewId, previewRevision)` applies exactly the most recently
validated canonical readback and atomically persists it to the active user set. Exposure-only
mode continues to use `apply(selection)` because it has no post-processing preview token.
After either Apply succeeds, the sample verifies the active user-set name and enumerates its
available parameters through `camera.currentUserSet()`. It reads each value through the public
`Parameter` API and prints the **actual applied values**, including exposure and gain when those
parameters exist on the connected model. The pre-Apply canonical list contains only the selected
post-processing preview parameters; it is not the final parameter group. Parameter names, types,
and counts come from the camera rather than a hard-coded model list. Command, category, and binary
register nodes have no printable configuration value and are counted as omitted in the console.

Usage:

```
InteractiveAutoTuning [--exposure-only] [--expected-ip=<address> --expected-serial=<serial>] [--roi=x,y,width,height]
```

- Default: full auto tuning (exposure + coding mode + post-processing), complete reference image
  as ROI, exposure priority selected. Surface quality is preferred when available; otherwise the
  sample selects the first post-processing effect advertised by the connected camera.
- `--exposure-only`: only steps 1-2; the coding mode and post-processing parameters are kept
  unchanged and `selection.hasPostProcessEffect` must stay `false`.
- `--expected-ip` and `--expected-serial` must be supplied together. In this mode the sample
  connects directly to that IP, checks the connected camera's actual IP and serial number, and
  aborts before starting the session if either value differs. Use these guards when automating a
  run that will apply and persist parameters; no discovery-list input is required.
- `--roi=x,y,width,height` uses nonnegative integer pixel coordinates in the reference image,
  with positive width and height. For example, `--roi=20,40,34,10` selects a 34-by-10 region
  beginning at pixel (20, 40). The sample rejects malformed or overflowing numbers before
  connecting and rejects a rectangle outside the *newly captured* reference frame or its
  advertised selectable range before generating previews. Omitting the option retains the empty
  ROI, which selects the full range.
  This CLI does not pause after saving the image: an operator who needs to draw an ROI on the
  current frame should use the session API in an interactive client instead of assuming a saved
  image from a previous run has the same `referenceId` or scene content. This is a one-shot
  example: once the camera identity and reference ROI checks pass, it continues to Apply and
  persist without an additional confirmation prompt.

Output files:

| File | Content |
|---|---|
| `AutoTuningReference.pgm` or `.ppm` | Exact ROI reference frame returned by `captureReference()` |
| `ExposurePriority.ply` | Point cloud of the exposure-priority candidate |
| `SpeedPriority.ply` | Point cloud of the speed-priority candidate |
| `<Effect>PresetPreview.ply` | Initial preset preview (full auto tuning only) |
| `<Effect>EditedPreview.ply` | Edited preview, when a value has an alternative |
| `<Effect>ResetPreview.ply` | Reset product-preset preview |
| `<Effect>FinalEditedPreview.ply` | Final edited preview that is applied, when an alternative value exists |
| `AutoTunedUserSets.json` | Export of **all** user sets on the device after applying |

The console prints `Applied user set <name> (<count> parameter values):` followed by the values
read from that active user set. `AutoTunedUserSets.json` is an optional archive of **all** device
user sets, not a separate return value or a file containing only the tuning result. For any one
parameter, applications can also use `camera.currentUserSet().getParameter(name)` directly.

Important contracts:

- ROI coordinates always belong to the returned reference image; an empty ROI selects the full
  selectable range. Failure to save that frame stops the sample before exposure preview or Apply.
- `planId` cannot be reused across sessions or after a new reference capture; a configuration or
  user-set change invalidates it (`MMIND_STATUS_INVALID_STATE`), and the correct recovery is to
  capture a new reference image.
- A successful `apply()` has already persisted the parameters; do not call
  `saveAllParametersToDevice()` afterwards. `camera.userSetManager().saveToFile()` exports all
  user sets, not just the auto-tuned one.
- Full auto tuning requires `selection.hasPostProcessEffect = true`; exposure-only requires
  `false` and must not call the post-processing query/preview/reset APIs.
- Parameter and enum counts are dynamic. Do not hard-code a model-specific list. The C API uses
  caller-owned count/capacity/pointer buffers and reports required counts without truncation; the
  C++ wrapper performs those allocation passes automatically.
- The original session functions remain protocol version 1 compatible. Dynamic query/edit,
  cached reprocessing, reset, preview tokens and `applyEx()` require
  `capabilities.protocolVersion >= 2`; old firmware returns `MMIND_STATUS_NO_SUPPORT_ERROR`
  without sending an unsupported Ex command. This version is unrelated to ImageReply framing,
  which remains version 1.
- Every successful Ex preview supersedes the previous preview token. `applyEx()` accepts only the
  latest token and persists exactly its canonical device readback; an edited-but-not-previewed
  local vector can never be applied.
- A timeout does not equal cancellation: query `getStatus()` or call `cancel()` before retrying.
  After an apply with an uncertain outcome the API returns `MMIND_STATUS_DEVICE_STATE_UNKNOWN`;
  reconnect and inspect the device instead of retrying blindly.
- `MMIND_STATUS_LOCAL_PARAMETER_CACHE_STALE` is different: the device confirmed and persisted
  Apply, and the returned user set, apply ID and fingerprint are valid. Refresh the local parameter
  state by disconnecting and reconnecting; do not repeat Apply. The example prints
  those confirmed identifiers and exits with code 2 rather than calling its generic
  failure/cleanup path. It does **not** enumerate or print final parameter values from the stale
  cache. If the subsequent public-parameter readback or optional JSON export fails after a
  successful Apply, the sample likewise reports the confirmed Apply separately and never retries
  or cancels it as though persistence had failed.
- Close the session explicitly with `close()` on the normal path; on errors, cancel-then-close
  is best-effort cleanup. The destructor only releases the local handle. If transport disappears
  before `close()`, the server reclaims the abandoned session after its idle timeout.
- If the camera firmware predates the session protocol, `getAutoTuningCapabilities()` returns
  `MMIND_STATUS_NO_SUPPORT_ERROR` with an upgrade hint; there is no local fallback.
- Auto tuning is unavailable while Partition Projection is active (`Scan3DPartitionProjection`
  is true). `getAutoTuningCapabilities()` then reports both workflows as unsupported and
  `createAutoTuningSession()` returns `NO_SUPPORT_ERROR` with that description. Turn off the
  Partition Projection switch (`Scan3DPartitionProjection`) and retry.
- Run the session methods on a worker thread in GUI applications; `cancel()` is the only method
  that may be called from another thread while an operation is running. It uses the same serialized
  camera request channel, so it takes effect only after that operation returns or times out; it is
  not an immediate transport-level interrupt.

Compare with the one-shot sample `Advanced/AutoTuning` (`Camera::runAutoTuning()`), which runs
the same engine without any interaction and returns only a final status.

## Offline checks

`tests/InteractiveAutoTuningOfflineTest.cpp` checks decimal parsing and overflow, reference
and selectable ROI boundaries, exact PGM/PPM dimensions and row order, BGR-to-RGB conversion,
failed file opens, and applied-user-set output against a controlled public `UserSet`/`Parameter`
readback fixture (including dynamic parameter counts and read failure). It includes the sample
source in a separate test translation unit, is not part of the published CMake sample target,
and never opens a camera connection. Build it
explicitly against the installed SDK headers and `MechEyeApi` library with a C++14-capable
compiler, then pass it an existing, empty temporary output directory. A successful run prints
`Offline sample checks: PASS, failures=0`; the directory will contain a 3-by-2 PGM and PPM.
