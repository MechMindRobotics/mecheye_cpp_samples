# Partition ROI: query, rectangle, and concave polygon

This sample uses the area-camera `PartitionRoiTool` API. It requires an SDK build containing
`area_scan_3d_camera/PartitionRoi.h` and matching native and language binding libraries. An older
installed SDK or a published package without this API cannot build/run this sample.

The same options are available in C++, Python, and C#. `--help` and invalid-option checks run
before connecting to a camera. No discovery or automatic choice of camera is performed.

## Query only

```text
PartitionRoi --ip CAMERA_IP
```

This reads capabilities and, when supported, the current configuration. It does not capture,
set parameters, or save a user set. An unsupported device prints the capability reason.

## Apply one rectangle or a concave L-shaped polygon

```text
PartitionRoi --ip CAMERA_IP --apply --action rectangle --region X,Y,WIDTH,HEIGHT --z-min MIN_MM --z-max MAX_MM
PartitionRoi --ip CAMERA_IP --apply --action polygon --region X,Y,WIDTH,HEIGHT --z-min MIN_MM --z-max MAX_MM
```

Replace the uppercase placeholders with values chosen for your scene. There are no guessed
depth defaults. Depths are cam0 optical-axis millimeters, with `0 < MIN_MM < MAX_MM <= 1000000`.
They are rounded to 0.001 mm before submission; a collapsed interval is rejected.

`--region` contains integer boundaries in the returned **reference image**: nonnegative X/Y,
WIDTH/HEIGHT at least 64, with all boundaries inside that image. The polygon action constructs
a six-vertex concave L inside this rectangle. Its corners, relative to X/Y, are
`(0,0), (WIDTH,0), (WIDTH,HEIGHT/2), (WIDTH/2,HEIGHT/2), (WIDTH/2,HEIGHT), (0,HEIGHT)`
using integer half extents. This demonstrates concavity; adapt the vertex list for an actual
workpiece. The sample replaces the **entire ROI list** with this one region.

The geometry flow is:

1. Read the peer's capabilities and current configuration.
2. Call `captureReferenceFrame` (`capture_reference_frame` / `CaptureReferenceFrame`).
3. Save that exact grayscale image as `partition_reference.pgm`, or the path supplied with
   `--reference-file`. The file is overwritten. No image window is opened.
4. Convert region boundaries using **that frame's own** `imageBoundaryToCanonicalPoint` helper. Canonical
   coordinates are `OrientedCam0Distorted1x1`, independent of texture-camera coordinates.
5. Submit one complete runtime configuration with the ROI list and the single Partition Projection switch.
6. Call `capture3D` to exercise pattern preparation and capture. A successful Set alone does
   not prove that a pattern upload or capture has succeeded.
7. If `--save` was also supplied, explicitly save the current user set to the device.
8. Get the configuration again and compare the complete snapshot, including vertices/depths.

Reference capture returns oriented native grayscale before output resizing. It supplies the
same-frame geometry, valid image rectangle, hardware binning factor, frame and geometry IDs,
and source/calibration identity. Region bounds use the continuous edge transform, not
pixel-center mapping; the right and bottom boundaries are valid when they lie in the valid
image rectangle. The sample rejects out-of-range or non-integral vertices and never substitutes
ordinary `capture2D`, external texture, or inferred scaling.

Rectangle/polygon actions turn on Partition Projection and its associated calculation.
The single switch is `scan3DPartitionProjection` in C++, `scan_3d_partition_projection` in Python,
and `Scan3DPartitionProjection` in C#. It controls both projection and calculation; the SDK
does not expose a separate calculation switch.

## Disable, clear, or save explicitly

```text
PartitionRoi --ip CAMERA_IP --apply --action disable
PartitionRoi --ip CAMERA_IP --apply --action clear
PartitionRoi --ip CAMERA_IP --apply --action polygon --region X,Y,WIDTH,HEIGHT --z-min MIN_MM --z-max MAX_MM --save
```

`disable` turns off Partition Projection and its associated calculation without changing the ROI list.
`clear` turns off the same switch and also empties the ROI list. These two actions need no reference capture or depth
arguments. Every `--apply` action performs a 3D capture after Set. `--save` requires `--apply`
and is reached only after that capture succeeds. Without `--save`, the sample does not request
persistent saving.

These operations use the current user set at each call. They do not reserve a user set, acquire
an edit lock, or undo concurrent changes. Run with one configuration owner. Readback mismatch
is an error, not a reason to silently overwrite the peer again. A timeout, capture failure, or
save failure does not imply rollback; query current state before retrying. No automatic retry
or hardware rollback is attempted.

## Build and run

- **C++:** This directory has a standalone CMake project and is registered in the area-camera
  sample CMake list. Configure against the new SDK (`MECHEYE_DIR` on Windows; `MechEyeApi`
  pkg-config package on Linux). No OpenCV/PCL dependency is required for PGM output.
- **Python:** Use `src/api/samples/python/area_scan_3d_camera/advanced/partition_roi.py` with the
  matching `mecheye` package and its normal NumPy dependency. For example,
  `python partition_roi.py --help`, then replace `PartitionRoi` in commands above with
  `python partition_roi.py`.
- **C#:** Restore NuGet packages and build `Advanced/PartitionRoi/PartitionRoi.csproj` via
  `MechEyeCSharpSamples.sln` (or standalone). The project references the `MechEyeApiNet` 2.7.0
  NuGet package, which bundles both the managed assembly and native runtime DLLs. It targets
  .NET Framework 4.8 / x64 and outputs to `Build/PartitionRoi` (Release) or
  `Build_debug/PartitionRoi` (Debug).

Exit codes: 0 for success/help, 2 for invalid CLI arguments, 1 for API/workflow/file errors.

## Python and C# collection lifetimes

In the language bindings, `config.rois` / `config.Rois` and `roi.vertices` / `roi.Vertices`
are mutable views of their parent's vector. The view retains its parent against garbage
collection, so appending, clearing, or assigning an index changes that parent object.
Reading an element through indexing, `front`/`back`, or iteration returns an **owning copy**.
That copy remains valid after the original vector expands or is cleared. Editing a copy
does not change the original element until you explicitly assign it back.

For a configuration that already contains a polygon, a nested edit therefore uses both
write-back steps:

```python
roi = config.rois[0]             # owning ROI copy
vertex = roi.vertices[0]         # owning vertex copy
vertex.x += 1
roi.vertices[0] = vertex         # update the ROI copy's vector
config.rois[0] = roi             # update the configuration's vector
```

```csharp
var roi = config.Rois[0];        // owning ROI copy
var vertex = roi.Vertices[0];    // owning vertex copy
vertex.X += 1;
roi.Vertices[0] = vertex;
config.Rois[0] = roi;
```

After editing vertices, recompute the ROI bounds when necessary and validate the complete
polygon before submitting it. These snippets illustrate ownership, not a complete geometry
edit. Do not add/remove/clear elements while iterating a vector. In C#, do not explicitly
`Dispose()` a parent while one of its container views is still in use; garbage-collection
keep-alive does not override explicit disposal. In Python, do not manually invoke generated
`__swig_destroy__` methods. `reference.image` / `reference.Image` returns an owning Array2D
copy rather than a borrowed image wrapper.

## Offline verification

From the Python sample directory, run:

```text
uv run --offline --no-project python -B -m unittest -v test_partition_roi
```

The fake SDK never creates sockets. Tests check query-only behavior, explicit authorization
flags/depths, reference failure, 1:1 geometry rejection, single full commit, ordering of capture /
optional save / readback, and capture failure blocking persistence. Compile checks and these
offline tests do not establish device acceptance or hardware upload behavior.
