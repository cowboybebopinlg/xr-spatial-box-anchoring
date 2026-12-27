# XR 2D-to-3D Spatial Box Anchoring (`com.auraguide.spatial-anchoring`)

An LLM-agnostic **Unity Package (UPM)** for projecting 2D bounding boxes from **OpenAI Vision / Realtime API**, **Gemini Live**, **Claude**, or local vision detectors (YOLO/ONNX) into world-locked 3D `ARAnchor` overlays on **Unity 6 + AR Foundation** — supporting both **Android XR headsets** and **mobile AR (ARCore / ARKit)** with plane tracking.

<p align="center">
  <img src="docs/images/demo-3d-boxes.png" alt="Multi-object 3D anchored wireframe bounding boxes over desk, laptop, and coffee mug" width="49%" />
  <img src="docs/images/demo-3d-boxes-angled.png" alt="Angled 3D perspective showing world-locked bounding boxes" width="49%" />
</p>

---

## Why This Package Exists

Projecting a 2D bounding box (`box_2d`) from a multimodal LLM into 3D AR space on optical see-through glasses (such as **XREAL AURA** on Android XR) fails in practice for four predictable reasons that this package solves out of the box:

1. **Hardware Raycast Fallback Chain (Headsets & Mobile):** `AROcclusionManager.TryAcquireEnvironmentDepthCpuImage` is unimplemented in `com.unity.xr.androidxr-openxr`. This package uses **`ARRaycastManager.Raycast`** with a **5-point foreground-biased ray pattern** inside `box_2d`, trying `TrackableType.Depth | TrackableType.PlaneWithinPolygon` first, then `TrackableType.FeaturePoint` (ideal for mobile ARCore/ARKit), and finally `ARMeshManager` if present.
2. **RGB Camera Aspect Ratio & Mobile Auto-FOV:** Many XR cameras (`WebCamTexture`) emit `640×480` (`4:3`) frames while displays are `16:10`, and mobile phones switch between portrait (`9:16`) and landscape (`16:9`). `BoxUnprojector` derives vertical FOV dynamically from the captured frame's actual aspect ratio, supports per-frame auto-FOV from `Camera.main` (`useCameraFov = true` for mobile ARCore/ARKit), and supports runtime headset calibration (`yaw`, `pitch`, `depth`, `horizontal_fov_deg`).
3. **Pose Lag Between Capture and Model Response:** Vision LLMs return bounding boxes 300–2,000 ms after capture. `PoseRingBuffer` maps outgoing `frame_id`s (with timestamp-nearest fallback) to historical `HeadPose` snapshots.
4. **Multi-Box & `ARAnchor` Lifecycle Stability:** Keeps up to 6 simultaneous per-label boxes visible when emitted in the same prompt turn (`<= 1.5s`), auto-clears prior boxes on a new prompt turn, and updates a child `VisualRoot` so native `ARAnchorManager` tracking never fights smoothing or throws duplicate `TrackableId` collisions.

---

## Architecture

```mermaid
flowchart LR
    Cam["RGB Frame Capture\n(Any Camera / WebCamTexture)"] -->|"frameId, HeadPose, Aspect"| Buf["PoseRingBuffer\n(Pure C# Core)"]
    Cam -->|"JPEG + [spatial 3x3 depth]"| LLM["Any Vision Model\n(OpenAI / Gemini / YOLO)"]
    LLM -->|"label + box_2d + frame_id"| Svc["SpatialBoxAnchoringService\n(Multi-Box + Smoothing)"]
    Buf -->|"Historical Pose + Aspect"| Svc
    Svc -->|"5-Point Ray Pattern"| Ray["ARFoundationRaycastAdapter\n(TrackableType.Depth | Plane)"]
    Ray -->|"Foreground Hit"| Unproj["BoxUnprojector\n(Aspect FOV + Calibration)"]
    Unproj --> Anchor["ARFoundationAnchorAdapter\n(Per-Label ARAnchor + VisualRoot)"]
    Anchor --> Vis["BoxOutlineRenderer\n(12-Bar URP Unlit Wireframe)"]
```

---

## Installation (Unity Package Manager)

### Option A — Git URL in `Packages/manifest.json`
```json
{
  "dependencies": {
    "com.auraguide.spatial-anchoring": "https://github.com/cowboybebopinlg/xr-spatial-box-anchoring.git"
  }
}
```

### Option B — Unity Package Manager UI
1. Open **Window → Package Manager**.
2. Click **`+` → Add package from git URL...**
3. Enter `https://github.com/cowboybebopinlg/xr-spatial-box-anchoring.git`.

---

## Quickstart (OpenAI Vision / Realtime API)

1. Ensure your `XROrigin` has **`ARAnchorManager`** and **`ARRaycastManager`** attached (and `Android XR: Raycasts` + `Android XR: Anchors` enabled in OpenXR settings).
2. Add **`XRBoxAnchorRig`** to a GameObject in your scene.
3. Wire your frame capture and OpenAI response (see `Samples~/OpenAIAdapterSample/OpenAIBoxAnchorBridge.cs`):

```csharp
using AuraGuide.SpatialAnchoring.ARFoundation;
using AuraGuide.SpatialAnchoring.Core;
using UnityEngine;

// 1. When capturing a frame to send to OpenAI Vision / Realtime API:
string frameId = boxAnchorRig.RecordFrame(Camera.main, frameWidth, frameHeight);

// (Optional) Send compact 3x3 metric depth context (~45 tokens) in your OpenAI prompt:
string spatialNote = boxAnchorRig.FormatSpatialContext(frameId);

// 2. When OpenAI returns a 2D bounding box (supports 0..1000, 0..1, or pixel coords):
Box2D box = Box2D.FromNormalized1000(yMin, xMin, yMax, xMax);
// or: Box2D.FromNormalized01(yMin01, xMin01, yMax01, xMax01);
// or: Box2D.FromPixels(x, y, width, height, frameWidth, frameHeight);

boxAnchorRig.PlaceBox("coffee mug", box, Color.cyan, frameId);

// 3. Clear all anchored boxes:
boxAnchorRig.ClearAll();
```

### Bounding Box Coordinate Conventions (Gemini vs. OpenAI vs. YOLO)

Vision models do **not** share a single default bounding box coordinate spec. `Box2D` normalizes all common formats internally to `0..1000` `(YMin, XMin, YMax, XMax)` (top-left origin):

| Model / Source | Native Spec? | Typical Axis Order & Scale | `Box2D` Factory |
| :--- | :--- | :--- | :--- |
| **Gemini** | Yes | **`y` first**: `[ymin, xmin, ymax, xmax]` in `0..1000` | `Box2D.FromNormalized1000(yMin, xMin, yMax, xMax)` |
| **OpenAI (Vision / Realtime / Responses)** | No (schema-driven) | Usually **`x` first**: `{x_min, y_min, x_max, y_max}` in `0..1` or `0..1000` | `Box2D.FromNormalized01(yMin, xMin, yMax, xMax)` or `FromNormalized1000(...)` |
| **YOLO / ONNX / Pixel Detectors** | Varies | **`x` first**: `(x, y, width, height)` in pixels | `Box2D.FromPixels(x, y, width, height, frameWidth, frameHeight)` |

> **Tips for OpenAI:**
> 1. **Prefer normalized coordinates (`0..1` or `0..1000`) over raw pixels.** OpenAI's vision pipeline internally resizes images into tiles, so raw pixel outputs can drift from your original capture dimensions.
> 2. **Use explicit named fields** (`x_min`, `y_min`, `x_max`, `y_max`) in your OpenAI JSON tool schema instead of positional arrays to avoid `[x, y]` vs. `[y, x]` axis swaps.
> 3. **Watch parameter order:** `Box2D.FromNormalized1000` and `Box2D.FromNormalized01` take `(yMin, xMin, yMax, xMax)` (`y` first), whereas `Box2D.FromPixels` takes `(x, y, width, height, imageWidth, imageHeight)` (`x` first).

### Attaching Your Own UI Cards
Subscribe to `XRBoxAnchorRig` events to parent your own World-Space UI cards to each anchored object's `Transform`:

```csharp
boxAnchorRig.BoxPlacedOrUpdated += (label, anchorRoot, worldBox) =>
{
    myCard.transform.SetParent(anchorRoot, false);
    myCard.transform.localPosition = new Vector3(worldBox.Extents.X + 0.16f, 0f, -(worldBox.Extents.Z + 0.05f));
};
boxAnchorRig.BoxEvicted += (label) => { /* unparent shared UI before eviction */ };
boxAnchorRig.BoxCleared += () => { /* hide UI */ };
```

### Mobile AR Setup (ARCore / ARKit — Plane Tracking, No Spatial Mesh Needed)

This package works out of the box on iOS (ARKit) and Android (ARCore) phones/tablets **without spatial mapping (`ARMeshManager`)**:

1. On your `XROrigin`, attach:
   - **`ARPlaneManager`** (enables `TrackableType.PlaneWithinPolygon` raycasts on tables, floors, and walls)
   - **`ARRaycastManager`** and **`ARAnchorManager`**
   - *(Optional)* **`ARPointCloudManager`** (enables the automatic `TrackableType.FeaturePoint` secondary fallback for objects sitting off a detected plane)
   - *(Optional)* **`AROcclusionManager`** (enables `TrackableType.Depth` on LiDAR / Depth API devices)
2. On **`XRBoxAnchorRig`**, enable **`Use Camera Fov`** (`useCameraFov = true` in the Inspector or via `boxAnchorRig.UseCameraFov = true`). Because `Camera.main` *is* the RGB pass-through camera on phones/tablets, this automatically reads the exact horizontal FOV for both portrait (`9:16`) and landscape (`16:9`) orientations with zero manual calibration.
3. Keep **`Enable Feature Point Fallback`** checked (`true` by default).
4. Ensure `ARPlaneManager.requestedDetectionMode` includes **`Horizontal | Vertical`** if you target both tabletops/floors and walls/panels.

### Large Objects (Vehicles / Equipment) & Horizontal / Vertical Surfaces

`XRBoxAnchorRig` and `CalibrationOffset` support both close-up tabletop inspection and large outdoor targets (such as semi trucks or industrial machinery at 5–25+ m):

- **Long-Range Raycasting (`maxRaycastDistanceMeters`, default `25m`):** Raise to `30–50m` on `XRBoxAnchorRig` for outdoor equipment/vehicles.
- **Ground-Contact Fallback Ray:** If all 5 interior rays miss reflective/curved surfaces (chrome, windshields, dark tires), `SpatialBoxAnchoringService` automatically casts a 6th ray at the **bottom-center** of the 2D box to hit the tracked ground plane beneath the object.
- **Proportional Depth & Adaptive Wireframes:** `maxBoxHalfDepthMeters` (default `1.5m`) gives large objects proportional 3D volume while keeping small tabletop items tight; `BoxOutlineRenderer` scales edge thickness (`scaleLineWidthWithBoxSize = true`) so boxes remain clearly visible at 15 m.
- **Surface Alignment (`SurfaceAlignmentMode`):**
  - `UprightObject` *(default)*: Gravity-aligned 3D volume for freestanding objects, tools, and vehicles.
  - `SurfaceFlush`: Thin (`4 cm`) frame aligned flush to the hit wall or floor normal with oblique-angle foreshortening compensation (ideal for wall panels, signs, whiteboards, or floor markings).

---

## Package Structure

| Assembly | Engine Refs | Contents |
| :--- | :--- | :--- |
| `AuraGuide.SpatialAnchoring.Core` | `noEngineReferences: true` | `SpatialTypes`, `PoseRingBuffer`, `SmoothingFilter`, `BoxUnprojector`, `SpatialContextFormatter`, `SpatialBoxAnchoringService` |
| `AuraGuide.SpatialAnchoring.ARFoundation` | AR Foundation | `ARFoundationRaycastAdapter`, `SpatialDepthGridSampler`, `CalibrationOffsetLoader`, `ARFoundationAnchorAdapter`, `BoxOutlineRenderer`, `XRBoxAnchorRig` |
| `AuraGuide.SpatialAnchoring.Tests.EditMode` | NUnit (Editor) | Pure-C# unit tests for coordinate conversion, multi-box turn clearing, and spatial context formatting |
| `Samples~/OpenAIAdapterSample` | Optional Sample | `OpenAIBoxAnchorBridge.cs` wiring OpenAI Vision/Realtime JSON tool calls to `XRBoxAnchorRig` |
