using System.Collections.Generic;
using AuraGuide.SpatialAnchoring.Core;
using NUnit.Framework;

namespace AuraGuide.SpatialAnchoring.Tests.EditMode
{
    public sealed class SpatialBoxAnchoringServiceTests
    {
        private sealed class FakeCalibration : ICalibrationPort
        {
            public CalibrationOffset Offset { get; set; } = CalibrationOffset.Default;
            public CalibrationOffset Load() => Offset;
            public void Save(CalibrationOffset offset) => Offset = offset;
        }

        private sealed class FakeAnchorPort : IAnchorPort
        {
            public readonly List<(string Label, WorldBox3D Box)> Placed = new();
            public int ClearCalls { get; private set; }

            public void PlaceOrUpdateBox(WorldBox3D box, string label, bool recreateAnchor = true) =>
                Placed.Add((label, box));

            public void ClearBoxes()
            {
                ClearCalls++;
                Placed.Clear();
            }
        }

        private sealed class FakeRaycaster : ISpatialRaycastPort
        {
            public float Distance { get; set; } = 0.60f;
            public bool TryRaycast(SpatialRay ray, float maxDistanceMeters, out SpatialHit hit)
            {
                hit = new SpatialHit(true, new Vec3(0f, 0f, Distance), new Vec3(0f, 0f, -1f), Distance);
                return true;
            }
        }

        [Test]
        public void Box2D_FactoriesConvertNormalized01AndPixels()
        {
            Box2D b01 = Box2D.FromNormalized01(0.25f, 0.10f, 0.75f, 0.90f);
            Assert.AreEqual(250f, b01.YMin, 0.01f);
            Assert.AreEqual(100f, b01.XMin, 0.01f);
            Assert.AreEqual(750f, b01.YMax, 0.01f);
            Assert.AreEqual(900f, b01.XMax, 0.01f);

            Box2D bp = Box2D.FromPixels(160f, 120f, 320f, 240f, 640f, 480f);
            Assert.AreEqual(250f, bp.XMin, 0.01f);
            Assert.AreEqual(250f, bp.YMin, 0.01f);
            Assert.AreEqual(750f, bp.XMax, 0.01f);
            Assert.AreEqual(750f, bp.YMax, 0.01f);
        }

        [Test]
        public void PlaceBox2D_KeepsMultipleBoxesInSameTurnAndClearsOnNewTurn()
        {
            var buf = new PoseRingBuffer(16);
            var anchor = new FakeAnchorPort();
            var service = new SpatialBoxAnchoringService(buf, new FakeCalibration(), anchor, new FakeRaycaster { Distance = 0.65f });
            var pose = new HeadPose(Vec3.Zero, Quat.Identity);

            service.RecordFrame("f1", 10.0, pose, 640f / 480f);
            service.PlaceBox2D("laptop", Box2D.FromNormalized1000(300, 200, 700, 600), "f1", pose, 10.5);
            service.PlaceBox2D("coffee mug", Box2D.FromNormalized1000(400, 650, 700, 850), "f1", pose, 10.6);

            Assert.AreEqual(2, anchor.Placed.Count);
            Assert.AreEqual(0, anchor.ClearCalls);

            // New user turn (> 1.5s later) clears previous boxes first
            service.PlaceBox2D("keyboard", Box2D.FromNormalized1000(600, 200, 900, 800), "f1", pose, 15.0);
            Assert.AreEqual(1, anchor.ClearCalls);
            Assert.AreEqual(1, anchor.Placed.Count);
            Assert.AreEqual("keyboard", anchor.Placed[0].Label);
        }

        [Test]
        public void FormatFrameContext_ProducesCompactMetricNote()
        {
            var head = new HeadPose(Vec3.Zero, Quat.Identity);
            var depths = new[] { 0.8f, 0.8f, 0.8f, 0.9f, 0.6f, 0.9f, 1.0f, 1.0f, 1.0f };
            var patch = new DepthPatch(3, 3, depths);

            string note = SpatialContextFormatter.FormatFrameContext("f42", head, patch, CalibrationOffset.Default);
            StringAssert.Contains("frame_id=f42", note);
            StringAssert.Contains("center_m=0.80", note);
            StringAssert.Contains("depth_3x3_m=[", note);
        }

        [Test]
        public void PlaceBox2D_UsesPerFrameHorizontalFovWhenProvidedAndFallsBackWhenZero()
        {
            var buf = new PoseRingBuffer(16);
            var anchor = new FakeAnchorPort();
            var cal = new FakeCalibration { Offset = new CalibrationOffset(horizontalFovDeg: 60f) };
            var service = new SpatialBoxAnchoringService(buf, cal, anchor, new FakeRaycaster { Distance = 1.0f });
            var pose = new HeadPose(Vec3.Zero, Quat.Identity);
            Box2D box = Box2D.FromNormalized1000(300, 300, 700, 700);

            // Per-frame FOV = 0 -> falls back to CalibrationOffset.HorizontalFovDeg (60 deg)
            service.RecordFrame("f_default", 1.0, pose, 16f / 9f, horizontalFovDeg: 0f);
            WorldBox3D boxDefault = service.PlaceBox2D("item_default", box, "f_default", pose, 1.2);

            // Per-frame FOV = 90 -> wider horizontal FOV produces wider world extents at same depth
            service.RecordFrame("f_wide", 5.0, pose, 16f / 9f, horizontalFovDeg: 90f);
            WorldBox3D boxWide = service.PlaceBox2D("item_wide", box, "f_wide", pose, 5.2);

            Assert.Greater(boxWide.Extents.X, boxDefault.Extents.X * 1.4f);
            Assert.Greater(boxWide.Extents.Y, boxDefault.Extents.Y * 1.4f);
        }

        [Test]
        public void ComputeVerticalFovDeg_HandlesPortraitAndLandscapeAspects()
        {
            float portraitVFov = BoxUnprojector.ComputeVerticalFovDeg(50f, 9f / 16f);
            float landscapeVFov = BoxUnprojector.ComputeVerticalFovDeg(60f, 16f / 9f);

            // Portrait phone (9:16): vertical FOV is significantly taller than horizontal FOV
            Assert.Greater(portraitVFov, 70f);
            Assert.Less(portraitVFov, 100f);

            // Landscape (16:9): vertical FOV is narrower than horizontal FOV
            Assert.Greater(landscapeVFov, 30f);
            Assert.Less(landscapeVFov, 45f);
        }
    }
}
