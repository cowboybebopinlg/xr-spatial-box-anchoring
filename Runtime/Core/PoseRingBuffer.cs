using System;

namespace AuraGuide.SpatialAnchoring.Core
{
    /// <summary>
    /// Fixed-capacity ring buffer mapping frame IDs and timestamps to historical HeadPose + DepthPatch snapshots.
    /// </summary>
    public sealed class PoseRingBuffer
    {
        private readonly PoseFrameEntry[] _buffer;
        private int _head;
        private int _count;

        public int Capacity => _buffer.Length;
        public int Count => _count;

        public PoseRingBuffer(int capacity = 32)
        {
            if (capacity < 1) capacity = 1;
            _buffer = new PoseFrameEntry[capacity];
        }

        public void Push(PoseFrameEntry entry)
        {
            if (entry == null) return;
            _buffer[_head] = entry;
            _head = (_head + 1) % _buffer.Length;
            if (_count < _buffer.Length) _count++;
        }

        public bool TryLookup(string frameId, double nowSec, double maxAgeSec, out PoseFrameEntry entry)
        {
            entry = null;
            if (_count == 0 || string.IsNullOrEmpty(frameId)) return false;

            for (int i = 0; i < _count; i++)
            {
                int idx = (_head - 1 - i + _buffer.Length) % _buffer.Length;
                PoseFrameEntry candidate = _buffer[idx];
                if (candidate == null) continue;
                if (!string.Equals(candidate.FrameId, frameId, StringComparison.Ordinal)) continue;

                double age = nowSec - candidate.TimestampSec;
                if (age < 0 || age > maxAgeSec) return false;

                entry = candidate;
                return true;
            }
            return false;
        }

        public bool TryFindNearestByTimestamp(double targetTimestampSec, double maxStaleSec, out PoseFrameEntry entry)
        {
            entry = null;
            if (_count == 0) return false;

            double bestAbsDelta = double.MaxValue;
            PoseFrameEntry best = null;
            for (int i = 0; i < _count; i++)
            {
                int idx = (_head - 1 - i + _buffer.Length) % _buffer.Length;
                PoseFrameEntry candidate = _buffer[idx];
                if (candidate == null) continue;

                double absDelta = Math.Abs(targetTimestampSec - candidate.TimestampSec);
                if (absDelta < bestAbsDelta)
                {
                    bestAbsDelta = absDelta;
                    best = candidate;
                }
            }

            if (best == null || bestAbsDelta > maxStaleSec) return false;
            entry = best;
            return true;
        }
    }

    /// <summary>
    /// Lerps small 3D box updates to eliminate vision-model jitter, or snaps immediately
    /// when displacement exceeds SnapThresholdMeters.
    /// </summary>
    public sealed class SmoothingFilter
    {
        public float SnapThresholdMeters { get; }
        public float LerpAlpha { get; }
        public bool HasValue { get; private set; }
        public WorldBox3D Current { get; private set; }

        public SmoothingFilter(float snapThresholdMeters = 0.25f, float lerpAlpha = 0.35f)
        {
            SnapThresholdMeters = snapThresholdMeters > 0.01f ? snapThresholdMeters : 0.25f;
            LerpAlpha = lerpAlpha < 0.01f ? 0.01f : (lerpAlpha > 1f ? 1f : lerpAlpha);
        }

        public WorldBox3D Update(WorldBox3D target, out bool snapped)
        {
            if (!HasValue)
            {
                Current = target;
                HasValue = true;
                snapped = true;
                return Current;
            }

            float dx = target.Center.X - Current.Center.X;
            float dy = target.Center.Y - Current.Center.Y;
            float dz = target.Center.Z - Current.Center.Z;
            float dist = (float)Math.Sqrt(dx * dx + dy * dy + dz * dz);

            float maxExtent = Math.Max(target.Extents.X, Math.Max(target.Extents.Y, target.Extents.Z));
            float effectiveSnap = Math.Max(SnapThresholdMeters, maxExtent * 0.5f);

            if (dist >= effectiveSnap)
            {
                Current = target;
                snapped = true;
                return Current;
            }

            float t = LerpAlpha;
            Vec3 c = new Vec3(Current.Center.X + t * dx, Current.Center.Y + t * dy, Current.Center.Z + t * dz);
            Vec3 e = new Vec3(
                Current.Extents.X + t * (target.Extents.X - Current.Extents.X),
                Current.Extents.Y + t * (target.Extents.Y - Current.Extents.Y),
                Current.Extents.Z + t * (target.Extents.Z - Current.Extents.Z));
            Quat r = Quat.Slerp(Current.Rotation, target.Rotation, t);
            Current = new WorldBox3D(c, e, r);
            snapped = false;
            return Current;
        }

        public void Reset() => HasValue = false;
    }
}
