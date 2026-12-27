using System;

namespace AuraGuide.SpatialAnchoring.Core
{
    public readonly struct Vec3
    {
        public float X { get; }
        public float Y { get; }
        public float Z { get; }

        public static Vec3 Zero => new Vec3(0f, 0f, 0f);

        public Vec3(float x, float y, float z)
        {
            X = x;
            Y = y;
            Z = z;
        }

        public Vec3 Normalized()
        {
            float len = (float)Math.Sqrt(X * X + Y * Y + Z * Z);
            if (len < 1e-6f) return Zero;
            float inv = 1f / len;
            return new Vec3(X * inv, Y * inv, Z * inv);
        }
    }

    public readonly struct Quat
    {
        public float X { get; }
        public float Y { get; }
        public float Z { get; }
        public float W { get; }

        public static Quat Identity => new Quat(0f, 0f, 0f, 1f);

        public Quat(float x, float y, float z, float w)
        {
            X = x;
            Y = y;
            Z = z;
            W = w;
        }

        public Quat Normalized()
        {
            float len = (float)Math.Sqrt(X * X + Y * Y + Z * Z + W * W);
            if (len < 1e-6f) return Identity;
            float inv = 1f / len;
            return new Quat(X * inv, Y * inv, Z * inv, W * inv);
        }

        public Vec3 Rotate(Vec3 v)
        {
            float qx = X, qy = Y, qz = Z, qw = W;
            float tx = 2f * (qy * v.Z - qz * v.Y);
            float ty = 2f * (qz * v.X - qx * v.Z);
            float tz = 2f * (qx * v.Y - qy * v.X);
            return new Vec3(
                v.X + qw * tx + (qy * tz - qz * ty),
                v.Y + qw * ty + (qz * tx - qx * tz),
                v.Z + qw * tz + (qx * ty - qy * tx));
        }

        public static Quat FromEulerDeg(float pitchDeg, float yawDeg, float rollDeg = 0f)
        {
            const float degToRad = (float)(Math.PI / 180.0);
            float hx = pitchDeg * degToRad * 0.5f;
            float hy = yawDeg * degToRad * 0.5f;
            float hz = rollDeg * degToRad * 0.5f;

            float cx = (float)Math.Cos(hx), sx = (float)Math.Sin(hx);
            float cy = (float)Math.Cos(hy), sy = (float)Math.Sin(hy);
            float cz = (float)Math.Cos(hz), sz = (float)Math.Sin(hz);

            return new Quat(
                sx * cy * cz + cx * sy * sz,
                cx * sy * cz - sx * cy * sz,
                cx * cy * sz - sx * sy * cz,
                cx * cy * cz + sx * sy * sz).Normalized();
        }

        public static Quat Multiply(Quat a, Quat b)
        {
            return new Quat(
                a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
                a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
                a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W,
                a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z).Normalized();
        }

        public static Quat LookRotation(Vec3 forward, Vec3 up)
        {
            Vec3 z = forward.Normalized();
            if (z.X == 0f && z.Y == 0f && z.Z == 0f) return Identity;

            Vec3 upN = up.Normalized();
            float dot = upN.X * z.X + upN.Y * z.Y + upN.Z * z.Z;
            if (Math.Abs(dot) > 0.999f)
                upN = Math.Abs(z.Y) < 0.9f ? new Vec3(0f, 1f, 0f) : new Vec3(0f, 0f, 1f);

            // Left-handed (Unity) right = up x forward
            Vec3 x = new Vec3(
                upN.Y * z.Z - upN.Z * z.Y,
                upN.Z * z.X - upN.X * z.Z,
                upN.X * z.Y - upN.Y * z.X).Normalized();
            Vec3 y = new Vec3(
                z.Y * x.Z - z.Z * x.Y,
                z.Z * x.X - z.X * x.Z,
                z.X * x.Y - z.Y * x.X).Normalized();

            float m00 = x.X, m01 = y.X, m02 = z.X;
            float m10 = x.Y, m11 = y.Y, m12 = z.Y;
            float m20 = x.Z, m21 = y.Z, m22 = z.Z;
            float trace = m00 + m11 + m22;

            if (trace > 0f)
            {
                float s = (float)Math.Sqrt(trace + 1f) * 2f;
                return new Quat((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25f * s).Normalized();
            }
            if (m00 > m11 && m00 > m22)
            {
                float s = (float)Math.Sqrt(1f + m00 - m11 - m22) * 2f;
                return new Quat(0.25f * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s).Normalized();
            }
            if (m11 > m22)
            {
                float s = (float)Math.Sqrt(1f + m11 - m00 - m22) * 2f;
                return new Quat((m01 + m10) / s, 0.25f * s, (m12 + m21) / s, (m02 - m20) / s).Normalized();
            }
            else
            {
                float s = (float)Math.Sqrt(1f + m22 - m00 - m11) * 2f;
                return new Quat((m02 + m20) / s, (m12 + m21) / s, 0.25f * s, (m10 - m01) / s).Normalized();
            }
        }

        public static Quat Slerp(Quat a, Quat b, float t)
        {
            t = t < 0f ? 0f : (t > 1f ? 1f : t);
            float dot = a.X * b.X + a.Y * b.Y + a.Z * b.Z + a.W * b.W;
            if (dot < 0f)
            {
                b = new Quat(-b.X, -b.Y, -b.Z, -b.W);
                dot = -dot;
            }
            if (dot > 0.9995f)
            {
                return new Quat(
                    a.X + t * (b.X - a.X),
                    a.Y + t * (b.Y - a.Y),
                    a.Z + t * (b.Z - a.Z),
                    a.W + t * (b.W - a.W)).Normalized();
            }
            double theta0 = Math.Acos(dot);
            double theta = theta0 * t;
            double sinTheta = Math.Sin(theta);
            double sinTheta0 = Math.Sin(theta0);
            float s0 = (float)(Math.Cos(theta) - dot * sinTheta / sinTheta0);
            float s1 = (float)(sinTheta / sinTheta0);
            return new Quat(s0 * a.X + s1 * b.X, s0 * a.Y + s1 * b.Y, s0 * a.Z + s1 * b.Z, s0 * a.W + s1 * b.W);
        }
    }

    public readonly struct HeadPose
    {
        public Vec3 Position { get; }
        public Quat Rotation { get; }

        public HeadPose(Vec3 position, Quat rotation)
        {
            Position = position;
            Rotation = rotation;
        }
    }

    public readonly struct SpatialRay
    {
        public Vec3 Origin { get; }
        public Vec3 Direction { get; }

        public SpatialRay(Vec3 origin, Vec3 direction)
        {
            Origin = origin;
            Direction = direction;
        }
    }

    public readonly struct SpatialHit
    {
        public bool Hit { get; }
        public Vec3 Point { get; }
        public Vec3 Normal { get; }
        public float DistanceMeters { get; }

        public static SpatialHit None => new SpatialHit(false, Vec3.Zero, new Vec3(0f, 1f, 0f), 0f);

        public SpatialHit(bool hit, Vec3 point, Vec3 normal, float distanceMeters)
        {
            Hit = hit;
            Point = point;
            Normal = normal;
            DistanceMeters = distanceMeters;
        }
    }

    /// <summary>
    /// Normalized 2D bounding box in 0..1000 image coordinates (top=0, bottom=1000; left=0, right=1000).
    /// Includes helpers for 0..1 and pixel [x, y, width, height] outputs (e.g., OpenAI / YOLO).
    /// </summary>
    public readonly struct Box2D
    {
        public float YMin { get; }
        public float XMin { get; }
        public float YMax { get; }
        public float XMax { get; }

        public Box2D(float yMin, float xMin, float yMax, float xMax)
        {
            YMin = yMin;
            XMin = xMin;
            YMax = yMax;
            XMax = xMax;
        }

        public static Box2D FromNormalized1000(float yMin, float xMin, float yMax, float xMax) =>
            new Box2D(yMin, xMin, yMax, xMax);

        public static Box2D FromNormalized01(float yMin, float xMin, float yMax, float xMax) =>
            new Box2D(yMin * 1000f, xMin * 1000f, yMax * 1000f, xMax * 1000f);

        public static Box2D FromPixels(float x, float y, float width, float height, float imageWidth, float imageHeight)
        {
            if (imageWidth <= 0f || imageHeight <= 0f)
                return new Box2D(400f, 400f, 600f, 600f);
            float xMin = (x / imageWidth) * 1000f;
            float yMin = (y / imageHeight) * 1000f;
            float xMax = ((x + width) / imageWidth) * 1000f;
            float yMax = ((y + height) / imageHeight) * 1000f;
            return new Box2D(yMin, xMin, yMax, xMax);
        }
    }

    public sealed class DepthPatch
    {
        public int Width { get; }
        public int Height { get; }
        public float[] DepthsMeters { get; }
        public byte[] Confidences { get; }

        public DepthPatch(int width, int height, float[] depthsMeters, byte[] confidences = null)
        {
            Width = width;
            Height = height;
            DepthsMeters = depthsMeters ?? Array.Empty<float>();
            Confidences = confidences ?? Array.Empty<byte>();
        }
    }

    public sealed class PoseFrameEntry
    {
        public string FrameId { get; }
        public double TimestampSec { get; }
        public HeadPose Pose { get; }
        public DepthPatch Depth { get; }
        public float FrameAspect { get; }
        public float HorizontalFovDeg { get; }

        public PoseFrameEntry(
            string frameId,
            double timestampSec,
            HeadPose pose,
            DepthPatch depth = null,
            float frameAspect = 0f,
            float horizontalFovDeg = 0f)
        {
            FrameId = frameId ?? string.Empty;
            TimestampSec = timestampSec;
            Pose = pose;
            Depth = depth;
            FrameAspect = frameAspect;
            HorizontalFovDeg = horizontalFovDeg;
        }
    }

    public enum SurfaceAlignmentMode
    {
        /// <summary>Gravity-aligned upright 3D box (ideal for freestanding objects, equipment, and vehicles).</summary>
        UprightObject = 0,
        /// <summary>Thin box aligned flush with the hit surface normal (ideal for wall panels, signs, or floor markings).</summary>
        SurfaceFlush = 1
    }

    public sealed class CalibrationOffset
    {
        public float FovScaleX { get; }
        public float FovScaleY { get; }
        public float YawOffsetDeg { get; }
        public float PitchOffsetDeg { get; }
        public float DefaultFallbackDepthM { get; }
        public int MinDepthConfidence { get; }
        public float DepthOffsetMeters { get; }
        public float HorizontalFovDeg { get; }
        public float MaxRaycastDistanceMeters { get; }
        public float MaxBoxHalfDepthMeters { get; }
        public SurfaceAlignmentMode SurfaceAlignment { get; }

        public CalibrationOffset(
            float fovScaleX = 1.0f,
            float fovScaleY = 1.0f,
            float yawOffsetDeg = 0.0f,
            float pitchOffsetDeg = 0.0f,
            float defaultFallbackDepthM = 0.75f,
            int minDepthConfidence = 120,
            float depthOffsetMeters = 0.0f,
            float horizontalFovDeg = 60.0f,
            float maxRaycastDistanceMeters = 25.0f,
            float maxBoxHalfDepthMeters = 1.5f,
            SurfaceAlignmentMode surfaceAlignment = SurfaceAlignmentMode.UprightObject)
        {
            FovScaleX = fovScaleX > 0.01f ? fovScaleX : 1.0f;
            FovScaleY = fovScaleY > 0.01f ? fovScaleY : 1.0f;
            YawOffsetDeg = yawOffsetDeg;
            PitchOffsetDeg = pitchOffsetDeg;
            DefaultFallbackDepthM = defaultFallbackDepthM > 0.05f ? defaultFallbackDepthM : 0.75f;
            MinDepthConfidence = minDepthConfidence < 0 ? 0 : minDepthConfidence;
            DepthOffsetMeters = depthOffsetMeters;
            HorizontalFovDeg = (horizontalFovDeg > 10f && horizontalFovDeg < 160f) ? horizontalFovDeg : 60.0f;
            MaxRaycastDistanceMeters = maxRaycastDistanceMeters >= 1.0f ? maxRaycastDistanceMeters : 25.0f;
            MaxBoxHalfDepthMeters = maxBoxHalfDepthMeters >= 0.03f ? maxBoxHalfDepthMeters : 1.5f;
            SurfaceAlignment = surfaceAlignment;
        }

        public static CalibrationOffset Default => new CalibrationOffset();
    }

    public readonly struct WorldBox3D
    {
        public Vec3 Center { get; }
        public Vec3 Extents { get; }
        public Quat Rotation { get; }

        public WorldBox3D(Vec3 center, Vec3 extents, Quat rotation)
        {
            Center = center;
            Extents = extents;
            Rotation = rotation;
        }
    }

    public interface ISpatialRaycastPort
    {
        bool TryRaycast(SpatialRay ray, float maxDistanceMeters, out SpatialHit hit);
    }

    public interface ICalibrationPort
    {
        CalibrationOffset Load();
        void Save(CalibrationOffset offset);
    }

    public interface IAnchorPort
    {
        void PlaceOrUpdateBox(WorldBox3D box, string label, bool recreateAnchor = true);
        void ClearBoxes();
    }
}
