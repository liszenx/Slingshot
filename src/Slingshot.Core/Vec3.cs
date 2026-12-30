using System;

namespace Slingshot.Core
{
    /// <summary>Double-precision 3-vector in a right-handed inertial frame (z = reference-plane north).</summary>
    public struct Vec3
    {
        public double X, Y, Z;

        public Vec3(double x, double y, double z) { X = x; Y = y; Z = z; }

        public static readonly Vec3 Zero = new Vec3(0, 0, 0);
        public static readonly Vec3 UnitX = new Vec3(1, 0, 0);
        public static readonly Vec3 UnitY = new Vec3(0, 1, 0);
        public static readonly Vec3 UnitZ = new Vec3(0, 0, 1);

        public static Vec3 operator +(Vec3 a, Vec3 b) => new Vec3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static Vec3 operator -(Vec3 a, Vec3 b) => new Vec3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public static Vec3 operator -(Vec3 a) => new Vec3(-a.X, -a.Y, -a.Z);
        public static Vec3 operator *(Vec3 a, double s) => new Vec3(a.X * s, a.Y * s, a.Z * s);
        public static Vec3 operator *(double s, Vec3 a) => new Vec3(a.X * s, a.Y * s, a.Z * s);
        public static Vec3 operator /(Vec3 a, double s) => new Vec3(a.X / s, a.Y / s, a.Z / s);

        public static double Dot(Vec3 a, Vec3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

        public static Vec3 Cross(Vec3 a, Vec3 b) =>
            new Vec3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);

        public double Magnitude => Math.Sqrt(X * X + Y * Y + Z * Z);
        public double SqrMagnitude => X * X + Y * Y + Z * Z;

        public Vec3 Normalized
        {
            get
            {
                double m = Magnitude;
                return m > 0 ? this / m : Zero;
            }
        }

        /// <summary>Angle between two vectors in radians, numerically robust.</summary>
        public static double Angle(Vec3 a, Vec3 b) => Math.Atan2(Cross(a, b).Magnitude, Dot(a, b));

        public override string ToString() => $"({X:G6}, {Y:G6}, {Z:G6})";
    }
}
