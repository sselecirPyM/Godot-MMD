using System.Numerics;

using BSMatrix = BulletSharp.Math.Matrix;
using BSVector3 = BulletSharp.Math.Vector3;

namespace Mmd.addons.MMDImport
{
    public static class BulletSharpMathConversion
    {
        public static BSVector3 ToBulletSharp(this Vector3 v) => new BSVector3(v.X, v.Y, v.Z);
        public static Vector3 ToSystemNumerics(this BSVector3 v) => new Vector3(v.X, v.Y, v.Z);
        public static BSMatrix ToBulletSharp(this Matrix4x4 m) => new BSMatrix(
            m.M11, m.M12, m.M13, m.M14,
            m.M21, m.M22, m.M23, m.M24,
            m.M31, m.M32, m.M33, m.M34,
            m.M41, m.M42, m.M43, m.M44);
        public static Matrix4x4 ToSystemNumerics(this BSMatrix m) => new Matrix4x4(
            m.M11, m.M12, m.M13, m.M14,
            m.M21, m.M22, m.M23, m.M24,
            m.M31, m.M32, m.M33, m.M34,
            m.M41, m.M42, m.M43, m.M44);
    }
}
