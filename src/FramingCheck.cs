using System;
using System.Collections.Generic;
using System.Linq;

namespace VABimAI.AI
{
    public static class FramingCheck
    {
        public struct V
        {
            public double X, Y, Z;
            public V(double x, double y, double z) { X = x; Y = y; Z = z; }
            public static V operator +(V a, V b) => new V(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
            public static V operator -(V a, V b) => new V(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public static V operator *(V a, double k) => new V(a.X * k, a.Y * k, a.Z * k);
            public double Dot(V b) => X * b.X + Y * b.Y + Z * b.Z;
            public V Cross(V b) => new V(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
            public double Len => Math.Sqrt(Dot(this));
            public V N => this * (1 / Len);
            public override string ToString() => $"({X:0},{Y:0},{Z:0})";
        }

        /// <summary>A member: beam (location line = top centre, section square to the axis, sides vertical), brace (centre line) or post (vertical, P0 below).</summary>
        public sealed class Member
        {
            public V P0, P1;
            public double W, H;
            public string Justify = "top";   // top | center | post
        }

        public sealed class Box
        {
            public V C;
            public V[] A = new V[3];
            public double[] E = new double[3];
            public IEnumerable<V> Corners()
            {
                foreach (var sx in new[] { -1, 1 }) foreach (var sy in new[] { -1, 1 }) foreach (var sz in new[] { -1, 1 })
                            yield return C + A[0] * (sx * E[0]) + A[1] * (sy * E[1]) + A[2] * (sz * E[2]);
            }
        }

        public static Box BoxOf(Member m) => BoxOf(m, 0, 1);

        /// <summary>The box of the member between the fractions t0..t1 of its length (an end zone).</summary>
        public static Box BoxOf(Member m, double t0, double t1)
        {
            if (m.Justify == "post")
            {
                double zLo = m.P0.Z + (m.P1.Z - m.P0.Z) * t0, zHi = m.P0.Z + (m.P1.Z - m.P0.Z) * t1;
                return new Box { C = new V(m.P0.X, m.P0.Y, (zLo + zHi) / 2), A = new[] { new V(1, 0, 0), new V(0, 1, 0), new V(0, 0, 1) }, E = new[] { m.W / 2, m.H / 2, Math.Abs(zHi - zLo) / 2 } };
            }
            var axis = (m.P1 - m.P0).N;
            var side = new V(-axis.Y, axis.X, 0);
            side = side.Len < 1e-9 ? new V(1, 0, 0) : side.N;
            var down = axis.Cross(side).N;
            if (down.Z > 0) down = down * -1;
            var a = m.P0 + (m.P1 - m.P0) * t0;
            var b = m.P0 + (m.P1 - m.P0) * t1;
            var c = (a + b) * 0.5;
            if (m.Justify == "top") c = c + down * (m.H / 2);
            return new Box { C = c, A = new[] { axis, side, down }, E = new[] { (b - a).Len / 2, m.W / 2, m.H / 2 } };
        }
    }
}
