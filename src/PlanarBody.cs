using System;
using System.Collections.Generic;
using System.Linq;

namespace VABimAI.AI
{
    // Secondary separation proof for closed polyhedra with straight edges and planar faces.
    // It never substitutes a bounding box for an overlap or claims that an invalid mesh is clear.
    public sealed class PlanarBody
    {
        public readonly struct V
        {
            public readonly double X, Y, Z;
            public V(double x, double y, double z) { X = x; Y = y; Z = z; }
            public static V operator +(V a, V b) => new V(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
            public static V operator -(V a, V b) => new V(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public static V operator *(V a, double b) => new V(a.X * b, a.Y * b, a.Z * b);
            public double Dot(V b) => X * b.X + Y * b.Y + Z * b.Z;
            public V Cross(V b) => new V(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
            public double Length => Math.Sqrt(Dot(this));
        }
        public readonly struct T
        {
            public readonly V A, B, C;
            public T(V a, V b, V c) { A = a; B = b; C = c; }
        }
        private const double Eps = 1e-7; // feet; far below Revit's millimetre-scale clash tolerance
        private readonly List<T> triangles;
        private readonly List<(V A, V B, V Inward)> edges = new List<(V, V, V)>();
        private readonly V min, max;
        public bool Valid { get; }
        public string InvalidReason { get; private set; } = "unclassified";
        public IReadOnlyList<T> DebugTriangles => triangles;
        public static bool TriangulatePolygon(IEnumerable<V> vertices, V normal, out List<T> result)
        {
            result = new List<T>(); var p = vertices.ToList();
            if (p.Count < 3 || p.Count > 100 || normal.Length < 1e-10) return false;
            normal = normal * (1 / normal.Length);
            if (p.Any(v => Math.Abs((v - p[0]).Dot(normal)) > Eps)) return false;
            var area = 0d; for (var i = 1; i < p.Count - 1; i++) area += (p[i] - p[0]).Cross(p[i + 1] - p[0]).Dot(normal);
            if (Math.Abs(area) < Eps * Eps) return false;
            if (area < 0) p.Reverse();
            var guard = 0;
            while (p.Count > 3 && guard++ < 10000)
            {
                var found = false;
                for (var i = 0; i < p.Count; i++)
                {
                    var a = p[(i + p.Count - 1) % p.Count]; var b = p[i]; var c = p[(i + 1) % p.Count];
                    var cross = (b - a).Cross(c - b).Dot(normal);
                    if (Math.Abs(cross) < Eps * Eps) { p.RemoveAt(i); found = true; break; }
                    if (cross < 0) continue;
                    var contains = false;
                    for (var k = 0; k < p.Count; k++)
                    {
                        if (k == i || k == (i + p.Count - 1) % p.Count || k == (i + 1) % p.Count) continue;
                        var q = p[k];
                        if ((b - a).Cross(q - a).Dot(normal) >= -Eps * Eps && (c - b).Cross(q - b).Dot(normal) >= -Eps * Eps && (a - c).Cross(q - c).Dot(normal) >= -Eps * Eps) { contains = true; break; }
                    }
                    if (contains) continue;
                    result.Add(new T(a, b, c)); p.RemoveAt(i); found = true; break;
                }
                if (!found) return false;
            }
            if (p.Count != 3) return false;
            result.Add(new T(p[0], p[1], p[2])); return true;
        }
        public PlanarBody(IEnumerable<T> source)
        {
            triangles = source.ToList();
            if (triangles.Count == 0 || triangles.Count > 600) { InvalidReason = "triangle count " + triangles.Count; return; }
            var vertices = triangles.SelectMany(t => new[] { t.A, t.B, t.C }).ToList();
            if (vertices.Any(p => !double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.Z))) return;
            min = new V(vertices.Min(p => p.X), vertices.Min(p => p.Y), vertices.Min(p => p.Z));
            max = new V(vertices.Max(p => p.X), vertices.Max(p => p.Y), vertices.Max(p => p.Z));
            var origin = (min + max) * 0.5;
            string Key(V p) => Math.Round((p.X - origin.X) / Eps) + ":" + Math.Round((p.Y - origin.Y) / Eps) + ":" + Math.Round((p.Z - origin.Z) / Eps);
            var incidences = new Dictionary<string, (int Count, int Direction, V A, V B, V Normal)>();
            foreach (var t in triangles)
            {
                var cross = (t.B - t.A).Cross(t.C - t.A); var crossLength = cross.Length;
                var ab = t.B - t.A; var ac = t.C - t.A;
                if (crossLength < Eps * Eps || ab.Dot(ab) * ac.Dot(ac) - Math.Pow(ab.Dot(ac), 2) <= 0) return;
                var normal = cross * (1 / crossLength);
                foreach (var e in new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) })
                {
                    var a = Key(e.Item1); var b = Key(e.Item2); if (a == b) { InvalidReason = "collapsed triangulation edge"; return; }
                    var forward = string.CompareOrdinal(a, b) < 0; var key = forward ? a + "|" + b : b + "|" + a;
                    incidences.TryGetValue(key, out var old);
                    incidences[key] = (old.Count + 1, old.Direction + (forward ? 1 : -1), e.Item1, e.Item2, old.Normal + normal);
                }
            }
            if (incidences.Values.Any(x => x.Count != 2 || x.Direction != 0))
            {
                // Adjacent Revit faces may triangulate the same straight boundary with different
                // intermediate vertices. Split existing edges there; no surface or missing face is added.
                incidences.Clear();
                var uniqueVertices = vertices.GroupBy(Key).Select(g => g.First()).ToList();
                foreach (var t in triangles)
                {
                    var normal = (t.B - t.A).Cross(t.C - t.A); normal = normal * (1 / normal.Length);
                    foreach (var edge in new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) })
                    {
                        var direction = edge.Item2 - edge.Item1; var length2 = direction.Dot(direction);
                        var parts = new List<(double At, V Point)> { (0, edge.Item1), (1, edge.Item2) };
                        foreach (var vertex in uniqueVertices)
                        {
                            var at = (vertex - edge.Item1).Dot(direction) / length2;
                            if (at <= 1e-10 || at >= 1 - 1e-10) continue;
                            if ((vertex - (edge.Item1 + direction * at)).Length <= Eps) parts.Add((at, vertex));
                        }
                        parts = parts.OrderBy(x => x.At).ToList();
                        for (var i = 1; i < parts.Count; i++)
                        {
                            var a = Key(parts[i - 1].Point); var b = Key(parts[i].Point); if (a == b) continue;
                            var forward = string.CompareOrdinal(a, b) < 0; var key = forward ? a + "|" + b : b + "|" + a;
                            incidences.TryGetValue(key, out var old);
                            incidences[key] = (old.Count + 1, old.Direction + (forward ? 1 : -1), parts[i - 1].Point, parts[i].Point, old.Normal + normal);
                        }
                    }
                }
                if (incidences.Values.Any(x => x.Count != 2 || x.Direction != 0)) { InvalidReason = "unmatched edges: " + string.Join(",", incidences.Values.Where(x => x.Count != 2 || x.Direction != 0).Take(10).Select(x => x.Count + "/" + x.Direction)); return; }
            }
            if (incidences.Values.Any(x => x.Normal.Length < 1e-10)) { InvalidReason = "opposite normals"; return; }
            edges.AddRange(incidences.Values.Select(x => (x.A, x.B, x.Normal * (-1 / x.Normal.Length))));
            Valid = true;
            InvalidReason = "";
        }
        // 1 inside, 0 boundary, -1 outside. Solid angle avoids ray/vertex degeneracies.
        private int Locate(V p)
        {
            if (p.X < min.X - Eps || p.X > max.X + Eps || p.Y < min.Y - Eps || p.Y > max.Y + Eps || p.Z < min.Z - Eps || p.Z > max.Z + Eps) return -1;
            double angle = 0;
            foreach (var t in triangles)
            {
                var a = t.A - p; var b = t.B - p; var c = t.C - p;
                var n = (t.B - t.A).Cross(t.C - t.A); var len = n.Length;
                if (Math.Abs(a.Dot(n)) / len <= Eps)
                {
                    var u = t.B - t.A; var v = t.C - t.A; var q = p - t.A;
                    var uu = u.Dot(u); var uv = u.Dot(v); var vv = v.Dot(v); var qu = q.Dot(u); var qv = q.Dot(v); var den = uu * vv - uv * uv;
                    if (den <= 0) return 0;
                    var s = (qu * vv - qv * uv) / den; var r = (qv * uu - qu * uv) / den;
                    if (s >= -1e-8 && r >= -1e-8 && s + r <= 1 + 1e-8) return 0;
                }
                var la = a.Length; var lb = b.Length; var lc = c.Length;
                if (Math.Min(la, Math.Min(lb, lc)) < Eps) return 0;
                angle += 2 * Math.Atan2(a.Dot(b.Cross(c)), la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb);
            }
            return Math.Abs(angle) > 2 * Math.PI ? 1 : -1;
        }
        private bool HasInteriorEdge(PlanarBody other)
        {
            foreach (var edge in edges)
            {
                var d = edge.B - edge.A; var ts = new List<double> { 0, 1 };
                foreach (var t in other.triangles)
                {
                    var e1 = t.B - t.A; var e2 = t.C - t.A; var h = d.Cross(e2); var determinant = e1.Dot(h);
                    if (Math.Abs(determinant) < 1e-12) continue;
                    var inv = 1 / determinant; var s = edge.A - t.A; var u = inv * s.Dot(h);
                    if (u < -1e-9 || u > 1 + 1e-9) continue;
                    var q = s.Cross(e1); var v = inv * d.Dot(q);
                    if (v < -1e-9 || u + v > 1 + 1e-9) continue;
                    var at = inv * e2.Dot(q); if (at > 0 && at < 1) ts.Add(at);
                }
                ts.Sort();
                for (var i = 1; i < ts.Count; i++)
                {
                    if ((ts[i] - ts[i - 1]) * d.Length <= 4 * Eps) continue;
                    var point = edge.A + d * ((ts[i] + ts[i - 1]) / 2); var location = other.Locate(point);
                    if (location == 1) return true;
                    if (location == 0)
                    {
                        var interior = point + edge.Inward * (4 * Eps);
                        if (Locate(interior) == 1 && other.Locate(interior) == 1) return true;
                    }
                }
            }
            // Coincident/contained bodies may have all boundary edges on the other boundary.
            foreach (var t in triangles)
            {
                var normal = (t.B - t.A).Cross(t.C - t.A); var point = (t.A + t.B + t.C) * (1.0 / 3) - normal * (4 * Eps / normal.Length);
                if (Locate(point) == 1 && other.Locate(point) == 1) return true;
            }
            return false;
        }
        public static bool ProvesNoVolumeOverlap(PlanarBody a, PlanarBody b)
        {
            if (a == null || b == null || !a.Valid || !b.Valid) return false;
            return !a.HasInteriorEdge(b) && !b.HasInteriorEdge(a);
        }
    }
}
