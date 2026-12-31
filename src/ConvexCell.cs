using System;
using System.Collections.Generic;
using System.Linq;

namespace VABimAI.AI
{
    // Exact planar clipping in millimetres. Difference is a disjoint union of convex cells.
    // No clearance, vertex displacement, or bounding-box approximation is introduced.
    public sealed class ConvexCell
    {
        public readonly List<List<FramingCheck.V>> Faces;
        public const double Epsilon = 1e-6;
        public ConvexCell(IEnumerable<IEnumerable<FramingCheck.V>> faces) { Faces = faces.Select(f => f.ToList()).ToList(); }
        public List<FramingCheck.V> Vertices => Faces.SelectMany(f => f).ToList();
        public double Volume
        {
            get
            {
                var vertices = Vertices; if (vertices.Count == 0) return 0;
                var center = vertices.Aggregate(new FramingCheck.V(), (s, p) => s + p) * (1d / vertices.Count);
                var sum = 0d; foreach (var face in Faces) for (var i = 1; i < face.Count - 1; i++) sum += (face[0] - center).Dot((face[i] - center).Cross(face[i + 1] - center)) / 6;
                return Math.Abs(sum);
            }
        }
        public static ConvexCell Box(FramingCheck.Box box)
        {
            var faces = new List<List<FramingCheck.V>>();
            for (var axis = 0; axis < 3; axis++) foreach (var sign in new[] { -1, 1 })
                {
                    var center = box.C + box.A[axis] * (box.E[axis] * sign); var u = box.A[(axis + 1) % 3] * box.E[(axis + 1) % 3]; var v = box.A[(axis + 2) % 3] * box.E[(axis + 2) % 3];
                    var face = new List<FramingCheck.V> { center - u - v, center + u - v, center + u + v, center - u + v };
                    if ((face[1] - face[0]).Cross(face[2] - face[0]).Dot(box.A[axis] * sign) < 0) face.Reverse(); faces.Add(face);
                }
            return new ConvexCell(faces);
        }
        public ConvexCell Clip(FramingCheck.V normal, double distance)
        {
            var faces = new List<List<FramingCheck.V>>(); var cap = new List<FramingCheck.V>();
            foreach (var face in Faces)
            {
                var polygon = new List<FramingCheck.V>();
                for (var i = 0; i < face.Count; i++)
                {
                    var a = face[i]; var b = face[(i + 1) % face.Count]; var da = a.Dot(normal) - distance; var db = b.Dot(normal) - distance;
                    var insideA = da <= Epsilon; var insideB = db <= Epsilon;
                    if (insideA) polygon.Add(a);
                    if (insideA != insideB)
                    {
                        var p = a + (b - a) * (da / (da - db)); polygon.Add(p); cap.Add(p);
                    }
                    if (Math.Abs(da) <= Epsilon) cap.Add(a);
                }
                polygon = Clean(polygon); if (polygon.Count >= 3) faces.Add(polygon);
            }
            cap = cap.Where((p, i) => !cap.Take(i).Any(q => (p - q).Len <= Epsilon)).ToList();
            if (cap.Count >= 3)
            {
                var center = cap.Aggregate(new FramingCheck.V(), (s, p) => s + p) * (1d / cap.Count);
                var u = (cap[0] - center).N; var v = normal.Cross(u).N;
                cap = cap.OrderBy(p => Math.Atan2((p - center).Dot(v), (p - center).Dot(u))).ToList();
                cap = Clean(cap);
                if (!faces.Any(f => f.All(p => Math.Abs(p.Dot(normal) - distance) <= Epsilon))) faces.Add(cap);
            }
            if (faces.Count < 4) return null;
            var result = new ConvexCell(faces); return result.Volume > 1e-6 ? result : null;
        }
        private static List<FramingCheck.V> Clean(List<FramingCheck.V> polygon)
        {
            var result = new List<FramingCheck.V>(); foreach (var p in polygon) if (result.Count == 0 || (p - result[^1]).Len > Epsilon) result.Add(p);
            if (result.Count > 1 && (result[0] - result[^1]).Len <= Epsilon) result.RemoveAt(result.Count - 1);
            for (var pass = 0; pass < 100 && result.Count > 3; pass++)
            {
                var removed = false;
                for (var i = 0; i < result.Count; i++)
                {
                    var a = result[(i + result.Count - 1) % result.Count]; var b = result[i]; var c = result[(i + 1) % result.Count];
                    if ((b - a).Cross(c - b).Len <= Epsilon * Math.Max((b - a).Len, (c - b).Len) && (b - a).Dot(c - b) >= 0)
                    { result.RemoveAt(i); removed = true; break; }
                }
                if (!removed) break;
            }
            return result;
        }
        public ConvexCell RegularizeShortEdges(double minimumLength)
        {
            ConvexCell current = this;
            for (var pass = 0; pass < 100; pass++)
            {
                var edge = current.Faces.SelectMany(f => f.Select((p, i) => (A: p, B: f[(i + 1) % f.Count], Length: (p - f[(i + 1) % f.Count]).Len)))
                    .Where(e => e.Length < minimumLength).OrderBy(e => e.Length).FirstOrDefault();
                if (edge.Length == 0) return current;
                var all = current.Vertices; var vertices = all.Where((p, i) => !all.Take(i).Any(q => (p - q).Len < Epsilon)).ToList();
                var a = Hull(vertices.Where(p => (p - edge.A).Len > Epsilon)); var b = Hull(vertices.Where(p => (p - edge.B).Len > Epsilon));
                current = (a?.Volume ?? 0) >= (b?.Volume ?? 0) ? a : b;
                if (current == null) return null;
            }
            throw new InvalidOperationException("Short-edge regularization did not converge");
        }
        private static ConvexCell Hull(IEnumerable<FramingCheck.V> source)
        {
            var points = source.ToList(); if (points.Count < 4) return null;
            var planes = new List<(FramingCheck.V N, double D)>();
            for (var i = 0; i < points.Count; i++) for (var j = i + 1; j < points.Count; j++) for (var k = j + 1; k < points.Count; k++)
                    {
                        var n = (points[j] - points[i]).Cross(points[k] - points[i]); if (n.Len < Epsilon) continue; n = n.N;
                        var d = n.Dot(points[i]); var offsets = points.Select(p => n.Dot(p) - d).ToList();
                        if (offsets.All(x => x <= Epsilon)) { }
                        else if (offsets.All(x => x >= -Epsilon)) { n = n * -1; d = -d; }
                        else continue;
                        if (planes.Any(p => (p.N - n).Len < 1e-8 && Math.Abs(p.D - d) < Epsilon)) continue;
                        planes.Add((n, d));
                    }
            var faces = new List<List<FramingCheck.V>>();
            foreach (var plane in planes)
            {
                var face = points.Where(p => Math.Abs(p.Dot(plane.N) - plane.D) < Epsilon).ToList();
                if (face.Count < 3) continue;
                var center = face.Aggregate(new FramingCheck.V(), (s, p) => s + p) * (1d / face.Count);
                var u = (face[0] - center).N; var v = plane.N.Cross(u).N;
                face = Clean(face.OrderBy(p => Math.Atan2((p - center).Dot(v), (p - center).Dot(u))).ToList());
                if (face.Count >= 3) faces.Add(face);
            }
            if (faces.Count < 4) return null; var result = new ConvexCell(faces); return result.Volume > 1e-6 ? result : null;
        }
        public IEnumerable<ConvexCell> Minus(ConvexCell cutter)
        {
            var vertices = Vertices;
            var planes = cutter.Faces.Select(f => { var n = (f[1] - f[0]).Cross(f[2] - f[0]).N; return (N: n, D: n.Dot(f[0])); }).ToList();
            if (planes.Any(p => vertices.All(v => v.Dot(p.N) > p.D + Epsilon))) return new[] { this };
            var result = new List<ConvexCell>(); var inside = this;
            foreach (var plane in planes)
            {
                var outside = inside.Clip(plane.N * -1, -plane.D); if (outside != null) result.Add(outside);
                inside = inside.Clip(plane.N, plane.D); if (inside == null) break;
            }
            return result;
        }
    }
}
