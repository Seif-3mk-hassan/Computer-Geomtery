using System;
using System.Collections.Generic;
using CGUtilities;

namespace CGAlgorithms.Algorithms.PolygonTriangulation
{
    /// <summary>
    /// Polygon triangulation by Subtracting Ears (ear clipping) in O(N^2).
    /// Precomputes ear status in O(N^2) and updates only the two neighbors after each ear removal.
    /// </summary>
    public class SubtractingEars : Algorithm
    {
        private const double GeomEps = 1e-9;

        public override void Run(
            List<Point> points, List<Line> lines, List<Polygon> polygons,
            ref List<Point> outPoints, ref List<Line> outLines, ref List<Polygon> outPolygons)
        {
            outPoints = new List<Point>();
            outLines = new List<Line>();
            outPolygons = new List<Polygon>();

            if (polygons == null || polygons.Count == 0)
                return;

            foreach (Polygon polygon in polygons)
            {
                TriangulatePolygon(polygon, outLines, outPolygons);
            }
        }

        private static void TriangulatePolygon(Polygon polygon, List<Line> outLines, List<Polygon> outPolygons)
        {
            List<Point> vertices = ExtractCcwVertices(polygon);
            int n = vertices.Count;
            if (n < 3)
                return;

            if (n == 3)
            {
                outPolygons.Add(BuildTriangle(vertices[0], vertices[1], vertices[2]));
                return;
            }

            int[] prev = new int[n];
            int[] next = new int[n];
            bool[] removed = new bool[n];
            bool[] isEar = new bool[n];

            for (int i = 0; i < n; i++)
            {
                prev[i] = (i - 1 + n) % n;
                next[i] = (i + 1) % n;
            }

            // O(N^2) initial ear classification
            for (int i = 0; i < n; i++)
            {
                isEar[i] = CheckIsEar(i, vertices, prev, next, removed, strictConvex: true);
            }

            int remaining = n;
            int cursor = 0;

            while (remaining > 3)
            {
                int ear = FindNextEar(cursor, n, next, removed, isEar);

                // Fallback for degenerate/collinear boundary vertices if no strictly convex ear was found
                if (ear == -1)
                {
                    ear = FindFallbackEar(cursor, n, vertices, prev, next, removed);
                    if (ear == -1)
                        break;
                }

                int p = prev[ear];
                int q = next[ear];

                outLines.Add(new Line(vertices[p], vertices[q]));
                outPolygons.Add(BuildTriangle(vertices[p], vertices[ear], vertices[q]));

                // Clip the ear vertex in O(1)
                next[p] = q;
                prev[q] = p;
                removed[ear] = true;
                isEar[ear] = false;
                remaining--;

                // Only the two adjacent vertices can change ear status: O(N) each -> O(N^2) total
                isEar[p] = CheckIsEar(p, vertices, prev, next, removed, strictConvex: true);
                isEar[q] = CheckIsEar(q, vertices, prev, next, removed, strictConvex: true);

                cursor = q;
            }

            if (remaining == 3)
            {
                int a = cursor;
                while (removed[a])
                    a = (a + 1) % n;
                int b = next[a];
                int c = next[b];
                outPolygons.Add(BuildTriangle(vertices[a], vertices[b], vertices[c]));
            }
        }

        private static int FindNextEar(int start, int n, int[] next, bool[] removed, bool[] isEar)
        {
            int idx = start;
            while (removed[idx])
                idx = (idx + 1) % n;

            int first = idx;
            do
            {
                if (isEar[idx])
                    return idx;
                idx = next[idx];
            } while (idx != first);

            return -1;
        }

        private static int FindFallbackEar(int start, int n, List<Point> vertices, int[] prev, int[] next, bool[] removed)
        {
            int idx = start;
            while (removed[idx])
                idx = (idx + 1) % n;

            int first = idx;
            do
            {
                if (CheckIsEar(idx, vertices, prev, next, removed, strictConvex: false))
                    return idx;
                idx = next[idx];
            } while (idx != first);

            return -1;
        }

        private static bool CheckIsEar(int i, List<Point> vertices, int[] prev, int[] next, bool[] removed, bool strictConvex)
        {
            if (removed[i])
                return false;

            int p = prev[i];
            int q = next[i];
            Point a = vertices[p];
            Point b = vertices[i];
            Point c = vertices[q];

            double cross = Cross(a, b, c);
            if (strictConvex)
            {
                if (cross <= 1e-11)
                    return false;
            }
            else
            {
                if (cross < -GeomEps)
                    return false;
            }

            // Test every other remaining vertex against CCW triangle (a, b, c).
            int curr = next[q];
            while (curr != p)
            {
                Point pt = vertices[curr];
                if (strictConvex)
                {
                    if (PointInOrOnCcwTriangle(pt, a, b, c))
                        return false;
                }
                else
                {
                    if (PointStrictlyInCcwTriangle(pt, a, b, c))
                        return false;
                }
                curr = next[curr];
            }

            return true;
        }

        private static bool PointInOrOnCcwTriangle(Point pt, Point a, Point b, Point c)
        {
            return Cross(a, b, pt) >= -GeomEps &&
                   Cross(b, c, pt) >= -GeomEps &&
                   Cross(c, a, pt) >= -GeomEps;
        }

        private static bool PointStrictlyInCcwTriangle(Point pt, Point a, Point b, Point c)
        {
            return Cross(a, b, pt) > GeomEps &&
                   Cross(b, c, pt) > GeomEps &&
                   Cross(c, a, pt) > GeomEps;
        }

        private static List<Point> ExtractCcwVertices(Polygon polygon)
        {
            List<Point> pts = new List<Point>();
            if (polygon == null || polygon.lines == null || polygon.lines.Count == 0)
                return pts;

            foreach (Line line in polygon.lines)
            {
                if (line == null || line.Start == null)
                    continue;
                if (pts.Count == 0 || !pts[pts.Count - 1].Equals(line.Start))
                    pts.Add(line.Start);
            }

            if (pts.Count > 1 && pts[pts.Count - 1].Equals(pts[0]))
                pts.RemoveAt(pts.Count - 1);

            if (pts.Count < 3)
                return pts;

            double area2 = 0.0;
            for (int i = 0; i < pts.Count; i++)
            {
                Point curr = pts[i];
                Point nxt = pts[(i + 1) % pts.Count];
                area2 += curr.X * nxt.Y - nxt.X * curr.Y;
            }

            if (Math.Abs(area2) <= 1e-12)
            {
                pts.Clear();
                return pts;
            }

            if (area2 < 0)
                pts.Reverse();

            return pts;
        }

        private static Polygon BuildTriangle(Point a, Point b, Point c)
        {
            return new Polygon(new List<Line>
            {
                new Line(a, b),
                new Line(b, c),
                new Line(c, a)
            });
        }

        private static double Cross(Point o, Point a, Point b)
        {
            return (a.X - o.X) * (b.Y - o.Y) - (a.Y - o.Y) * (b.X - o.X);
        }

        public override string ToString()
        {
            return "Subtracting Ears";
        }
    }
}
