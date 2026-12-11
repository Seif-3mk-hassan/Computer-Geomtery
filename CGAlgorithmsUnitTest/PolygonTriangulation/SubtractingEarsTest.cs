using System;
using System.Collections.Generic;
using System.Diagnostics;
using CGAlgorithms.Algorithms.PolygonTriangulation;
using CGUtilities;
using Microsoft.VisualStudio.TestTools.UnitTesting;

namespace CGAlgorithmsUnitTest.PolygonTriangulation
{
    [TestClass]
    public class SubtractingEarsTest
    {
        private static Polygon MakePolygon(params double[] xy)
        {
            List<Line> lines = new List<Line>();
            int n = xy.Length / 2;
            for (int i = 0; i < n; i++)
            {
                int j = (i + 1) % n;
                lines.Add(new Line(new Point(xy[2 * i], xy[2 * i + 1]), new Point(xy[2 * j], xy[2 * j + 1])));
            }
            return new Polygon(lines);
        }

        private static double PolygonArea(Polygon p)
        {
            double a = 0;
            foreach (Line l in p.lines)
            {
                a += l.Start.X * l.End.Y - l.End.X * l.Start.Y;
            }
            return Math.Abs(a) * 0.5;
        }

        private static double SignedPolygonArea(Polygon p)
        {
            double a = 0;
            foreach (Line l in p.lines)
            {
                a += l.Start.X * l.End.Y - l.End.X * l.Start.Y;
            }
            return a * 0.5;
        }

        private static void AssertValidTriangulation(Polygon input)
        {
            SubtractingEars alg = new SubtractingEars();
            List<Point> outPoints = new List<Point>();
            List<Line> outLines = new List<Line>();
            List<Polygon> outPolygons = new List<Polygon>();
            alg.Run(new List<Point>(), new List<Line>(), new List<Polygon> { input },
                ref outPoints, ref outLines, ref outPolygons);

            int n = input.lines.Count;
            Assert.AreEqual(n - 3, outLines.Count, "Expected N - 3 diagonals");
            Assert.AreEqual(n - 2, outPolygons.Count, "Expected N - 2 triangles");

            double totalArea = 0;
            foreach (Polygon tri in outPolygons)
            {
                Assert.AreEqual(3, tri.lines.Count);
                double signedArea = SignedPolygonArea(tri);
                Assert.IsTrue(signedArea > 1e-9, "Triangle should be CCW with positive area");
                totalArea += signedArea;
            }
            Assert.AreEqual(PolygonArea(input), totalArea, 1e-6, "Total triangle area must match polygon area");

            // Verify diagonals do not properly cross each other or polygon boundary
            List<Line> allSegments = new List<Line>(input.lines);
            allSegments.AddRange(outLines);
            for (int i = 0; i < outLines.Count; i++)
            {
                Line d = outLines[i];
                for (int j = 0; j < allSegments.Count; j++)
                {
                    Line s = allSegments[j];
                    if (d.Start.Equals(s.Start) || d.Start.Equals(s.End) || d.End.Equals(s.Start) || d.End.Equals(s.End))
                        continue;
                    Assert.IsFalse(ProperlyIntersects(d, s), "Diagonal crosses another edge/diagonal");
                }
            }
        }

        private static bool ProperlyIntersects(Line a, Line b)
        {
            double c1 = Cross(a.Start, a.End, b.Start);
            double c2 = Cross(a.Start, a.End, b.End);
            double c3 = Cross(b.Start, b.End, a.Start);
            double c4 = Cross(b.Start, b.End, a.End);
            return ((c1 > 1e-9 && c2 < -1e-9) || (c1 < -1e-9 && c2 > 1e-9)) &&
                   ((c3 > 1e-9 && c4 < -1e-9) || (c3 < -1e-9 && c4 > 1e-9));
        }

        private static double Cross(Point o, Point a, Point b)
        {
            return (a.X - o.X) * (b.Y - o.Y) - (a.Y - o.Y) * (b.X - o.X);
        }

        [TestMethod]
        public void SubtractingEars_Triangle()
        {
            AssertValidTriangulation(MakePolygon(0, 0, 10, 0, 5, 8));
        }

        [TestMethod]
        public void SubtractingEars_ConvexHexagon_CcwAndCw()
        {
            AssertValidTriangulation(MakePolygon(0, 0, 4, 0, 6, 3, 4, 6, 0, 6, -2, 3));
            AssertValidTriangulation(MakePolygon(-2, 3, 0, 6, 4, 6, 6, 3, 4, 0, 0, 0));
        }

        [TestMethod]
        public void SubtractingEars_ConcaveStarAndComb()
        {
            // 5-pointed star (10 vertices)
            double[] star = new double[20];
            for (int i = 0; i < 10; i++)
            {
                double r = (i % 2 == 0) ? 100.0 : 40.0;
                double ang = i * Math.PI / 5.0;
                star[2 * i] = r * Math.Cos(ang);
                star[2 * i + 1] = r * Math.Sin(ang);
            }
            AssertValidTriangulation(MakePolygon(star));

            // Comb polygon
            AssertValidTriangulation(MakePolygon(
                0, 0, 100, 0, 100, 50, 80, 50, 80, 15, 60, 15,
                60, 50, 40, 50, 40, 15, 20, 15, 20, 50, 0, 50));
        }

        [TestMethod]
        public void SubtractingEars_CollinearBoundaryVertices()
        {
            AssertValidTriangulation(MakePolygon(0, 0, 5, 0, 10, 0, 10, 10, 5, 6, 0, 10));
        }

        [TestMethod]
        public void SubtractingEars_PerformanceO_N2()
        {
            int n = 1000;
            List<Line> polyLines = new List<Line>(n);
            List<Point> pts = new List<Point>(n);
            for (int i = 0; i < n; i++)
            {
                double ang = 2.0 * Math.PI * i / n;
                double r = (i % 2 == 0) ? 100.0 : 75.0;
                pts.Add(new Point(r * Math.Cos(ang), r * Math.Sin(ang)));
            }
            for (int i = 0; i < n; i++)
                polyLines.Add(new Line(pts[i], pts[(i + 1) % n]));

            Polygon p = new Polygon(polyLines);
            Stopwatch sw = Stopwatch.StartNew();
            SubtractingEars alg = new SubtractingEars();
            List<Point> op = new List<Point>();
            List<Line> ol = new List<Line>();
            List<Polygon> opg = new List<Polygon>();
            alg.Run(new List<Point>(), new List<Line>(), new List<Polygon> { p }, ref op, ref ol, ref opg);
            sw.Stop();

            Assert.AreEqual(n - 3, ol.Count);
            Assert.AreEqual(n - 2, opg.Count);
            Assert.IsTrue(sw.ElapsedMilliseconds < 2000, $"SubtractingEars took {sw.ElapsedMilliseconds} ms");
        }
    }
}
