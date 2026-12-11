using System;
using System.Collections.Generic;
using System.Diagnostics;
using CGAlgorithms.Algorithms.PolygonTriangulation;
using CGUtilities;
using Microsoft.VisualStudio.TestTools.UnitTesting;

namespace CGAlgorithmsUnitTest.PolygonTriangulation
{
    [TestClass]
    public class MonotonePartitioningTest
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
                a += l.Start.X * l.End.Y - l.End.X * l.Start.Y;
            return Math.Abs(a) * 0.5;
        }

        private static bool IsAbove(Point a, Point b)
        {
            if (a.Y != b.Y)
                return a.Y > b.Y;
            return a.X < b.X;
        }

        private static bool IsYMonotone(Polygon poly)
        {
            int n = poly.lines.Count;
            if (n < 3)
                return false;

            List<Point> pts = new List<Point>(n);
            foreach (Line l in poly.lines)
                pts.Add(l.Start);

            int localMaxima = 0;
            int localMinima = 0;
            for (int i = 0; i < n; i++)
            {
                Point prev = pts[(i - 1 + n) % n];
                Point curr = pts[i];
                Point next = pts[(i + 1) % n];

                bool prevBelow = IsAbove(curr, prev);
                bool nextBelow = IsAbove(curr, next);

                if (prevBelow && nextBelow)
                    localMaxima++;
                else if (!prevBelow && !nextBelow)
                    localMinima++;
            }
            return localMaxima == 1 && localMinima == 1;
        }

        private static void AssertValidYMonotonePartition(Polygon input, int? expectedDiagonals = null)
        {
            MonotonePartitioning alg = new MonotonePartitioning();
            List<Point> outPoints = new List<Point>();
            List<Line> outLines = new List<Line>();
            List<Polygon> outPolygons = new List<Polygon>();
            alg.Run(new List<Point>(), new List<Line>(), new List<Polygon> { input },
                ref outPoints, ref outLines, ref outPolygons);

            if (expectedDiagonals.HasValue)
                Assert.AreEqual(expectedDiagonals.Value, outLines.Count, "Unexpected diagonal count");

            Assert.IsTrue(outPolygons.Count >= 1);
            double totalArea = 0;
            foreach (Polygon piece in outPolygons)
            {
                Assert.IsTrue(IsYMonotone(piece), "Partitioned piece is not Y-monotone");
                totalArea += PolygonArea(piece);
            }
            Assert.AreEqual(PolygonArea(input), totalArea, 1e-6, "Total area of monotone pieces must match input");
        }

        [TestMethod]
        public void MonotonePartitioning_AlreadyMonotone()
        {
            // Convex diamond is already Y-monotone -> 0 diagonals
            AssertValidYMonotonePartition(MakePolygon(0, 0, 5, 5, 0, 10, -5, 5), 0);
        }

        [TestMethod]
        public void MonotonePartitioning_UShapeWithHorizontalEdges()
        {
            Polygon uShape = MakePolygon(
                0, 0, 10, 0, 10, 10, 7, 10, 7, 5, 3, 5, 3, 10, 0, 10);
            AssertValidYMonotonePartition(uShape, 1);

            // CW version
            Polygon uShapeCw = MakePolygon(
                0, 10, 3, 10, 3, 5, 7, 5, 7, 10, 10, 10, 10, 0, 0, 0);
            AssertValidYMonotonePartition(uShapeCw, 1);
        }

        [TestMethod]
        public void MonotonePartitioning_SplitAndMergeComplexPolygon()
        {
            // De Berg book-style polygon with split, merge, and regular vertices
            Polygon poly = MakePolygon(
                10, 15, 7, 13, 6, 17, 2, 12, 4, 8, 1, 5, 5, 1, 8, 4, 12, 2, 14, 7, 11, 10, 13, 13);
            AssertValidYMonotonePartition(poly);
        }

        [TestMethod]
        public void MonotonePartitioning_CombAndStar()
        {
            Polygon comb = MakePolygon(
                0, 0, 100, 0, 100, 50, 80, 50, 80, 15, 60, 15,
                60, 50, 40, 50, 40, 15, 20, 15, 20, 50, 0, 50);
            AssertValidYMonotonePartition(comb);

            double[] star = new double[20];
            for (int i = 0; i < 10; i++)
            {
                double r = (i % 2 == 0) ? 100.0 : 40.0;
                double ang = i * Math.PI / 5.0;
                star[2 * i] = r * Math.Cos(ang);
                star[2 * i + 1] = r * Math.Sin(ang);
            }
            AssertValidYMonotonePartition(MakePolygon(star));
        }

        [TestMethod]
        public void MonotonePartitioning_PerformanceO_NLogN()
        {
            // Large comb with 2000 teeth -> 4002 vertices
            int teeth = 1000;
            List<Point> pts = new List<Point>();
            pts.Add(new Point(0, 0));
            pts.Add(new Point(teeth * 4.0, 0));
            for (int i = teeth; i >= 1; i--)
            {
                double xRight = i * 4.0;
                pts.Add(new Point(xRight, 50));
                pts.Add(new Point(xRight - 1.5, 50));
                pts.Add(new Point(xRight - 2.0, 10));
                pts.Add(new Point(xRight - 2.5, 50));
            }
            pts.Add(new Point(0, 50));

            List<Line> polyLines = new List<Line>(pts.Count);
            for (int i = 0; i < pts.Count; i++)
                polyLines.Add(new Line(pts[i], pts[(i + 1) % pts.Count]));

            Polygon comb = new Polygon(polyLines);

            Stopwatch sw = Stopwatch.StartNew();
            MonotonePartitioning alg = new MonotonePartitioning();
            List<Point> op = new List<Point>();
            List<Line> ol = new List<Line>();
            List<Polygon> opg = new List<Polygon>();
            alg.Run(new List<Point>(), new List<Line>(), new List<Polygon> { comb }, ref op, ref ol, ref opg);
            sw.Stop();

            Assert.IsTrue(ol.Count >= teeth - 1);
            foreach (Polygon piece in opg)
                Assert.IsTrue(IsYMonotone(piece));
            Assert.IsTrue(sw.ElapsedMilliseconds < 2000, $"MonotonePartitioning took {sw.ElapsedMilliseconds} ms");
        }

        [TestMethod]
        public void MonotonePartitioning_SameYMultipleSplitsAndMerges()
        {
            // Polygon with multiple Split and Merge vertices sharing identical Y coordinates
            Polygon poly = MakePolygon(
                0, 0, 20, 0, 20, 10, 16, 10, 16, 5, 12, 5, 12, 10, 8, 10, 8, 5, 4, 5, 4, 10, 0, 10);
            AssertValidYMonotonePartition(poly);

            // Spiral polygon
            Polygon spiral = MakePolygon(
                0, 0, 20, 0, 20, 20, 4, 20, 4, 6, 14, 6, 14, 14, 8, 14, 8, 10, 10, 10,
                10, 12, 12, 12, 12, 8, 6, 8, 6, 18, 18, 18, 18, 2, 0, 2);
            AssertValidYMonotonePartition(spiral);
        }
    }
}
