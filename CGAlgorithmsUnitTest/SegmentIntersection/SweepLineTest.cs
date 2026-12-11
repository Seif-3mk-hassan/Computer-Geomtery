using System;
using System.Collections.Generic;
using System.Diagnostics;
using CGAlgorithms.Algorithms.SegmentIntersection;
using CGUtilities;
using Microsoft.VisualStudio.TestTools.UnitTesting;

namespace CGAlgorithmsUnitTest.SegmentIntersection
{
    [TestClass]
    public class SweepLineTest
    {
        private List<Point> RunSweep(List<Line> lines)
        {
            SweepLine alg = new SweepLine();
            List<Point> outPoints = new List<Point>();
            List<Line> outLines = new List<Line>();
            List<Polygon> outPolygons = new List<Polygon>();
            alg.Run(new List<Point>(), lines, new List<Polygon>(), ref outPoints, ref outLines, ref outPolygons);
            return outPoints;
        }

        private static List<Point> BruteForceIntersections(List<Line> lines)
        {
            List<Point> raw = new List<Point>();
            for (int i = 0; i < lines.Count; i++)
            {
                for (int j = i + 1; j < lines.Count; j++)
                {
                    Point a1 = lines[i].Start, a2 = lines[i].End;
                    Point b1 = lines[j].Start, b2 = lines[j].End;
                    double d1x = a2.X - a1.X, d1y = a2.Y - a1.Y;
                    double d2x = b2.X - b1.X, d2y = b2.Y - b1.Y;
                    double denom = d1x * d2y - d1y * d2x;
                    if (Math.Abs(denom) <= 1e-12)
                        continue;
                    double t = ((b1.X - a1.X) * d2y - (b1.Y - a1.Y) * d2x) / denom;
                    double u = ((b1.X - a1.X) * d1y - (b1.Y - a1.Y) * d1x) / denom;
                    if (t >= -1e-9 && t <= 1.0 + 1e-9 && u >= -1e-9 && u <= 1.0 + 1e-9)
                    {
                        raw.Add(new Point(a1.X + t * d1x, a1.Y + t * d1y));
                    }
                }
            }

            List<Point> unique = new List<Point>();
            foreach (Point p in raw)
            {
                bool found = false;
                foreach (Point u in unique)
                {
                    if (u.Equals(p))
                    {
                        found = true;
                        break;
                    }
                }
                if (!found)
                    unique.Add(p);
            }
            return unique;
        }

        private static void AssertPointSetsEqual(List<Point> expected, List<Point> actual, string context = "")
        {
            Assert.AreEqual(expected.Count, actual.Count, "Count mismatch " + context);
            foreach (Point e in expected)
            {
                bool found = false;
                foreach (Point a in actual)
                {
                    if (e.Equals(a))
                    {
                        found = true;
                        break;
                    }
                }
                Assert.IsTrue(found, $"Missing expected point ({e.X}, {e.Y}) {context}");
            }
        }

        [TestMethod]
        public void SweepLine_EmptyAndDisjoint()
        {
            Assert.AreEqual(0, RunSweep(new List<Line>()).Count);

            List<Line> disjoint = new List<Line>
            {
                new Line(0, 0, 10, 0),
                new Line(0, 5, 10, 5),
                new Line(15, -5, 15, 10)
            };
            Assert.AreEqual(0, RunSweep(disjoint).Count);
        }

        [TestMethod]
        public void SweepLine_SimpleCross()
        {
            List<Line> lines = new List<Line>
            {
                new Line(0, 0, 10, 10),
                new Line(0, 10, 10, 0)
            };
            AssertPointSetsEqual(new List<Point> { new Point(5, 5) }, RunSweep(lines));
        }

        [TestMethod]
        public void SweepLine_TripleIntersectionAtSamePoint()
        {
            List<Line> lines = new List<Line>
            {
                new Line(0, 0, 10, 10),
                new Line(0, 10, 10, 0),
                new Line(0, 5, 10, 5),
                new Line(5, 0, 5, 10)
            };
            AssertPointSetsEqual(new List<Point> { new Point(5, 5) }, RunSweep(lines));
        }

        [TestMethod]
        public void SweepLine_GridVerticalAndHorizontal()
        {
            List<Line> lines = new List<Line>();
            List<Point> expected = new List<Point>();
            for (int i = 0; i < 5; i++)
            {
                lines.Add(new Line(0, i * 10, 40, i * 10));
                lines.Add(new Line(i * 10, 0, i * 10, 40));
            }
            for (int x = 0; x < 5; x++)
                for (int y = 0; y < 5; y++)
                    expected.Add(new Point(x * 10, y * 10));

            AssertPointSetsEqual(expected, RunSweep(lines));
        }

        [TestMethod]
        public void SweepLine_SharedEndpointsAndTIntersections()
        {
            List<Line> lines = new List<Line>
            {
                new Line(0, 0, 10, 0),
                new Line(10, 0, 20, 10),
                new Line(5, -5, 5, 0),
                new Line(5, 0, 15, 10)
            };
            AssertPointSetsEqual(BruteForceIntersections(lines), RunSweep(lines));
        }

        [TestMethod]
        public void SweepLine_RandomStressAgainstBruteForce()
        {
            Random rng = new Random(42);
            for (int trial = 0; trial < 200; trial++)
            {
                int n = 25;
                List<Line> lines = new List<Line>(n);
                for (int i = 0; i < n; i++)
                {
                    double x1 = rng.Next(-100, 101);
                    double y1 = rng.Next(-100, 101);
                    double x2 = rng.Next(-100, 101);
                    double y2 = rng.Next(-100, 101);
                    if (Math.Abs(x1 - x2) < 1e-9 && Math.Abs(y1 - y2) < 1e-9)
                        x2 += 5;
                    lines.Add(new Line(x1, y1, x2, y2));
                }

                // Skip degenerate collinear overlapping pairs for pure crossing comparison
                List<Point> expected = BruteForceIntersections(lines);
                List<Point> actual = RunSweep(lines);
                AssertPointSetsEqual(expected, actual, "trial " + trial);
            }
        }

        [TestMethod]
        public void SweepLine_PerformanceO_NLogN()
        {
            int n = 2000;
            List<Line> lines = new List<Line>(n);
            for (int i = 0; i < n; i++)
            {
                lines.Add(new Line(0, i * 2.0, 1000, i * 2.0 + 0.5));
            }
            lines.Add(new Line(500, -10, 500, n * 2.0 + 10));

            Stopwatch sw = Stopwatch.StartNew();
            List<Point> res = RunSweep(lines);
            sw.Stop();

            Assert.AreEqual(n, res.Count);
            Assert.IsTrue(sw.ElapsedMilliseconds < 2000, $"SweepLine took {sw.ElapsedMilliseconds} ms");
        }
    }
}
