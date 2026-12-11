using System;
using System.Collections.Generic;
using CGUtilities;

namespace CGAlgorithms.Algorithms.SegmentIntersection
{
    /// <summary>
    /// Line segment intersection using the Bentley-Ottmann sweep line algorithm.
    /// Sweeps left-to-right with an event queue and sweep-line status BST in O((N + K) log N).
    /// </summary>
    public class SweepLine : Algorithm
    {
        private const double GeomEps = 1e-9;

        private sealed class Segment
        {
            public int Id;
            public Point Start;
            public Point End;
            public bool IsVertical;
            public double Slope;
            public bool IsProbe;
            public bool InStatus;

            public Segment(int id, Point start, Point end)
            {
                Id = id;
                Start = start;
                End = end;
                double dx = end.X - start.X;
                double dy = end.Y - start.Y;
                IsVertical = Math.Abs(dx) <= 1e-11;
                Slope = IsVertical ? double.PositiveInfinity : dy / dx;
                IsProbe = false;
            }

            public double YAt(double x)
            {
                if (IsVertical)
                    return Start.Y;
                if (Math.Abs(x - Start.X) <= 1e-12)
                    return Start.Y;
                if (Math.Abs(x - End.X) <= 1e-12)
                    return End.Y;
                return Start.Y + Slope * (x - Start.X);
            }
        }

        private sealed class SweepEvent
        {
            public Point Point;
            public List<Segment> StartingSegments = new List<Segment>();
            public List<Segment> EndingSegments = new List<Segment>();
            public List<Segment> VerticalStarting = new List<Segment>();
            public List<Segment> VerticalEnding = new List<Segment>();
            public bool HasIntersection;

            public SweepEvent(Point point)
            {
                Point = point;
            }
        }

        public override void Run(
            List<Point> points, List<Line> lines, List<Polygon> polygons,
            ref List<Point> outPoints, ref List<Line> outLines, ref List<Polygon> outPolygons)
        {
            outPoints = new List<Point>();
            outLines = new List<Line>();
            outPolygons = new List<Polygon>();

            if (lines == null || lines.Count < 2)
                return;

            List<Segment> segments = BuildOrientedSegments(lines);
            if (segments.Count < 2)
                return;

            AvlTree<SweepEvent> eventQueue = new AvlTree<SweepEvent>(CompareEvents);

            foreach (Segment seg in segments)
            {
                if (seg.IsVertical)
                {
                    eventQueue.GetOrAdd(new SweepEvent(seg.Start)).VerticalStarting.Add(seg);
                    eventQueue.GetOrAdd(new SweepEvent(seg.End)).VerticalEnding.Add(seg);
                }
                else
                {
                    eventQueue.GetOrAdd(new SweepEvent(seg.Start)).StartingSegments.Add(seg);
                    eventQueue.GetOrAdd(new SweepEvent(seg.End)).EndingSegments.Add(seg);
                }
            }

            double sweepX = double.NegativeInfinity;
            double sweepY = double.NegativeInfinity;
            double prevEventX = double.NegativeInfinity;
            double lastSwappedY = double.NegativeInfinity;
            bool afterCurrentEvent = false;

            AvlTree<Segment> status = new AvlTree<Segment>((a, b) =>
            {
                if (ReferenceEquals(a, b))
                    return 0;

                double ya = a.YAt(sweepX);
                double yb = b.YAt(sweepX);
                double diff = ya - yb;
                if (Math.Abs(diff) > GeomEps)
                    return diff < 0 ? -1 : 1;

                if (a.IsProbe || b.IsProbe)
                {
                    // Probe stays strictly before (lower than) or after depending on Slope,
                    // and never collides with any real segment (Id = -1).
                    int slopeCmp = a.Slope.CompareTo(b.Slope);
                    if (slopeCmp != 0)
                        return slopeCmp;
                    return a.Id.CompareTo(b.Id);
                }

                double midY = 0.5 * (ya + yb);
                bool usePostOrder = (midY < sweepY - GeomEps) ||
                                    (midY <= lastSwappedY + 1e-12) ||
                                    (Math.Abs(midY - sweepY) <= GeomEps && afterCurrentEvent);

                int mCmp = a.Slope.CompareTo(b.Slope);
                if (Math.Abs(a.Slope - b.Slope) > 1e-11 && mCmp != 0)
                    return usePostOrder ? mCmp : -mCmp;

                return a.Id.CompareTo(b.Id);
            });

            HashSet<long> checkedPairs = new HashSet<long>();
            List<Segment> activeVerticals = new List<Segment>();
            List<Point> rawIntersections = new List<Point>();

            while (eventQueue.Count > 0)
            {
                SweepEvent ev = eventQueue.RemoveFirst();
                Point p = ev.Point;

                if (p.X > prevEventX + 1e-12)
                    lastSwappedY = double.NegativeInfinity;
                prevEventX = p.X;
                sweepX = p.X;
                sweepY = p.Y;
                afterCurrentEvent = false;

                // Gather segments in status passing through or ending at p in O(log N + K).
                List<Segment> atP = new List<Segment>();
                status.CollectRange(s =>
                {
                    double ny = s.YAt(p.X);
                    if (Math.Abs(ny - p.Y) <= GeomEps)
                        return 0;
                    return ny < p.Y ? -1 : 1;
                }, atP);

                List<Segment> endingHere = new List<Segment>();
                List<Segment> crossingHere = new List<Segment>();
                foreach (Segment s in atP)
                {
                    if (IsPointEqual(s.End, p))
                        endingHere.Add(s);
                    else
                        crossingHere.Add(s);
                }

                // Also ensure any segments explicitly marked as ending at p (within FP tolerance) are included.
                if (ev.EndingSegments.Count > 0)
                {
                    foreach (Segment s in ev.EndingSegments)
                    {
                        if (s.InStatus && !endingHere.Contains(s))
                        {
                            endingHere.Add(s);
                            crossingHere.Remove(s);
                        }
                    }
                }

                // Check active vertical segments against segments starting/ending/crossing at p.
                if (activeVerticals.Count > 0)
                {
                    int nonVertCount = ev.StartingSegments.Count + endingHere.Count + crossingHere.Count;
                    if (nonVertCount > 0)
                    {
                        foreach (Segment v in activeVerticals)
                        {
                            if (p.Y >= v.Start.Y - GeomEps && p.Y <= v.End.Y + GeomEps)
                                rawIntersections.Add(p);
                        }
                    }
                }

                // Check newly starting vertical segments against active verticals and active status segments.
                if (ev.VerticalStarting.Count > 0)
                {
                    foreach (Segment v in ev.VerticalStarting)
                    {
                        // Overlap / touching with already active vertical segments
                        foreach (Segment av in activeVerticals)
                        {
                            if (Math.Abs(v.Start.X - av.Start.X) <= GeomEps &&
                                v.Start.Y <= av.End.Y + GeomEps && av.Start.Y <= v.End.Y + GeomEps)
                            {
                                double overlapLow = Math.Max(v.Start.Y, av.Start.Y);
                                double overlapHigh = Math.Min(v.End.Y, av.End.Y);
                                rawIntersections.Add(new Point(v.Start.X, overlapLow));
                                if (Math.Abs(overlapHigh - overlapLow) > Constants.Epsilon)
                                    rawIntersections.Add(new Point(v.Start.X, overlapHigh));
                            }
                        }

                        // Intersections with non-vertical segments currently in status within [v.Start.Y, v.End.Y]
                        List<Segment> hitByVertical = new List<Segment>();
                        status.CollectRange(s =>
                        {
                            double sy = s.YAt(v.Start.X);
                            if (sy < v.Start.Y - GeomEps)
                                return -1;
                            if (sy > v.End.Y + GeomEps)
                                return 1;
                            return 0;
                        }, hitByVertical);

                        foreach (Segment s in hitByVertical)
                            rawIntersections.Add(new Point(v.Start.X, s.YAt(v.Start.X)));

                        // Intersections with non-vertical segments starting at the exact same point p
                        if (ev.StartingSegments.Count > 0)
                            rawIntersections.Add(p);

                        activeVerticals.Add(v);
                    }
                }

                // Check vertical segments ending at p against non-vertical segments starting at p.
                if (ev.VerticalEnding.Count > 0 && ev.StartingSegments.Count > 0)
                    rawIntersections.Add(p);

                // If this is a pure intersection event with no starting/ending segments and the crossing
                // segments are already in post-crossing (+slope) order, it is an FP-duplicate event.
                bool isPureIntersection = ev.StartingSegments.Count == 0 &&
                                          endingHere.Count == 0 &&
                                          ev.VerticalStarting.Count == 0 &&
                                          ev.VerticalEnding.Count == 0;

                if (isPureIntersection && IsAlreadyAscendingBySlope(crossingHere))
                {
                    // Already swapped at an earlier clustered event within GeomEps; still ensure point is recorded if >= 2.
                    continue;
                }

                int involvedCount = ev.StartingSegments.Count + endingHere.Count + crossingHere.Count;
                if (involvedCount >= 2)
                {
                    rawIntersections.Add(p);
                }

                // Remove L(p) U C(p) from status while in pre-event (-slope) order.
                foreach (Segment s in endingHere)
                {
                    if (status.Remove(s))
                        s.InStatus = false;
                }
                foreach (Segment s in crossingHere)
                {
                    if (status.Remove(s))
                        s.InStatus = false;
                }

                // Switch to post-event (+slope) order at p and re-insert U(p) U C(p).
                afterCurrentEvent = true;
                lastSwappedY = p.Y;

                List<Segment> toInsert = new List<Segment>(ev.StartingSegments.Count + crossingHere.Count);
                toInsert.AddRange(ev.StartingSegments);
                toInsert.AddRange(crossingHere);

                foreach (Segment s in toInsert)
                {
                    status.Add(s);
                    s.InStatus = true;
                }

                if (toInsert.Count == 0)
                {
                    // Only segments ended at p: check the two segments that just became adjacent around p.
                    Segment probe = CreateProbe(p);
                    Segment left = status.FindGreatestLessThan(probe);
                    Segment right = status.FindSmallestGreaterThan(probe);

                    if (left != null && right != null)
                        CheckAndEnqueue(left, right, p, eventQueue, checkedPairs);
                }
                else
                {
                    // Find lowest and highest inserted segments in status and test with their outer neighbors.
                    Segment lowest = toInsert[0];
                    Segment highest = toInsert[0];
                    for (int i = 1; i < toInsert.Count; i++)
                    {
                        if (status.Comparer.Compare(toInsert[i], lowest) < 0)
                            lowest = toInsert[i];
                        if (status.Comparer.Compare(toInsert[i], highest) > 0)
                            highest = toInsert[i];
                    }

                    Segment left = status.FindGreatestLessThan(lowest);
                    if (left != null)
                        CheckAndEnqueue(left, lowest, p, eventQueue, checkedPairs);

                    Segment right = status.FindSmallestGreaterThan(highest);
                    if (right != null)
                        CheckAndEnqueue(highest, right, p, eventQueue, checkedPairs);
                }

                // Remove vertical segments ending at p after processing p.
                if (ev.VerticalEnding.Count > 0)
                {
                    foreach (Segment v in ev.VerticalEnding)
                        activeVerticals.Remove(v);
                }
            }

            outPoints = DeduplicatePoints(rawIntersections);
        }

        private static List<Segment> BuildOrientedSegments(List<Line> lines)
        {
            List<Segment> segments = new List<Segment>(lines.Count);
            int id = 0;
            foreach (Line line in lines)
            {
                if (line == null || line.Start == null || line.End == null)
                    continue;
                if (IsPointEqual(line.Start, line.End))
                    continue;

                Point a = line.Start;
                Point b = line.End;
                if (ComparePoints(a, b) > 0)
                {
                    a = line.End;
                    b = line.Start;
                }

                segments.Add(new Segment(id++, a, b));
            }
            return segments;
        }

        private static int ComparePoints(Point a, Point b)
        {
            if (a.X != b.X)
                return a.X < b.X ? -1 : 1;
            if (a.Y != b.Y)
                return a.Y < b.Y ? -1 : 1;
            return 0;
        }

        private static int CompareEvents(SweepEvent a, SweepEvent b)
        {
            return ComparePoints(a.Point, b.Point);
        }

        private static Segment CreateProbe(Point p)
        {
            Segment probe = new Segment(-1, p, new Point(p.X + 1.0, p.Y));
            probe.Slope = 0.0;
            probe.IsProbe = true;
            return probe;
        }

        private static bool IsAlreadyAscendingBySlope(List<Segment> segs)
        {
            for (int i = 1; i < segs.Count; i++)
            {
                Segment prev = segs[i - 1];
                Segment curr = segs[i];
                int cmp = Math.Abs(prev.Slope - curr.Slope) > 1e-11
                    ? prev.Slope.CompareTo(curr.Slope)
                    : prev.Id.CompareTo(curr.Id);
                if (cmp > 0)
                    return false;
            }
            return true;
        }

        private static void CheckAndEnqueue(
            Segment a, Segment b, Point currentPoint,
            AvlTree<SweepEvent> eventQueue, HashSet<long> checkedPairs)
        {
            int minId = Math.Min(a.Id, b.Id);
            int maxId = Math.Max(a.Id, b.Id);
            long key = ((long)minId << 32) | (uint)maxId;
            if (!checkedPairs.Add(key))
                return;

            Point intersection;
            if (!TryIntersectNonVertical(a, b, out intersection))
                return;

            // Only enqueue intersections at or ahead of currentPoint in sweep order (never move backwards).
            if (intersection.X > currentPoint.X + 1e-12)
            {
                SweepEvent ev = eventQueue.GetOrAdd(new SweepEvent(intersection));
                ev.HasIntersection = true;
            }
            else if (Math.Abs(intersection.X - currentPoint.X) <= 1e-12 && intersection.Y >= currentPoint.Y - 1e-12)
            {
                Point clamped = new Point(
                    Math.Max(intersection.X, currentPoint.X),
                    intersection.X <= currentPoint.X ? Math.Max(intersection.Y, currentPoint.Y) : intersection.Y);
                SweepEvent ev = eventQueue.GetOrAdd(new SweepEvent(clamped));
                ev.HasIntersection = true;
            }
        }

        private static bool TryIntersectNonVertical(Segment a, Segment b, out Point intersection)
        {
            intersection = null;

            double d1x = a.End.X - a.Start.X;
            double d1y = a.End.Y - a.Start.Y;
            double d2x = b.End.X - b.Start.X;
            double d2y = b.End.Y - b.Start.Y;

            double denom = d1x * d2y - d1y * d2x;
            if (Math.Abs(denom) <= 1e-12)
            {
                // Collinear or parallel: endpoint overlaps are already caught at Start/End events.
                return false;
            }

            double dx = b.Start.X - a.Start.X;
            double dy = b.Start.Y - a.Start.Y;

            double t = (dx * d2y - dy * d2x) / denom;
            double u = (dx * d1y - dy * d1x) / denom;

            if (t < -GeomEps || t > 1.0 + GeomEps || u < -GeomEps || u > 1.0 + GeomEps)
                return false;

            // Snap to exact endpoint if intersection falls on an endpoint to avoid FP drift.
            if (Math.Abs(t) <= GeomEps)
                intersection = a.Start;
            else if (Math.Abs(t - 1.0) <= GeomEps)
                intersection = a.End;
            else if (Math.Abs(u) <= GeomEps)
                intersection = b.Start;
            else if (Math.Abs(u - 1.0) <= GeomEps)
                intersection = b.End;
            else
                intersection = new Point(a.Start.X + t * d1x, a.Start.Y + t * d1y);

            return true;
        }

        private static bool IsPointEqual(Point a, Point b)
        {
            return Math.Abs(a.X - b.X) <= GeomEps && Math.Abs(a.Y - b.Y) <= GeomEps;
        }

        private static List<Point> DeduplicatePoints(List<Point> raw)
        {
            if (raw.Count == 0)
                return new List<Point>();

            List<Point> sorted = new List<Point>(raw);
            sorted.Sort(ComparePoints);

            List<Point> unique = new List<Point>(sorted.Count);
            for (int i = 0; i < sorted.Count; i++)
            {
                Point cand = sorted[i];
                bool seen = false;
                for (int j = unique.Count - 1; j >= 0 && cand.X - unique[j].X <= Constants.Epsilon; j--)
                {
                    if (unique[j].Equals(cand))
                    {
                        seen = true;
                        break;
                    }
                }
                if (!seen)
                    unique.Add(cand);
            }
            return unique;
        }

        public override string ToString()
        {
            return "Sweep Line";
        }

        private sealed class AvlTree<T>
        {
            private sealed class Node
            {
                public T Value;
                public Node Left;
                public Node Right;
                public int Height;

                public Node(T value)
                {
                    Value = value;
                    Height = 1;
                }
            }

            private readonly IComparer<T> comparer;
            private Node root;
            private int count;

            public AvlTree(Comparison<T> comparison)
            {
                comparer = Comparer<T>.Create(comparison);
            }

            public int Count { get { return count; } }
            public IComparer<T> Comparer { get { return comparer; } }

            public bool Add(T item)
            {
                bool inserted;
                root = Insert(root, item, out inserted);
                if (inserted) count++;
                return inserted;
            }

            public T GetOrAdd(T item)
            {
                Node curr = root;
                while (curr != null)
                {
                    int cmp = comparer.Compare(item, curr.Value);
                    if (cmp == 0) return curr.Value;
                    curr = cmp < 0 ? curr.Left : curr.Right;
                }
                Add(item);
                return item;
            }

            public bool Remove(T item)
            {
                bool removed;
                root = Delete(root, item, out removed);
                if (removed) count--;
                return removed;
            }

            public T RemoveFirst()
            {
                Node minNode;
                root = DeleteMin(root, out minNode);
                count--;
                return minNode.Value;
            }

            public T FindGreatestLessThan(T probe)
            {
                Node curr = root, best = null;
                while (curr != null)
                {
                    if (comparer.Compare(curr.Value, probe) < 0)
                    {
                        best = curr;
                        curr = curr.Right;
                    }
                    else curr = curr.Left;
                }
                return best != null ? best.Value : default(T);
            }

            public T FindSmallestGreaterThan(T probe)
            {
                Node curr = root, best = null;
                while (curr != null)
                {
                    if (comparer.Compare(curr.Value, probe) > 0)
                    {
                        best = curr;
                        curr = curr.Left;
                    }
                    else curr = curr.Right;
                }
                return best != null ? best.Value : default(T);
            }

            public void CollectRange(Func<T, int> rangeCmp, List<T> results)
            {
                CollectRange(root, rangeCmp, results);
            }

            private static void CollectRange(Node node, Func<T, int> rangeCmp, List<T> results)
            {
                if (node == null) return;
                int cmp = rangeCmp(node.Value);
                if (cmp >= 0) CollectRange(node.Left, rangeCmp, results);
                if (cmp == 0) results.Add(node.Value);
                if (cmp <= 0) CollectRange(node.Right, rangeCmp, results);
            }

            private Node Insert(Node node, T item, out bool inserted)
            {
                if (node == null) { inserted = true; return new Node(item); }
                int cmp = comparer.Compare(item, node.Value);
                if (cmp < 0) node.Left = Insert(node.Left, item, out inserted);
                else if (cmp > 0) node.Right = Insert(node.Right, item, out inserted);
                else { inserted = false; return node; }
                return inserted ? Balance(node) : node;
            }

            private Node Delete(Node node, T item, out bool removed)
            {
                if (node == null) { removed = false; return null; }
                int cmp = comparer.Compare(item, node.Value);
                if (cmp < 0) node.Left = Delete(node.Left, item, out removed);
                else if (cmp > 0) node.Right = Delete(node.Right, item, out removed);
                else
                {
                    removed = true;
                    if (node.Left == null) return node.Right;
                    if (node.Right == null) return node.Left;
                    Node successor;
                    node.Right = DeleteMin(node.Right, out successor);
                    successor.Left = node.Left;
                    successor.Right = node.Right;
                    return Balance(successor);
                }
                return removed ? Balance(node) : node;
            }

            private static Node DeleteMin(Node node, out Node minNode)
            {
                if (node.Left == null) { minNode = node; return node.Right; }
                node.Left = DeleteMin(node.Left, out minNode);
                return Balance(node);
            }

            private static int Height(Node node) { return node != null ? node.Height : 0; }

            private static void UpdateHeight(Node node)
            {
                int lh = Height(node.Left), rh = Height(node.Right);
                node.Height = (lh > rh ? lh : rh) + 1;
            }

            private static Node Balance(Node node)
            {
                UpdateHeight(node);
                int bf = Height(node.Left) - Height(node.Right);
                if (bf > 1)
                {
                    if (Height(node.Left.Left) < Height(node.Left.Right)) node.Left = RotateLeft(node.Left);
                    return RotateRight(node);
                }
                if (bf < -1)
                {
                    if (Height(node.Right.Right) < Height(node.Right.Left)) node.Right = RotateRight(node.Right);
                    return RotateLeft(node);
                }
                return node;
            }

            private static Node RotateRight(Node y)
            {
                Node x = y.Left; y.Left = x.Right; x.Right = y;
                UpdateHeight(y); UpdateHeight(x); return x;
            }

            private static Node RotateLeft(Node x)
            {
                Node y = x.Right; x.Right = y.Left; y.Left = x;
                UpdateHeight(x); UpdateHeight(y); return y;
            }
        }
    }
}
