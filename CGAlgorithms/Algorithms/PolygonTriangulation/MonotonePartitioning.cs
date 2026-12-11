using System;
using System.Collections.Generic;
using CGUtilities;

namespace CGAlgorithms.Algorithms.PolygonTriangulation
{
    /// <summary>
    /// Partitions a simple polygon into Y-monotone polygons in O(N log N) time
    /// using the sweep-line algorithm (Start, End, Split, Merge, Regular vertices).
    /// </summary>
    public class MonotonePartitioning : Algorithm
    {
        private const double GeomEps = 1e-9;

        private enum VertexType
        {
            Start,
            End,
            Split,
            Merge,
            Regular
        }

        private sealed class SweepEdge
        {
            public int Index; // Edge index i for (v_i -> v_{i+1}); -1 for probe
            public Point Top;
            public Point Bottom;
            public bool IsHorizontal;
            public double InvSlope; // dx / (-dy) = (Bottom.X - Top.X) / (Top.Y - Bottom.Y)
            public int Helper;
            public bool HelperIsMerge;

            public SweepEdge(int index, Point top, Point bottom)
            {
                Index = index;
                Top = top;
                Bottom = bottom;
                double dy = top.Y - bottom.Y;
                IsHorizontal = Math.Abs(dy) <= 1e-12;
                InvSlope = IsHorizontal ? double.PositiveInfinity : (bottom.X - top.X) / dy;
                Helper = index;
                HelperIsMerge = false;
            }

            public double XAt(double y)
            {
                if (IsHorizontal || Math.Abs(y - Top.Y) <= 1e-12)
                    return Top.X;
                if (Math.Abs(y - Bottom.Y) <= 1e-12)
                    return Bottom.X;
                return Top.X + InvSlope * (Top.Y - y);
            }
        }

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
                PartitionPolygon(polygon, outLines, outPolygons);
            }
        }

        private static void PartitionPolygon(Polygon polygon, List<Line> outLines, List<Polygon> outPolygons)
        {
            List<Point> vertices = ExtractCcwVertices(polygon);
            int n = vertices.Count;
            if (n < 3)
                return;

            if (n == 3)
            {
                outPolygons.Add(BuildPolygonFromIndices(vertices, new List<int> { 0, 1, 2 }));
                return;
            }

            // Classify vertices in O(N)
            VertexType[] types = new VertexType[n];
            bool[] regularInteriorRight = new bool[n];

            for (int i = 0; i < n; i++)
            {
                int prev = (i - 1 + n) % n;
                int next = (i + 1) % n;
                bool prevBelow = IsAbove(vertices, i, prev);
                bool nextBelow = IsAbove(vertices, i, next);
                double cross = Cross(vertices[prev], vertices[i], vertices[next]);

                if (prevBelow && nextBelow)
                {
                    types[i] = cross > 0 ? VertexType.Start : VertexType.Split;
                }
                else if (!prevBelow && !nextBelow)
                {
                    types[i] = cross > 0 ? VertexType.End : VertexType.Merge;
                }
                else
                {
                    types[i] = VertexType.Regular;
                    // In CCW order, if prev is above i and next is below i, interior lies to the right.
                    regularInteriorRight[i] = !prevBelow && nextBelow;
                }
            }

            // Sort vertex indices top-to-bottom (Y desc, X asc) in O(N log N)
            int[] order = new int[n];
            for (int i = 0; i < n; i++)
                order[i] = i;

            Array.Sort(order, (a, b) => IsAbove(vertices, a, b) ? -1 : (IsAbove(vertices, b, a) ? 1 : 0));

            double sweepY = double.PositiveInfinity;
            AvlTree<SweepEdge> status = new AvlTree<SweepEdge>((a, b) =>
            {
                if (ReferenceEquals(a, b))
                    return 0;

                double xa = a.XAt(sweepY);
                double xb = b.XAt(sweepY);
                double diff = xa - xb;
                if (Math.Abs(diff) > GeomEps)
                    return diff < 0 ? -1 : 1;

                if (a.Index == -1 || b.Index == -1)
                    return a.Index.CompareTo(b.Index);

                int slopeCmp = a.InvSlope.CompareTo(b.InvSlope);
                if (Math.Abs(a.InvSlope - b.InvSlope) > 1e-11 && slopeCmp != 0)
                    return slopeCmp;

                return a.Index.CompareTo(b.Index);
            });

            SweepEdge[] edges = new SweepEdge[n];
            for (int i = 0; i < n; i++)
            {
                int next = (i + 1) % n;
                if (IsAbove(vertices, i, next))
                    edges[i] = new SweepEdge(i, vertices[i], vertices[next]);
            }

            List<KeyValuePair<int, int>> diagonals = new List<KeyValuePair<int, int>>();
            HashSet<long> diagonalKeys = new HashSet<long>();

            Action<int, int> addDiagonal = (u, v) =>
            {
                if (u == v)
                    return;
                int min = Math.Min(u, v);
                int max = Math.Max(u, v);
                // Ignore boundary edges
                if ((min + 1) % n == max || (max + 1) % n == min)
                    return;
                long key = ((long)min << 32) | (uint)max;
                if (diagonalKeys.Add(key))
                {
                    diagonals.Add(new KeyValuePair<int, int>(u, v));
                    outLines.Add(new Line(vertices[u], vertices[v]));
                }
            };

            foreach (int i in order)
            {
                sweepY = vertices[i].Y;
                int prevEdgeIdx = (i - 1 + n) % n;

                switch (types[i])
                {
                    case VertexType.Start:
                    {
                        SweepEdge ei = edges[i];
                        ei.Helper = i;
                        ei.HelperIsMerge = false;
                        status.Add(ei);
                        break;
                    }
                    case VertexType.End:
                    {
                        SweepEdge prevEdge = edges[prevEdgeIdx];
                        if (prevEdge != null)
                        {
                            if (prevEdge.HelperIsMerge)
                                addDiagonal(i, prevEdge.Helper);
                            status.Remove(prevEdge);
                        }
                        break;
                    }
                    case VertexType.Split:
                    {
                        SweepEdge leftEdge = FindLeftEdge(status, vertices[i]);
                        if (leftEdge != null)
                        {
                            addDiagonal(i, leftEdge.Helper);
                            leftEdge.Helper = i;
                            leftEdge.HelperIsMerge = false;
                        }
                        SweepEdge ei = edges[i];
                        ei.Helper = i;
                        ei.HelperIsMerge = false;
                        status.Add(ei);
                        break;
                    }
                    case VertexType.Merge:
                    {
                        SweepEdge prevEdge = edges[prevEdgeIdx];
                        if (prevEdge != null)
                        {
                            if (prevEdge.HelperIsMerge)
                                addDiagonal(i, prevEdge.Helper);
                            status.Remove(prevEdge);
                        }
                        SweepEdge leftEdge = FindLeftEdge(status, vertices[i]);
                        if (leftEdge != null)
                        {
                            if (leftEdge.HelperIsMerge)
                                addDiagonal(i, leftEdge.Helper);
                            leftEdge.Helper = i;
                            leftEdge.HelperIsMerge = true;
                        }
                        break;
                    }
                    case VertexType.Regular:
                    {
                        if (regularInteriorRight[i])
                        {
                            SweepEdge prevEdge = edges[prevEdgeIdx];
                            if (prevEdge != null)
                            {
                                if (prevEdge.HelperIsMerge)
                                    addDiagonal(i, prevEdge.Helper);
                                status.Remove(prevEdge);
                            }
                            SweepEdge ei = edges[i];
                            ei.Helper = i;
                            ei.HelperIsMerge = false;
                            status.Add(ei);
                        }
                        else
                        {
                            SweepEdge leftEdge = FindLeftEdge(status, vertices[i]);
                            if (leftEdge != null)
                            {
                                if (leftEdge.HelperIsMerge)
                                    addDiagonal(i, leftEdge.Helper);
                                leftEdge.Helper = i;
                                leftEdge.HelperIsMerge = false;
                            }
                        }
                        break;
                    }
                }
            }

            ExtractMonotonePolygons(vertices, diagonals, outPolygons);
        }

        private static SweepEdge FindLeftEdge(AvlTree<SweepEdge> status, Point v)
        {
            if (status.Count == 0)
                return null;
            SweepEdge probe = new SweepEdge(-1, new Point(v.X, v.Y + 1.0), new Point(v.X, v.Y - 1.0));
            return status.FindGreatestLessThan(probe);
        }

        private sealed class HalfEdge
        {
            public int From;
            public int To;
            public double Angle;
            public int Twin;
            public int Next;
            public bool Visited;
        }

        private static void ExtractMonotonePolygons(
            List<Point> vertices, List<KeyValuePair<int, int>> diagonals, List<Polygon> outPolygons)
        {
            int n = vertices.Count;
            if (diagonals.Count == 0)
            {
                List<int> all = new List<int>(n);
                for (int i = 0; i < n; i++)
                    all.Add(i);
                outPolygons.Add(BuildPolygonFromIndices(vertices, all));
                return;
            }

            List<HalfEdge> halfEdges = new List<HalfEdge>(n + 2 * diagonals.Count);
            List<int>[] outgoing = new List<int>[n];
            for (int i = 0; i < n; i++)
                outgoing[i] = new List<int>();

            // Boundary CCW edges (interior faces lie to the left of i -> (i+1)%n)
            for (int i = 0; i < n; i++)
            {
                int next = (i + 1) % n;
                int id = halfEdges.Count;
                halfEdges.Add(new HalfEdge
                {
                    From = i,
                    To = next,
                    Angle = Math.Atan2(vertices[next].Y - vertices[i].Y, vertices[next].X - vertices[i].X),
                    Twin = -1,
                    Next = -1
                });
                outgoing[i].Add(id);
            }

            // Diagonal twin pairs
            foreach (KeyValuePair<int, int> diag in diagonals)
            {
                int u = diag.Key;
                int v = diag.Value;
                int id1 = halfEdges.Count;
                int id2 = id1 + 1;

                halfEdges.Add(new HalfEdge
                {
                    From = u,
                    To = v,
                    Angle = Math.Atan2(vertices[v].Y - vertices[u].Y, vertices[v].X - vertices[u].X),
                    Twin = id2,
                    Next = -1
                });
                halfEdges.Add(new HalfEdge
                {
                    From = v,
                    To = u,
                    Angle = Math.Atan2(vertices[u].Y - vertices[v].Y, vertices[u].X - vertices[v].X),
                    Twin = id1,
                    Next = -1
                });

                outgoing[u].Add(id1);
                outgoing[v].Add(id2);
            }

            // Sort outgoing half-edges at each vertex in CCW angle order, and map incoming->next
            int[] posInOutgoing = new int[halfEdges.Count];
            for (int v = 0; v < n; v++)
            {
                outgoing[v].Sort((a, b) => halfEdges[a].Angle.CompareTo(halfEdges[b].Angle));
                for (int k = 0; k < outgoing[v].Count; k++)
                    posInOutgoing[outgoing[v][k]] = k;
            }

            // For half-edge (u -> v), the next edge along the interior face to its left
            // is the edge at v immediately clockwise from the reverse direction (v -> u).
            for (int id = 0; id < halfEdges.Count; id++)
            {
                HalfEdge he = halfEdges[id];
                int v = he.To;
                List<int> outV = outgoing[v];

                if (he.Twin != -1)
                {
                    int revPos = posInOutgoing[he.Twin];
                    int nextPos = (revPos - 1 + outV.Count) % outV.Count;
                    he.Next = outV[nextPos];
                }
                else
                {
                    // Boundary edge (u -> v): incoming direction reverse (v -> u) angle
                    double revAngle = Math.Atan2(vertices[he.From].Y - vertices[v].Y, vertices[he.From].X - vertices[v].X);
                    int revPos = FindAngleIndex(outV, halfEdges, revAngle);
                    int nextPos = (revPos - 1 + outV.Count) % outV.Count;
                    he.Next = outV[nextPos];
                }
            }

            for (int id = 0; id < halfEdges.Count; id++)
            {
                if (halfEdges[id].Visited)
                    continue;

                List<int> cycle = new List<int>();
                int curr = id;
                while (!halfEdges[curr].Visited)
                {
                    halfEdges[curr].Visited = true;
                    cycle.Add(halfEdges[curr].From);
                    curr = halfEdges[curr].Next;
                }

                if (cycle.Count >= 3)
                    outPolygons.Add(BuildPolygonFromIndices(vertices, cycle));
            }
        }

        private static int FindAngleIndex(List<int> outV, List<HalfEdge> halfEdges, double revAngle)
        {
            // Find the position in sorted outV where revAngle would sit; the clockwise predecessor
            // in outV is the largest angle strictly less than revAngle (or last if revAngle <= outV[0]).
            int lo = 0;
            int hi = outV.Count;
            while (lo < hi)
            {
                int mid = (lo + hi) >> 1;
                if (halfEdges[outV[mid]].Angle < revAngle)
                    lo = mid + 1;
                else
                    hi = mid;
            }
            // Notice caller computes (revPos - 1 + Count) % Count, so returning lo gives the element
            // strictly less than revAngle at index (lo - 1 + Count) % Count!
            return lo;
        }

        private static bool IsAbove(List<Point> vertices, int i, int j)
        {
            Point a = vertices[i];
            Point b = vertices[j];
            if (a.Y != b.Y)
                return a.Y > b.Y;
            if (a.X != b.X)
                return a.X < b.X;
            return i < j;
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

        private static Polygon BuildPolygonFromIndices(List<Point> vertices, List<int> indices)
        {
            List<Line> polyLines = new List<Line>(indices.Count);
            for (int i = 0; i < indices.Count; i++)
            {
                Point start = vertices[indices[i]];
                Point end = vertices[indices[(i + 1) % indices.Count]];
                polyLines.Add(new Line(start, end));
            }
            return new Polygon(polyLines);
        }

        private static double Cross(Point o, Point a, Point b)
        {
            return (a.X - o.X) * (b.Y - o.Y) - (a.Y - o.Y) * (b.X - o.X);
        }

        public override string ToString()
        {
            return "Monotone Partitioning";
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

            public bool Add(T item)
            {
                bool inserted;
                root = Insert(root, item, out inserted);
                if (inserted) count++;
                return inserted;
            }

            public bool Remove(T item)
            {
                bool removed;
                root = Delete(root, item, out removed);
                if (removed) count--;
                return removed;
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
