using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;
using Rhino.Input;
using Rhino.Input.Custom;
using Rhino.FileIO;
using Rhino.UI;

namespace ClustersClimber
{
    /// <summary>
    /// Command that scatters log meshes (approximated as cylinders) along the Z axis,
    /// keeping each placed mesh tangent to neighbouring logs or the chosen boundary.
    /// </summary>
    public class ClustersClimberCommand : Command
    {
        public ClustersClimberCommand()
        {
            Instance = this;
        }

        public static ClustersClimberCommand Instance { get; private set; }

        private const string DefaultLogFilePath = @"C:\Users\Fatima.Ghaderi\SynologyDrive\DEVELOPER\ClustersClimber\LogsRef.3dm";

        public override string EnglishName => "ClustersClimberCommand";


        private enum LogProfileSource
        {
            DefaultLibrary,
            UserFile,
            SceneSelection
        }

        /// <summary>
        /// Prompts the user for a planar closed curve (or planar surface) and validates that it is horizontal.
        /// </summary>
        private static bool TryGetBoundary(RhinoDoc doc, double tolerance, out Curve boundary, out Plane plane)
        {
            boundary = null;
            plane = Plane.Unset;

            var getter = new GetObject();
            getter.SetCommandPrompt("Select planar closed curve or planar surface boundary");
            getter.GeometryFilter = ObjectType.Curve | ObjectType.Surface | ObjectType.Brep;
            getter.SubObjectSelect = false;
            getter.GroupSelect = false;
            getter.DeselectAllBeforePostSelect = false;
            getter.EnablePreSelect(true, true);

            GetResult result = getter.Get();
            if (result != GetResult.Object || getter.CommandResult() != Result.Success)
                return false;

            ObjRef boundaryRef = getter.Object(0);

            // Curves: duplicate and validate planarity/closure.
            Curve boundaryCurve = boundaryRef.Curve();
            if (boundaryCurve != null)
            {
                Curve duplicate = boundaryCurve.DuplicateCurve();
                if (!duplicate.IsClosed)
                {
                    duplicate.Dispose();
                    RhinoApp.WriteLine("Boundary curve must be closed.");
                    return false;
                }

                if (!duplicate.TryGetPlane(out plane, tolerance))
                {
                    duplicate.Dispose();
                    RhinoApp.WriteLine("Boundary curve must be planar.");
                    return false;
                }

                if (plane.Normal.IsParallelTo(Vector3d.ZAxis, RhinoMath.DefaultAngleTolerance) == 0)
                {
                    duplicate.Dispose();
                    RhinoApp.WriteLine("Boundary plane must be horizontal (normal parallel to world Z).");
                    return false;
                }

                boundary = duplicate;
                return true;
            }

            // Surfaces or Breps: take the first face and use its outer loop.
            BrepFace face = boundaryRef.Face();
            if (face == null)
            {
                Surface surface = boundaryRef.Surface();
                if (surface != null)
                {
                    Brep brep = surface.ToBrep();
                    face = brep?.Faces.FirstOrDefault();
                }
            }

            if (face == null)
            {
                RhinoApp.WriteLine("Unsupported boundary selection.");
                return false;
            }

            if (!face.TryGetPlane(out plane, tolerance))
            {
                RhinoApp.WriteLine("Boundary surface must be planar.");
                return false;
            }

            if (plane.Normal.IsParallelTo(Vector3d.ZAxis, RhinoMath.DefaultAngleTolerance) == 0)
            {
                RhinoApp.WriteLine("Boundary plane must be horizontal (normal parallel to world Z).");
                return false;
            }

            Curve outerLoop = face.OuterLoop?.To3dCurve();
            if (outerLoop == null || !outerLoop.IsClosed)
            {
                outerLoop?.Dispose();
                RhinoApp.WriteLine("Could not extract a closed outer loop from the boundary surface.");
                return false;
            }

            boundary = outerLoop;
            return true;
        }

        /// <summary>
        /// Attempts to load log profiles from the default library before prompting the user.
        /// </summary>
        private static List<LogProfile> PromptForLogProfiles(RhinoDoc doc, double tolerance, bool allowDefault = true)
        {
            if (allowDefault)
            {
                var defaultProfiles = LoadLogProfilesFromDefaultFile(doc, tolerance);
                if (defaultProfiles != null)
                    return defaultProfiles;
            }

            while (true)
            {
                using (var getter = new GetObject())
                {
                    getter.SetCommandPrompt("Select mesh logs to scatter or choose FromFile");
                    getter.GeometryFilter = ObjectType.Mesh;
                    getter.SubObjectSelect = false;
                    getter.GroupSelect = true;
                    getter.DeselectAllBeforePostSelect = false;
                    getter.EnablePreSelect(true, true);
                    int fromFileOption = getter.AddOption("FromFile");

                    GetResult result = getter.GetMultiple(1, 0);

                    if (result == GetResult.Option)
                    {
                        var option = getter.Option();
                        if (option != null && option.Index == fromFileOption)
                        {
                            var imported = PromptForLogProfilesFromFile(doc, tolerance);
                            if (imported == null)
                                return null;

                            if (imported.Count == 0)
                                continue;

                            return imported;
                        }

                        continue;
                    }

                    if (result == GetResult.Cancel || result == GetResult.Nothing)
                        return null;

                    if (getter.CommandResult() != Result.Success)
                        return new List<LogProfile>();

                    var profiles = new List<LogProfile>();
                    for (int i = 0; i < getter.ObjectCount; ++i)
                    {
                        ObjRef meshRef = getter.Object(i);
                        Mesh mesh = meshRef.Mesh();
                        if (mesh == null || !mesh.IsValid)
                            continue;

                        LogProfile profile = LogProfile.FromMesh(mesh, tolerance, LogProfileSource.SceneSelection);
                        if (profile != null)
                            profiles.Add(profile);
                    }

                    return profiles;
                }
            }
        }

        private static List<LogPlacement> GeneratePlacements(
            Curve boundary,
            Plane plane,
            IEnumerable<LogProfile> profiles,
            double tolerance,
            out int skippedTooLarge,
            out bool hadUsableProfiles,
            out double boundaryDiameter)
        {
            skippedTooLarge = 0;
            hadUsableProfiles = false;
            boundaryDiameter = 0.0;

            if (profiles == null)
                return new List<LogPlacement>();

            var profileList = profiles.Where(p => p != null).ToList();
            if (profileList.Count == 0)
                return new List<LogPlacement>();

            BoundingBox bbox = boundary.GetBoundingBox(true);
            if (!bbox.IsValid)
                return new List<LogPlacement>();

            double width = bbox.Max.X - bbox.Min.X;
            double depth = bbox.Max.Y - bbox.Min.Y;
            boundaryDiameter = Math.Max(0.0, Math.Min(width, depth) - tolerance);
            double maxAllowedRadius = Math.Max(0.0, boundaryDiameter * 0.5);

            if (maxAllowedRadius <= RhinoMath.ZeroTolerance)
            {
                skippedTooLarge = profileList.Count;
                return new List<LogPlacement>();
            }

            var usable = new List<LogProfile>();
            int scaledCount = 0;

            foreach (var profile in profileList)
            {
                if (profile.Radius <= maxAllowedRadius + tolerance)
                {
                    usable.Add(profile);
                    continue;
                }

                if (profile.Source == LogProfileSource.DefaultLibrary && profile.Radius > RhinoMath.ZeroTolerance)
                {
                    double targetRadius = Math.Max(maxAllowedRadius - tolerance, tolerance * 2.0);
                    double scale = targetRadius > RhinoMath.ZeroTolerance ? targetRadius / profile.Radius : 0.0;

                    if (scale > 0.0 && scale < 1.0 - RhinoMath.ZeroTolerance)
                    {
                        var scaled = profile.CreateScaled(scale, tolerance);
                        if (scaled != null && scaled.Radius <= maxAllowedRadius + tolerance)
                        {
                            usable.Add(scaled);
                            scaledCount++;
                            continue;
                        }
                    }
                }

                skippedTooLarge++;
            }

            if (scaledCount > 0)
            {
                double percent = 100.0 * scaledCount / Math.Max(1, profileList.Count);
                RhinoApp.WriteLine($"Scaled {scaledCount} log(s) from the default library to fit the boundary (~{percent:F0}% of available logs).");
            }

            hadUsableProfiles = usable.Count > 0;
            if (!hadUsableProfiles)
                return new List<LogPlacement>();

            usable.Sort((a, b) => b.Radius.CompareTo(a.Radius));
            return CirclePackingUtility.PackProfiles(boundary, plane, usable, tolerance);
        }

        /// <summary>
        /// Loads mesh log profiles from the configured default file path.
        /// </summary>
        private static List<LogProfile> LoadLogProfilesFromDefaultFile(RhinoDoc doc, double tolerance)
        {
            if (string.IsNullOrWhiteSpace(DefaultLogFilePath))
                return null;

            if (!File.Exists(DefaultLogFilePath))
            {
                RhinoApp.WriteLine($"Default log library not found at '{DefaultLogFilePath}'.");
                return null;
            }

            var profiles = LoadLogProfilesFromFile(doc, tolerance, DefaultLogFilePath, LogProfileSource.DefaultLibrary);
            if (profiles == null || profiles.Count == 0)
            {
                if (profiles != null && profiles.Count == 0)
                    RhinoApp.WriteLine("Default log library did not contain any mesh logs to use.");
                return null;
            }

            RhinoApp.WriteLine($"Loaded {profiles.Count} log meshes from default library.");
            return profiles;
        }

        /// <summary>
        /// Loads mesh log profiles from the provided Rhino file path.
        /// </summary>
        private static List<LogProfile> LoadLogProfilesFromFile(RhinoDoc doc, double tolerance, string filePath, LogProfileSource source)
        {
            var profiles = new List<LogProfile>();

            try
            {
                using (File3dm file = File3dm.Read(filePath))
                {
                    if (file == null)
                    {
                        RhinoApp.WriteLine($"Unable to read the Rhino file '{filePath}'.");
                        return null;
                    }

                    double unitScale = RhinoMath.UnitScale(file.Settings.ModelUnitSystem, doc.ModelUnitSystem);
                    if (double.IsNaN(unitScale) || double.IsInfinity(unitScale) || unitScale <= 0.0)
                        unitScale = 1.0;

                    foreach (File3dmObject obj in file.Objects)
                    {
                        if (obj?.Geometry is Mesh mesh)
                        {
                            Mesh prepared = mesh.DuplicateMesh();
                            if (prepared == null || !prepared.IsValid)
                            {
                                prepared?.Dispose();
                                continue;
                            }

                            if (!RhinoMath.EpsilonEquals(unitScale, 1.0, RhinoMath.ZeroTolerance))
                                prepared.Scale(unitScale);

                            LogProfile profile = LogProfile.FromMesh(prepared, tolerance, source);
                            prepared.Dispose();

                            if (profile != null)
                                profiles.Add(profile);
                        }
                    }
                }
            }
            catch (Exception ex)
            {
                RhinoApp.WriteLine($"Error reading Rhino file '{filePath}': {ex.Message}");
                return null;
            }

            return profiles;
        }

        /// <summary>
        /// Loads mesh log profiles from an external Rhino 3DM file.
        /// </summary>
        private static List<LogProfile> PromptForLogProfilesFromFile(RhinoDoc doc, double tolerance)
        {
            var dialog = new OpenFileDialog
            {
                Title = "Select Rhino file containing log meshes",
                Filter = "Rhino 3D Model (*.3dm)|*.3dm",
                DefaultExt = "3dm"
            };

            bool accepted = dialog.ShowOpenDialog();
            if (!accepted || string.IsNullOrWhiteSpace(dialog.FileName))
                return null;

            if (!File.Exists(dialog.FileName))
            {
                RhinoApp.WriteLine("Selected file could not be found.");
                return new List<LogProfile>();
            }

            var profiles = LoadLogProfilesFromFile(doc, tolerance, dialog.FileName, LogProfileSource.UserFile);
            if (profiles == null)
                return new List<LogProfile>();

            if (profiles.Count == 0)
                RhinoApp.WriteLine("No mesh logs were found in the selected file.");

            return profiles;
        }
        /// <summary>
        /// Holds the basic cylinder-like description extracted from a mesh.
        /// </summary>
        private sealed class LogProfile
        {
            private LogProfile(Mesh sourceMesh, double radius, double height, Point3d basePoint, LogProfileSource source)
            {
                SourceMesh = sourceMesh;
                Radius = radius;
                Height = height;
                BasePoint = basePoint;
                Source = source;
            }

            public Mesh SourceMesh { get; }
            public double Radius { get; }
            public double Height { get; }
            public Point3d BasePoint { get; }
            public LogProfileSource Source { get; }

            public static LogProfile FromMesh(Mesh mesh, double tolerance, LogProfileSource source)
            {
                Mesh duplicate = mesh.DuplicateMesh();
                BoundingBox bbox = duplicate.GetBoundingBox(true);
                if (!bbox.IsValid)
                    return null;

                double radius = 0.5 * Math.Max(bbox.Max.X - bbox.Min.X, bbox.Max.Y - bbox.Min.Y);
                double height = bbox.Max.Z - bbox.Min.Z;
                if (radius < tolerance || height < tolerance)
                {
                    RhinoApp.WriteLine("Skipping a mesh that is too small to be treated as a log.");
                    duplicate.Dispose();
                    return null;
                }

                Point3d basePoint = new Point3d(
                    0.5 * (bbox.Min.X + bbox.Max.X),
                    0.5 * (bbox.Min.Y + bbox.Max.Y),
                    bbox.Min.Z);

                return new LogProfile(duplicate, radius, height, basePoint, source);
            }

            public LogProfile CreateScaled(double scale, double tolerance)
            {
                if (scale <= RhinoMath.ZeroTolerance || double.IsNaN(scale) || double.IsInfinity(scale))
                    return null;

                if (Math.Abs(scale - 1.0) <= RhinoMath.ZeroTolerance)
                    return this;

                Mesh duplicate = SourceMesh.DuplicateMesh();
                if (duplicate == null)
                    return null;

                Transform scaleXform = Transform.Scale(BasePoint, scale);
                if (!duplicate.Transform(scaleXform))
                {
                    duplicate.Dispose();
                    return null;
                }

                BoundingBox bbox = duplicate.GetBoundingBox(true);
                if (!bbox.IsValid)
                {
                    duplicate.Dispose();
                    return null;
                }

                double radius = 0.5 * Math.Max(bbox.Max.X - bbox.Min.X, bbox.Max.Y - bbox.Min.Y);
                double height = bbox.Max.Z - bbox.Min.Z;
                if (radius < tolerance || height < tolerance)
                {
                    duplicate.Dispose();
                    return null;
                }

                Point3d basePoint = new Point3d(
                    0.5 * (bbox.Min.X + bbox.Max.X),
                    0.5 * (bbox.Min.Y + bbox.Max.Y),
                    bbox.Min.Z);

                return new LogProfile(duplicate, radius, height, basePoint, Source);
            }
        }

        /// <summary>
        /// Records a successful placement of a log profile.
        /// </summary>
        private sealed class LogPlacement
        {
            public LogPlacement(LogProfile profile, Point3d center)
            {
                Profile = profile;
                Center = center;
            }

            public LogProfile Profile { get; }
            public Point3d Center { get; }
            public double Radius => Profile.Radius;

            public Transform CreatePlacementTransform()
            {
                Vector3d translation = Center - Profile.BasePoint;
                return Transform.Translation(translation);
            }
        }

        /// <summary>
        /// Greedy tangent circle packing in the boundary plane.
        /// </summary>
        private static class CirclePackingUtility
        {
            private const int BoundarySampleCount = 32;

            public static List<LogPlacement> PackProfiles(Curve boundary, Plane plane, IEnumerable<LogProfile> profiles, double tolerance)
            {
                var prototypes = profiles
                    .Where(p => p != null)
                    .OrderByDescending(p => p.Radius)
                    .ToList();

                var placements = new List<LogPlacement>();
                if (prototypes.Count == 0)
                    return placements;

                Point3d centroid = ComputeCentroid(boundary) ?? plane.Origin;

                while (true)
                {
                    LogPlacement next = null;

                foreach (LogProfile profile in prototypes)
                {
                    next = FindPlacement(boundary, plane, placements, profile, centroid, tolerance);
                    if (next != null)
                        break;

                    {
                        if (next == null)
                        break;

                        placements.Add(next);
                    }
                }

                return placements;
            }
  }   

          private static LogPlacement FindPlacement(
                Curve boundary,
                Plane plane,
                List<LogPlacement> existing,
                LogProfile profile,
                Point3d centroid,
                double tolerance)
            {
                Curve offsetCurve = CreateOffsetCurve(boundary, plane, profile.Radius, tolerance);
                var candidates = new List<Point3d>();

                // Make sure the very first cylinder has an interior seed point.
                if (existing.Count == 0)
                {
                    var containment = boundary.Contains(centroid, plane, tolerance);
                    if (containment != PointContainment.Outside)
                        candidates.Add(centroid);
                }

                if (offsetCurve != null)
                    candidates.AddRange(SampleCurve(offsetCurve, BoundarySampleCount));

                if (existing.Count > 0)
                {
                    if (offsetCurve != null)
                    {
                        foreach (LogPlacement placement in existing)
                        {
                            Circle support = new Circle(plane, placement.Center, placement.Radius + profile.Radius);
                            using (var circleCurve = new ArcCurve(support))
                            {
                                var ccx = Intersection.CurveCurve(offsetCurve, circleCurve, tolerance, tolerance);
                                foreach (var evt in ccx)
                                    candidates.Add(evt.PointA);
                            }
                        }
                    }

                    for (int i = 0; i < existing.Count; ++i)
                    {
                        for (int j = i + 1; j < existing.Count; ++j)
                            candidates.AddRange(CircleCircleIntersections(plane, existing[i], existing[j], profile.Radius, tolerance));
                    }
                }

                offsetCurve?.Dispose();

                var uniqueCandidates = Deduplicate(candidates, tolerance);
                Point3d? bestCandidate = null;
                double bestScore = double.MaxValue;

                foreach (Point3d candidate in uniqueCandidates)
                {
                    if (!IsCandidateValid(candidate, profile.Radius, boundary, plane, existing, tolerance))
                        continue;

                    double score = candidate.DistanceToSquared(centroid);
                    if (score < bestScore)
                    {
                        bestScore = score;
                        bestCandidate = candidate;
                    }
                }

                return bestCandidate.HasValue ? new LogPlacement(profile, bestCandidate.Value) : null;
            }


            private static Curve CreateOffsetCurve(Curve boundary, Plane plane, double radius, double tolerance)
            {
                Curve[] offsets = boundary.Offset(plane, -radius, tolerance, CurveOffsetCornerStyle.Round);
                if (offsets == null)
                    return null;

                foreach (Curve offset in offsets)
                {
                    if (offset != null && offset.IsClosed && offset.IsValid)
                        return offset;
                    offset?.Dispose();
                }

                return null;
            }

            private static IEnumerable<Point3d> SampleCurve(Curve curve, int count)
            {
                var points = new List<Point3d>();
                if (curve == null || count <= 0)
                    return points;

                curve.DivideByCount(count, true, out Point3d[] divisionPoints);
                if (divisionPoints != null && divisionPoints.Length > 0)
                    points.AddRange(divisionPoints);

                return points;
            }

            private static List<Point3d> Deduplicate(IEnumerable<Point3d> points, double tolerance)
            {
                var unique = new List<Point3d>();
                foreach (Point3d point in points)
                {
                    bool alreadyPresent = unique.Any(existing => existing.DistanceTo(point) <= tolerance);
                    if (!alreadyPresent)
                        unique.Add(point);
                }

                return unique;
            }

            private static bool IsCandidateValid(Point3d center, double radius, Curve boundary, Plane plane, List<LogPlacement> existing, double tolerance)
            {
                PointContainment containment = boundary.Contains(center, plane, tolerance);
                if (containment == PointContainment.Outside)
                    return false;

                if (!IsCircleInsideBoundary(center, radius, boundary, plane, tolerance))
                    return false;

                bool touchesSomething = existing.Count == 0;

                foreach (LogPlacement placement in existing)
                {
                    double desired = placement.Radius + radius;
                    double actual = center.DistanceTo(placement.Center);

                    if (actual < desired - tolerance)
                        return false;

                    if (Math.Abs(actual - desired) <= tolerance * 2.0)
                        touchesSomething = true;
                }

                if (!touchesSomething && boundary.ClosestPoint(center, out double t))
                {
                    Point3d closest = boundary.PointAt(t);
                    double boundaryDistance = center.DistanceTo(closest);
                    if (Math.Abs(boundaryDistance - radius) <= tolerance * 2.0)
                        touchesSomething = true;
                }

                return touchesSomething;
            }

            private static bool IsCircleInsideBoundary(Point3d center, double radius, Curve boundary, Plane plane, double tolerance)
            {
                Vector3d xAxis = plane.XAxis;
                Vector3d yAxis = plane.YAxis;
                if (!xAxis.Unitize() || !yAxis.Unitize())
                    return false;

                const int samples = 24;
                for (int i = 0; i < samples; ++i)
                {
                    double angle = (2.0 * Math.PI * i) / samples;
                    Vector3d offset = xAxis * (Math.Cos(angle) * radius) + yAxis * (Math.Sin(angle) * radius);
                    Point3d testPoint = center + offset;
                    PointContainment containment = boundary.Contains(testPoint, plane, tolerance);
                    if (containment == PointContainment.Outside)
                        return false;
                }

                return true;
            }

            private static IEnumerable<Point3d> CircleCircleIntersections(Plane plane, LogPlacement first, LogPlacement second, double radius, double tolerance)
            {
                var intersections = new List<Point3d>();

                if (!TryGetPlaneCoordinates(plane, first.Center, out Point2d a))
                    return intersections;
                if (!TryGetPlaneCoordinates(plane, second.Center, out Point2d b))
                    return intersections;

                Vector2d delta = b - a;
                double distance = delta.Length;
                double r1 = first.Radius + radius;
                double r2 = second.Radius + radius;

                if (distance < tolerance || distance > (r1 + r2 + tolerance))
                    return intersections;
                if (distance < Math.Abs(r1 - r2) - tolerance)
                    return intersections;

                Vector2d direction = delta;
                if (!direction.Unitize())
                    return intersections;

                double along = (r1 * r1 - r2 * r2 + distance * distance) / (2.0 * distance);
                double heightSquared = Math.Max(0.0, r1 * r1 - along * along);
                double height = Math.Sqrt(heightSquared);

                Point2d midpoint = a + direction * along;
                Vector2d perpendicular = new Vector2d(-direction.Y, direction.X);
                if (!perpendicular.Unitize())
                    return intersections;

                perpendicular *= height;

                Point2d solutionA = new Point2d(midpoint.X + perpendicular.X, midpoint.Y + perpendicular.Y);
                intersections.Add(plane.PointAt(solutionA.X, solutionA.Y));

                if (height > tolerance)
                {
                    Point2d solutionB = new Point2d(midpoint.X - perpendicular.X, midpoint.Y - perpendicular.Y);
                    intersections.Add(plane.PointAt(solutionB.X, solutionB.Y));
                }

                return intersections;
            }

            private static bool TryGetPlaneCoordinates(Plane plane, Point3d point, out Point2d uv)
            {
                if (plane.ClosestParameter(point, out double u, out double v))
                {
                    uv = new Point2d(u, v);
                    return true;
                }

                uv = Point2d.Unset;
                return false;
            }

            private static Point3d? ComputeCentroid(Curve boundary)
            {
                AreaMassProperties area = AreaMassProperties.Compute(boundary);
                if (area == null)
                    return null;

                Point3d centroid = area.Centroid;
                area.Dispose();
                return centroid;
            }
        }
    }
}




















































