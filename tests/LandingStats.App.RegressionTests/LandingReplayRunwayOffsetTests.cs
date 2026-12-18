using System;
using LandingStats.App.Models;

namespace LandingStats.App.RegressionTests;

internal static class LandingReplayRunwayOffsetTests
{
    public static void RunAll()
    {
        foreach (var heading in new[] { 0d, 90d, 180d, 270d, 75.1, 240 })
        {
            var record = Record(heading, 12);
            Near(Offset(record, heading), 12, .1, "Primary direction right must follow the runway, not world east.");
            record.Runway = "secondary";
            Near(Offset(record, (heading + 180) % 360), -12, .1, "Reciprocal direction must reverse left/right.");
            record.Runway = " primary ";
            Near(Offset(record), 12, .1, "Selected runway end names are case/whitespace tolerant.");
            record = Record(heading, -8);
            Near(Offset(record), -8, .1, "Primary direction left must be negative.");
            record = Record(heading, 0);
            Near(Offset(record), 0, .01, "On-centreline must read zero.");
        }

        var inferred = Record(90, 10);
        inferred.Runway = "—";
        foreach (var sample in inferred.Series) sample.HeadingTrueDegrees = 270;
        Near(Offset(inferred), 10, .1, "Ground motion, not the nose heading, must resolve a missing end name.");
        var reverse = Record(90, 10, reverse: true);
        reverse.Runway = "—";
        Near(Offset(reverse), -10, .1, "Reciprocal approach must work without a stored end name.");

        var changing = Record(90, 15);
        Require(LandingReplayTrack.TryCreate(changing, out var track), "Fixture track.");
        Require(LandingReplayRunwayOffset.TryCreate(changing, track!, out var helper), "Fixture helper.");
        Require(track!.TrySample(0, out var pose), "Fixture pose.");
        Require(helper!.TryGetMeters(pose, out var before), "Fixture offset.");
        changing.Series[changing.Series.Count - 1].HeadingTrueDegrees = 270;
        changing.Series[changing.Series.Count - 1].PlaneAltitudeFeet += 1000;
        Require(LandingReplayTrack.TryCreate(changing, out track) && track!.TrySample(0, out pose), "Changed attitude fixture.");
        Require(helper!.TryGetMeters(pose, out var after), "Changed attitude offset.");
        Near(after, before, .000001, "Altitude and aircraft rotation cannot change lateral distance.");

        var water = Record(90, 10); water.RunwayGeometry!.SurfaceType = 2; Unavailable(water, "Water runway is not a paved centreline.");
        var missing = Record(90, 10); missing.RunwayGeometry = null; Unavailable(missing, "No invented track-as-runway fallback.");
        var invalid = Record(90, 10); invalid.RunwayGeometry!.WidthMeters = double.NaN; Unavailable(invalid, "Invalid geometry unavailable.");
        var ambiguous = Record(90, 10); ambiguous.RunwayGeometry!.SecondaryName = "primary"; Unavailable(ambiguous, "Ambiguous end name unavailable.");
        var stationary = Record(90, 10); stationary.Runway = "—";
        foreach (var point in stationary.Series) point.LongitudeDegrees = 0;
        Unavailable(stationary, "Stationary motion cannot select an unknown runway direction.");
        var gap = Record(90, 10); gap.Runway = "—"; gap.Series.RemoveRange(1, 3);
        Unavailable(gap, "No direction inference across missing telemetry.");
        var cross = Record(90, 10); cross.Runway = "—"; cross.RunwayGeometry!.HeadingTrueDegrees = 0;
        Unavailable(cross, "Crossing a runway cannot establish its landing direction.");

        // LS-041: the facility heading is true at the runway centre. A contact on
        // the centreline (WGS84 normal section) 1.5 km from the centre at 60°
        // reads zero; laying the heading off with the contact's north skewed the
        // line by about d²·tan(latitude)/R ≈ 0.6 m.
        foreach (var latitude in new[] { 40d, 60d, 70d, -60d })
        foreach (var heading in new[] { 90d, 270d, 45d, 0d })
        foreach (var along in new[] { 1500d, -1500d, 0d })
        foreach (var lateral in new[] { 0d, 12d })
            Near(Offset(GeoRecord(latitude, heading, along, lateral)), lateral, .02,
                $"A point {lateral} m from the centreline, {along} m from the centre at {latitude}° on {heading}°, reads its true offset.");

        // An aircraft tracking the centreline holds the runway's true heading at
        // its own position, which differs from the centre's by the meridian
        // convergence. Its rendered heading and runway-relative yaw use the same
        // scene north as the runway axis: zero yaw at the contact and far from it.
        foreach (var latitude in new[] { 70d, -60d })
        foreach (var heading in new[] { 90d, 270d })
        {
            var record = GeoRecord(latitude, heading, -1500, 0, localHeadings: true, span: 2500);
            Require(LandingReplayTrack.TryCreate(record, out var alignedTrack), "Aligned yaw track.");
            Require(LandingReplayRunwayOffset.TryCreate(record, alignedTrack!, out var alignedOffset), "Aligned yaw runway.");
            foreach (var frame in alignedTrack!.Frames)
                Near((frame.HeadingDegrees - alignedOffset!.HeadingTrueDegrees + 540) % 360 - 180, 0, .003,
                    $"An aligned aircraft {frame.TimeSeconds} s along the centreline at {latitude}° on {heading}° shows no runway-relative yaw.");
        }

        // A contact beyond the pole from the runway centre: the selected end and
        // the wind indicator's threshold still agree in the scene frame.
        var polar = GeoRecord(89.995, 0, 1500, 0, localHeadings: true);
        Require(LandingReplayTrack.TryCreate(polar, out var polarTrack), "Polar track.");
        Require(LandingReplayRunwayOffset.TryCreate(polar, polarTrack!, out var polarOffset), "Polar runway.");
        Require(LandingStats.App.Controls.ReplayWindIndicator.LandsTowardPrimary(polarTrack!, polar.RunwayGeometry!, polarOffset!.HeadingTrueDegrees),
            "A primary-end landing beyond the pole placed the wind indicator at the secondary threshold.");
    }

    /// <summary>
    /// A track on the WGS84 normal section through the facility centre along its
    /// true heading: the plane spanned by the centre's ellipsoid normal and that
    /// heading. Each point is the centre plus along/lateral metres in that
    /// tangent frame, returned to geodetic coordinates; dropping the resulting
    /// height moves a point only millimetres sideways over a few kilometres.
    /// </summary>
    private static LandingRecord GeoRecord(double latitude, double heading, double alongAtContact, double lateral, bool localHeadings = false, double span = 60)
    {
        const double centerLongitude = 30;
        var record = new LandingRecord { Runway = "primary", RunwayGeometry = new RunwayFacility
        {
            AirportIdent = "TEST", HeadingTrueDegrees = heading, LatitudeDegrees = latitude, LongitudeDegrees = centerLongitude,
            LengthMeters = 4000, WidthMeters = 45, AltitudeMeters = 100, PrimaryName = "primary", SecondaryName = "secondary",
        }};
        double lat = latitude * Radians, lon = centerLongitude * Radians, course = heading * Radians;
        var center = Ecef(lat, lon);
        var east = (-Math.Sin(lon), Math.Cos(lon), 0d);
        var north = (-Math.Sin(lat) * Math.Cos(lon), -Math.Sin(lat) * Math.Sin(lon), Math.Cos(lat));
        var forward = Add(Scale(east, Math.Sin(course)), Scale(north, Math.Cos(course)));
        var right = Add(Scale(east, Math.Cos(course)), Scale(north, -Math.Sin(course)));
        for (var i = 0; i <= 6; i++)
        {
            var time = -1 + i * .25;
            var (pointLatitude, pointLongitude) = Geodetic(Add(center, Add(Scale(forward, alongAtContact + time * span), Scale(right, lateral))));
            // The axis direction measured against true north at the point itself.
            var pointEast = (-Math.Sin(pointLongitude), Math.Cos(pointLongitude), 0d);
            var pointNorth = (-Math.Sin(pointLatitude) * Math.Cos(pointLongitude), -Math.Sin(pointLatitude) * Math.Sin(pointLongitude), Math.Cos(pointLatitude));
            var localHeading = (Math.Atan2(Dot(forward, pointEast), Dot(forward, pointNorth)) / Radians + 360) % 360;
            record.Series.Add(new LandingSeriesPoint
            {
                TimeSeconds = time, LatitudeDegrees = pointLatitude / Radians, LongitudeDegrees = pointLongitude / Radians,
                PlaneAltitudeFeet = 350, GroundAltitudeFeet = 328, HeadingTrueDegrees = localHeadings ? localHeading : heading,
            });
        }
        return record;
    }

    private const double Radians = Math.PI / 180, SemiMajor = 6378137, EccentricitySquared = 0.0066943799901413165;
    private static (double X, double Y, double Z) Add((double X, double Y, double Z) a, (double X, double Y, double Z) b) => (a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    private static double Dot((double X, double Y, double Z) a, (double X, double Y, double Z) b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    private static (double X, double Y, double Z) Scale((double X, double Y, double Z) a, double s) => (a.X * s, a.Y * s, a.Z * s);
    private static (double X, double Y, double Z) Ecef(double latitude, double longitude)
    {
        var n = SemiMajor / Math.Sqrt(1 - EccentricitySquared * Math.Sin(latitude) * Math.Sin(latitude));
        return (n * Math.Cos(latitude) * Math.Cos(longitude), n * Math.Cos(latitude) * Math.Sin(longitude), n * (1 - EccentricitySquared) * Math.Sin(latitude));
    }
    private static (double Latitude, double Longitude) Geodetic((double X, double Y, double Z) p)
    {
        var horizontal = Math.Sqrt(p.X * p.X + p.Y * p.Y);
        var latitude = Math.Atan2(p.Z, horizontal * (1 - EccentricitySquared));
        for (var i = 0; i < 8; i++)
        {
            var n = SemiMajor / Math.Sqrt(1 - EccentricitySquared * Math.Sin(latitude) * Math.Sin(latitude));
            var height = horizontal / Math.Cos(latitude) - n;
            latitude = Math.Atan2(p.Z, horizontal * (1 - EccentricitySquared * n / (n + height)));
        }
        return (latitude, Math.Atan2(p.Y, p.X));
    }

    private static double Offset(LandingRecord record, double? expectedHeading = null)
    {
        Require(LandingReplayTrack.TryCreate(record, out var track), "Valid fixture track.");
        Require(LandingReplayRunwayOffset.TryCreate(record, track!, out var offset), "Valid runway direction.");
        Require(track!.TrySample(0, out var pose), "Valid pose.");
        Require(offset!.TryGetMeters(pose, out var result), "Finite offset.");
        if (expectedHeading.HasValue) Near(offset.HeadingTrueDegrees, expectedHeading.Value, .000001, "Yaw reference uses the selected landing direction.");
        return result;
    }

    private static void Unavailable(LandingRecord record, string message)
    {
        Require(LandingReplayTrack.TryCreate(record, out var track), "Unavailable fixture track.");
        Require(!LandingReplayRunwayOffset.TryCreate(record, track!, out _), message);
    }

    private static LandingRecord Record(double heading, double lateral, bool reverse = false)
    {
        var record = new LandingRecord { Runway = "primary", RunwayGeometry = new RunwayFacility
        {
            AirportIdent = "TEST", HeadingTrueDegrees = heading, LatitudeDegrees = 0, LongitudeDegrees = 0,
            LengthMeters = 3000, WidthMeters = 45, AltitudeMeters = 100, PrimaryName = "primary", SecondaryName = "secondary",
        }};
        var angle = heading * Math.PI / 180;
        for (var i = 0; i <= 6; i++)
        {
            var time = -1 + i * .25;
            var along = time * 60 * (reverse ? -1 : 1);
            var east = Math.Sin(angle) * along + Math.Cos(angle) * lateral;
            var north = Math.Cos(angle) * along - Math.Sin(angle) * lateral;
            record.Series.Add(new LandingSeriesPoint
            {
                TimeSeconds = time, LatitudeDegrees = north / 110574.2758, LongitudeDegrees = east / 111319.4908,
                PlaneAltitudeFeet = 350, GroundAltitudeFeet = 328, HeadingTrueDegrees = heading,
            });
        }
        return record;
    }

    private static void Near(double actual, double expected, double tolerance, string message) =>
        Require(Math.Abs(actual - expected) <= tolerance, message + $" Expected {expected}, got {actual}.");
    private static void Require(bool condition, string message) { if (!condition) throw new InvalidOperationException(message); }
}
