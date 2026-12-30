using System.Collections.Generic;
using System.Linq;
using Godot;
using HillBomb3d.Buildings.Generation;

namespace HillBomb3d.Street
{
	/// <summary>
	/// Lays out the street of a chunk: where cars are parked, where the lanes run past them and where on
	/// the kerbs the grindables stand. Each placement of the chunk draws one of the <see cref="Patterns"/>.
	/// The XZ plane of the node is the surface of the road, with +Z down the hill and the origin in the
	/// middle of the street at the top of the chunk; its children are the <see cref="ParkingBay"/>s and the
	/// <see cref="GrindSpot"/>s. See docs/street-layout.md.
	/// </summary>
	[GlobalClass]
	public partial class StreetLayout : Node3D
	{
		// Keeps the draws apart from those of the houses and the obstacles, which use the same chunk seed.
		private const uint SeedSalt = 0x5bee7a19;

		// From the line of a grindable to either side, m. A rider on it takes up half of that.
		private const float GrindClearance = 0.5f;

		// Of the double line between the lanes, m.
		private const float CentreLineWidth = 0.15f;
		private const float CentreLineGap = 0.15f;
		private const float CentreLineStart = 0.5f;

		private const float StallLineWidth = 0.12f;

		// Length of the bar that ends the line between two cars parked one behind the other, m.
		private const float StallBarLength = 0.8f;

		/// <summary>The patterns of parked cars. Without any, the street stays free of them.</summary>
		[Export] public StreetPattern[] Patterns = [];

		/// <summary>Least share of a bay's stalls that is taken. Each share up to <see cref="MaxOccupancy"/> is equally likely.</summary>
		[Export(PropertyHint.Range, "0,1,0.05")] public float MinOccupancy = 0.5f;

		/// <summary>Largest share of a bay's stalls that is taken.</summary>
		[Export(PropertyHint.Range, "0,1,0.05")] public float MaxOccupancy = 1f;

		/// <summary>
		/// The vehicles that are parked, each equally likely. The origin of a scene lies on the ground below
		/// the middle of the vehicle, the front points to +Z. Its collision shapes are boxes; those of the
		/// largest vehicle also decide the size of the stalls.
		/// </summary>
		[Export] public PackedScene[] ParkedCars = [];

		/// <summary>Colours of the parked cars, each equally likely. toon_parked_car.tres paints them on.</summary>
		[Export] public ColorPalette Paints = new() { Colors = [Colors.White] };

		/// <summary>
		/// The rails and red kerbs of the chunk. Each placement puts each of them on another
		/// <see cref="GrindSpot"/>, where neither cars are parked nor obstacles stand then. A grindable is in
		/// the group "Grindable" and has a <see cref="Path3D"/>, which decides how long it is.
		/// </summary>
		[Export] public Node3D[] Grindables = [];

		/// <summary>The waypoints of the lane that comes up the hill, in driving order.</summary>
		[ExportGroup("Lanes")]
		[Export] public TrafficWaypoint[] OncomingLane = [];

		/// <summary>The waypoints of the lane that goes down the hill, in driving order.</summary>
		[Export] public TrafficWaypoint[] OutgoingLane = [];

		/// <summary>Distance between the middle of the street and the kerb.</summary>
		[Export(PropertyHint.Range, "1,20,0.1,suffix:m")] public float HalfWidth = 7.2f;

		/// <summary>
		/// Distance down the street from which on the lanes are where the scene has them, so that they
		/// meet those of the next chunk: the far side of the junction.
		/// </summary>
		[Export(PropertyHint.Range, "0,200,0.5,suffix:m")] public float LanesEnd = 122f;

		/// <summary>Distance down the street at which the line between the lanes ends: before the crosswalk.</summary>
		[ExportGroup("Markings")]
		[Export(PropertyHint.Range, "0,200,0.5,suffix:m")] public float CentreLineEnd = 95f;

		[Export] public Material CentreLineMaterial;

		[Export] public Material StallMaterial;

		private readonly HashSet<StreetPattern> _reported = [];
		private StreetSpec _spec;
		private StreetPlan _plan;
		private ParkedCarBatch _cars;
		private GrindSpot[] _grindSpots;
		private StreetGrindable[] _grindables;
		private StreetLane[] _lanes;
		private RoadLines _centreLine;
		private RoadLines _stallLines;

		/// <summary>The pattern of the present cars; null while the street is free of them.</summary>
		public StreetPattern Pattern { get; private set; }

		/// <summary>Number of cars parked at present.</summary>
		public int ParkedCarCount => _cars?.Count ?? 0;

		/// <summary>
		/// Parks other cars, drawn from <paramref name="chunkSeed"/>, lays the lanes past them and puts the
		/// grindables in other places. Call it once the chunk is in place and while no car drives on it: the
		/// lanes would move below it.
		/// </summary>
		public void Regenerate(uint chunkSeed)
		{
			if (_spec == null)
			{
				Initialize();
			}

			var random = new HouseRandom(HouseHash.Combine(chunkSeed, SeedSalt));
			Pattern = DrawPattern(ref random);
			_plan = StreetPlanner.Plan(_spec, Pattern?.ToPatternSpec() ?? default, ref random);
			_cars.Place(_plan.Cars, Paints.Colors);
			foreach (StreetLane lane in _lanes)
			{
				lane.Lay(_plan);
			}

			for (int i = 0; i < _plan.Grindables.Count; i++)
			{
				PlacedGrindable place = _plan.Grindables[i];
				_grindables[i].Place(_grindSpots[place.Spot].Position.X, place.Position);
			}

			PaintCentreLine();
			PaintStalls();
		}

		/// <summary>
		/// Whether an obstacle can stand at a place, given in world space: no parked car, no lane and no
		/// <see cref="GrindSpot"/> that is in use is closer to it than <paramref name="margin"/>.
		/// </summary>
		public bool IsFree(Vector3 position, float margin)
		{
			if (_plan == null)
			{
				return true;
			}

			Vector3 place = ToLocal(position);
			LanePoint lanes = _plan.LanesAt(place.Z);
			return Mathf.Abs(place.X - lanes.Middle) >= lanes.LaneWidth + margin && !_cars.IsTaken(place, margin) &&
				!IsBesideGrindable(place, margin);
		}

		// In the whole stretch, so that riders have room before and after a grindable that is shorter.
		private bool IsBesideGrindable(Vector3 place, float margin)
		{
			return _plan.Grindables.Select(grindable => _grindSpots[grindable.Spot]).Any(spot =>
				Mathf.Abs(place.X - spot.Position.X) < GrindClearance + margin &&
				Mathf.Abs(place.Z - spot.Position.Z) < (0.5f * spot.Length) + margin);
		}

		private void Initialize()
		{
			_cars = new ParkedCarBatch(this, ParkedCars);
			_grindSpots = GetChildren().OfType<GrindSpot>().ToArray();
			_grindables = Grindables.Select(grindable => new StreetGrindable(this, grindable)).ToArray();
			if (_grindables.Length > _grindSpots.Length)
			{
				GD.PushWarning($"{Name}: {_grindables.Length} grindables have {_grindSpots.Length} {nameof(GrindSpot)}s; the others stay in place.");
			}

			_lanes =
			[
				new StreetLane(this, StreetSide.Oncoming, OncomingLane),
				new StreetLane(this, StreetSide.Outgoing, OutgoingLane),
			];
			_centreLine = new RoadLines(this, "CentreLine", CentreLineMaterial);
			_stallLines = new RoadLines(this, "Stalls", StallMaterial);
			_spec = new StreetSpec
			{
				HalfWidth = HalfWidth,
				LaneWidth = OncomingLane[0].LaneWidth,
				LanesEnd = LanesEnd,
				Vehicles = _cars.Sizes,
				MinOccupancy = MinOccupancy,
				MaxOccupancy = MaxOccupancy,
				PaintCount = Paints.Colors.Length,
				Bays = GetChildren().OfType<ParkingBay>().Select(bay => bay.ToBaySpec()).ToArray(),
				GrindSpots = _grindSpots.Select(spot => spot.ToGrindSpotSpec()).ToArray(),
				GrindableLengths = _grindables.Select(grindable => grindable.Length).ToArray(),
			};
		}

		private StreetPattern DrawPattern(ref HouseRandom random)
		{
			double[] weights = Patterns.Select(pattern => IsUsable(pattern) ? (double)pattern.Weight : 0.0).ToArray();
			return weights.Sum() > 0.0 ? Patterns[random.WeightedIndex(weights)] : null;
		}

		// Warns once about a pattern that does not suit the street.
		private bool IsUsable(StreetPattern pattern)
		{
			// An element added in the inspector is empty until a pattern is assigned.
			string problem = pattern == null ? null : StreetPlanner.FindProblem(_spec, pattern.ToPatternSpec());
			if (problem != null && _reported.Add(pattern))
			{
				GD.PushWarning($"{Name}: pattern \"{pattern.ResourceName}\" is left out: {problem}.");
			}

			return pattern != null && problem == null;
		}

		private void PaintCentreLine()
		{
			LanePoint[] points = _plan.Lanes.Where(point => point.Position > CentreLineStart && point.Position < CentreLineEnd)
				.Prepend(_plan.LanesAt(CentreLineStart)).Append(_plan.LanesAt(CentreLineEnd)).ToArray();
			foreach (int side in new[] { -1, 1 })
			{
				var beside = new Vector2(side * 0.5f * (CentreLineGap + CentreLineWidth), 0f);
				for (int i = 1; i < points.Length; i++)
				{
					_centreLine.Add(
						beside + new Vector2(points[i - 1].Middle, points[i - 1].Position),
						beside + new Vector2(points[i].Middle, points[i].Position),
						CentreLineWidth);
				}
			}

			_centreLine.Commit();
		}

		private void PaintStalls()
		{
			foreach (StallGroup stalls in _plan.Stalls)
			{
				float side = stalls.Side == StreetSide.Oncoming ? 1f : -1f;
				for (int i = 0; i <= stalls.Count; i++)
				{
					float position = stalls.From + (i * stalls.StallLength);
					var end = new Vector2(side * (HalfWidth - stalls.Depth), position);
					_stallLines.Add(new Vector2(side * HalfWidth, position), end, StallLineWidth);
					if (stalls.Kind == ParkingKind.Parallel)
					{
						var bar = new Vector2(0f, 0.5f * StallBarLength);
						_stallLines.Add(end - bar, end + bar, StallLineWidth);
					}
				}
			}

			_stallLines.Commit();
		}
	}
}
