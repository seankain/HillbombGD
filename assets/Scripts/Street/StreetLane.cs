using System.Collections.Generic;
using System.Linq;
using Godot;

namespace HillBomb3d.Street
{
	/// <summary>
	/// The waypoints of one lane of a <see cref="StreetLayout"/>. It moves them to the side to where the
	/// lane runs, and puts further ones where the lane bends. They keep to the heights that the
	/// waypoints of the scene give the lane.
	/// </summary>
	internal sealed class StreetLane
	{
		private readonly StreetLayout _street;
		private readonly StreetSide _side;
		private readonly TrafficWaypoint[] _waypoints;
		private readonly Vector3[] _route;
		private readonly List<TrafficWaypoint> _bends = [];

		/// <param name="street">The street, with the waypoints beside it in the scene.</param>
		/// <param name="side">Which lane it is.</param>
		/// <param name="waypoints">Its waypoints in the scene, in driving order.</param>
		public StreetLane(StreetLayout street, StreetSide side, TrafficWaypoint[] waypoints)
		{
			_street = street;
			_side = side;
			_waypoints = waypoints;
			_route = waypoints.Select(waypoint => street.ToLocal(waypoint.GlobalPosition)).ToArray();
		}

		/// <summary>Lays the lane as in <paramref name="plan"/>.</summary>
		public void Lay(StreetPlan plan)
		{
			var points = new List<(TrafficWaypoint Waypoint, Vector3 Position)>();
			for (int i = 0; i < _waypoints.Length; i++)
			{
				points.Add((_waypoints[i], _route[i]));
			}

			// The first and the last point of the plan are the ends of the street.
			for (int i = 1; i < plan.Lanes.Count - 1; i++)
			{
				points.Add((GetBend(i - 1), GetRoutePoint(plan.Lanes[i].Position)));
			}

			float direction = Mathf.Sign(_route[^1].Z - _route[0].Z);
			points.Sort((a, b) => (direction * a.Position.Z).CompareTo(direction * b.Position.Z));
			for (int i = 0; i < points.Count; i++)
			{
				(TrafficWaypoint waypoint, Vector3 position) = points[i];
				LanePoint lanes = plan.LanesAt(position.Z);
				waypoint.GlobalPosition = _street.ToGlobal(position with { X = lanes.MiddleOf(_side) });
				waypoint.LaneWidth = lanes.LaneWidth;
				if (i + 1 < points.Count)
				{
					// Other ways on, such as a turn, stay.
					waypoint.NextWaypoints = (waypoint.NextWaypoints ?? []).Where(next => !IsOnLane(next))
						.Append(points[i + 1].Waypoint).ToArray();
				}
			}
		}

		private bool IsOnLane(TrafficWaypoint waypoint) => _waypoints.Contains(waypoint) || _bends.Contains(waypoint);

		private TrafficWaypoint GetBend(int index)
		{
			while (_bends.Count <= index)
			{
				// Beside the others: NpcCar finds the chunk that a waypoint is on through its parent.
				var bend = new TrafficWaypoint { Name = $"{_side}Bend{_bends.Count}", LaneId = _waypoints[0].LaneId };
				_waypoints[0].GetParent().AddChild(bend);
				_bends.Add(bend);
			}

			return _bends[index];
		}

		// The point of the lane as it is in the scene, at a distance down the street.
		private Vector3 GetRoutePoint(float position)
		{
			for (int i = 1; i < _route.Length; i++)
			{
				float t = (position - _route[i - 1].Z) / (_route[i].Z - _route[i - 1].Z);
				if (t is >= 0f and <= 1f)
				{
					return _route[i - 1].Lerp(_route[i], t);
				}
			}

			return Mathf.Abs(position - _route[0].Z) < Mathf.Abs(position - _route[^1].Z) ? _route[0] : _route[^1];
		}
	}
}
