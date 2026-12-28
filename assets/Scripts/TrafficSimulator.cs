using System.Collections.Generic;
using Godot;
using HillBomb3d.Traffic;

/// <summary>
/// Knows all cars on the street and keeps them apart: decides how hard each accelerates or brakes and
/// whether another car may join. Cars see each other along their routes, so a car in the next lane or
/// on a crossing street does not count as one ahead.
/// </summary>
public partial class TrafficSimulator : Node
{
	/// <summary>Deceleration that a joining car may cause, its own or that of the car behind it, m/s².</summary>
	private const float MaxJoinBraking = 1.5f;

	/// <summary>Distance beyond a stop line that has to be free of crossing and of crawling cars, m.</summary>
	private const float JunctionLength = 35.0f;

	/// <summary>A slower car on a junction may be about to stop there, m/s.</summary>
	private const float CrawlSpeed = 3.0f;

	/// <summary>Distance between the middles of two crossing cars at which they pass each other, m.</summary>
	private const float CrossingClearance = 3.5f;

	/// <summary>Distance that a pedestrian keeps to the line on which a car drives, or in front of a waiting car, m.</summary>
	private const float PedestrianClearance = 1.0f;

	private readonly HashSet<NpcCar> _activeCars = new();
	private readonly CarFollowing _following = new();

	public void Register(NpcCar car) => _activeCars.Add(car);
	public void Unregister(NpcCar car) => _activeCars.Remove(car);

	/// <summary>The acceleration that keeps a car behind the traffic and the closed stop lines on its route, m/s².</summary>
	public float ChooseAcceleration(NpcCar car)
	{
		float acceleration = _following.Accelerate(car.Speed, car.CruiseSpeed);
		float distance = car.DistanceToTarget;
		for (int i = 0; i < car.Route.Count; i++)
		{
			if (i > 0)
			{
				distance += DistanceBetween(car.Route[i - 1], car.Route[i]);
			}

			foreach (NpcCar other in _activeCars)
			{
				if (other != car && TryGetDistanceAhead(other, car.Route[i], distance, out float ahead))
				{
					float gap = ahead - car.FrontLength - other.RearLength;
					acceleration = Mathf.Min(acceleration, _following.Accelerate(car.Speed, car.CruiseSpeed, gap, other.Speed));
				}
			}

			if (_following.CanStopWithin(car.Speed, distance) && !IsOpen(car, i))
			{
				acceleration = Mathf.Min(acceleration, _following.AccelerateToStop(car.Speed, car.CruiseSpeed, distance));
			}
		}

		return acceleration;
	}

	/// <summary>
	/// Whether a car that is about to start from its <see cref="NpcCar.CurrentWaypoint"/> has enough
	/// room to the cars ahead and behind, and to the next closed stop line.
	/// </summary>
	public bool CanJoin(NpcCar car)
	{
		if (ChooseAcceleration(car) < -MaxJoinBraking)
		{
			return false;
		}

		float distance = car.DistanceToTarget;
		for (int i = 0; i < car.Route.Count; i++)
		{
			if (i > 0)
			{
				distance += DistanceBetween(car.Route[i - 1], car.Route[i]);
			}

			if (!_following.CanStopWithin(car.Speed, distance) && !IsOpen(car, i))
			{
				return false;
			}
		}

		foreach (NpcCar other in _activeCars)
		{
			if (TryGetDistanceTo(other, car.CurrentWaypoint, out float behind))
			{
				float gap = behind - other.FrontLength - car.RearLength;
				if (_following.Accelerate(other.Speed, other.CruiseSpeed, gap, car.Speed) < -MaxJoinBraking)
				{
					return false;
				}
			}
		}

		return true;
	}

	/// <summary>
	/// Whether a car is on the way of a pedestrian who crosses the street from one point to another, or
	/// will drive over it before it stops for a light. Cars that wait at their stop line are not.
	/// </summary>
	public bool IsCarOnTheWay(Vector3 from, Vector3 to)
	{
		foreach (NpcCar car in _activeCars)
		{
			if (DistanceToWay(car, from, to) < PedestrianClearance)
			{
				return true;
			}
		}

		return false;
	}

	// How far a car is ahead of one that has yet to drive waypointDistance to the waypoint. The other
	// car drives to the same waypoint, or it has just left it and its rear is still there.
	private static bool TryGetDistanceAhead(NpcCar other, TrafficWaypoint waypoint, float waypointDistance, out float ahead)
	{
		ahead = 0.0f;
		if (other.TargetWaypoint == waypoint)
		{
			ahead = waypointDistance - other.DistanceToTarget;
		}
		else if (other.CurrentWaypoint == waypoint && other.DistanceDriven < other.RearLength)
		{
			ahead = waypointDistance + other.DistanceDriven;
		}

		return ahead > 0.0f;
	}

	private static bool TryGetDistanceTo(NpcCar car, TrafficWaypoint waypoint, out float distance)
	{
		distance = car.DistanceToTarget;
		for (int i = 0; i < car.Route.Count; i++)
		{
			if (i > 0)
			{
				distance += DistanceBetween(car.Route[i - 1], car.Route[i]);
			}

			if (car.Route[i] == waypoint)
			{
				return true;
			}
		}

		return false;
	}

	private bool IsOpen(NpcCar car, int routeIndex)
	{
		TrafficWaypoint waypoint = car.Route[routeIndex];
		return !waypoint.IsStopLine || waypoint.StopLight == null ||
			(waypoint.StopLight.State == TrafficLightState.Green && IsJunctionClear(car, routeIndex));
	}

	// Whether a car that passes a stop line can cross the junction behind it. A light turns green while
	// cars that could not stop for the other one are still on the junction, and a queue can reach back
	// to it. Only cars before their stop line ask, so two cars on the junction never wait for each other.
	private bool IsJunctionClear(NpcCar car, int stopLineIndex)
	{
		Vector3 from = car.Route[stopLineIndex].GlobalPosition;
		float distance = 0.0f;
		for (int i = stopLineIndex + 1; i < car.Route.Count && distance < JunctionLength; i++)
		{
			Vector3 waypoint = car.Route[i].GlobalPosition;
			Vector3 to = from.MoveToward(waypoint, JunctionLength - distance);
			distance += from.DistanceTo(waypoint);
			foreach (NpcCar other in _activeCars)
			{
				if (other == car)
				{
					continue;
				}

				bool isInTheWay = other.Speed < CrawlSpeed &&
					TryGetDistanceAhead(other, car.Route[i], distance, out float ahead) &&
					ahead - other.RearLength < JunctionLength;
				if (isInTheWay || Crosses(other, from, to))
				{
					return false;
				}
			}

			from = waypoint;
		}

		return true;
	}

	// Whether a car is on the way from one point to another, or will be, at an angle to it.
	private bool Crosses(NpcCar other, Vector3 from, Vector3 to)
	{
		bool isAtAnAngle = Mathf.Abs(other.Heading.Dot(from.DirectionTo(to))) <= 0.7f;
		return isAtAnAngle && DistanceToWay(other, from, to) < CrossingClearance;
	}

	// Distance between the line from one point to another and the ground that a car takes up now or will
	// drive over before it stops for a light, m. Seen from above: that ground is taken as a straight strip,
	// and on a slope it would lead below the junction at its foot.
	private float DistanceToWay(NpcCar car, Vector3 from, Vector3 to)
	{
		from.Y = 0f;
		to.Y = 0f;
		Vector3 position = car.RoadPosition with { Y = 0f };
		Vector3 heading = (car.Heading with { Y = 0f }).Normalized();
		Vector3 rear = position - (heading * car.RearLength);
		Vector3 front = position + (heading * (car.FrontLength + DistanceToRedLight(car)));
		Vector3[] closest = Geometry3D.GetClosestPointsBetweenSegments(rear, front, from, to);
		return closest[0].DistanceTo(closest[1]);
	}

	// How far a car will drive before it stops for a light, at most JunctionLength.
	private float DistanceToRedLight(NpcCar car)
	{
		float distance = car.DistanceToTarget;
		for (int i = 0; i < car.Route.Count && distance < JunctionLength; i++)
		{
			TrafficWaypoint waypoint = car.Route[i];
			if (waypoint.IsStopLine && waypoint.StopLight != null &&
				waypoint.StopLight.State != TrafficLightState.Green && _following.CanStopWithin(car.Speed, distance))
			{
				return distance;
			}

			if (i + 1 < car.Route.Count)
			{
				distance += DistanceBetween(waypoint, car.Route[i + 1]);
			}
		}

		return JunctionLength;
	}

	private static float DistanceBetween(TrafficWaypoint a, TrafficWaypoint b)
	{
		return a.GlobalPosition.DistanceTo(b.GlobalPosition);
	}
}
