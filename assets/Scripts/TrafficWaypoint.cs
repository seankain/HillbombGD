using Godot;

public partial class TrafficWaypoint : Node3D
{
	[Export] public TrafficWaypoint[] NextWaypoints;
	[Export] public bool IsSpawnPoint;
	[Export] public bool IsStopLine;
	[Export] public TrafficLight StopLight;
	[Export] public string LaneId;

	/// <summary>
	/// Direction in which the road comes to a spawn point, where it is another one than that in which
	/// it goes on. The rear wheels of a car that starts here stand on that part of the road.
	/// </summary>
	[Export] public Vector3 Approach;

	/// <summary>
	/// Width of the lane here. The less room it leaves, the less drivers drift to its sides. A lane
	/// beside parked cars gets the width that they leave, see <see cref="HillBomb3d.Street.StreetLayout"/>.
	/// </summary>
	[Export(PropertyHint.Range, "3,12,0.1,suffix:m")] public float LaneWidth = 6f;
}
