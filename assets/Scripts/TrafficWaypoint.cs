using Godot;

public partial class TrafficWaypoint : Node3D
{
	[Export] public TrafficWaypoint[] NextWaypoints;
	[Export] public bool IsSpawnPoint;
	[Export] public bool IsStopLine;
	[Export] public TrafficLight StopLight;
	[Export] public string LaneId;

	/// <summary>
	/// Width of the lane here. The less room it leaves, the less drivers drift to its sides. A lane
	/// beside parked cars gets the width that they leave, see <see cref="HillBomb3d.Street.StreetLayout"/>.
	/// </summary>
	[Export(PropertyHint.Range, "3,12,0.1,suffix:m")] public float LaneWidth = 6f;
}
