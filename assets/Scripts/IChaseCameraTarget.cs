using Godot;

/// <summary>
/// State that <see cref="CameraController"/> reads from the node it follows, beyond its position.
/// </summary>
public interface IChaseCameraTarget
{
	/// <summary>World velocity, m/s.</summary>
	Vector3 Velocity { get; }

	/// <summary>Speed along the direction of travel, m/s.</summary>
	float Speed { get; }

	/// <summary>Direction of travel as a yaw angle, radians; forward is (sin yaw, 0, cos yaw).</summary>
	float TravelYaw { get; }

	/// <summary>True while on the ground.</summary>
	bool Grounded { get; }

	/// <summary>Normal of the ground under the target, valid while <see cref="Grounded"/>.</summary>
	Vector3 CurrentSurfaceNormal { get; }

	/// <summary>
	/// Side acceleration across the direction of travel, m/s², positive to the right. Without quick swings
	/// such as those of the speed wobble: the camera leans with it.
	/// </summary>
	float LateralAcceleration { get; }

	/// <summary>True while the rider pushes or tucks to go faster.</summary>
	bool IsBoosting { get; }

	/// <summary>True while the wheels slide sideways.</summary>
	bool IsSkidding { get; }

	/// <summary>True during a crash.</summary>
	bool IsCrashed { get; }
}
