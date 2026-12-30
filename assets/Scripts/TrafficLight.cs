using Godot;

public enum TrafficLightState
{
	Green,
	Yellow,
	Red
}

/// <summary>
/// A traffic signal on a pole. The cars read its <see cref="State"/>, the player sees it from the lens
/// that is lit. The origin is on the ground below the pole, the lenses face +Z. See docs/TrafficSystem.md.
/// </summary>
public partial class TrafficLight : Node3D
{
	[Export]
	public MeshInstance3D RedLens;
	[Export]
	public MeshInstance3D YellowLens;
	[Export]
	public MeshInstance3D GreenLens;

	/// <summary>Material of the lens that is lit. The others keep the dark one of the model.</summary>
	[Export]
	public Material LitMaterial;

	public TrafficLightState State { get; private set; } = TrafficLightState.Red;

	public override void _Ready()
	{
		ShowState();
	}

	public void SetState(TrafficLightState state)
	{
		State = state;
		ShowState();
	}

	private void ShowState()
	{
		SetLit(RedLens, State == TrafficLightState.Red);
		SetLit(YellowLens, State == TrafficLightState.Yellow);
		SetLit(GreenLens, State == TrafficLightState.Green);
	}

	private void SetLit(MeshInstance3D lens, bool isLit)
	{
		if (lens != null)
		{
			lens.MaterialOverride = isLit ? LitMaterial : null;
		}
	}
}
