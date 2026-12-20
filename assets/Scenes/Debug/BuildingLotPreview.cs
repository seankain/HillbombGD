using Godot;
using HillBomb3d.Buildings;

/// <summary>
/// Debug scene for <see cref="BuildingLot"/> previews. The lots set PreviewInGame, so they
/// build their houses when the scene runs. Space draws a new seed for every lot.
/// </summary>
public partial class BuildingLotPreview : Node3D
{
	private readonly RandomNumberGenerator _rng = new();

	public override void _UnhandledInput(InputEvent @event)
	{
		if (@event is InputEventKey { Pressed: true, Echo: false, Keycode: Key.Space })
		{
			Reseed(this);
		}
	}

	private void Reseed(Node node)
	{
		foreach (Node child in node.GetChildren())
		{
			if (child is BuildingLot lot)
			{
				lot.PreviewSeed = (int)(_rng.Randi() >> 1);
				GD.Print($"{lot.Name}: PreviewSeed {lot.PreviewSeed}");
			}

			Reseed(child);
		}
	}
}
