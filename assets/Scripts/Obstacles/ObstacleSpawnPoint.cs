using Godot;

namespace HillBomb3d.Obstacles
{
	/// <summary>
	/// Marks a place where a chunk may put an obstacle. The origin lies on the ground, +Y points up
	/// from it and +Z to where the front of the obstacle faces. It works anywhere below a
	/// <see cref="HillChunk"/>. See docs/obstacles.md.
	/// </summary>
	[GlobalClass]
	public partial class ObstacleSpawnPoint : Marker3D
	{
		/// <summary>Type of the obstacles that may stand here.</summary>
		[Export] public ObstacleType ObstacleType = ObstacleType.MovableProp;

		/// <summary>The scenes of the pool that may stand here; empty allows all of the type.</summary>
		[Export] public PackedScene[] Scenes = [];

		/// <summary>Chance of an obstacle standing here, drawn each time the chunk is placed.</summary>
		[Export(PropertyHint.Range, "0,1,0.05")] public float SpawnChance = 0.5f;

		/// <summary>Largest turn of the obstacle about +Y to either side, degrees, drawn with it.</summary>
		[Export(PropertyHint.Range, "0,180,1,suffix:°")] public float MaxTurnDeg = 10f;
	}
}
