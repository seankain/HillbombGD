using Godot;

namespace HillBomb3d.Street
{
	/// <summary>
	/// A stretch of the kerb where a grindable can stand, such as a rail: between two driveways, where the
	/// kerb has its full height. It is a child of a <see cref="StreetLayout"/>, with the origin in the middle
	/// of the stretch, as far from the middle of the street as the grindable is to stand. See
	/// docs/street-layout.md.
	/// </summary>
	[GlobalClass]
	public partial class GrindSpot : Marker3D
	{
		/// <summary>Length of the stretch along the kerb.</summary>
		[Export(PropertyHint.Range, "1,100,0.1,suffix:m")] public float Length = 11.5f;

		/// <summary>The place as the planner reads it.</summary>
		public GrindSpotSpec ToGrindSpotSpec() => new(
			Position.X > 0f ? StreetSide.Oncoming : StreetSide.Outgoing,
			Position.Z - (0.5f * Length),
			Position.Z + (0.5f * Length));
	}
}
