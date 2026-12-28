using Godot;

namespace HillBomb3d.Street
{
	/// <summary>
	/// A stretch of the kerb where cars can be parked, between two driveways. It is a child of a
	/// <see cref="StreetLayout"/>, with the origin at the kerb in the middle of the stretch. See
	/// docs/street-layout.md.
	/// </summary>
	[GlobalClass]
	public partial class ParkingBay : Marker3D
	{
		/// <summary>Length of the stretch along the kerb.</summary>
		[Export(PropertyHint.Range, "1,100,0.1,suffix:m")] public float Length = 12f;

		/// <summary>The bay as the planner reads it.</summary>
		public BaySpec ToBaySpec() => new(
			Position.X > 0f ? StreetSide.Oncoming : StreetSide.Outgoing,
			Position.Z - (0.5f * Length),
			Position.Z + (0.5f * Length));
	}
}
