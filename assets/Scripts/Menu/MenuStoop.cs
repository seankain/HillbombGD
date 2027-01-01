using System.Collections.Generic;
using System.Linq;
using Godot;
using HillBomb3d.Buildings;
using HillBomb3d.Buildings.Generation;

namespace HillBomb3d.Menu
{
	/// <summary>
	/// The stoop on which the skateboarder of the main menu sits. Its children are the skateboarder, the
	/// skateboard and the camera, placed on the stoop of a house on the left side of the street: the origin
	/// is the middle of the threshold, +X points up the hill and +Z from the door to the street.
	/// </summary>
	[GlobalClass]
	public partial class MenuStoop : Node3D
	{
		// Keeps the draw apart from those of the houses and the street, which use the same seed.
		private const uint SeedSalt = 0x3a7c51e9;

		/// <summary>The houses among which the stoop is drawn.</summary>
		[Export] public ChunkBuildings Buildings;

		/// <summary>
		/// Numbers of the lots whose stoops are used. Left out are those with a place for a tree right in
		/// front of the camera, and those that are too close to the end of the block.
		/// </summary>
		[Export] public int[] Lots = [1, 3, 4, 5, 6, 7];

		/// <summary>Moves to one of the stoops, drawn from <paramref name="seed"/>. Call it once the houses are built.</summary>
		public void MoveToStoop(uint seed)
		{
			List<Transform3D> stoops = FindStoops();
			if (stoops.Count == 0)
			{
				GD.PushWarning($"{Name}: no house has a stoop here.");
				return;
			}

			var random = new HouseRandom(HouseHash.Combine(seed, SeedSalt));
			GlobalTransform = stoops[random.Index(stoops.Count)];
		}

		private List<Transform3D> FindStoops()
		{
			List<Transform3D> stoops = [];
			foreach (int i in Lots)
			{
				if (!Buildings.HasHouse(i))
				{
					continue;
				}

				Transform3D lot = Buildings.Lots[i].GlobalTransform;
				stoops.AddRange(Buildings.Blueprints[i].Pieces
					.Where(piece => piece.Piece == PieceId.Door)
					.Select(door => lot.TranslatedLocal(new Vector3((float)door.X, (float)door.Y, (float)door.Z))));
			}

			return stoops;
		}
	}
}
