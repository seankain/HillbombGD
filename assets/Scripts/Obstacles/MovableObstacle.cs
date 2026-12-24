using Godot;

namespace HillBomb3d.Obstacles
{
	/// <summary>
	/// An obstacle that stands free and is knocked away by what hits it, such as the recycling bin. It
	/// is the root of its scene, with the origin on the ground below the model and the front toward +Z.
	/// See docs/obstacles.md.
	/// </summary>
	[GlobalClass]
	public partial class MovableObstacle : RigidBody3D, IObstacleType
	{
		public ObstacleType ObstacleType => ObstacleType.MovableProp;

		public override void _Ready()
		{
			// CrashReplay records the members of this group.
			AddToGroup("MovableObstacles");

			// The board pushes obstacles itself (BoardController.PushObstacles). The physics engine
			// takes it for immovable: it would press them through walls and throw them at a respawn.
			if (GetTree().GetFirstNodeInGroup("Player") is BoardController board)
			{
				AddCollisionExceptionWith(board);
			}
		}
	}
}
