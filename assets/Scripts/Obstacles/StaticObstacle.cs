using Godot;

namespace HillBomb3d.Obstacles
{
	/// <summary>
	/// An obstacle that is fixed to the ground and does not move when it is hit, such as the
	/// streetlight. It is the root of its scene, with the origin on the ground below the model and the
	/// front toward +Z. The board collides with it as with a wall. See docs/obstacles.md.
	/// </summary>
	[GlobalClass]
	public partial class StaticObstacle : StaticBody3D, IObstacleType
	{
		public ObstacleType ObstacleType => ObstacleType.StaticProp;
	}
}
