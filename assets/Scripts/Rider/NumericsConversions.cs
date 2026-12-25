using Godot;

namespace HillBomb3d.Rider
{
	/// <summary>Conversions between Godot's vectors and quaternions and those of the engine-free rider code.</summary>
	internal static class NumericsConversions
	{
		public static Vector3 ToGodot(this System.Numerics.Vector3 v)
		{
			return new Vector3(v.X, v.Y, v.Z);
		}

		public static Quaternion ToGodot(this System.Numerics.Quaternion q)
		{
			return new Quaternion(q.X, q.Y, q.Z, q.W);
		}

		public static System.Numerics.Vector3 ToNumerics(this Vector3 v)
		{
			return new System.Numerics.Vector3(v.X, v.Y, v.Z);
		}

		public static System.Numerics.Quaternion ToNumerics(this Quaternion q)
		{
			return new System.Numerics.Quaternion(q.X, q.Y, q.Z, q.W);
		}
	}
}
