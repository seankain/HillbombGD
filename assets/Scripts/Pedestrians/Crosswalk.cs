using Godot;

namespace HillBomb3d.Pedestrians
{
	/// <summary>
	/// The stretch of a street that pedestrians walk over from kerb to kerb, while the light holds back
	/// the cars of that street. The origin lies in the middle on the road, X points along the street
	/// and Z across it. Paints its own stripes. See docs/pedestrians.md.
	/// </summary>
	[GlobalClass]
	public partial class Crosswalk : Node3D
	{
		/// <summary>Lights of the junction.</summary>
		[Export] public TrafficLightController Lights;

		/// <summary>The cars that drive over the crosswalk.</summary>
		[Export] public TrafficStream CrossedStream;

		/// <summary>Distance between the kerbs, m.</summary>
		[Export] public float Length = 14.7f;

		/// <summary>Width of the stripes, m.</summary>
		[Export] public float Width = 3.0f;

		/// <summary>Material of the stripes.</summary>
		[Export] public Material StripeMaterial;

		// Along Z.
		private const float StripeSize = 0.5f;
		private const float StripeSpacing = 1.0f;

		// Above the road, so that the two do not flicker.
		private const float StripeHeight = 0.02f;

		// Pedestrians pushed off the stripes are still on the crosswalk.
		private const float SideMargin = 0.5f;

		/// <summary>The cars on the street; without it pedestrians rely on the lights alone.</summary>
		public TrafficSimulator Traffic { get; set; }

		/// <summary>Time until the cars that cross here get green, s; 0 while they have green or yellow.</summary>
		public float RedTimeLeft => Lights?.GetRedTimeLeft(CrossedStream) ?? float.PositiveInfinity;

		public override void _Ready()
		{
			PaintStripes();
		}

		/// <summary>Whether a point is on the road between the kerbs, at any height.</summary>
		public bool IsOnRoad(Vector3 position)
		{
			Vector3 local = ToLocal(position);
			return Mathf.Abs(local.Z) < Length * 0.5f && Mathf.Abs(local.X) < (Width * 0.5f) + SideMargin;
		}

		/// <summary>The direction over the street, from kerb to kerb, that is closest to <paramref name="heading"/>.</summary>
		public Vector3 GetWayAcross(Vector3 heading)
		{
			Vector3 across = GlobalBasis.Z.Normalized();
			return (heading.Dot(across) < 0f) ? -across : across;
		}

		/// <summary>Distance to the far kerb for someone who crosses in the direction <paramref name="wayAcross"/>, m.</summary>
		public float GetDistanceToFarKerb(Vector3 position, Vector3 wayAcross)
		{
			return (Length * 0.5f) - (position - GlobalPosition).Dot(wayAcross);
		}

		/// <summary>
		/// Whether a pedestrian may step onto the road: the red phase of the cars lasts long enough, and
		/// no car is on the way that could not stop for the light any more.
		/// </summary>
		public bool CanStart(Vector3 position, Vector3 wayAcross)
		{
			float distance = GetDistanceToFarKerb(position, wayAcross);
			return CrossingPace.CanStart(distance, RedTimeLeft) &&
				(Traffic == null || !Traffic.IsCarOnTheWay(position, position + (wayAcross * distance)));
		}

		private void PaintStripes()
		{
			int count = Mathf.FloorToInt((Length - StripeSize) / StripeSpacing) + 1;
			var stripes = new MultiMesh
			{
				TransformFormat = MultiMesh.TransformFormatEnum.Transform3D,
				Mesh = new PlaneMesh { Size = new Vector2(Width, StripeSize), Material = StripeMaterial },
				InstanceCount = count,
			};
			for (int i = 0; i < count; i++)
			{
				float z = (i - ((count - 1) * 0.5f)) * StripeSpacing;
				stripes.SetInstanceTransform(i, new Transform3D(Basis.Identity, new Vector3(0f, StripeHeight, z)));
			}

			AddChild(new MultiMeshInstance3D
			{
				Name = "Stripes",
				Multimesh = stripes,
				CastShadow = GeometryInstance3D.ShadowCastingSetting.Off,
			});
		}
	}
}
