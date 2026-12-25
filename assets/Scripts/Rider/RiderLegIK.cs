using System;
using Godot;

namespace HillBomb3d.Rider
{
	/// <summary>
	/// Keeps the rider's feet planted on the deck and the upper body upright. Runs after the riding
	/// animation has posed the skeleton: moves the hips by <see cref="HipShift"/> without turning them,
	/// so the torso keeps its animated orientation; carries both animated feet with
	/// <see cref="FootMotion"/>, the deck's motion under them; and bends each leg with
	/// <see cref="LegIK"/> so its ankle reaches its foot. When the shift would stretch a leg beyond its
	/// animated length, the hips also lower along <see cref="Up"/>. With no shift and no deck motion
	/// the animated pose is left as it is.
	/// </summary>
	[GlobalClass]
	public partial class RiderLegIK : SkeletonModifier3D
	{
		// Bone names are looked up when the modifier first runs on a skeleton.
		[ExportGroup("Bones")]
		[Export] public string HipsBone { get; set; } = "Hips";
		[Export] public string LeftThighBone { get; set; } = "LeftUpLeg";
		[Export] public string LeftShinBone { get; set; } = "LeftLeg";
		[Export] public string LeftFootBone { get; set; } = "LeftFoot";
		[Export] public string RightThighBone { get; set; } = "RightUpLeg";
		[Export] public string RightShinBone { get; set; } = "RightLeg";
		[Export] public string RightFootBone { get; set; } = "RightFoot";

		private readonly LegChain _left = new LegChain();
		private readonly LegChain _right = new LegChain();
		private Skeleton3D _resolvedSkeleton;
		private int _hips = -1;
		private bool _valid;

		/// <summary>Motion of the deck under the feet relative to the animated pose, in skeleton space.</summary>
		public Transform3D FootMotion { get; set; } = Transform3D.Identity;

		/// <summary>
		/// How far the left foot follows <see cref="FootMotion"/>: 1 while it stands on the deck, 0 while
		/// it is off the board in a push.
		/// </summary>
		public float LeftFootOnDeck { get; set; } = 1f;

		/// <summary>The same for the right foot.</summary>
		public float RightFootOnDeck { get; set; } = 1f;

		/// <summary>Movement of the hips in skeleton space; the hips do not rotate.</summary>
		public Vector3 HipShift { get; set; }

		/// <summary>The board's up direction in skeleton space, along which the hips lower.</summary>
		public Vector3 Up { get; set; } = Vector3.Up;

		public override void _ProcessModificationWithDelta(double delta)
		{
			Skeleton3D skeleton = GetSkeleton();
			if (skeleton == null)
			{
				return;
			}

			if (skeleton != _resolvedSkeleton)
			{
				Resolve(skeleton);
			}

			if (!_valid)
			{
				return;
			}

			// Read the whole animated pose before changing any bone.
			Transform3D hipsPose = skeleton.GetBoneGlobalPose(_hips);
			int hipsParent = skeleton.GetBoneParent(_hips);
			Transform3D hipsParentPose = hipsParent >= 0 ? skeleton.GetBoneGlobalPose(hipsParent) : Transform3D.Identity;
			_left.Read(skeleton);
			_right.Read(skeleton);
			_left.Target = MotionUnder(LeftFootOnDeck) * _left.Foot;
			_right.Target = MotionUnder(RightFootOnDeck) * _right.Foot;

			// Lower the hips when the shift would stretch a leg beyond its animated length.
			Vector3 up = Up.Normalized();
			float drop = Math.Max(_left.HipDrop(HipShift, up), _right.HipDrop(HipShift, up));
			Vector3 move = HipShift - (up * drop);

			// The hips translate only, so every bone above them keeps its animated orientation.
			skeleton.SetBonePosePosition(_hips, hipsParentPose.AffineInverse() * (hipsPose.Origin + move));
			_left.Apply(skeleton, _hips, move);
			_right.Apply(skeleton, _hips, move);
		}

		/// <summary>Motion of the deck for a foot that follows it by <paramref name="onDeck"/>, 0 to 1.</summary>
		private Transform3D MotionUnder(float onDeck)
		{
			return onDeck >= 1f ? FootMotion : Transform3D.Identity.InterpolateWith(FootMotion, onDeck);
		}

		private void Resolve(Skeleton3D skeleton)
		{
			_resolvedSkeleton = skeleton;
			_hips = skeleton.FindBone(HipsBone);
			bool left = _left.Resolve(skeleton, LeftThighBone, LeftShinBone, LeftFootBone);
			bool right = _right.Resolve(skeleton, RightThighBone, RightShinBone, RightFootBone);
			_valid = _hips >= 0 && left && right;
			if (!_valid)
			{
				GD.PushWarning($"{Name}: the hips, thigh, shin and foot bones must exist, each leg as a thigh-shin-foot chain; leg IK is off.");
			}
		}
	}
}
