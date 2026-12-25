using System;
using Godot;

namespace HillBomb3d.Rider
{
	/// <summary>
	/// Keeps the rider's feet planted on the deck and the upper body upright. Runs after the riding
	/// animation has posed the skeleton: moves the hips by <see cref="HipShift"/> without turning them,
	/// so the torso keeps its animated orientation; puts both animated feet down on the deck
	/// (<see cref="CaptureStance"/>) and carries them with <see cref="FootMotion"/>, the deck's motion
	/// under them; and bends each leg with <see cref="LegIK"/> so its ankle reaches its foot. When that
	/// would stretch a leg beyond its animated length, the hips also lower along <see cref="Up"/>,
	/// unless the legs may <see cref="Straighten"/>. With no shift, no deck motion and both soles on the
	/// deck the animated pose is left as it is.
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
		private FootSole _leftSole;
		private FootSole _rightSole;
		private float _deckHeight; // m along Up, of the deck in the riding stance
		private int _hips = -1;
		private bool _valid;

		/// <summary>Motion of the deck under the feet relative to the animated pose, in skeleton space.</summary>
		public Transform3D FootMotion { get; set; } = Transform3D.Identity;

		/// <summary>
		/// How far the left foot keeps to the deck: 1 while it stands on it, 0 while it is off the board in
		/// a push.
		/// </summary>
		public float LeftFootOnDeck { get; set; } = 1f;

		/// <summary>The same for the right foot.</summary>
		public float RightFootOnDeck { get; set; } = 1f;

		/// <summary>Movement of the hips in skeleton space; the hips do not rotate.</summary>
		public Vector3 HipShift { get; set; }

		/// <summary>The board's up direction in skeleton space, along which the hips lower.</summary>
		public Vector3 Up { get; set; } = Vector3.Up;

		/// <summary>
		/// How far the legs may straighten to reach the deck before the hips lower: 0 keeps the animated
		/// length of each leg, 1 lets it get almost straight, as the back leg does when it pops the tail.
		/// </summary>
		public float Straighten { get; set; }

		/// <summary>
		/// Takes the pose the skeleton has now as the riding stance, with both feet on the deck, and reads
		/// the soles from the rider's mesh. From then on a foot on the deck is moved up or down until its
		/// sole touches it: where a cross-fade of two clips would let it hover or sink in, it slides.
		/// </summary>
		public void CaptureStance()
		{
			Skeleton3D skeleton = GetSkeleton();
			SkinnedMesh mesh = skeleton != null && ResolveOnce(skeleton) ? SkinnedMesh.Read(skeleton) : null;
			if (mesh == null)
			{
				return;
			}

			Vector3 up = Up.Normalized();
			_leftSole = FootSole.Read(skeleton, mesh, _left.FootBones, up);
			_rightSole = FootSole.Read(skeleton, mesh, _right.FootBones, up);
			_deckHeight = Mathf.Min(
				_leftSole?.Height(skeleton, up) ?? float.PositiveInfinity,
				_rightSole?.Height(skeleton, up) ?? float.PositiveInfinity);
		}

		public override void _ProcessModificationWithDelta(double delta)
		{
			Skeleton3D skeleton = GetSkeleton();
			if (skeleton == null || !ResolveOnce(skeleton))
			{
				return;
			}

			// Read the whole animated pose before changing any bone.
			Transform3D hipsPose = skeleton.GetBoneGlobalPose(_hips);
			int hipsParent = skeleton.GetBoneParent(_hips);
			Transform3D hipsParentPose = hipsParent >= 0 ? skeleton.GetBoneGlobalPose(hipsParent) : Transform3D.Identity;
			Vector3 up = Up.Normalized();
			_left.Read(skeleton);
			_right.Read(skeleton);
			_left.Target = PlaceOnDeck(skeleton, _left.Foot, _leftSole, up, LeftFootOnDeck);
			_right.Target = PlaceOnDeck(skeleton, _right.Foot, _rightSole, up, RightFootOnDeck);

			// Lower the hips when the shift or the deck would stretch a leg too far.
			float drop = Math.Max(_left.HipDrop(HipShift, up, Straighten), _right.HipDrop(HipShift, up, Straighten));
			Vector3 move = HipShift - (up * drop);

			// The hips translate only, so every bone above them keeps its animated orientation.
			skeleton.SetBonePosePosition(_hips, hipsParentPose.AffineInverse() * (hipsPose.Origin + move));
			_left.Apply(skeleton, _hips, move);
			_right.Apply(skeleton, _hips, move);
		}

		/// <summary>
		/// Pose of a foot that keeps to the deck by <paramref name="onDeck"/>, 0 to 1: put down with its
		/// sole on the deck, and moved with the deck.
		/// </summary>
		private Transform3D PlaceOnDeck(Skeleton3D skeleton, Transform3D foot, FootSole sole, Vector3 up, float onDeck)
		{
			if (sole != null && onDeck > 0f)
			{
				foot.Origin -= up * (onDeck * (sole.Height(skeleton, up) - _deckHeight));
			}

			return (onDeck >= 1f ? FootMotion : Transform3D.Identity.InterpolateWith(FootMotion, onDeck)) * foot;
		}

		/// <summary>Finds the bones when the modifier first meets a skeleton; false if some are missing.</summary>
		private bool ResolveOnce(Skeleton3D skeleton)
		{
			if (skeleton != _resolvedSkeleton)
			{
				Resolve(skeleton);
			}

			return _valid;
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
