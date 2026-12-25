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
		/// How far the right foot follows <see cref="FootMotion"/>: 1 while it stands on the deck, 0 while
		/// it is off the board in a push.
		/// </summary>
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
			_left.Read(skeleton, FootMotion);
			_right.Read(skeleton, RightFootOnDeck >= 1f ? FootMotion : Transform3D.Identity.InterpolateWith(FootMotion, RightFootOnDeck));

			// Lower the hips when the shift would stretch a leg beyond its animated length.
			Vector3 up = Up.Normalized();
			float drop = Math.Max(_left.HipDrop(HipShift, up), _right.HipDrop(HipShift, up));
			Vector3 move = HipShift - (up * drop);

			// The hips translate only, so every bone above them keeps its animated orientation.
			skeleton.SetBonePosePosition(_hips, hipsParentPose.AffineInverse() * (hipsPose.Origin + move));
			_left.Apply(skeleton, _hips, move);
			_right.Apply(skeleton, _hips, move);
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

		private static void SetGlobalPose(Skeleton3D skeleton, int bone, Transform3D pose, Transform3D parentPose)
		{
			Transform3D local = parentPose.AffineInverse() * pose;
			skeleton.SetBonePosePosition(bone, local.Origin);
			skeleton.SetBonePoseRotation(bone, local.Basis.GetRotationQuaternion());
		}

		private static bool IsDescendant(Skeleton3D skeleton, int bone, int ancestor)
		{
			for (int b = bone; b >= 0; b = skeleton.GetBoneParent(b))
			{
				if (b == ancestor)
				{
					return true;
				}
			}

			return false;
		}

		private static System.Numerics.Vector3 ToNumerics(Vector3 v)
		{
			return new System.Numerics.Vector3(v.X, v.Y, v.Z);
		}

		private static Vector3 ToGodot(System.Numerics.Vector3 v)
		{
			return new Vector3(v.X, v.Y, v.Z);
		}

		private static Quaternion ToGodot(System.Numerics.Quaternion q)
		{
			return new Quaternion(q.X, q.Y, q.Z, q.W);
		}

		/// <summary>One leg: thigh, shin and foot bones, their animated poses and the foot's target.</summary>
		private sealed class LegChain
		{
			private int _thigh;
			private int _shin;
			private int _foot;
			private int _toe;
			private int _thighParent;
			private Transform3D _thighPose;
			private Transform3D _shinPose;
			private Transform3D _footPose;
			private Transform3D _thighParentPose;
			private Transform3D _target;
			private Vector3 _toePosition;

			/// <summary>Finds the bones; false unless they form a thigh-shin-foot chain.</summary>
			public bool Resolve(Skeleton3D skeleton, string thigh, string shin, string foot)
			{
				_thigh = skeleton.FindBone(thigh);
				_shin = skeleton.FindBone(shin);
				_foot = skeleton.FindBone(foot);
				if (_thigh < 0 || _shin < 0 || _foot < 0
					|| skeleton.GetBoneParent(_shin) != _thigh
					|| skeleton.GetBoneParent(_foot) != _shin)
				{
					return false;
				}

				_thighParent = skeleton.GetBoneParent(_thigh);
				int[] toes = skeleton.GetBoneChildren(_foot);
				_toe = toes.Length > 0 ? toes[0] : -1;
				return true;
			}

			public void Read(Skeleton3D skeleton, Transform3D footMotion)
			{
				_thighPose = skeleton.GetBoneGlobalPose(_thigh);
				_shinPose = skeleton.GetBoneGlobalPose(_shin);
				_footPose = skeleton.GetBoneGlobalPose(_foot);
				_thighParentPose = _thighParent >= 0 ? skeleton.GetBoneGlobalPose(_thighParent) : Transform3D.Identity;
				_toePosition = _toe >= 0 ? skeleton.GetBoneGlobalPose(_toe).Origin : _footPose.Origin;
				_target = footMotion * _footPose;
			}

			/// <summary>How far the hips must lower so this leg is not stretched beyond its animated length.</summary>
			public float HipDrop(Vector3 shift, Vector3 up)
			{
				float animatedReach = _thighPose.Origin.DistanceTo(_footPose.Origin);
				return LegIK.HipDrop(ToNumerics(_thighPose.Origin + shift), ToNumerics(_target.Origin), ToNumerics(up), animatedReach);
			}

			public void Apply(Skeleton3D skeleton, int hips, Vector3 move)
			{
				// Bones below the hips move with them.
				bool moved = IsDescendant(skeleton, _thighParent, hips);
				Transform3D thighParent = moved
					? new Transform3D(_thighParentPose.Basis, _thighParentPose.Origin + move)
					: _thighParentPose;
				Vector3 hip = _thighPose.Origin + (moved ? move : Vector3.Zero);

				// Knees bend over the toes when the animated leg is straight.
				Vector3 bendHint = _toePosition - _footPose.Origin;
				LegSolution solution = LegIK.SolveLeg(
					ToNumerics(_thighPose.Origin),
					ToNumerics(_shinPose.Origin),
					ToNumerics(_footPose.Origin),
					ToNumerics(hip),
					ToNumerics(_target.Origin),
					ToNumerics(bendHint));

				var thigh = new Transform3D(new Basis(ToGodot(solution.ThighRotation)) * _thighPose.Basis, hip);
				var shin = new Transform3D(new Basis(ToGodot(solution.ShinRotation)) * _shinPose.Basis, ToGodot(solution.Knee));
				var foot = new Transform3D(_target.Basis, ToGodot(solution.Ankle));
				SetGlobalPose(skeleton, _thigh, thigh, thighParent);
				SetGlobalPose(skeleton, _shin, shin, thigh);
				SetGlobalPose(skeleton, _foot, foot, shin);
			}
		}
	}
}
