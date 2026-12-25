using Godot;

namespace HillBomb3d.Rider
{
	/// <summary>
	/// One leg of a skeleton, a chain of a thigh, a shin and a foot bone, that is re-aimed with
	/// <see cref="LegIK"/> so that its foot takes the pose <see cref="Target"/>. All poses are in
	/// skeleton space.
	/// </summary>
	internal sealed class LegChain
	{
		private const float StraightLeg = 0.98f; // reach of an almost straight leg, share of its bones' lengths

		private int _thigh;
		private int _shin;
		private int _foot;
		private int _toe;
		private int _thighParent;
		private Transform3D _thighPose;
		private Transform3D _shinPose;
		private Transform3D _thighParentPose;

		/// <summary>Pose of the foot bone, at the ankle, when the leg was read.</summary>
		public Transform3D Foot { get; private set; }

		/// <summary>Position of the toe bone, at the ball of the foot, when the leg was read.</summary>
		public Vector3 Ball { get; private set; }

		/// <summary>Pose that <see cref="Apply"/> gives the foot bone.</summary>
		public Transform3D Target { get; set; }

		/// <summary>The bones that carry the foot: the foot bone and, if there is one, the toe bone.</summary>
		public int[] FootBones => _toe >= 0 ? new[] { _foot, _toe } : new[] { _foot };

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

		/// <summary>Reads the leg's pose, the one that <see cref="Apply"/> bends.</summary>
		public void Read(Skeleton3D skeleton)
		{
			_thighPose = skeleton.GetBoneGlobalPose(_thigh);
			_shinPose = skeleton.GetBoneGlobalPose(_shin);
			Foot = skeleton.GetBoneGlobalPose(_foot);
			_thighParentPose = _thighParent >= 0 ? skeleton.GetBoneGlobalPose(_thighParent) : Transform3D.Identity;
			Ball = _toe >= 0 ? skeleton.GetBoneGlobalPose(_toe).Origin : Foot.Origin;
			Target = Foot;
		}

		/// <summary>
		/// How far the hips must lower so this leg is not stretched beyond the length it was read with. As
		/// <paramref name="straighten"/> goes from 0 to 1, it may get longer, up to an almost straight leg.
		/// </summary>
		public float HipDrop(Vector3 shift, Vector3 up, float straighten)
		{
			float reach = _thighPose.Origin.DistanceTo(Foot.Origin);
			float straight = StraightLeg * (_thighPose.Origin.DistanceTo(_shinPose.Origin) + _shinPose.Origin.DistanceTo(Foot.Origin));
			reach = Mathf.Lerp(reach, Mathf.Max(reach, straight), straighten);
			return LegIK.HipDrop((_thighPose.Origin + shift).ToNumerics(), Target.Origin.ToNumerics(), up.ToNumerics(), reach);
		}

		/// <summary>Bends the leg so that the foot takes its target, after the hips have moved by <paramref name="move"/>.</summary>
		public void Apply(Skeleton3D skeleton, int hips, Vector3 move)
		{
			// Bones below the hips move with them.
			bool moved = IsDescendant(skeleton, _thighParent, hips);
			Transform3D thighParent = moved
				? new Transform3D(_thighParentPose.Basis, _thighParentPose.Origin + move)
				: _thighParentPose;
			Vector3 hip = _thighPose.Origin + (moved ? move : Vector3.Zero);

			// Knees bend over the toes when the leg is straight.
			Vector3 bendHint = Ball - Foot.Origin;
			LegSolution solution = LegIK.SolveLeg(
				_thighPose.Origin.ToNumerics(),
				_shinPose.Origin.ToNumerics(),
				Foot.Origin.ToNumerics(),
				hip.ToNumerics(),
				Target.Origin.ToNumerics(),
				bendHint.ToNumerics());

			var thigh = new Transform3D(new Basis(solution.ThighRotation.ToGodot()) * _thighPose.Basis, hip);
			var shin = new Transform3D(new Basis(solution.ShinRotation.ToGodot()) * _shinPose.Basis, solution.Knee.ToGodot());
			var foot = new Transform3D(Target.Basis, solution.Ankle.ToGodot());
			SetGlobalPose(skeleton, _thigh, thigh, thighParent);
			SetGlobalPose(skeleton, _shin, shin, thigh);
			SetGlobalPose(skeleton, _foot, foot, shin);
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
	}
}
