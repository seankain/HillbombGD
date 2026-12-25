using Godot;

namespace HillBomb3d.Rider
{
	/// <summary>
	/// Turns the rider around on the board. The rider stands sideways, and the clips look, lean and
	/// push toward the nose; mirrored left to right they do so toward the tail, for a board that rolls
	/// backward. Runs after the animation has posed the skeleton and before <see cref="RiderLegIK"/>.
	/// </summary>
	/// <remarks>
	/// Each bone takes the turn of its partner on the other side of the body, mirrored, from its own
	/// rest orientation, so the bones keep their lengths. The feet are the exception: they stay in
	/// their places on the deck (<see cref="CaptureStance"/>) until the clip moves them, and the legs
	/// are re-aimed at them.
	/// </remarks>
	[GlobalClass]
	public partial class RiderMirror : SkeletonModifier3D
	{
		private const string LeftShinBone = "LeftLeg";
		private const string LeftFootBone = "LeftFoot";
		private const string RightShinBone = "RightLeg";
		private const string RightFootBone = "RightFoot";

		private readonly LegChain _left = new LegChain();
		private readonly LegChain _right = new LegChain();
		private int _hips = -1;
		private int[] _partner;           // per bone; a bone in the middle is its own
		private Quaternion[] _rest;       // per bone, skeleton space
		private Quaternion[] _mirrored;   // per bone, skeleton space, this frame
		private FootPose _leftPlace;      // the feet in the riding stance
		private FootPose _rightPlace;
		private float _middle;            // x halfway between them
		private bool _valid;

		/// <summary>How far the rider has turned around, 0 (as animated) to 1 (mirrored).</summary>
		public float Weight { get; set; }

		/// <summary>
		/// Takes the pose the skeleton has now as the riding stance: it gives the feet's places on the
		/// deck and the middle between them, about which the hips are mirrored. Without it the modifier
		/// does nothing.
		/// </summary>
		public void CaptureStance()
		{
			Skeleton3D skeleton = GetSkeleton();
			_valid = skeleton != null && Resolve(skeleton);
			if (!_valid)
			{
				GD.PushWarning($"{Name}: the skeleton needs the bone {RiderRagdollRig.HipsBone} and two legs; the rider will not turn around.");
				return;
			}

			_left.Read(skeleton);
			_right.Read(skeleton);
			_leftPlace = new FootPose(_left);
			_rightPlace = new FootPose(_right);
			_middle = 0.5f * (_leftPlace.Ball.X + _rightPlace.Ball.X);
		}

		public override void _ProcessModificationWithDelta(double delta)
		{
			Skeleton3D skeleton = GetSkeleton();
			if (!_valid || skeleton == null || Weight <= 0f)
			{
				return;
			}

			float share = Mathf.SmoothStep(0f, 1f, Weight);

			// Read the whole animated pose before changing any bone.
			for (int bone = 0; bone < _partner.Length; bone++)
			{
				Quaternion partner = skeleton.GetBoneGlobalPose(_partner[bone]).Basis.GetRotationQuaternion();
				_mirrored[bone] = PoseMirror.Follow(
					_rest[bone].ToNumerics(), partner.ToNumerics(), _rest[_partner[bone]].ToNumerics()).ToGodot();
			}

			_left.Read(skeleton);
			_right.Read(skeleton);
			var left = new FootPose(_left);
			var right = new FootPose(_right);

			// Every joint turns the short way from its animated to its mirrored rotation.
			for (int bone = 0; bone < _partner.Length; bone++)
			{
				int parent = skeleton.GetBoneParent(bone);
				Quaternion local = parent >= 0 ? _mirrored[parent].Inverse() * _mirrored[bone] : _mirrored[bone];
				skeleton.SetBonePoseRotation(bone, skeleton.GetBonePoseRotation(bone).Slerp(local, share));
			}

			Vector3 hips = skeleton.GetBonePosePosition(_hips);
			skeleton.SetBonePosePosition(_hips, hips.Lerp(PoseMirror.Reflect(hips.ToNumerics(), _middle).ToGodot(), share));

			_left.Read(skeleton);
			_right.Read(skeleton);
			_left.Target = TurnFoot(_leftPlace, left, _rightPlace, right, share);
			_right.Target = TurnFoot(_rightPlace, right, _leftPlace, left, share);
			_left.Apply(skeleton, _hips, Vector3.Zero);
			_right.Apply(skeleton, _hips, Vector3.Zero);
		}

		/// <summary>
		/// Pose of a foot bone whose foot stands at <paramref name="place"/> in the riding stance and is
		/// animated at <paramref name="foot"/>, as the rider turns around by <paramref name="share"/>.
		/// </summary>
		private Transform3D TurnFoot(in FootPose place, in FootPose foot, in FootPose partnerPlace, in FootPose partner, float share)
		{
			System.Numerics.Vector3 offset = PoseMirror.TurnOffset(
				(foot.Ball - place.Ball).ToNumerics(),
				PoseMirror.FootOffset(place.Ball.ToNumerics(), partnerPlace.Ball.ToNumerics(), partner.Ball.ToNumerics(), _middle),
				share);
			Quaternion mirrored = PoseMirror.Follow(
				place.Rotation.ToNumerics(), partner.Rotation.ToNumerics(), partnerPlace.Rotation.ToNumerics()).ToGodot();
			Quaternion rotation = foot.Rotation.Slerp(mirrored, share);
			return new Transform3D(new Basis(rotation), place.Ball + offset.ToGodot() - (rotation * foot.BallInFoot));
		}

		private bool Resolve(Skeleton3D skeleton)
		{
			int count = skeleton.GetBoneCount();
			_partner = new int[count];
			_rest = new Quaternion[count];
			_mirrored = new Quaternion[count];
			for (int bone = 0; bone < count; bone++)
			{
				int partner = skeleton.FindBone(PoseMirror.PartnerOf(skeleton.GetBoneName(bone)));
				_partner[bone] = partner >= 0 ? partner : bone;
				_rest[bone] = skeleton.GetBoneGlobalRest(bone).Basis.GetRotationQuaternion();
			}

			_hips = skeleton.FindBone(RiderRagdollRig.HipsBone);
			bool left = _left.Resolve(skeleton, RiderRagdollRig.LeftThighBone, LeftShinBone, LeftFootBone);
			bool right = _right.Resolve(skeleton, RiderRagdollRig.RightThighBone, RightShinBone, RightFootBone);
			return _hips >= 0 && skeleton.GetBoneParent(_hips) < 0 && left && right;
		}

		/// <summary>A foot in skeleton space: its orientation and the ball that it stands and pivots on.</summary>
		private readonly struct FootPose
		{
			public FootPose(LegChain leg)
			{
				Rotation = leg.Foot.Basis.GetRotationQuaternion();
				Ball = leg.Ball;
				BallInFoot = Rotation.Inverse() * (leg.Ball - leg.Foot.Origin);
			}

			public Quaternion Rotation { get; }

			public Vector3 Ball { get; }

			/// <summary>From the ankle to the ball, in the foot's own axes.</summary>
			public Vector3 BallInFoot { get; }
		}
	}
}
