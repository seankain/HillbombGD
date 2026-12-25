using System;
using System.Numerics;
using HillBomb3d.Rider;
using Xunit;

namespace HillBomb3d.Board.Physics.Tests
{
	public class PoseMirrorTests
	{
		// Balls of the feet in the riding stance, skeleton space: x toward the nose, y up, z to the
		// rider's back. The two are not mirror images of each other.
		private static readonly Vector3 _leftPlace = new Vector3(0.122f, 0.105f, 0.040f);
		private static readonly Vector3 _rightPlace = new Vector3(-0.136f, 0.096f, 0.081f);
		private static readonly float _middle = 0.5f * (_leftPlace.X + _rightPlace.X);

		[Theory]
		[InlineData("LeftUpLeg", "RightUpLeg")]
		[InlineData("RightForeArm", "LeftForeArm")]
		[InlineData("Hips", "Hips")]
		[InlineData("Spine02", "Spine02")]
		[InlineData("headfront", "headfront")]
		public void PartnerOf_IsTheSameBoneOnTheOtherSide(string bone, string partner)
		{
			Assert.Equal(partner, PoseMirror.PartnerOf(bone));
			Assert.Equal(bone, PoseMirror.PartnerOf(partner));
		}

		[Fact]
		public void Reflect_MirrorsAPointAcrossThePlane()
		{
			var point = new Vector3(0.5f, 1f, -2f);

			AssertClose(new Vector3(-0.1f, 1f, -2f), PoseMirror.Reflect(point, 0.2f));
			AssertClose(point, PoseMirror.Reflect(PoseMirror.Reflect(point, 0.2f), 0.2f));
		}

		[Fact]
		public void Reflect_OfARotationTurnsMirroredVectorsLikeTheRotationTurnsTheOriginals()
		{
			Quaternion rotation = Rotation(new Vector3(1f, 2f, -0.5f), 70f);
			var vector = new Vector3(0.3f, -1f, 0.8f);

			Vector3 turnedThenMirrored = PoseMirror.Reflect(Vector3.Transform(vector, rotation), 0f);
			Vector3 mirroredThenTurned = Vector3.Transform(PoseMirror.Reflect(vector, 0f), PoseMirror.Reflect(rotation));

			AssertClose(turnedThenMirrored, mirroredThenTurned);
		}

		[Fact]
		public void Follow_TurnsABoneAsItsPartnerHasTurnedMirrored()
		{
			// Two bones whose own axes differ although they are alike in the reference pose.
			Quaternion reference = Rotation(new Vector3(0f, 1f, 1f), 40f);
			Quaternion partnerReference = Rotation(new Vector3(1f, 0f, 0.3f), -110f);
			Quaternion turn = Rotation(new Vector3(0.2f, 1f, -0.4f), 65f);

			Quaternion followed = PoseMirror.Follow(reference, turn * partnerReference, partnerReference);

			AssertClose(PoseMirror.Reflect(turn) * reference, followed);
			AssertClose(reference, PoseMirror.Follow(reference, partnerReference, partnerReference));

			// The partner of the mirrored bone gives back where it came from.
			AssertClose(turn * partnerReference, PoseMirror.Follow(partnerReference, followed, reference));
		}

		[Fact]
		public void FootOffset_IsZeroWhileThePartnerStandsInItsPlace()
		{
			AssertClose(Vector3.Zero, PoseMirror.FootOffset(_leftPlace, _rightPlace, _rightPlace, _middle));
		}

		[Fact]
		public void FootOffset_FollowsTheMirroredPathOnceThePartnerHasSteppedOff()
		{
			// The right foot on the ground beside the board, as in a push.
			var onGround = new Vector3(-0.05f, 0.02f, -0.21f);

			Vector3 left = _leftPlace + PoseMirror.FootOffset(_leftPlace, _rightPlace, onGround, _middle);

			AssertClose(PoseMirror.Reflect(onGround, _middle), left);
			Assert.Equal(onGround.Y, left.Y, 5);
			Assert.Equal(onGround.Z, left.Z, 5);
		}

		[Fact]
		public void FootOffset_ChangesWithoutAJumpWhileThePartnerStepsOff()
		{
			var direction = Vector3.Normalize(new Vector3(0.3f, 0.5f, -1f));
			Vector3 last = Vector3.Zero;
			for (float away = 0f; away <= 0.3f; away += 0.002f)
			{
				Vector3 offset = PoseMirror.FootOffset(_leftPlace, _rightPlace, _rightPlace + (away * direction), _middle);
				Assert.True(Vector3.Distance(offset, last) < 0.004f, $"{Vector3.Distance(offset, last)} m at {away} m");
				last = offset;
			}
		}

		[Fact]
		public void TurnOffset_StartsAndEndsAtTheTwoPoses()
		{
			var from = new Vector3(0.02f, -0.1f, 0.2f);
			var to = new Vector3(-0.03f, -0.04f, 0.3f);

			AssertClose(from, PoseMirror.TurnOffset(from, to, 0f));
			AssertClose(to, PoseMirror.TurnOffset(from, to, 1f));
			AssertClose(new Vector3(0f, -0.04f, 0.2f), PoseMirror.TurnOffset(from, to, 0.5f));
		}

		[Fact]
		public void TurnOffset_PutsAFootThatStandsInEitherPoseInItsPlaceHalfway()
		{
			var steppedOff = new Vector3(0.05f, -0.08f, 0.25f);

			AssertClose(Vector3.Zero, PoseMirror.TurnOffset(steppedOff, Vector3.Zero, 0.5f));
			AssertClose(Vector3.Zero, PoseMirror.TurnOffset(Vector3.Zero, steppedOff, 0.5f));
			AssertClose(Vector3.Zero, PoseMirror.TurnOffset(Vector3.Zero, Vector3.Zero, 0.3f));
		}

		private static Quaternion Rotation(Vector3 axis, float degrees)
		{
			return Quaternion.CreateFromAxisAngle(Vector3.Normalize(axis), degrees * MathF.PI / 180f);
		}

		private static void AssertClose(Vector3 expected, Vector3 actual)
		{
			Assert.True(Vector3.Distance(expected, actual) < 1e-5f, $"expected {expected}, got {actual}");
		}

		private static void AssertClose(Quaternion expected, Quaternion actual)
		{
			Assert.True(1f - MathF.Abs(Quaternion.Dot(expected, actual)) < 1e-5f, $"expected {expected}, got {actual}");
		}
	}
}
