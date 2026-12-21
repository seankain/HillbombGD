using System;
using System.Numerics;
using Xunit;

namespace HillBomb3d.Replay.Tests
{
	public class PoseFloatsTests
	{
		[Fact]
		public void WriteThenRead_ReturnsThePose()
		{
			var pose = new float[PoseFloats.Size];
			var position = new Vector3(1f, -2f, 3.5f);
			Quaternion rotation = Quaternion.CreateFromAxisAngle(Vector3.Normalize(new Vector3(1f, 2f, 3f)), 0.7f);

			PoseFloats.Write(pose, position, rotation);

			Assert.Equal(position, PoseFloats.Position(pose));
			AssertSameRotation(rotation, PoseFloats.Rotation(pose));
		}

		[Fact]
		public void Rotation_IsNormalizedAndIdentityForZero()
		{
			var scaled = new float[] { 0f, 0f, 0f, 0f, 0f, 0f, 2f };
			var zero = new float[PoseFloats.Size];

			Assert.Equal(Quaternion.Identity, PoseFloats.Rotation(scaled));
			Assert.Equal(Quaternion.Identity, PoseFloats.Rotation(zero));
		}

		[Fact]
		public void Interpolate_MovesPositionLinearlyAndRotationAlongTheArc()
		{
			float[] a = Pose(new Vector3(0f, 0f, 0f), Quaternion.Identity);
			float[] b = Pose(new Vector3(2f, 4f, -2f), Quaternion.CreateFromAxisAngle(Vector3.UnitY, 1.2f));

			PoseFloats.Interpolate(a, b, 0.25f, 10f, out Vector3 position, out Quaternion rotation);

			AssertClose(new Vector3(0.5f, 1f, -0.5f), position);
			AssertSameRotation(Quaternion.CreateFromAxisAngle(Vector3.UnitY, 0.3f), rotation);
		}

		[Fact]
		public void Interpolate_TakesTheShorterArc()
		{
			// The same orientation stored with opposite signs must not swing the long way round.
			Quaternion turn = Quaternion.CreateFromAxisAngle(Vector3.UnitX, 0.4f);
			float[] a = Pose(Vector3.Zero, Quaternion.Identity);
			float[] b = Pose(Vector3.Zero, Quaternion.Negate(turn));

			PoseFloats.Interpolate(a, b, 0.5f, 10f, out _, out Quaternion rotation);

			AssertSameRotation(Quaternion.CreateFromAxisAngle(Vector3.UnitX, 0.2f), rotation);
		}

		[Theory]
		[InlineData(0.2f, false)]
		[InlineData(0.49f, false)]
		[InlineData(0.5f, true)]
		[InlineData(0.9f, true)]
		public void Interpolate_JumpsAcrossATeleport(float alpha, bool late)
		{
			Quaternion turned = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, 1f);
			float[] a = Pose(new Vector3(0f, 0f, 0f), Quaternion.Identity);
			float[] b = Pose(new Vector3(30f, 0f, 0f), turned);

			PoseFloats.Interpolate(a, b, alpha, 5f, out Vector3 position, out Quaternion rotation);

			AssertClose(late ? new Vector3(30f, 0f, 0f) : Vector3.Zero, position);
			AssertSameRotation(late ? turned : Quaternion.Identity, rotation);
		}

		[Fact]
		public void Translate_MovesOnlyThePosition()
		{
			Quaternion rotation = Quaternion.CreateFromAxisAngle(Vector3.UnitY, 0.5f);
			float[] pose = Pose(new Vector3(1f, 2f, 3f), rotation);

			PoseFloats.Translate(pose, new Vector3(-1f, 0.5f, 10f));

			AssertClose(new Vector3(0f, 2.5f, 13f), PoseFloats.Position(pose));
			AssertSameRotation(rotation, PoseFloats.Rotation(pose));
		}

		[Fact]
		public void Lerp_ClampsTheFraction()
		{
			Assert.Equal(2f, PoseFloats.Lerp(1f, 3f, 0.5f));
			Assert.Equal(1f, PoseFloats.Lerp(1f, 3f, -1f));
			Assert.Equal(3f, PoseFloats.Lerp(1f, 3f, 2f));
		}

		private static float[] Pose(Vector3 position, Quaternion rotation)
		{
			var pose = new float[PoseFloats.Size];
			PoseFloats.Write(pose, position, rotation);
			return pose;
		}

		private static void AssertClose(Vector3 expected, Vector3 actual)
		{
			Assert.True(Vector3.Distance(expected, actual) < 1e-5f, $"expected {expected}, got {actual}");
		}

		private static void AssertSameRotation(Quaternion expected, Quaternion actual)
		{
			float dot = Math.Abs(Quaternion.Dot(Quaternion.Normalize(expected), Quaternion.Normalize(actual)));
			Assert.True(dot > 1f - 1e-5f, $"expected {expected}, got {actual}");
		}
	}
}
