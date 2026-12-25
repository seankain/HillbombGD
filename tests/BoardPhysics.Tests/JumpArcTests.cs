using System;
using Xunit;

namespace HillBomb3d.Board.Physics.Tests
{
	public class JumpArcTests
	{
		private const float RiseGravity = 9.8f;
		private const float FallGravity = 24.5f;

		[Theory]
		[InlineData(5f, 0.3f)]
		[InlineData(5f, 0.9f)]
		[InlineData(5f, 1.5f)]
		[InlineData(0f, 0.6f)]
		[InlineData(-6f, 0.6f)]
		public void Rise_IsTheHeightAFlightInSmallStepsReaches(float verticalSpeed, float time)
		{
			const int steps = 100000;
			double dt = (double)time / steps;
			double speed = verticalSpeed;
			double height = 0.0;
			for (int i = 0; i < steps; i++)
			{
				double before = speed;
				speed -= (speed > 0.0 ? RiseGravity : FallGravity) * dt;
				height += 0.5 * (before + speed) * dt;
			}

			Assert.Equal(height, JumpArc.Rise(verticalSpeed, RiseGravity, FallGravity, time), 0.001);
		}

		[Fact]
		public void Rise_IsHighestWhenTheSpeedIsGone()
		{
			const float speed = 5f;
			float apexTime = speed / RiseGravity;

			float apex = JumpArc.Rise(speed, RiseGravity, FallGravity, apexTime);

			Assert.Equal(speed * speed / (2f * RiseGravity), apex, 4);
			Assert.True(JumpArc.Rise(speed, RiseGravity, FallGravity, apexTime - 0.05f) < apex);
			Assert.True(JumpArc.Rise(speed, RiseGravity, FallGravity, apexTime + 0.05f) < apex);
		}
	}
}
