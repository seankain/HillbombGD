using System;
using Xunit;

namespace HillBomb3d.Menu.Tests
{
	public class WheelSpinTests
	{
		private const float PushSpeed = 4f;
		private const float MaxSpeed = 30f;
		private const float Friction = 1.5f;
		private const float Frame = 1f / 60f;

		private static void AssertNear(float expected, float actual, float tolerance)
		{
			Assert.True(MathF.Abs(expected - actual) <= tolerance, $"expected {expected}, got {actual}");
		}

		private static WheelSpin Pushed(int pushes)
		{
			var spin = new WheelSpin(PushSpeed, MaxSpeed, Friction);
			for (int i = 0; i < pushes; i++)
			{
				spin.Push();
			}

			return spin;
		}

		[Fact]
		public void StandsStillUntilPushed()
		{
			WheelSpin spin = Pushed(0);
			Assert.Equal(0f, spin.Advance(1f));
			Assert.Equal(0f, spin.Speed);
		}

		[Fact]
		public void Push_AddsTheSameSpeedEveryTime()
		{
			WheelSpin spin = Pushed(0);
			for (int pushes = 1; pushes <= 7; pushes++)
			{
				spin.Push();
				AssertNear(pushes * PushSpeed, spin.Speed, 1e-5f);
			}
		}

		[Fact]
		public void Push_AddsToTheSpeedThatIsLeft()
		{
			WheelSpin spin = Pushed(2);
			spin.Advance(1f);
			spin.Push();
			AssertNear((3 * PushSpeed) - Friction, spin.Speed, 1e-5f);
		}

		[Fact]
		public void Push_EndsAtTheMaximum()
		{
			WheelSpin spin = Pushed(8);
			Assert.Equal(MaxSpeed, spin.Speed);
			spin.Push();
			Assert.Equal(MaxSpeed, spin.Speed);
		}

		[Fact]
		public void Advance_SlowsTheWheelDownToAStop()
		{
			WheelSpin spin = Pushed(8);
			float seconds = 0f;
			while (spin.Speed > 0f && seconds < 60f)
			{
				float before = spin.Speed;
				float angle = spin.Advance(Frame);
				seconds += Frame;
				Assert.True(spin.Speed < before, $"{spin.Speed} after {before} rad/s");
				Assert.True(angle > 0f, $"turned by {angle} rad at {before} rad/s");
			}

			AssertNear(MaxSpeed / Friction, seconds, 2f * Frame);
			Assert.Equal(0f, spin.Speed);
			Assert.Equal(0f, spin.Advance(Frame));
		}

		// The angle from a speed w to the stop at the constant rate f is w² / 2f.
		[Theory]
		[InlineData(1f / 144f)]
		[InlineData(1f / 60f)]
		[InlineData(1f / 7f)]
		[InlineData(100f)]
		public void Advance_TurnsTheWheelEquallyFarAtEveryFrameRate(float frame)
		{
			WheelSpin spin = Pushed(3);
			float angle = 0f;
			while (spin.Speed > 0f)
			{
				angle += spin.Advance(frame);
			}

			AssertNear(9f * PushSpeed * PushSpeed / (2f * Friction), angle, 1e-2f);
		}
	}
}
