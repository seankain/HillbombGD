using System;
using Xunit;

namespace HillBomb3d.Replay.Tests
{
	public class ScreenFadeTests
	{
		private static void AssertNear(float expected, float actual, float tolerance = 1e-6f)
		{
			Assert.True(MathF.Abs(expected - actual) <= tolerance, $"expected {expected}, got {actual}");
		}

		[Fact]
		public void StartsClear()
		{
			var fade = new ScreenFade();
			Assert.Equal(0f, fade.Opacity);
			Assert.False(fade.Fading);
		}

		[Fact]
		public void FadeOut_ReachesBlackAfterItsSeconds()
		{
			var fade = new ScreenFade();
			fade.FadeOut(0.5);
			Assert.True(fade.Fading);
			fade.Advance(0.25);
			AssertNear(0.5f, fade.Opacity);
			Assert.True(fade.Fading);
			fade.Advance(0.25);
			Assert.Equal(1f, fade.Opacity);
			Assert.False(fade.Fading);
		}

		[Fact]
		public void FadeIn_ClearsAfterItsSeconds()
		{
			var fade = new ScreenFade();
			fade.FadeOut(0.0);
			fade.FadeIn(0.6);
			fade.Advance(0.3);
			AssertNear(0.5f, fade.Opacity);
			fade.Advance(0.3);
			Assert.Equal(0f, fade.Opacity);
			Assert.False(fade.Fading);
		}

		[Fact]
		public void ZeroSeconds_IsACut()
		{
			var fade = new ScreenFade();
			fade.FadeOut(0.0);
			Assert.Equal(1f, fade.Opacity);
			Assert.False(fade.Fading);
			fade.FadeIn(-1.0);
			Assert.Equal(0f, fade.Opacity);
			Assert.False(fade.Fading);
		}

		[Fact]
		public void Advance_StopsAtTheEnd()
		{
			var fade = new ScreenFade();
			fade.FadeOut(0.5);
			fade.Advance(10.0);
			Assert.Equal(1f, fade.Opacity);
			fade.Advance(1.0);
			Assert.Equal(1f, fade.Opacity);
		}

		[Fact]
		public void FadeIn_FromPartWayTakesTheTimeLeftAtItsRate()
		{
			var fade = new ScreenFade();
			fade.FadeOut(1.0);
			fade.Advance(0.4);
			AssertNear(0.4f, fade.Opacity);
			fade.FadeIn(1.0);
			fade.Advance(0.2);
			AssertNear(0.2f, fade.Opacity);
			fade.Advance(0.25);
			Assert.Equal(0f, fade.Opacity);
		}

		[Fact]
		public void Clear_ShowsTheSceneAtOnce()
		{
			var fade = new ScreenFade();
			fade.FadeOut(1.0);
			fade.Advance(0.5);
			fade.Clear();
			Assert.Equal(0f, fade.Opacity);
			Assert.False(fade.Fading);
			fade.Advance(0.5);
			Assert.Equal(0f, fade.Opacity);
		}

		[Fact]
		public void Advance_IgnoresNegativeTime()
		{
			var fade = new ScreenFade();
			fade.FadeOut(1.0);
			fade.Advance(-0.5);
			Assert.Equal(0f, fade.Opacity);
		}
	}
}
