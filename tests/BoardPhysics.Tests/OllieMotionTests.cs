using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;

namespace HillBomb3d.Board.Physics.Tests
{
	public class OllieMotionTests
	{
		private const float Dt = 1f / 60f;
		private const float NoGround = MathF.PI; // pitch limit away from the ground
		private const float PeakPitch = 0.7f;

		// The phases of the rider's Ollie clip.
		private static readonly OllieClip _clip = new OllieClip(0.10f, 0.38f, 0.50f, 0.75f);

		[Theory]
		[InlineData(false, 1f)]
		[InlineData(true, -1f)]
		public void Pop_LiftsTheLeadingEndAtOnce(bool backward, float sign)
		{
			var ollie = new OllieMotion();
			ollie.Pop(_clip, PeakPitch, backward);
			Assert.True(ollie.Airborne);
			Assert.Equal(backward, ollie.NosePopped);
			Assert.Equal(0f, ollie.Pitch);

			for (int i = 0; i < 3; i++)
			{
				ollie.StepAirborne(0.9f - (i * Dt), NoGround, Dt);
			}

			Assert.InRange(sign * ollie.Pitch, 0.95f * PeakPitch, PeakPitch);
		}

		[Fact]
		public void Pitch_GoesBackToLevelUntilTheLegsAreFolded()
		{
			List<State> flight = Fly(0.9f);

			State peak = flight.MaxBy(state => state.Pitch);
			Assert.InRange(peak.Time, 0f, 0.07f);
			State[] after = flight.Where(state => state.Time > peak.Time).ToArray();
			Assert.All(after.Zip(after.Skip(1)), pair => Assert.True(pair.Second.Pitch <= pair.First.Pitch));
			Assert.All(flight.Where(state => state.ClipTime >= _clip.Tucked), state => Assert.Equal(0f, state.Pitch, 5));
		}

		[Theory]
		[InlineData(0.35f)] // off a steep rail at a high speed
		[InlineData(0.5f)]
		[InlineData(0.65f)] // onto a box
		[InlineData(0.75f)]
		[InlineData(0.9f)]  // on the flat
		[InlineData(1.2f)]
		[InlineData(1.57f)] // down a steep street at a high speed
		public void Clip_EndsAtTheTouchdown_AndNeverStandsStillBefore(float flightTime)
		{
			List<State> flight = Fly(flightTime);

			Assert.Equal(_clip.Length, flight[^1].ClipTime, 0.001f);
			Assert.True(flight[^3].ClipTime < _clip.Length);
			foreach ((State before, State after) in flight.Zip(flight.Skip(1)).SkipLast(2))
			{
				Assert.InRange((after.ClipTime - before.ClipTime) / Dt, 0.1f, 3.001f);
			}
		}

		[Theory]
		[InlineData(0.75f)]
		[InlineData(0.9f)]
		[InlineData(1.57f)]
		public void Clip_RunsAtItsOwnPaceUntilTheLegsAreFolded_AndInTheReach(float flightTime)
		{
			List<State> flight = Fly(flightTime);

			Assert.All(flight.Where(state => state.Time <= _clip.Tucked), state => Assert.Equal(state.Time, state.ClipTime, 0.001f));
			Assert.All(flight.Where(state => state.Time >= flightTime - _clip.ReachTime && state.Time < flightTime),
				state => Assert.Equal(_clip.Length - (flightTime - state.Time), state.ClipTime, Dt));
		}

		[Fact]
		public void ShortFlight_HurriesAllThatFollowsThePop()
		{
			List<State> flight = Fly(0.4f);

			Assert.All(flight.Where(state => state.Time <= _clip.Popped), state => Assert.Equal(state.Time, state.ClipTime, 0.001f));
			State[] hurried = flight.Where(state => state.Time > _clip.Popped + (2f * Dt)).SkipLast(1).ToArray();
			float[] rates = hurried.Zip(hurried.Skip(1), (before, after) => (after.ClipTime - before.ClipTime) / Dt).ToArray();
			Assert.All(rates, rate => Assert.Equal(rates[0], rate, 0.05f));
			Assert.InRange(rates[0], 2f, 2.3f);
		}

		[Fact]
		public void GroundThatComesEarly_IsMetWithTheLegsOut()
		{
			// The ground looks far away until half a second into the flight, then a box is under the board.
			List<State> flight = Fly(time => time < 0.5f ? 1.5f : 0.7f - time, 0.7f);

			Assert.Equal(_clip.Length, flight[^1].ClipTime, 0.001f);
		}

		[Fact]
		public void GroundThatGoesAway_SlowsTheReach()
		{
			// The board misses the edge it would have landed on.
			List<State> flight = Fly(time => time < 0.8f ? 0.9f - time : 1.4f - time, 1.4f);

			State[] after = flight.Where(state => state.Time > 0.8f + Dt).ToArray();
			Assert.All(after.Zip(after.Skip(1)).SkipLast(1),
				pair => Assert.InRange((pair.Second.ClipTime - pair.First.ClipTime) / Dt, 0.1f, 0.3f));
			Assert.Equal(_clip.Length, flight[^1].ClipTime, 0.001f);
		}

		[Fact]
		public void Pitch_StaysWithinTheGroundsLimit()
		{
			var ollie = new OllieMotion();
			ollie.Pop(_clip, PeakPitch, backward: true);
			ollie.StepAirborne(0.9f, 0.1f, Dt);
			ollie.StepAirborne(0.9f, 0.2f, Dt);
			Assert.Equal(-0.2f, ollie.Pitch, 5);
			ollie.StepAirborne(0.9f, -0.1f, Dt);
			Assert.Equal(0f, ollie.Pitch);
		}

		[Theory]
		[InlineData(0f)]
		[InlineData(0.02f)]
		[InlineData(0.083f)]
		[InlineData(0.2f)]
		public void MaxPitch_PutsTheLowestPointOfTheBoardOnTheGround(float clearance)
		{
			const float axle = 0.216f;
			float pitch = OllieMotion.MaxPitch(clearance, axle);

			// Heights above the ground of the bottom of the trailing wheels and of the end of the deck.
			float middle = clearance + 0.0615f;
			float wheels = middle - (axle * MathF.Sin(pitch)) - (0.0615f * MathF.Cos(pitch));
			float tip = middle - (0.405f * MathF.Sin(pitch)) + (0.0365f * MathF.Cos(pitch));
			Assert.Equal(0f, MathF.Min(wheels, tip), 4);
		}

		[Fact]
		public void Land_EndsTheOllie_AndTheBoardDropsLevel()
		{
			var ollie = new OllieMotion();
			ollie.Pop(_clip, PeakPitch, backward: false);
			ollie.StepAirborne(0.9f, NoGround, Dt);
			ollie.StepAirborne(0.9f, NoGround, Dt);
			ollie.StepAirborne(0.9f, NoGround, Dt);
			ollie.Land();
			float clipTime = ollie.ClipTime;
			float pitch = ollie.Pitch;

			ollie.StepAirborne(0.9f, NoGround, Dt);
			Assert.False(ollie.Airborne);
			Assert.Equal(clipTime, ollie.ClipTime);
			Assert.Equal(pitch, ollie.Pitch);

			ollie.Settle(Dt);
			Assert.InRange(ollie.Pitch, 0.5f * pitch, 0.9f * pitch);
			for (int i = 0; i < 6; i++)
			{
				ollie.Settle(Dt);
				Assert.True(ollie.Pitch >= 0f);
			}

			Assert.Equal(0f, ollie.Pitch);
		}

		[Fact]
		public void Reset_LeavesALevelBoardOnTheGround()
		{
			var ollie = new OllieMotion();
			ollie.Pop(_clip, PeakPitch, backward: true);
			ollie.StepAirborne(0.9f, NoGround, Dt);
			ollie.Reset();

			Assert.False(ollie.Airborne);
			Assert.False(ollie.NosePopped);
			Assert.Equal(0f, ollie.ClipTime);
			Assert.Equal(0f, ollie.Pitch);
		}

		private static List<State> Fly(float flightTime)
		{
			return Fly(time => flightTime - time, flightTime);
		}

		/// <summary>States of an ollie after each step of a flight, given the time to the ground at each time.</summary>
		private static List<State> Fly(Func<float, float> timeToGround, float flightTime)
		{
			var ollie = new OllieMotion();
			ollie.Pop(_clip, PeakPitch, backward: false);
			var states = new List<State>();
			int steps = (int)MathF.Ceiling(flightTime / Dt);
			for (int i = 0; i < steps; i++)
			{
				ollie.StepAirborne(timeToGround(i * Dt), NoGround, Dt);
				states.Add(new State((i + 1) * Dt, ollie.ClipTime, ollie.Pitch));
			}

			return states;
		}

		private readonly record struct State(float Time, float ClipTime, float Pitch);
	}
}
