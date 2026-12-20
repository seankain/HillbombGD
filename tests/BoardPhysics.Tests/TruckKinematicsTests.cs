using System;
using Xunit;

namespace HillBomb3d.Board.Physics.Tests
{
	public class TruckKinematicsTests
	{
		[Theory]
		[InlineData(30f, 5f)]
		[InlineData(45f, 10f)]
		[InlineData(50f, 2f)]
		[InlineData(50f, 15f)]
		[InlineData(60f, 12f)]
		public void SteerAngle_SatisfiesTanDeltaEqualsTanLambdaSinPhi(float pivotDeg, float tiltDeg)
		{
			float pivot = Simulation.Deg(pivotDeg);
			float tilt = Simulation.Deg(tiltDeg);

			float steer = TruckKinematics.SteerAngle(tilt, pivot);

			Assert.Equal(MathF.Tan(pivot) * MathF.Sin(tilt), MathF.Tan(steer), 5);
		}

		[Fact]
		public void SteerAngle_IsZeroWithoutTilt_AndOddInTilt()
		{
			float pivot = Simulation.Deg(50f);

			Assert.Equal(0f, TruckKinematics.SteerAngle(0f, pivot));
			Assert.Equal(-TruckKinematics.SteerAngle(0.1f, pivot), TruckKinematics.SteerAngle(-0.1f, pivot), 6);
		}

		[Fact]
		public void SteeperPivot_SteersMoreForTheSameTilt()
		{
			float tilt = Simulation.Deg(8f);

			Assert.True(TruckKinematics.SteerAngle(tilt, Simulation.Deg(50f)) > TruckKinematics.SteerAngle(tilt, Simulation.Deg(40f)));
		}

		[Fact]
		public void Curvature_IsSumOfAxleSteerTangentsOverWheelbase()
		{
			float front = Simulation.Deg(50f);
			float rear = Simulation.Deg(42f);
			float tilt = Simulation.Deg(9f);
			const float wheelbase = 0.4f;

			float expected = (MathF.Tan(TruckKinematics.SteerAngle(tilt, front)) + MathF.Tan(TruckKinematics.SteerAngle(tilt, rear))) / wheelbase;
			float curvature = TruckKinematics.Curvature(tilt, MathF.Tan(front) + MathF.Tan(rear), wheelbase);

			Assert.Equal(expected, curvature, 4);
		}

		[Fact]
		public void DeckTiltForCurvature_InvertsCurvature()
		{
			float tangentSum = 2f * MathF.Tan(Simulation.Deg(50f));
			float tilt = Simulation.Deg(7f);

			float curvature = TruckKinematics.Curvature(tilt, tangentSum, 0.4f);

			Assert.Equal(tilt, TruckKinematics.DeckTiltForCurvature(curvature, tangentSum, 0.4f), 5);
			Assert.Equal(MathF.PI * 0.5f, TruckKinematics.DeckTiltForCurvature(1000f, tangentSum, 0.4f), 5);
		}
	}
}
