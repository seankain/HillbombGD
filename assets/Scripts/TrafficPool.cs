using Godot;
using System;
using System.Collections.Generic;

public partial class TrafficPool : Node3D
{
	[Export]
	public PackedScene NpcCarScene;

	[Export]
	public int PoolSize = 20;

	private Stack<NpcCar> _available;
	private HashSet<NpcCar> _active;
	private TrafficSimulator _simulator;

	/// <summary>Knows the cars on the street; null until <see cref="SetSimulator"/>.</summary>
	public TrafficSimulator Simulator => _simulator;

	public override void _Ready()
	{
		_available = new Stack<NpcCar>(PoolSize);
		_active = new HashSet<NpcCar>();

		for (int i = 0; i < PoolSize; i++)
		{
			var carNode = NpcCarScene.Instantiate<NpcCar>();
			AddChild(carNode);
			carNode.AddToGroup("MovableObstacles");
			carNode.CarReachedSink += HandleCarReachedSink;
			carNode.Disable();
			_available.Push(carNode);
		}
	}

	public void SetSimulator(TrafficSimulator simulator)
	{
		_simulator = simulator;
	}

	/// <summary>Takes a car out of the pool, still disabled; <see cref="NpcCar.TryActivate"/> places and enables it.</summary>
	public NpcCar Checkout()
	{
		if (_available.Count == 0)
		{
			return null;
		}

		var car = _available.Pop();
		_active.Add(car);
		if (_simulator != null)
			car.SetSimulator(_simulator);
		return car;
	}

	public void Return(NpcCar car)
	{
		if (!_active.Contains(car))
		{
			return;
		}

		car.Reset();
		car.Disable();
		_active.Remove(car);
		_available.Push(car);
	}

	public void ReturnAll()
	{
		var carsToReturn = new List<NpcCar>(_active);
		foreach (var car in carsToReturn)
		{
			Return(car);
		}
	}

	/// <summary>
	/// Returns the cars on a chunk that has moved. The other cars plan their routes anew, as these may
	/// lead over that chunk.
	/// </summary>
	public void ReturnCarsOn(HillChunk chunk)
	{
		foreach (NpcCar car in new List<NpcCar>(_active))
		{
			if (car.IsOn(chunk))
			{
				Return(car);
			}
			else
			{
				car.ForgetRoute();
			}
		}
	}

	private void HandleCarReachedSink(NpcCar car)
	{
		Return(car);
	}
}
