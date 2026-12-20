using System.Collections.Generic;
using Godot;

namespace HillBomb3d.Buildings
{
	/// <summary>
	/// Connections to the <c>changed</c> signal of resources. Pass a callable made from an object
	/// and a method name: unlike one made from a delegate, it compares equal after a C# assembly
	/// reload. The reload calls the export setters again; connecting then finds the existing
	/// connection and adds no second one.
	/// </summary>
	internal static class ChangedSignal
	{
		/// <summary>
		/// Moves <paramref name="callable"/> from the changed signal of <paramref name="watched"/> to
		/// that of <paramref name="resource"/>, either of which may be null, and returns
		/// <paramref name="resource"/>.
		/// </summary>
		public static T Rewatch<T>(T watched, T resource, Callable callable)
			where T : Resource
		{
			if ((watched != null) && (watched != resource))
			{
				Disconnect(watched, callable);
			}

			if (resource != null)
			{
				Connect(resource, callable);
			}

			return resource;
		}

		/// <summary>Connects or disconnects <paramref name="callable"/> for each resource; null entries are skipped.</summary>
		public static void WatchAll(IEnumerable<Resource> resources, Callable callable, bool connect)
		{
			foreach (Resource resource in resources)
			{
				if (resource == null)
				{
					continue;
				}

				if (connect)
				{
					Connect(resource, callable);
				}
				else
				{
					Disconnect(resource, callable);
				}
			}
		}

		private static void Connect(Resource resource, Callable callable)
		{
			if (!resource.IsConnected(Resource.SignalName.Changed, callable))
			{
				resource.Connect(Resource.SignalName.Changed, callable);
			}
		}

		private static void Disconnect(Resource resource, Callable callable)
		{
			if (resource.IsConnected(Resource.SignalName.Changed, callable))
			{
				resource.Disconnect(Resource.SignalName.Changed, callable);
			}
		}
	}
}
