using Godot;
using Godot.Collections;
using HillBomb3d.Buildings.Generation;

namespace HillBomb3d.Buildings
{
	/// <summary>
	/// Catalog entry of one generator piece: its source scene, the adapter from scene space to
	/// piece space and the mesh nodes it is drawn with. A placement is applied as
	/// T(pos) · R_y(yaw) · S(scale) · <see cref="Adapter"/> · node transform.
	/// </summary>
	[Tool]
	[GlobalClass]
	public partial class HousePieceDef : Resource
	{
		private PieceId _piece;
		private PackedScene _source;
		private Transform3D _adapter = Transform3D.Identity;
		private Array<HousePartDef> _parts = [];

		[Export]
		public PieceId Piece
		{
			get => _piece;
			set
			{
				_piece = value;
				EmitChanged();
			}
		}

		[Export]
		public PackedScene Source
		{
			get => _source;
			set
			{
				_source = value;
				EmitChanged();
			}
		}

		/// <summary>Transform from the source scene's space to piece space.</summary>
		[Export]
		public Transform3D Adapter
		{
			get => _adapter;
			set
			{
				_adapter = value;
				EmitChanged();
			}
		}

		[Export]
		public Array<HousePartDef> Parts
		{
			get => _parts;
			set
			{
				Watch(_parts, false);
				_parts = value ?? [];
				Watch(_parts, true);
				EmitChanged();
			}
		}

		// Forwards the parts' changed signals. A callable made from an object and a method name
		// keeps comparing equal after a C# assembly reload, unlike one made from a delegate. The
		// reload calls the Parts setter again; IsConnected then finds the existing connection,
		// and no second one is added.
		private void Watch(Array<HousePartDef> parts, bool connect)
		{
			Callable emitChanged = new(this, MethodName.EmitChanged);
			foreach (HousePartDef part in parts)
			{
				if (part == null)
				{
					continue;
				}

				bool connected = part.IsConnected(SignalName.Changed, emitChanged);
				if (connect && !connected)
				{
					part.Connect(SignalName.Changed, emitChanged);
				}
				else if (!connect && connected)
				{
					part.Disconnect(SignalName.Changed, emitChanged);
				}
			}
		}
	}
}
