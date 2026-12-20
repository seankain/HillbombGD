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

		// Forwards the parts' changed signals.
		private void Watch(Array<HousePartDef> parts, bool connect)
		{
			ChangedSignal.WatchAll(parts, new Callable(this, MethodName.EmitChanged), connect);
		}
	}
}
