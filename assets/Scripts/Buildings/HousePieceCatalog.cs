using System;
using Godot;
using Godot.Collections;

namespace HillBomb3d.Buildings
{
	/// <summary>
	/// The pieces houses are built from: one <see cref="HousePieceDef"/> per generator piece, and
	/// the paint material shared by the palette-textured parts.
	/// </summary>
	[Tool]
	[GlobalClass]
	public partial class HousePieceCatalog : Resource
	{
		/// <summary>The catalog used when a node names none.</summary>
		public const string DefaultPath = "res://assets/models/Environment/Buildings/house_piece_catalog.tres";

		private Material _paintMaterial;
		private Array<HousePieceDef> _pieces = [];
		private HousePartSet _partSet;

		/// <summary>Material of the parts whose shading is <see cref="HousePartShading.Paint"/>.</summary>
		[Export]
		public Material PaintMaterial
		{
			get => _paintMaterial;
			set
			{
				_paintMaterial = value;
				OnContentChanged();
			}
		}

		[Export]
		public Array<HousePieceDef> Pieces
		{
			get => _pieces;
			set
			{
				Watch(_pieces, false);
				_pieces = value ?? [];
				Watch(_pieces, true);
				OnContentChanged();
			}
		}

		/// <summary>
		/// Meshes, transforms and materials of all parts. Compiled on first use and again after
		/// the catalog or one of its entries emits <c>changed</c>. Call from the main thread.
		/// </summary>
		/// <exception cref="InvalidOperationException">The catalog is incomplete or invalid.</exception>
		public HousePartSet GetPartSet() => _partSet ??= HousePartSet.Compile(this);

		/// <summary>
		/// <paramref name="catalog"/>, or the catalog at <see cref="DefaultPath"/> when it is null;
		/// null when neither exists.
		/// </summary>
		public static HousePieceCatalog OrDefault(HousePieceCatalog catalog)
		{
			if ((catalog == null) && ResourceLoader.Exists(DefaultPath))
			{
				catalog = ResourceLoader.Load<HousePieceCatalog>(DefaultPath);
			}

			return catalog;
		}

		private void OnContentChanged()
		{
			_partSet = null;
			EmitChanged();
		}

		// Watches the entries' changed signals. Connects a callable made from an object and a
		// method name, for the reason given in HousePieceDef.Watch.
		private void Watch(Array<HousePieceDef> pieces, bool connect)
		{
			Callable onContentChanged = new(this, MethodName.OnContentChanged);
			foreach (HousePieceDef piece in pieces)
			{
				if (piece == null)
				{
					continue;
				}

				bool connected = piece.IsConnected(SignalName.Changed, onContentChanged);
				if (connect && !connected)
				{
					piece.Connect(SignalName.Changed, onContentChanged);
				}
				else if (!connect && connected)
				{
					piece.Disconnect(SignalName.Changed, onContentChanged);
				}
			}
		}
	}
}
