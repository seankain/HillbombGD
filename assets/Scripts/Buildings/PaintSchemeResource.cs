using System;
using Godot;
using HillBomb3d.Buildings.Generation;

namespace HillBomb3d.Buildings
{
	/// <summary>
	/// One paint scheme of a <see cref="HouseStyleResource"/>: the palette cells that replace the
	/// wall and trim colours of the pieces, as <see cref="PaintScheme"/> holds them.
	/// </summary>
	[Tool]
	[GlobalClass]
	public partial class PaintSchemeResource : Resource
	{
		private string _name = string.Empty;
		private Vector2I _body = new(3, 4);
		private Vector2I _trim = Vector2I.Zero;
		private double _weight = 1.0;

		[Export]
		public string Name
		{
			get => _name;
			set
			{
				_name = value ?? string.Empty;
				EmitChanged();
			}
		}

		/// <summary>Palette cell (column, row) that replaces cell (3,4), the wall colour of the pieces.</summary>
		[Export]
		public Vector2I Body
		{
			get => _body;
			set
			{
				_body = value;
				EmitChanged();
			}
		}

		/// <summary>Palette cell (column, row) that replaces cell (0,0), the trim colour of the pieces.</summary>
		[Export]
		public Vector2I Trim
		{
			get => _trim;
			set
			{
				_trim = value;
				EmitChanged();
			}
		}

		/// <summary>Weight of the scheme in the paint draw.</summary>
		[Export(PropertyHint.Range, "0,10,0.01,or_greater")]
		public double Weight
		{
			get => _weight;
			set
			{
				_weight = value;
				EmitChanged();
			}
		}

		/// <summary>The scheme as the generator reads it; <see cref="HouseStyle.Validate"/> checks its values.</summary>
		public PaintScheme ToPaintScheme()
		{
			return new PaintScheme
			{
				Name = _name,
				Body = new PaletteCell(_body.X, _body.Y),
				Trim = new PaletteCell(_trim.X, _trim.Y),
				Weight = _weight,
			};
		}

		/// <summary>Takes the values of <paramref name="scheme"/>; emits changed once.</summary>
		public void CopyFrom(PaintScheme scheme)
		{
			ArgumentNullException.ThrowIfNull(scheme);
			_name = scheme.Name;
			_body = new Vector2I(scheme.Body.Column, scheme.Body.Row);
			_trim = new Vector2I(scheme.Trim.Column, scheme.Trim.Row);
			_weight = scheme.Weight;
			EmitChanged();
		}
	}
}
