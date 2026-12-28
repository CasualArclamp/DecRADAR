# Credits

`src/models.bin` and `src/bellies.bin` contain height maps that `tools/models.py` makes from 3D models of the
[FlightGear](https://www.flightgear.org) project. FlightGear publishes them under the GNU
General Public License, and its policy for new aircraft is version 2 or later. DecRADAR uses them under version 3 or later.
The models are changed: they are now grids of heights with no textures.

The notes of the MiG-29 name version 2, and they do not say "or later". If you are an author of a model and you do not
agree with this use, please open an issue. The model then goes out of the program.

## Aircraft

From [FGAddon](https://svn.code.sf.net/p/flightgear/fgaddon/trunk/Aircraft/):

| Model | Authors |
|---|---|
| 757-200 | Liam Gathercole, Skyop, Isais Prestes, Juuso Tapaninen, John Williams, evaair214 |
| 747-400 | Gijs de Rooy and others |
| 737-800 | The FlightGear 737-800 authors |
| ATR-72-500 | Ryan Miller |
| C-130 | Emmanuel Baranger, Didier Fabert |
| KC-135 | Innis Cunningham, Vivian Meazza, David Culp, Julien Pierru |
| B-52F | Lee Elliott, Ron Horn |
| F-15C | Richard Harrison and others |
| F-16 | Erik Hofman and others |
| A-10 | Lee Elliott, Alexis Bory, David Bastien |
| UH-60 | Emmanuel Baranger |
| MiG-29 | Gary Neely, Detlef Faber |
| Sukhoi Su-33 | Emmanuel Baranger |

The engines of the ATR-72 are not in its file, so `tools/models.py` adds a simple shape. The
Cessna 172 is not from FlightGear: `tools/models.py` makes a simple shape from the main sizes of the aircraft.

## Buildings and ships

From the [FlightGear scenery](https://flightgear.sourceforge.net/scenery/Models/), by its contributors: towers,
hangars, a terminal, houses, flats, shops, a hotel, an office tower, containers, a tank and four ships. The
list with the file names is in `tools/models.py`.

## Rust crates and fonts

[THIRD-PARTY.txt](THIRD-PARTY.txt) has the licences of the Rust crates and the fonts in the Windows program.
`tools/notices.py` makes it.

## Make the height maps again

1. Get the files from the two addresses. Put them in `reference/models/planes` and `reference/models/buildings`.
2. Install Python with `numpy` and `scipy`.
3. Run `python tools/models.py`.
