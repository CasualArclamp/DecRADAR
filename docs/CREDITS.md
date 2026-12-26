# Credits

`src/models.bin` and `src/bellies.bin` contain height maps that `tools/models.py` makes from 3D models of the
[FlightGear](https://www.flightgear.org) project. The GNU General Public License, version 2 or later, applies
to the aircraft of FlightGear. DecRADAR uses them under version 3 or later.

## Aircraft

From [FGAddon](https://svn.code.sf.net/p/flightgear/fgaddon/trunk/Aircraft/):

| Model | Authors |
|---|---|
| 757-200 | Liam Gathercole, Skyop, Isais Prestes, Juuso Tapaninen, John Williams |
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
| MiG-29 | The FlightGear MiG-29 authors |
| Sukhoi Su-33 | Emmanuel Baranger |

The engines of the ATR-72 are not in its file, so `tools/models.py` adds a simple shape. The
Cessna 172 is not from FlightGear: `tools/models.py` makes a simple shape from the main sizes of the aircraft.

## Buildings and ships

From the [FlightGear scenery](https://flightgear.sourceforge.net/scenery/Models/), by its contributors: towers,
hangars, a terminal, houses, flats, shops, a hotel, an office tower, containers, a tank and four ships. The
list with the file names is in `tools/models.py`.

## Make the file again

1. Get the files from the two addresses. Put them in `reference/models/planes` and `reference/models/buildings`.
2. Install Python with `numpy` and `scipy`.
3. Run `python tools/models.py`.
