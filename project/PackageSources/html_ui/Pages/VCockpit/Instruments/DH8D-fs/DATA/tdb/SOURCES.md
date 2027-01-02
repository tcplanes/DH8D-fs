# dh8d-fs terrain database: sources and licence

The files in this folder (index.bin, B<lat>_<lon>.bin) hold the terrain elevations that the MFD terrain display and the weather
radar ground returns use. The aircraft reads them from the package. Nothing comes from the simulator's terrain.

| files | source | licence |
|---|---|---|
| index.bin, B*.bin | ETOPO1 Global Relief Model, 1 arc-minute (ice-surface grid), NOAA National Centers for Environmental Information (Amante, C. and B.W. Eakins, 2009, NOAA Technical Memorandum NESDIS NGDC-24, doi:10.7289/V5C8276M). Repacked by tools/terrain/build_tdb.js into 1° tiles of 61x61 quantised posts (base + step x byte), 10°x10° block files, sea-only blocks/tiles left out. | public domain (US government work); the repacking is own work, GPL |
