# Notices

## LINZ's deformation model and geoid (CC BY 4.0)

The PPP tab (`gnss_ppp`) and `gnss_datum` give New Zealand positions in
NZGD2000 and heights above sea level in NZVD2016, and the GUI's map draws in
NZGD2000, with two of Land Information New Zealand's (LINZ's)
datasets (the map with the first):

- the NZGD2000 deformation model (version 20180701),
  <https://www.geodesy.linz.govt.nz/download/nzgd2000/nzgd2000_deformation_20180701_full.zip>
- NZGeoid2016, in LINZ's Sideris format,
  <https://www.geodesy.linz.govt.nz/download/nzgeoid/nzgeoid2016/nzgeoid2016_sid.zip>

Sourced from Land Information New Zealand (LINZ) and licensed by
LINZ for re-use under the Creative Commons Attribution 4.0
International licence (CC BY 4.0,
<https://creativecommons.org/licenses/by/4.0/>). © Land
Information New Zealand (LINZ).

They aren't in this package: each is downloaded once from LINZ (the
addresses above, which Settings, PPP, Sources can change) into the PPP
products' cache when a result in New Zealand first needs it. They are used
as LINZ publishes them, unchanged; the NZGD2000 coordinates and NZVD2016
heights the programs show are worked out from them by LINZ's published
method ("Transforming between ITRF and NZGD2000", LINZ, 2017; the model's
interpolation as LINZ's own code in the model's zip). LINZ doesn't endorse
this software or its results.

## LINZ's geodetic marks (CC BY 4.0)

The GUI's map can show LINZ's geodetic marks (Settings, Map), and Find a LINZ
mark by code fetches one mark's record:

- the LINZ Data Service's layers "NZ Geodetic Marks" (50787) and "NZ Geodetic
  Vertical Marks" (50784), <https://data.linz.govt.nz/layer/50787-nz-geodetic-marks/>
  and <https://data.linz.govt.nz/layer/50784-nz-geodetic-vertical-marks/>,
  downloaded whole with the user's own LDS API key;
- a mark's record in LINZ's geodetic database,
  <https://www.geodesy.linz.govt.nz/gdb/>, asked for by its code alone.

Sourced from Land Information New Zealand (LINZ) and licensed by
LINZ for re-use under the Creative Commons Attribution 4.0
International licence (CC BY 4.0). They aren't in this package; they're
kept in the PPP products' cache's `marks` folder as LINZ sent them, and a
mark copied into the survey points keeps LINZ's values as published, with
this credit. LINZ doesn't endorse this software or its results.
