# The signal specifications

Comments in the code give sections and tables of these. The PDFs here are unchanged copies of their publishers' own files. They're the publishers' documents: JGNSS's licence doesn't cover them.

| Document | For | From |
|---|---|---|
| [IS-GPS-200N](IS-GPS-200N.pdf) | GPS L1 C/A | [GPS.gov](https://www.gps.gov/interface-control-documents-icds-interface-specifications-iss). Approved for public release, distribution unlimited. |
| [IS-GPS-800J](IS-GPS-800J.pdf), and its later changes [IRN-IS-800J-003](IRN-IS-800J-003.pdf) and [IRN-IS-800J-004](IRN-IS-800J-004.pdf) | GPS L1C | The same |
| [Galileo OS SIS ICD 2.0](Galileo_OS_SIS_ICD_v2.0.pdf) | Galileo E1 | [European GNSS Service Centre](https://www.gsc-europa.eu/electronic-library/programme-reference-documents). © European Union 2021. Anyone passing it on must keep it whole and unchanged, with its terms of use. It's the issue the code was written from: the Service Centre has the current one. |
| [IS-QZSS-PNT-006](IS-QZSS-PNT-006.pdf) | QZSS L1 C/A and L1C | Source: [Quasi-Zenith Satellite System website](https://qzss.go.jp/en/technical/ps-is-qzss/ps-is-qzss.html). Provided by: National Space Policy Secretariat, Cabinet Office (Japan). Its disclaimer is on its second page. |

These two aren't copied here, only linked:

| Document | For | Where |
|---|---|---|
| BDS-SIS-ICD-B1C 1.0 | BeiDou B1C | [BeiDou's site](http://en.beidou.gov.cn/SYSTEMS/ICD/) ([the PDF](http://en.beidou.gov.cn/SYSTEMS/ICD/201806/P020180608519640359959.pdf)) |
| Galileo's ionosphere correction algorithm (NeQuick G) | Galileo's ionosphere | [European GNSS Service Centre](https://www.gsc-europa.eu/electronic-library/programme-reference-documents) |

You don't need any of these to build JGNSS. The L1C code tables in `src/gnss/gps_l1c_tables.cpp` were made from `IS-GPS-800J.pdf` by `src/tools/make_l1c_tables.py`. To make them again, from the top folder (it needs `pdftotext`, from poppler-utils):

```
python3 src/tools/make_l1c_tables.py doc/IS-GPS-800J.pdf > src/gnss/gps_l1c_tables.cpp
```
