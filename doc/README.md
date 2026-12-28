# The signal specifications

Comments in the code give sections and tables of these. They're their publishers' documents, so they aren't copied here:

| Document | Where |
|---|---|
| IS-GPS-200N (L1 C/A), IS-GPS-800J (L1C) | GPS.gov, the interface control documents: <https://www.gps.gov> |
| Galileo OS SIS ICD, and the Galileo ionosphere correction algorithm (NeQuick G) | European GNSS Service Centre: <https://www.gsc-europa.eu/electronic-library/programme-reference-documents> |
| BDS-SIS-ICD-B1C 1.0 | BeiDou: <http://en.beidou.gov.cn/SYSTEMS/ICD/> |
| IS-QZSS-PNT-006 | QZSS: <https://qzss.go.jp/en/technical/ps-is-qzss/ps-is-qzss.html> |

`src/tools/make_l1c_tables.py` reads `IS-GPS-800J.pdf` from this folder.
