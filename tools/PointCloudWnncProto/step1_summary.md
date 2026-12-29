# Step 1: 60-case `AmbiguousOrientation` Refusal Classification (#3426)

Sample: `60` rows drawn with `random.Random(2026122911)` from the `1,188` `AmbiguousOrientation` rows of `gh_rows_pr4568_v2_fresh100.jsonl` (`42` unique closed models, seed `101`, plain `PointCloudNormals` defaults). All meshes deleted after classification.

## Primary category breakdown (`60 / 60 = 100%`)
| Category | Count | Share |
|---|---:|---:|
| thin wall | 54 | 90.0% |
| gap | 4 | 6.7% |
| inner surfaces | 2 | 3.3% |
| noise | 0 | 0.0% |
| uneven density | 0 | 0.0% |
| really open surface | 0 | 0.0% |

## Thin-wall sub-bands (`54` rows)
| Sub-band | Count | Share of 60 |
|---|---:|---:|
| Very thin (`p05 < 1.5` spacings) | 37 | 61.7% |
| Moderate thin (`1.5 <= p05 < 4.0` spacings) | 17 | 28.3% |
| Probe-only thin (`p05 >= 4.0` spacings) | 0 | 0.0% |

## Secondary co-occurring flags
| Flag | Count | Share of 60 |
|---|---:|---:|
| `very-thin` | 38 | 63.3% |
| `mod-thin` | 21 | 35.0% |
| `noise-drives-alpha` | 14 | 23.3% |
| `both-inside` | 5 | 8.3% |
| `nested-shell` | 1 | 1.7% |
| `gap` | 1 | 1.7% |

*(Note: `really open surface` is 0/60 because `clean_models.csv` contains closed manifold models only; real scans/open surfaces are tested via the Step 2 refusal traps.)*

## All 60 rows
| # | ID | Variant | Primary | Thin band | `p05/s` | `conf` | `confA` | `bo` | `bi` | `far` | `uncov` |
|---:|---:|---|---|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | `41984` | `scan-line_nosc_25000_n0` | gap |  | 2.40 | 0.77 | 0.72 | 0.17 | 0.02 | 0.01 | 0.02 |
| 2 | `41984` | `scan-line_nosc_25000_n025` | gap |  | 2.39 | 0.77 | 0.73 | 0.17 | 0.02 | 0.02 | 0.02 |
| 3 | `41984` | `scan-line_nosc_3000_n0` | thin wall | very thin (p05<1.5s) | 0.91 | 0.06 | 0.05 | 0.94 | 0.00 | 0.00 | 0.00 |
| 4 | `45370` | `random_nosc_10000_n0` | thin wall | very thin (p05<1.5s) | 1.09 | 0.46 | 0.46 | 0.53 | 0.00 | 0.00 | 0.00 |
| 5 | `48338` | `random_nosc_3000_n025` | thin wall | very thin (p05<1.5s) | 0.71 | 0.18 | 0.21 | 0.75 | 0.00 | 0.00 | 0.00 |
| 6 | `55353` | `random_nosc_25000_n025` | thin wall | moderate thin (1.5..4s) | 3.20 | 0.44 | 0.43 | 0.42 | 0.09 | 0.00 | 0.00 |
| 7 | `56498` | `random_nosc_3000_n0` | thin wall | moderate thin (1.5..4s) | 2.28 | 0.03 | 0.03 | 0.97 | 0.00 | 0.00 | 0.00 |
| 8 | `56498` | `scan-line_nosc_3000_n0` | thin wall | very thin (p05<1.5s) | 1.36 | 0.00 | 0.00 | 1.00 | 0.00 | 0.00 | 0.00 |
| 9 | `60918` | `scan-line_nosc_25000_n025` | thin wall | very thin (p05<1.5s) | 0.92 | 0.02 | 0.03 | 0.97 | 0.00 | 0.00 | 0.00 |
| 10 | `63245` | `random_nosc_3000_n0` | thin wall | moderate thin (1.5..4s) | 1.79 | 0.22 | 0.21 | 0.78 | 0.00 | 0.00 | 0.00 |
| 11 | `67856` | `random_nosc_10000_n0` | thin wall | very thin (p05<1.5s) | 0.53 | 0.11 | 0.11 | 0.87 | 0.00 | 0.00 | 0.00 |
| 12 | `67991` | `even_nosc_25000_n025` | thin wall | moderate thin (1.5..4s) | 2.88 | 0.10 | 0.10 | 0.85 | 0.03 | 0.00 | 0.00 |
| 13 | `67991` | `scan-line_nosc_3000_n025` | thin wall | very thin (p05<1.5s) | 0.73 | 0.00 | 0.00 | 1.00 | 0.00 | 0.00 | 0.00 |
| 14 | `69696` | `random_nosc_3000_n0` | thin wall | moderate thin (1.5..4s) | 3.03 | 0.37 | 0.35 | 0.58 | 0.00 | 0.00 | 0.00 |
| 15 | `71260` | `random_nosc_10000_n025` | thin wall | moderate thin (1.5..4s) | 1.74 | 0.43 | 0.43 | 0.53 | 0.01 | 0.00 | 0.00 |
| 16 | `73736` | `scan-line_nosc_3000_n0` | thin wall | very thin (p05<1.5s) | 0.73 | 0.02 | 0.02 | 0.97 | 0.00 | 0.00 | 0.00 |
| 17 | `76581` | `scan-line_nosc_3000_n0` | thin wall | very thin (p05<1.5s) | 0.37 | 0.00 | 0.00 | 1.00 | 0.00 | 0.00 | 0.00 |
| 18 | `84641` | `even_nosc_3000_n0` | thin wall | very thin (p05<1.5s) | 1.14 | 0.02 | 0.02 | 0.98 | 0.00 | 0.00 | 0.00 |
| 19 | `91023` | `even_nosc_25000_n0` | inner surfaces |  | 3.54 | 0.66 | 0.67 | 0.12 | 0.15 | 0.12 | 0.00 |
| 20 | `91611` | `random_nosc_3000_n0` | thin wall | very thin (p05<1.5s) | 1.17 | 0.01 | 0.01 | 0.98 | 0.00 | 0.00 | 0.00 |
| 21 | `91611` | `scan-line_nosc_10000_n0` | thin wall | very thin (p05<1.5s) | 0.77 | 0.00 | 0.00 | 0.99 | 0.00 | 0.00 | 0.00 |
| 22 | `104402` | `random_nosc_3000_n0` | thin wall | moderate thin (1.5..4s) | 1.95 | 0.49 | 0.51 | 0.41 | 0.00 | 0.00 | 0.00 |
| 23 | `104929` | `random_nosc_3000_n0` | thin wall | very thin (p05<1.5s) | 0.97 | 0.29 | 0.29 | 0.71 | 0.00 | 0.00 | 0.00 |
| 24 | `110907` | `even_nosc_10000_n025` | thin wall | moderate thin (1.5..4s) | 2.79 | 0.20 | 0.20 | 0.80 | 0.00 | 0.00 | 0.00 |
| 25 | `110907` | `scan-line_nosc_10000_n025` | thin wall | moderate thin (1.5..4s) | 1.84 | 0.12 | 0.10 | 0.88 | 0.00 | 0.00 | 0.00 |
| 26 | `113134` | `even_nosc_25000_n0` | thin wall | moderate thin (1.5..4s) | 1.63 | 0.16 | 0.16 | 0.78 | 0.01 | 0.00 | 0.00 |
| 27 | `113134` | `scan-line_nosc_10000_n025` | thin wall | very thin (p05<1.5s) | 0.91 | 0.13 | 0.14 | 0.86 | 0.00 | 0.00 | 0.00 |
| 28 | `113134` | `scan-line_nosc_3000_n0` | thin wall | very thin (p05<1.5s) | 0.57 | 0.08 | 0.10 | 0.92 | 0.00 | 0.00 | 0.00 |
| 29 | `130961` | `random_nosc_3000_n0` | thin wall | very thin (p05<1.5s) | 0.11 | 0.02 | 0.02 | 0.98 | 0.00 | 0.00 | 0.00 |
| 30 | `130961` | `random_nosc_3000_n025` | thin wall | very thin (p05<1.5s) | 0.11 | 0.02 | 0.02 | 0.97 | 0.00 | 0.00 | 0.00 |
| 31 | `178199` | `even_nosc_10000_n025` | thin wall | very thin (p05<1.5s) | 0.76 | 0.22 | 0.21 | 0.64 | 0.12 | 0.00 | 0.00 |
| 32 | `178199` | `scan-line_nosc_10000_n025` | thin wall | very thin (p05<1.5s) | 0.36 | 0.26 | 0.18 | 0.74 | 0.00 | 0.00 | 0.00 |
| 33 | `206494` | `random_nosc_3000_n0` | thin wall | very thin (p05<1.5s) | 0.24 | 0.01 | 0.01 | 0.99 | 0.00 | 0.00 | 0.00 |
| 34 | `225957` | `even_nosc_10000_n025` | thin wall | moderate thin (1.5..4s) | 1.54 | 0.40 | 0.40 | 0.55 | 0.00 | 0.00 | 0.00 |
| 35 | `225957` | `random_nosc_25000_n0` | thin wall | moderate thin (1.5..4s) | 2.56 | 0.31 | 0.31 | 0.62 | 0.02 | 0.00 | 0.00 |
| 36 | `238420` | `random_nosc_10000_n025` | thin wall | moderate thin (1.5..4s) | 1.76 | 0.46 | 0.47 | 0.32 | 0.13 | 0.00 | 0.00 |
| 37 | `238420` | `random_nosc_25000_n025` | inner surfaces |  | 2.69 | 0.61 | 0.60 | 0.02 | 0.33 | 0.07 | 0.00 |
| 38 | `255495` | `even_nosc_25000_n0` | thin wall | moderate thin (1.5..4s) | 1.55 | 0.47 | 0.47 | 0.27 | 0.00 | 0.00 | 0.00 |
| 39 | `263225` | `even_nosc_3000_n0` | thin wall | very thin (p05<1.5s) | 0.78 | 0.07 | 0.07 | 0.93 | 0.00 | 0.00 | 0.00 |
| 40 | `263225` | `random_nosc_10000_n025` | thin wall | very thin (p05<1.5s) | 0.68 | 0.09 | 0.09 | 0.89 | 0.00 | 0.00 | 0.00 |
| 41 | `267666` | `random_nosc_10000_n0` | thin wall | very thin (p05<1.5s) | 0.33 | 0.16 | 0.16 | 0.59 | 0.16 | 0.00 | 0.00 |
| 42 | `289677` | `even_nosc_3000_n0` | thin wall | moderate thin (1.5..4s) | 2.57 | 0.14 | 0.14 | 0.82 | 0.01 | 0.00 | 0.00 |
| 43 | `314969` | `even_nosc_3000_n0` | thin wall | very thin (p05<1.5s) | 1.37 | 0.05 | 0.05 | 0.92 | 0.01 | 0.00 | 0.00 |
| 44 | `375280` | `even_nosc_10000_n0` | thin wall | moderate thin (1.5..4s) | 2.46 | 0.36 | 0.36 | 0.50 | 0.08 | 0.00 | 0.00 |
| 45 | `449998` | `scan-line_nosc_10000_n025` | thin wall | very thin (p05<1.5s) | 0.51 | 0.00 | 0.00 | 1.00 | 0.00 | 0.00 | 0.00 |
| 46 | `619569` | `scan-line_sc_3000_n025` | thin wall | very thin (p05<1.5s) | 0.64 | 0.89 | 0.89 | 0.11 | 0.00 | 0.00 | 0.00 |
| 47 | `622000` | `even_nosc_25000_n0` | thin wall | very thin (p05<1.5s) | 1.30 | 0.38 | 0.38 | 0.59 | 0.00 | 0.00 | 0.00 |
| 48 | `622000` | `random_nosc_25000_n0` | thin wall | very thin (p05<1.5s) | 1.35 | 0.44 | 0.44 | 0.52 | 0.01 | 0.00 | 0.00 |
| 49 | `650184` | `scan-line_nosc_10000_n0` | thin wall | very thin (p05<1.5s) | 0.72 | 0.29 | 0.29 | 0.71 | 0.00 | 0.00 | 0.00 |
| 50 | `650184` | `scan-line_nosc_25000_n025` | thin wall | very thin (p05<1.5s) | 1.09 | 0.05 | 0.06 | 0.95 | 0.00 | 0.00 | 0.00 |
| 51 | `682292` | `even_nosc_3000_n0` | thin wall | very thin (p05<1.5s) | 0.27 | 0.03 | 0.02 | 0.97 | 0.00 | 0.00 | 0.00 |
| 52 | `682292` | `random_nosc_25000_n0` | thin wall | very thin (p05<1.5s) | 0.76 | 0.00 | 0.00 | 1.00 | 0.00 | 0.00 | 0.00 |
| 53 | `682292` | `scan-line_nosc_10000_n0` | thin wall | very thin (p05<1.5s) | 0.47 | 0.00 | 0.00 | 1.00 | 0.00 | 0.00 | 0.00 |
| 54 | `842651` | `scan-line_nosc_25000_n0` | gap |  | 6.57 | 0.02 | 0.02 | 0.98 | 0.00 | 0.00 | 0.24 |
| 55 | `996797` | `even_nosc_25000_n025` | thin wall | moderate thin (1.5..4s) | 2.87 | 0.04 | 0.04 | 0.96 | 0.00 | 0.00 | 0.00 |
| 56 | `1036318` | `even_nosc_10000_n025` | thin wall | very thin (p05<1.5s) | 0.82 | 0.41 | 0.42 | 0.57 | 0.00 | 0.00 | 0.00 |
| 57 | `1120773` | `scan-line_nosc_10000_n025` | thin wall | very thin (p05<1.5s) | 0.88 | 0.03 | 0.02 | 0.97 | 0.00 | 0.00 | 0.00 |
| 58 | `1535139` | `even_nosc_25000_n0` | thin wall | very thin (p05<1.5s) | 1.44 | 0.09 | 0.09 | 0.89 | 0.00 | 0.00 | 0.00 |
| 59 | `1535139` | `even_nosc_3000_n0` | thin wall | very thin (p05<1.5s) | 0.53 | 0.02 | 0.02 | 0.97 | 0.00 | 0.00 | 0.00 |
| 60 | `1628455` | `scan-line_nosc_3000_n025` | gap |  | 0.54 | 0.00 | 0.00 | 1.00 | 0.00 | 0.00 | 0.00 |
