# Parameter Optimization — Detection Statistics

Evaluation of all 9 LSD detectors on the **York Urban** dataset (102 images,
12 122 ground-truth line segments) using three parameter strategies:

| Strategy     | Description |
|:-------------|:------------|
| **default**  | Detector's built-in defaults (no `DetectorProfile`). |
| **profile**  | `DetectorProfile(50, 50, 50, 50)` — neutral sliders, no adaptive factors: the "balanced" preset. |
| **adaptive** | `DetectorProfile.from_image(img)` — image-adaptive profile. |

Matching threshold: 5 px (endpoint distance), the default of
`detector_statistics.py`.

The annotations are in the detectors' pixel coordinates, with the center of the
first pixel at 0: `tools/scripts/convert_ground_truth.py` subtracts 1 px on York
Urban and 0.5 px on Wireframe.

Both sections come from one optimized build (`-c opt`) and one machine (4 cores
of an Intel Xeon at 2.1 GHz, December 2026), one detector at a time:

```bash
bazel run -c opt //evaluation/python:detector_statistics -- \
    --ground-truth $PWD/resources/datasets/ground_truth/york_urban_gt.csv \
    --image-dir $PWD/resources/datasets/YorkUrban/images
bazel run -c opt //evaluation/python:detector_statistics -- \
    --ground-truth $PWD/resources/datasets/ground_truth/wireframe_gt.csv \
    --image-dir $PWD/resources/datasets/Wireframe/images --max-images 50
```

A second run gives the same scores and detection counts. The times moved by up to
about 40% between the two runs, so a smaller difference between two detectors
means nothing.

---

## Presets

The three presets of each detector in `resources/presets/lsd_presets.json`, on
all images of both sets. `optimize_presets.py` chose them on **York Urban** (102
images, 500 random parameter sets per detector and 501 near the best of them).
**Wireframe** (462 images) took no part in the search.

- **balanced** is the set with the best F1.
- **accurate** is the set with the best recall. Its precision is very low.
- **fast** is the set with the best precision among those that reach at least half
  of the recall of "balanced".

| Detector   | Preset   | York P | York R | York F1 | York det/img | Wireframe P | Wireframe R | Wireframe F1 | Wireframe det/img |
|:-----------|:---------|-------:|-------:|--------:|-------------:|------------:|------------:|-------------:|------------------:|
| LsdCC      | fast     | 0.229 | 0.143 | 0.157 |    50 | 0.321 | 0.126 | 0.170 |    29 |
| LsdCC      | balanced | 0.171 | 0.283 | 0.190 |   169 | 0.219 | 0.264 | 0.229 |    95 |
| LsdCC      | accurate | 0.026 | 0.507 | 0.048 |  2921 | 0.028 | 0.525 | 0.053 |  1752 |
| LsdCP      | fast     | 0.237 | 0.129 | 0.147 |    44 | 0.313 | 0.106 | 0.149 |    25 |
| LsdCP      | balanced | 0.173 | 0.254 | 0.184 |   138 | 0.234 | 0.217 | 0.216 |    71 |
| LsdCP      | accurate | 0.012 | 0.471 | 0.023 |  5718 | 0.012 | 0.482 | 0.022 |  3812 |
| LsdBurns   | fast     | 0.269 | 0.154 | 0.171 |    49 | 0.334 | 0.145 | 0.191 |    32 |
| LsdBurns   | balanced | 0.196 | 0.302 | 0.212 |   150 | 0.249 | 0.274 | 0.250 |    84 |
| LsdBurns   | accurate | 0.012 | 0.508 | 0.023 |  6651 | 0.012 | 0.540 | 0.024 |  4357 |
| LsdFBW     | fast     | 0.275 | 0.166 | 0.182 |    50 | 0.341 | 0.139 | 0.186 |    30 |
| LsdFBW     | balanced | 0.194 | 0.327 | 0.217 |   174 | 0.241 | 0.300 | 0.257 |    97 |
| LsdFBW     | accurate | 0.015 | 0.520 | 0.028 |  5307 | 0.016 | 0.545 | 0.031 |  3313 |
| LsdFGioi   | fast     | 0.284 | 0.151 | 0.172 |    42 | 0.374 | 0.133 | 0.182 |    27 |
| LsdFGioi   | balanced | 0.208 | 0.300 | 0.217 |   135 | 0.267 | 0.269 | 0.255 |    77 |
| LsdFGioi   | accurate | 0.082 | 0.496 | 0.133 |   731 | 0.096 | 0.490 | 0.157 |   406 |
| LsdEDLZ    | fast     | 0.223 | 0.138 | 0.149 |    51 | 0.304 | 0.117 | 0.161 |    28 |
| LsdEDLZ    | balanced | 0.159 | 0.275 | 0.180 |   181 | 0.206 | 0.238 | 0.212 |    91 |
| LsdEDLZ    | accurate | 0.033 | 0.412 | 0.059 |  1825 | 0.037 | 0.405 | 0.066 |  1030 |
| LsdEL      | fast     | 0.178 | 0.130 | 0.131 |    68 | 0.266 | 0.134 | 0.169 |    37 |
| LsdEL      | balanced | 0.142 | 0.254 | 0.165 |   188 | 0.211 | 0.243 | 0.217 |    89 |
| LsdEL      | accurate | 0.029 | 0.476 | 0.052 |  2423 | 0.030 | 0.479 | 0.056 |  1440 |
| LsdEP      | fast     | 0.162 | 0.138 | 0.129 |    81 | 0.241 | 0.145 | 0.171 |    46 |
| LsdEP      | balanced | 0.128 | 0.268 | 0.157 |   228 | 0.192 | 0.256 | 0.211 |   105 |
| LsdEP      | accurate | 0.019 | 0.473 | 0.036 |  3651 | 0.019 | 0.484 | 0.037 |  2367 |
| LsdHoughP  | fast     | 0.087 | 0.069 | 0.065 |   102 | 0.135 | 0.061 | 0.073 |    52 |
| LsdHoughP  | balanced | 0.068 | 0.119 | 0.077 |   224 | 0.098 | 0.130 | 0.100 |   143 |
| LsdHoughP  | accurate | 0.024 | 0.191 | 0.040 |  1176 | 0.035 | 0.204 | 0.057 |   654 |

### Variants of LsdEL

The Line Analyzer's 15 variants of `LsdEL` differ in what finds the edges: another
gradient, a quadrature filter or phase congruency. Each has presets of its own, from
the same search as above.

| Detector         | Preset   | York P | York R | York F1 | York det/img | Wireframe P | Wireframe R | Wireframe F1 | Wireframe det/img |
|:-----------------|:---------|-------:|-------:|--------:|-------------:|------------:|------------:|-------------:|------------------:|
| LsdEL QFSt Odd   | fast     | 0.225 | 0.108 | 0.129 |    36 | 0.315 | 0.095 | 0.138 |    21 |
| LsdEL QFSt Odd   | balanced | 0.161 | 0.214 | 0.164 |   119 | 0.233 | 0.200 | 0.206 |    64 |
| LsdEL QFSt Odd   | accurate | 0.020 | 0.458 | 0.037 |  3397 | 0.019 | 0.458 | 0.037 |  2213 |
| LsdEL SQ Odd     | fast     | 0.211 | 0.136 | 0.144 |    55 | 0.288 | 0.130 | 0.170 |    32 |
| LsdEL SQ Odd     | balanced | 0.149 | 0.271 | 0.174 |   195 | 0.205 | 0.261 | 0.221 |   100 |
| LsdEL SQ Odd     | accurate | 0.023 | 0.484 | 0.043 |  3044 | 0.024 | 0.495 | 0.046 |  1888 |
| LsdEL SQF Odd    | fast     | 0.206 | 0.118 | 0.132 |    48 | 0.296 | 0.119 | 0.160 |    28 |
| LsdEL SQF Odd    | balanced | 0.159 | 0.227 | 0.166 |   147 | 0.223 | 0.227 | 0.216 |    79 |
| LsdEL SQF Odd    | accurate | 0.035 | 0.455 | 0.063 |  1890 | 0.037 | 0.446 | 0.066 |  1102 |
| LsdEL SQLGF Odd  | fast     | 0.194 | 0.113 | 0.125 |    48 | 0.288 | 0.097 | 0.137 |    23 |
| LsdEL SQLGF Odd  | balanced | 0.131 | 0.226 | 0.148 |   177 | 0.197 | 0.204 | 0.193 |    79 |
| LsdEL SQLGF Odd  | accurate | 0.019 | 0.455 | 0.036 |  3526 | 0.019 | 0.448 | 0.036 |  2158 |
| LsdEL QFSt Even  | fast     | 0.178 | 0.104 | 0.115 |    48 | 0.256 | 0.105 | 0.139 |    30 |
| LsdEL QFSt Even  | balanced | 0.142 | 0.198 | 0.147 |   133 | 0.187 | 0.181 | 0.175 |    75 |
| LsdEL QFSt Even  | accurate | 0.016 | 0.411 | 0.031 |  3579 | 0.015 | 0.408 | 0.029 |  2412 |
| LsdEL SQ Even    | fast     | 0.196 | 0.099 | 0.116 |    39 | 0.294 | 0.086 | 0.124 |    20 |
| LsdEL SQ Even    | balanced | 0.159 | 0.180 | 0.149 |   104 | 0.221 | 0.162 | 0.178 |    55 |
| LsdEL SQ Even    | accurate | 0.020 | 0.428 | 0.037 |  3182 | 0.020 | 0.428 | 0.037 |  1994 |
| LsdEL SQF Even   | fast     | 0.208 | 0.108 | 0.125 |    43 | 0.306 | 0.101 | 0.144 |    23 |
| LsdEL SQF Even   | balanced | 0.143 | 0.212 | 0.153 |   154 | 0.204 | 0.198 | 0.193 |    75 |
| LsdEL SQF Even   | accurate | 0.023 | 0.378 | 0.043 |  2416 | 0.025 | 0.360 | 0.045 |  1358 |
| LsdEL SQLGF Even | fast     | 0.213 | 0.108 | 0.125 |    39 | 0.316 | 0.091 | 0.132 |    20 |
| LsdEL SQLGF Even | balanced | 0.149 | 0.213 | 0.155 |   137 | 0.201 | 0.191 | 0.188 |    71 |
| LsdEL SQLGF Even | accurate | 0.016 | 0.445 | 0.031 |  3970 | 0.016 | 0.447 | 0.030 |  2593 |
| LsdEL PCLG       | fast     | 0.226 | 0.107 | 0.128 |    35 | 0.324 | 0.115 | 0.162 |    24 |
| LsdEL PCLG       | balanced | 0.150 | 0.212 | 0.154 |   140 | 0.204 | 0.222 | 0.206 |    79 |
| LsdEL PCLG       | accurate | 0.032 | 0.321 | 0.056 |  1314 | 0.038 | 0.339 | 0.068 |   716 |
| LsdEL PCSQ       | fast     | 0.228 | 0.061 | 0.085 |    19 | 0.272 | 0.056 | 0.088 |    14 |
| LsdEL PCSQ       | balanced | 0.157 | 0.115 | 0.114 |    60 | 0.179 | 0.106 | 0.127 |    42 |
| LsdEL PCSQ       | accurate | 0.015 | 0.221 | 0.026 |  2220 | 0.012 | 0.232 | 0.022 |  1708 |
| LsdEL PCLSq      | fast     | 0.182 | 0.061 | 0.078 |    29 | 0.238 | 0.059 | 0.088 |    18 |
| LsdEL PCLSq      | balanced | 0.114 | 0.119 | 0.101 |   106 | 0.157 | 0.112 | 0.124 |    55 |
| LsdEL PCLSq      | accurate | 0.017 | 0.239 | 0.030 |  1995 | 0.020 | 0.244 | 0.036 |  1138 |
| LsdEL PCLSqf     | fast     | 0.183 | 0.058 | 0.077 |    26 | 0.259 | 0.067 | 0.100 |    18 |
| LsdEL PCLSqf     | balanced | 0.124 | 0.115 | 0.104 |    93 | 0.169 | 0.120 | 0.133 |    54 |
| LsdEL PCLSqf     | accurate | 0.015 | 0.230 | 0.027 |  2214 | 0.017 | 0.248 | 0.031 |  1381 |
| LsdEL SUSAN      | fast     | 0.143 | 0.078 | 0.089 |    42 | 0.196 | 0.058 | 0.086 |    21 |
| LsdEL SUSAN      | balanced | 0.100 | 0.156 | 0.109 |   167 | 0.116 | 0.119 | 0.113 |    83 |
| LsdEL SUSAN      | accurate | 0.022 | 0.241 | 0.038 |  1601 | 0.022 | 0.215 | 0.039 |   960 |
| LsdEL RMG        | fast     | 0.154 | 0.067 | 0.082 |    36 | 0.204 | 0.055 | 0.082 |    20 |
| LsdEL RMG        | balanced | 0.113 | 0.132 | 0.108 |   131 | 0.124 | 0.105 | 0.107 |    69 |
| LsdEL RMG        | accurate | 0.011 | 0.241 | 0.021 |  3286 | 0.010 | 0.232 | 0.019 |  2141 |
| LsdEL RCMG       | fast     | 0.175 | 0.065 | 0.083 |    30 | 0.235 | 0.052 | 0.080 |    17 |
| LsdEL RCMG       | balanced | 0.125 | 0.129 | 0.112 |   113 | 0.140 | 0.102 | 0.111 |    59 |
| LsdEL RCMG       | accurate | 0.014 | 0.249 | 0.027 |  2633 | 0.013 | 0.232 | 0.025 |  1664 |

- `SQ Odd` is the best variant, with an F1 slightly above the one of `LsdEL` itself
  (0.174 against 0.165 on York Urban).
- With the "balanced" preset of `LsdEL`, whose thresholds suit the Sobel gradient,
  the variants reach these F1 scores instead:

| Detector         | York F1, preset of LsdEL | York F1, own preset | Wireframe F1, preset of LsdEL | Wireframe F1, own preset |
|:-----------------|-------------------------:|--------------------:|------------------------------:|-------------------------:|
| LsdEL QFSt Odd   | 0.143 | 0.164 | 0.176 | 0.206 |
| LsdEL SQ Odd     | 0.173 | 0.174 | 0.220 | 0.221 |
| LsdEL SQF Odd    | 0.160 | 0.166 | 0.218 | 0.216 |
| LsdEL SQLGF Odd  | 0.145 | 0.148 | 0.188 | 0.193 |
| LsdEL QFSt Even  | 0.090 | 0.147 | 0.098 | 0.175 |
| LsdEL SQ Even    | 0.111 | 0.149 | 0.131 | 0.178 |
| LsdEL SQF Even   | 0.080 | 0.153 | 0.110 | 0.193 |
| LsdEL SQLGF Even | 0.119 | 0.155 | 0.140 | 0.188 |
| LsdEL PCLG       | 0.100 | 0.154 | 0.128 | 0.206 |
| LsdEL PCSQ       | 0.080 | 0.114 | 0.081 | 0.127 |
| LsdEL PCLSq      | 0.034 | 0.101 | 0.044 | 0.124 |
| LsdEL PCLSqf     | 0.033 | 0.104 | 0.050 | 0.133 |
| LsdEL SUSAN      | 0.061 | 0.109 | 0.059 | 0.113 |
| LsdEL RMG        | 0.061 | 0.108 | 0.058 | 0.107 |
| LsdEL RCMG       | 0.034 | 0.112 | 0.036 | 0.111 |

- `PCSQ`, `PCLSq`, `PCLSqf`, `SUSAN`, `RMG` and `RCMG` find at most a quarter of the
  annotated lines, even with "accurate". The others find 32 % to 50 %.

Reproduce the search with:

```bash
bazel run -c opt //evaluation/python:optimize_presets -- \
    --ground-truth $PWD/resources/datasets/ground_truth/york_urban_gt.csv \
    --image-dir $PWD/resources/datasets/YorkUrban/images \
    --samples 500 --jobs 4 --output $PWD/resources/presets/lsd_presets.json
```

---

## Image Property Analysis (102 images)

| Property      |  Mean  |  Std   |  Min   |  Max   | Median |
|:--------------|-------:|-------:|-------:|-------:|-------:|
| contrast      | 0.4752 | 0.0811 | 0.2251 | 0.7356 | 0.4742 |
| noise_level   | 0.3396 | 0.1447 | 0.1483 | 0.8401 | 0.2965 |
| edge_density  | 0.3817 | 0.0653 | 0.2005 | 0.5390 | 0.3794 |
| dynamic_range | 0.7668 | 0.1095 | 0.3843 | 0.9765 | 0.7843 |

---

## Aggregate Results

All numbers are computed over 102 images per (detector, strategy) pair.

| Detector   | Strategy | mP    | mR    | mF1   | σF1   | mdF1  | μP    | μR    | μF1   | det/img | ms/img |
|:-----------|:---------|------:|------:|------:|------:|------:|------:|------:|------:|--------:|-------:|
| **LsdFBW** | profile  | 0.194 | 0.327 | **0.217** | 0.118 | 0.212 | 0.193 | 0.281 | 0.229 |  173.6 |   6.5 |
| **LsdFBW** | adaptive | 0.196 | 0.322 | **0.217** | 0.120 | 0.212 | 0.195 | 0.278 | 0.229 |  169.1 |   7.6 |
| LsdFGioi   | profile  | 0.208 | 0.300 | 0.217 | 0.114 | 0.204 | 0.202 | 0.229 | 0.214 |  134.8 |  44.8 |
| LsdFGioi   | adaptive | 0.210 | 0.297 | 0.216 | 0.114 | 0.203 | 0.204 | 0.227 | 0.215 |  132.2 |  48.0 |
| LsdBurns   | profile  | 0.197 | 0.302 | 0.212 | 0.116 | 0.196 | 0.195 | 0.247 | 0.218 |  150.4 |   5.2 |
| LsdBurns   | adaptive | 0.197 | 0.297 | 0.210 | 0.118 | 0.196 | 0.197 | 0.243 | 0.218 |  147.1 |   5.2 |
| LsdCC      | profile  | 0.171 | 0.283 | 0.190 | 0.104 | 0.181 | 0.168 | 0.239 | 0.197 |  169.4 |   2.6 |
| LsdCC      | adaptive | 0.171 | 0.278 | 0.189 | 0.104 | 0.178 | 0.170 | 0.236 | 0.197 |  165.3 |   2.7 |
| LsdCP      | profile  | 0.173 | 0.254 | 0.184 | 0.104 | 0.161 | 0.173 | 0.201 | 0.186 |  138.0 |   3.7 |
| LsdCP      | adaptive | 0.174 | 0.252 | 0.184 | 0.104 | 0.162 | 0.174 | 0.199 | 0.186 |  135.8 |   3.9 |
| LsdEDLZ    | profile  | 0.159 | 0.275 | 0.180 | 0.104 | 0.161 | 0.156 | 0.239 | 0.189 |  181.5 |   9.0 |
| LsdEDLZ    | adaptive | 0.159 | 0.272 | 0.179 | 0.104 | 0.161 | 0.158 | 0.236 | 0.189 |  178.0 |   8.1 |
| LsdEL      | adaptive | 0.143 | 0.252 | 0.165 | 0.101 | 0.152 | 0.145 | 0.225 | 0.177 |  184.1 |   2.9 |
| LsdEL      | profile  | 0.142 | 0.254 | 0.165 | 0.100 | 0.151 | 0.144 | 0.227 | 0.176 |  187.7 |   2.7 |
| LsdEP      | adaptive | 0.128 | 0.266 | 0.157 | 0.097 | 0.144 | 0.130 | 0.243 | 0.169 |  222.8 |   3.1 |
| LsdEP      | profile  | 0.128 | 0.268 | 0.157 | 0.096 | 0.144 | 0.128 | 0.245 | 0.168 |  227.5 |   3.0 |
| LsdEDLZ    | default  | 0.060 | 0.350 | 0.096 | 0.077 | 0.067 | 0.064 | 0.371 | 0.109 |  689.4 |  13.4 |
| LsdFGioi   | default  | 0.060 | 0.338 | 0.095 | 0.084 | 0.058 | 0.062 | 0.385 | 0.106 |  740.0 |  55.5 |
| LsdHoughP  | adaptive | 0.070 | 0.120 | 0.078 | 0.063 | 0.066 | 0.057 | 0.098 | 0.072 |  204.4 |  11.9 |
| LsdHoughP  | profile  | 0.068 | 0.119 | 0.077 | 0.062 | 0.066 | 0.052 | 0.098 | 0.068 |  223.6 |  14.8 |
| LsdFBW     | default  | 0.037 | 0.501 | 0.066 | 0.066 | 0.039 | 0.039 | 0.573 | 0.073 | 1751.6 |  25.8 |
| LsdCP      | default  | 0.035 | 0.457 | 0.061 | 0.062 | 0.034 | 0.036 | 0.518 | 0.068 | 1687.5 |   9.5 |
| LsdCC      | default  | 0.034 | 0.459 | 0.060 | 0.061 | 0.032 | 0.036 | 0.523 | 0.067 | 1747.5 |   8.3 |
| LsdEP      | default  | 0.015 | 0.456 | 0.027 | 0.035 | 0.013 | 0.014 | 0.540 | 0.028 | 4516.5 |   9.6 |
| LsdEL      | default  | 0.014 | 0.464 | 0.026 | 0.035 | 0.013 | 0.014 | 0.550 | 0.027 | 4739.8 |   9.0 |
| LsdBurns   | default  | 0.007 | 0.466 | 0.013 | 0.016 | 0.007 | 0.007 | 0.555 | 0.014 | 9481.1 |  27.1 |
| LsdHoughP  | default  | 0.003 | 0.062 | 0.006 | 0.008 | 0.002 | 0.003 | 0.086 | 0.006 | 3285.8 |  71.5 |

**Legend:**
mP = mean precision, mR = mean recall, mF1 = mean F1 (macro-averaged over images),
σF1 = std-dev of F1, mdF1 = median F1,
μP / μR / μF1 = micro-averaged precision / recall / F1 (pooled TP/FP/FN),
det/img = mean detections per image, ms/img = mean detection time per image.

---

## Best Strategy per Detector

| Detector   | Best Strategy | mF1   | Improvement over default |
|:-----------|:--------------|------:|:-------------------------|
| LsdFBW     | profile       | 0.217 | 3.3 times (0.066 → 0.217) |
| LsdFGioi   | profile       | 0.217 | 2.3 times (0.095 → 0.217) |
| LsdBurns   | profile       | 0.212 | 16.2 times (0.013 → 0.212) |
| LsdCC      | profile       | 0.190 | 3.2 times (0.060 → 0.190) |
| LsdCP      | profile       | 0.184 | 3.0 times (0.061 → 0.184) |
| LsdEDLZ    | profile       | 0.180 | 1.9 times (0.096 → 0.180) |
| LsdEL      | adaptive      | 0.165 | 6.2 times (0.026 → 0.165) |
| LsdEP      | adaptive      | 0.157 | 5.7 times (0.027 → 0.157) |
| LsdHoughP  | adaptive      | 0.078 | 13.6 times (0.006 → 0.078) |

---

## Key Findings

1. **The neutral profile is the "balanced" preset**, which `DetectorProfile` starts
   from. Its F1 on York Urban lies between 0.18 and 0.22 for all detectors but
   `LsdEL` (0.17), `LsdEP` (0.16) and `LsdHoughP` (0.08), and on Wireframe between
   0.20 and 0.25 for all but `LsdHoughP` (0.10).

2. **Every detector gains over its defaults by reducing over-detection.** The
   presets need much higher edge thresholds and longer edges than the defaults, so
   that they report a fraction of the segments (`LsdBurns`: 9 481 per image with the
   defaults, 150 with the neutral profile). The annotations hold the main lines of a
   scene, not every edge.

3. **Adapting to the image changes little on these photos.** The mean F1 of all
   detectors is 0.177 for both profiles on York Urban, 0.206 neutral and 0.207
   adaptive on Wireframe. `DetectorProfile.from_image` leaves a usual photo at the
   presets and only moves away from them for unusual contrast, noise, edge density or
   dynamic range.

4. **LsdFBW, LsdFGioi and LsdBurns are the strongest detectors** on both datasets,
   with an F1 of 0.21 to 0.22 on York Urban.

5. **LsdHoughP performs poorly across all strategies**, with an F1 of 0.08 on York
   Urban at best.

---

## Bug Fix: LsdCP Segfault (Heap-Buffer-Overflow)

### Symptoms

Prior to the fix, LsdCP crashed with SIGSEGV (signal 11) when using
non-default parameters (profile or adaptive strategy) on certain images.
The crash was non-deterministic and appeared only when processing
multiple images sequentially.

### Root Cause

**Heap-buffer-overflow** in `LsdCP::computePatterns()` at
`libs/lsd/include/lsd/lsd_cp.hpp`, line 790.

The `move_idx` lambda inside `find_gap()` advances an index into the
edge map (`emap_`) without checking array bounds:

```cpp
// BEFORE (buggy)
auto move_idx = [&pemap, &pdmap](int& idx, char ndir) {
    idx += pdmap[static_cast<int>(ndir)][0];
    return pemap[idx];       // ← out-of-bounds read when idx escapes image
};
```

During gap detection, `find_gap()` calls `move_idx` repeatedly in a
loop (up to `max_gap_` iterations), then branches left (`edir - 2`) and
right (`edir + 2`). When the search reaches the image border (where
`emap_[idx] == -1`), subsequent calls continue stepping outward — past
the allocated `emap_` buffer — causing a heap-buffer-overflow.

With default parameters (`max_gap_ = 0`), the gap search loop never
executes, masking the bug. Profile/adaptive parameters set `max_gap_`
to 2–3, activating the code path.

### Fix

Added a bounds check in `move_idx` to return `-2` (used-pixel sentinel,
which stops the search) when the index leaves the valid range:

```cpp
// AFTER (fixed)
auto move_idx = [&pemap, &pdmap, this](int& idx, char ndir) -> char {
    idx += pdmap[static_cast<int>(ndir)][0];
    if (idx < 0 || idx >= this->size_) {
        return -2;
    }
    return pemap[idx];
};
```

Additionally, the `tolerance()` setter was hardened to prevent
`pat_tol_` from being set to zero (protecting a separate `size / pat_tol_`
division in `computePatterns()`):

```cpp
void tolerance(int pt) { pat_tol_ = std::max(1, pt); }
```

### Verification

- **AddressSanitizer**: 8 new crash-regression tests pass under ASAN
  (`bazel test --config=asan //libs/lsd:test_lsd_cp_crash`).
- **Full test suite**: All 75 library tests pass
  (`bazel test //libs/...`).
- **Full statistics run**: LsdCP now completes all 27 strategy
  combinations on 102 York Urban images without any crashes.

### Affected Files

| File | Change |
|:-----|:-------|
| `libs/lsd/include/lsd/lsd_cp.hpp` | Bounds check in `move_idx`; clamp in `tolerance()` setter |
| `libs/lsd/tests/test_lsd_cp_crash.cpp` | New ASAN regression test (8 test cases) |
| `evaluation/python/tools/detector_statistics.py` | `set_double` → `set_float` (matching Python binding API) |
| `evaluation/python/tools/optimize_presets.py` | Same `set_double` → `set_float` fix |

---

## Wireframe Dataset Evaluation

Evaluation of all 9 LSD detectors on the **Wireframe** dataset (50 images,
ground-truth line segments) using the same three parameter strategies.
Matching threshold: 5 px (endpoint distance).

### Aggregate Results (Wireframe)

| Detector   | Strategy | mP    | mR    | mF1   | σF1   | mdF1  | μP    | μR    | μF1   | det/img | ms/img |
|:-----------|:---------|------:|------:|------:|------:|------:|------:|------:|------:|--------:|-------:|
| **LsdFBW** | adaptive | 0.236 | 0.278 | **0.246** | 0.069 | 0.247 | 0.225 | 0.258 | 0.240 |   95.8 |   4.4 |
| **LsdFGioi** | profile  | 0.255 | 0.257 | **0.244** | 0.067 | 0.232 | 0.239 | 0.234 | 0.236 |   81.7 |  28.4 |
| LsdFBW     | profile  | 0.230 | 0.281 | 0.243 | 0.069 | 0.247 | 0.215 | 0.262 | 0.236 |  101.5 |   4.9 |
| LsdFGioi   | adaptive | 0.258 | 0.251 | 0.242 | 0.069 | 0.232 | 0.245 | 0.227 | 0.236 |   77.3 |  27.1 |
| LsdBurns   | adaptive | 0.243 | 0.251 | 0.238 | 0.073 | 0.241 | 0.229 | 0.230 | 0.229 |   83.7 |   3.2 |
| LsdBurns   | profile  | 0.239 | 0.255 | 0.237 | 0.073 | 0.241 | 0.222 | 0.234 | 0.228 |   88.0 |   3.1 |
| LsdCC      | adaptive | 0.207 | 0.242 | 0.213 | 0.072 | 0.219 | 0.197 | 0.225 | 0.210 |   95.4 |   1.5 |
| LsdCC      | profile  | 0.201 | 0.245 | 0.211 | 0.070 | 0.219 | 0.189 | 0.229 | 0.207 |  101.2 |   1.3 |
| LsdCP      | profile  | 0.228 | 0.208 | 0.209 | 0.068 | 0.213 | 0.216 | 0.193 | 0.204 |   74.2 |   2.2 |
| LsdCP      | adaptive | 0.231 | 0.204 | 0.209 | 0.068 | 0.213 | 0.223 | 0.188 | 0.204 |   70.4 |   2.2 |
| LsdEL      | profile  | 0.203 | 0.223 | 0.205 | 0.063 | 0.207 | 0.193 | 0.210 | 0.201 |   90.7 |   1.6 |
| LsdEL      | adaptive | 0.206 | 0.219 | 0.205 | 0.068 | 0.200 | 0.196 | 0.206 | 0.201 |   87.7 |   1.4 |
| LsdEDLZ    | adaptive | 0.199 | 0.226 | 0.204 | 0.061 | 0.215 | 0.192 | 0.211 | 0.201 |   92.0 |   4.8 |
| LsdEDLZ    | profile  | 0.197 | 0.228 | 0.203 | 0.061 | 0.213 | 0.186 | 0.214 | 0.199 |   95.6 |   4.8 |
| LsdEP      | adaptive | 0.190 | 0.233 | 0.202 | 0.067 | 0.213 | 0.178 | 0.221 | 0.197 |  103.6 |   1.9 |
| LsdEP      | profile  | 0.187 | 0.237 | 0.202 | 0.064 | 0.217 | 0.176 | 0.226 | 0.198 |  107.5 |   1.9 |
| LsdEDLZ    | default  | 0.074 | 0.323 | 0.117 | 0.045 | 0.105 | 0.071 | 0.316 | 0.116 |  372.8 |   8.9 |
| LsdFGioi   | default  | 0.062 | 0.306 | 0.102 | 0.043 | 0.096 | 0.060 | 0.306 | 0.100 |  426.3 |  29.2 |
| LsdHoughP  | adaptive | 0.096 | 0.128 | 0.102 | 0.063 | 0.091 | 0.073 | 0.117 | 0.090 |  134.0 |   7.4 |
| LsdHoughP  | profile  | 0.095 | 0.130 | 0.100 | 0.061 | 0.084 | 0.069 | 0.119 | 0.087 |  145.1 |   9.7 |
| LsdFBW     | default  | 0.043 | 0.502 | 0.078 | 0.033 | 0.072 | 0.042 | 0.503 | 0.077 | 1011.9 |  15.6 |
| LsdCP      | default  | 0.041 | 0.427 | 0.073 | 0.030 | 0.068 | 0.040 | 0.426 | 0.072 |  899.7 |   4.2 |
| LsdCC      | default  | 0.040 | 0.436 | 0.073 | 0.031 | 0.065 | 0.039 | 0.436 | 0.072 |  930.4 |   4.6 |
| LsdEP      | default  | 0.018 | 0.458 | 0.035 | 0.017 | 0.033 | 0.017 | 0.462 | 0.033 | 2254.3 |   5.7 |
| LsdEL      | default  | 0.018 | 0.475 | 0.034 | 0.016 | 0.033 | 0.017 | 0.477 | 0.033 | 2367.9 |   4.9 |
| LsdBurns   | default  | 0.010 | 0.497 | 0.019 | 0.010 | 0.018 | 0.009 | 0.504 | 0.018 | 4715.2 |  14.7 |
| LsdHoughP  | default  | 0.006 | 0.082 | 0.011 | 0.008 | 0.009 | 0.005 | 0.084 | 0.010 | 1355.0 |  38.4 |

### Best Strategy per Detector (Wireframe)

| Detector   | Best Strategy | mF1   | Improvement over default |
|:-----------|:--------------|------:|:-------------------------|
| LsdFBW     | adaptive      | 0.246 | 3.1 times (0.078 → 0.246) |
| LsdFGioi   | profile       | 0.244 | 2.4 times (0.102 → 0.244) |
| LsdBurns   | adaptive      | 0.238 | 12.7 times (0.019 → 0.238) |
| LsdCC      | adaptive      | 0.213 | 2.9 times (0.073 → 0.213) |
| LsdCP      | profile       | 0.209 | 2.9 times (0.073 → 0.209) |
| LsdEL      | profile       | 0.205 | 6.0 times (0.034 → 0.205) |
| LsdEDLZ    | adaptive      | 0.204 | 1.7 times (0.117 → 0.204) |
| LsdEP      | adaptive      | 0.202 | 5.8 times (0.035 → 0.202) |
| LsdHoughP  | adaptive      | 0.102 | 9.4 times (0.011 → 0.102) |

### Cross-Dataset Comparison

| Detector   | Best (York Urban) | Best (Wireframe) | Δ mF1  |
|:-----------|:------------------|:-----------------|-------:|
| LsdFBW     | 0.217 (profile) | 0.246 (adaptive) | +0.028 |
| LsdFGioi   | 0.217 (profile) | 0.244 (profile) | +0.027 |
| LsdBurns   | 0.212 (profile) | 0.238 (adaptive) | +0.026 |
| LsdCC      | 0.190 (profile) | 0.213 (adaptive) | +0.024 |
| LsdCP      | 0.184 (profile) | 0.209 (profile) | +0.025 |
| LsdEDLZ    | 0.180 (profile) | 0.204 (adaptive) | +0.024 |
| LsdEL      | 0.165 (adaptive) | 0.205 (profile) | +0.041 |
| LsdEP      | 0.157 (adaptive) | 0.202 (adaptive) | +0.045 |
| LsdHoughP  | 0.078 (adaptive) | 0.102 (adaptive) | +0.024 |

**Key observations:**

- All detectors score **higher on Wireframe** than on York Urban, although the
  presets were chosen on York Urban. The gain over the defaults carries over to
  images the search did not see.
- The order of the detectors is nearly the same on both: `LsdFBW`, `LsdFGioi` and
  `LsdBurns` lead, `LsdHoughP` comes last.
- The neutral and the adaptive profile differ by at most 0.003 in F1.
