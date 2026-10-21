# Datasets used for the corrosion segmenter (Stage 6, D-086)

Both datasets are used under **CC BY 4.0** (attribution required). They were exported from Roboflow Universe by the
user before this project and are read from `Downloads\Compressed` (not committed; extracted to `~/perception_data`).

| Dataset | Source | Licence | Images (train / valid / test) | Labels used |
|---|---|---|---|---|
| Corrosion Detection in Subsea Pipelines, v3 (2023-05-08) | https://universe.roboflow.com/corrosion-detection-zvmog/corrosion-detection-in-subsea-pipelines (provided by a Roboflow user) | CC BY 4.0 | 82 / 33 / 38 | Polygons: mild / medium / severe corrosion, no corrosion |
| in pipe corrosion, v1 (2024-12-03) | https://universe.roboflow.com/in-pipe-corresion/in-pipe-corrosion (provided by a Roboflow user) | CC BY 4.0 | 423 / 41 / 20 | Polygons (corrosion, severity unknown) and box-only labels (ignored pixels) |

Not used: `DATA_SET_FOR_RELEASE_CORROSION.zip` ("Corrosion Image Data Set for BMVC release 2021", 600 images with
corrosion ratings 5–9). It has no licence statement.

Observed label quality (recorded, not corrected): the "subsea" set is mostly watermarked stock photographs (wrecks,
painted pipes, machinery), not subsea pipeline footage; some clean painted surfaces carry "mild corrosion" polygons;
in-pipe polygons often cover the whole pipe wall; the in-pipe training split contains Roboflow's 3x augmented copies.
