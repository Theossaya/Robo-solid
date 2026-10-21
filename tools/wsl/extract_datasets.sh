#!/usr/bin/env bash
# Stage 6 (D-086): extract the two CC BY 4.0 Roboflow corrosion sets to WSL ext4 (outside the repo).
set -e
DST=~/perception_data
mkdir -p $DST
SRC=/mnt/c/Users/Blue/Downloads/Compressed
unzip -q -o "$SRC/Corrosion Detection in Subsea Pipelines.v3i.coco.zip" -d $DST/subsea
unzip -q -o "$SRC/in pipe corrosion.v1i.coco.zip" -d $DST/inpipe
# the in-pipe export nests a second copy as a zip; it is not used
rm -f $DST/inpipe/corrosion.v1i.coco.zip
du -sh $DST $DST/*
