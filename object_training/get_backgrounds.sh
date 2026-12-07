#!/bin/bash
# get_backgrounds.sh - download free background photo sets for training
#   COCO val2017: 5000 photos of everyday places   (~1 GB)
#   DTD:          5640 surface/texture photos       (~0.6 GB)
# They go into data/backgrounds/coco and data/backgrounds/dtd, next to your own room photos.
set -e
cd "$(dirname "$0")"
mkdir -p data/backgrounds downloads

if [ ! -d data/backgrounds/coco ]; then
  echo "== COCO (1 GB) =="
  wget -c -O downloads/val2017.zip http://images.cocodataset.org/zips/val2017.zip
  unzip -q downloads/val2017.zip -d downloads/
  mv downloads/val2017 data/backgrounds/coco
fi

if [ ! -d data/backgrounds/dtd ]; then
  echo "== DTD textures (0.6 GB) =="
  wget -c -O downloads/dtd.tar.gz https://www.robots.ox.ac.uk/~vgg/data/dtd/download/dtd-r1.0.1.tar.gz
  tar -xzf downloads/dtd.tar.gz -C downloads/
  mkdir -p data/backgrounds/dtd
  find downloads/dtd/images -name "*.jpg" -exec mv {} data/backgrounds/dtd/ \;
fi

echo "done:"
for d in data/backgrounds/*/ data/backgrounds; do
  echo "  $d  $(find "$d" -maxdepth 1 -iname '*.jpg' -o -maxdepth 1 -iname '*.png' | wc -l) photos"
done
echo "you can delete the downloads/ folder now to free space"
