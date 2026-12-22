#!/bin/sh
# Renders a few screen states to docs/screens.png from the firmware's own drawing code.
# Run tools/hostsim/run.sh first (it builds the objects into /tmp/hostsim). Needs python3 + Pillow + DejaVu fonts.
set -e
cd "$(dirname "$0")/../../.."
AJ=${ARDUINOJSON:-$(ls -d .pio/libdeps/*/ArduinoJson/src 2>/dev/null | head -1)}
OUT=/tmp/screens; rm -rf $OUT; mkdir -p $OUT
FL="-std=gnu++17 -O0 -DARDUINO=10800 -DARDUINOJSON_ENABLE_ARDUINO_STRING=1 -DARDUINOJSON_ENABLE_PROGMEM=0
    -DARDUINOJSON_ENABLE_ARDUINO_STREAM=0 -DARDUINOJSON_ENABLE_ARDUINO_PRINT=0 -Itools/hostsim/stubs -Iinclude -Isrc -I$AJ"
g++ $FL tools/hostsim/screens/scene.cpp $(ls /tmp/hostsim/*.o | grep -v /test.o) -o $OUT/scene -lpthread
OUT=$OUT $OUT/scene
for f in $OUT/*.log; do python3 tools/hostsim/screens/draw.py $f ${f%.log}.png 0; done
python3 - <<PY
from PIL import Image
import glob
fs=sorted(glob.glob('$OUT/[0-9]*.png')); ims=[Image.open(f) for f in fs]
w,h=ims[0].size; g=Image.new('RGB',(w*4+30,h*2+10),(255,255,255))
for i,im in enumerate(ims): g.paste(im,((i%4)*(w+10),(i//4)*(h+10)))
g.save('docs/screens.png')
PY
echo docs/screens.png
