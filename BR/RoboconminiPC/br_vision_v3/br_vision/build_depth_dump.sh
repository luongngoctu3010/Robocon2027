#!/bin/bash
# Bien dich depth_dump:  ./build_depth_dump.sh <thu muc OpenNI_2.3.0.86_..._linux>
SDK="${1:?Cach dung: ./build_depth_dump.sh <thu muc SDK Orbbec>}"
cd "$(dirname "$0")"
g++ -O2 -o depth_dump depth_dump.cpp -I"$SDK/sdk/Include" -L"$SDK/sdk/libs" -lOpenNI2 -Wl,-rpath,"$SDK/sdk/libs" \
  && echo "Bien dich xong: $(pwd)/depth_dump"
