#!/usr/bin/env bash
# Builds the Go simulation core as a C shared library and copies it, with
# its headers, into the Unreal plugin's ThirdParty folder.
#
#   scripts/build_lib.sh            # host platform
#   GOOS=linux GOARCH=amd64 CC=... scripts/build_lib.sh   # cross (needs a C cross compiler)
#
# Windows: run from a shell with a MinGW-w64 gcc on PATH (cgo needs gcc);
# the produced openroad.dll is loaded at runtime, so no MSVC import library
# is required.
set -euo pipefail
cd "$(dirname "$0")/../sim"

GOOS=${GOOS:-$(go env GOOS)}
GOARCH=${GOARCH:-$(go env GOARCH)}
case "$GOOS" in
  darwin)  LIB=libopenroad.dylib; PLAT=Mac ;;
  linux)   LIB=libopenroad.so;    PLAT=Linux ;;
  windows) LIB=openroad.dll;      PLAT=Win64 ;;
  *) echo "unsupported GOOS $GOOS"; exit 1 ;;
esac

OUT=../build/$PLAT
mkdir -p "$OUT"
EXTRA=()
if [ "$GOOS" = darwin ]; then
  # Give the dylib a relocatable install name so UE can load it from the plugin.
  EXTRA=(-ldflags "-extldflags=-Wl,-install_name,@rpath/$LIB")
fi
CGO_ENABLED=1 GOOS=$GOOS GOARCH=$GOARCH go build -trimpath -buildmode=c-shared "${EXTRA[@]}" -o "$OUT/$LIB" ./capi
rm -f "$OUT/${LIB%.*}.h" # cgo's generated header; openroad.h is the public one
cp capi/openroad.h capi/openroad_types.h "$OUT/"

DEST=../unreal/OpenRoad/Plugins/OpenRoadSim/Source/ThirdParty/OpenRoadLib
mkdir -p "$DEST/include" "$DEST/$PLAT"
cp capi/openroad.h capi/openroad_types.h "$DEST/include/"
cp "$OUT/$LIB" "$DEST/$PLAT/"
echo "built $OUT/$LIB and installed into $DEST/$PLAT"
