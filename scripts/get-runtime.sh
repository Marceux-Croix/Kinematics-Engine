#!/bin/sh
# Puts the library that runs the neural tracker in models/locotrack (macOS and Linux).
# It is ONNX Runtime from Microsoft, MIT License. Needed once; after that no network.
set -eu
version=1.23.2
case "$(uname -s)-$(uname -m)" in
  Darwin-arm64) name=osx-arm64; sum=b4d513ab2b26f088c66891dbbc1408166708773d7cc4163de7bdca0e9bbb7856 ;;
  Darwin-x86_64) name=osx-x86_64; sum=d10359e16347b57d9959f7e80a225a5b4a66ed7d7e007274a15cae86836485a6 ;;
  Linux-x86_64) name=linux-x64; sum=1fa4dcaef22f6f7d5cd81b28c2800414350c10116f5fdd46a2160082551c5f9b ;;
  Linux-aarch64) name=linux-aarch64; sum=7c63c73560ed76b1fac6cff8204ffe34fe180e70d6582b5332ec094810241e5c ;;
  *) echo "There is no ready library for this computer. The program uses the engine that is built in."; exit 1 ;;
esac
folder="$(cd "$(dirname "$0")/.." && pwd)/models/locotrack"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
curl -sSfL -o "$work/runtime.tgz" \
  "https://github.com/microsoft/onnxruntime/releases/download/v$version/onnxruntime-$name-$version.tgz"
if command -v sha256sum >/dev/null; then found="$(sha256sum "$work/runtime.tgz")"
else found="$(shasum -a 256 "$work/runtime.tgz")"; fi
[ "${found%% *}" = "$sum" ] || { echo "The file is not the expected one. Nothing was installed."; exit 1; }
tar xzf "$work/runtime.tgz" -C "$work"
for library in "$work"/onnxruntime-*/lib/libonnxruntime.dylib "$work"/onnxruntime-*/lib/libonnxruntime.so; do
  [ -e "$library" ] && cp -L "$library" "$folder/"
done
echo "Ready: $folder"
