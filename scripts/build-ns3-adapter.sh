#!/usr/bin/env bash
# Builds ns3-adapter/ against external/ns-3. Run again after changing the adapter.
set -euo pipefail
cd "$(dirname "$0")/.."
root=$PWD
log=$root/external/ns3-build.log
mkdir -p external/bin
cp ns3-adapter/dronemesh-ns3.cc external/ns-3/scratch/
cd external/ns-3
printf '\n== Building ns-3 and the adapter (several minutes the first time)\n'
{
  if [ ! -f .dronemesh-configured ]; then
    ./ns3 configure --build-profile=optimized -G Ninja \
      --enable-modules=core,network,internet,mobility,propagation,olsr,wifi
    touch .dronemesh-configured
  fi
  ./ns3 build -j "$(getconf _NPROCESSORS_ONLN)"
} >"$log" 2>&1 || { tail -40 "$log"; echo "ns-3 failed to build. Full log: $log" >&2; exit 1; }
program=$(find "$PWD/build/scratch" -type f -name '*dronemesh-ns3*' -perm -u+x | head -1)
[ -n "$program" ] || { echo "The adapter was not produced. See $log" >&2; exit 1; }
ln -sf "$program" "$root/external/bin/dronemesh-ns3"
"$program" --exponent=2 --lossAt=100 >/dev/null
