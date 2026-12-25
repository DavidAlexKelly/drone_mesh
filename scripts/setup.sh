#!/usr/bin/env bash
# Downloads and builds everything DroneMesh needs. Safe to run again: finished steps are quick.
#
#   scripts/setup.sh                 everything
#   scripts/setup.sh --no-ns3        skip ns-3 (mesh scenarios will not run)
#   scripts/setup.sh --no-ardupilot  skip ArduPilot (only "path" vehicles will run)
set -euo pipefail
cd "$(dirname "$0")/.."
root=$PWD

ARDUPILOT_TAG=Copter-4.7.3
NS3_TAG=ns-3.49

want_ns3=1 want_ap=1
for a in "$@"; do
  case $a in
    --no-ns3) want_ns3=0 ;;
    --no-ardupilot) want_ap=0 ;;
    *) echo "Unknown option $a" >&2; exit 2 ;;
  esac
done
say() { printf '\n== %s\n' "$*"; }
need() { command -v "$1" >/dev/null || { echo "Missing: $1. $2" >&2; exit 1; }; }

case $root in *" "*) echo "Please move this folder to a path without spaces; ArduPilot's build needs that." >&2; exit 1 ;; esac

if [ "$(uname)" = Darwin ]; then
  xcode-select -p >/dev/null 2>&1 || { echo "Run this first, then try again:  xcode-select --install" >&2; exit 1; }
  need brew "Install Homebrew from https://brew.sh"
  for p in cmake ninja; do command -v $p >/dev/null || brew install $p; done
fi
need git "Install git"
need cargo "Install Rust from https://rustup.rs, then open a new terminal"
mkdir -p external/bin

fetch() { # url tag folder
  if [ ! -d "external/$3/.git" ]; then
    say "Downloading $3 ($2)"
    git clone --quiet --depth 1 --branch "$2" -c advice.detachedHead=false "$1" "external/$3"
  fi
  git -C "external/$3" tag --points-at HEAD | grep -qx "$2" ||
    echo "Note: external/$3 is not at $2, the version this was tested with."
}

if [ $want_ap = 1 ]; then
  fetch https://github.com/ArduPilot/ardupilot.git $ARDUPILOT_TAG ardupilot
  say "Preparing ArduPilot"
  git -C external/ardupilot submodule update --quiet --init --recursive --depth 1 \
    modules/waf modules/mavlink modules/DroneCAN modules/littlefs modules/lwip modules/gsoap
  # ArduPilot's build scripts need a few Python packages. They stay in this folder.
  if [ ! -x external/python/bin/python3 ]; then
    py=python3
    for v in 3.13 3.12 3.11; do command -v python$v >/dev/null && { py=python$v; break; }; done
    $py -m venv external/python
  fi
  external/python/bin/python3 -m pip install --quiet --upgrade pip setuptools \
    empy==3.3.4 pexpect future dronecan pymavlink
  say "Building ArduPilot (several minutes the first time)"
  (
    cd external/ardupilot
    export PATH="$root/external/python/bin:$PATH"
    ./waf configure --board sitl >"$root/external/ardupilot-build.log" 2>&1 &&
      ./waf copter >>"$root/external/ardupilot-build.log" 2>&1
  ) || { tail -40 external/ardupilot-build.log; echo "ArduPilot failed to build. Full log: external/ardupilot-build.log" >&2; exit 1; }
fi

if [ $want_ns3 = 1 ]; then
  fetch https://github.com/nsnam/ns-3-dev-git.git $NS3_TAG ns-3
  scripts/build-ns3-adapter.sh
fi

say "Building DroneMesh"
cargo build --release

{
  for p in ardupilot ns-3; do
    [ -d external/$p/.git ] && echo "$p $(git -C external/$p rev-parse HEAD) $(git -C external/$p tag --points-at HEAD | tr '\n' ' ')"
  done
  cargo --version
  uname -srm
} >external/VERSIONS || true
say "Ready. Try:  target/release/dronemesh run scenarios/01-quick-start.toml"
