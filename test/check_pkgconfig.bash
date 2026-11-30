#!/bin/bash
# Builds and runs a test program with the flags of the installed traversability_generator3d.pc
# only, as Rock packages (e.g. orogen typekits) use the library.
#
# Usage: check_pkgconfig.bash <staging prefix> <dependencies prefix> <test source> [extra flags]
set -e
stage=$1
deps=$2
source=$3
shift 3

export PKG_CONFIG_PATH=$stage/lib/pkgconfig:$deps/lib/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}
export LD_LIBRARY_PATH=$stage/lib:$deps/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}

flags=$(pkg-config --cflags --libs traversability_generator3d)
echo "$flags"
# utilrb (used by orogen) rejects a standalone -I
if [[ " $flags " == *" -I "* ]]; then
    echo "-I without directory in traversability_generator3d.pc" >&2
    exit 1
fi

out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
${CXX:-c++} "$source" -o "$out/test" $flags "$@"
"$out/test"
