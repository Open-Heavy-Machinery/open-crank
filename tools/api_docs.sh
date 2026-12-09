#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# Generates open-crank's API reference from the contract's headers
# (docs/api.md) with Doxygen (docs/api-reference/Doxyfile), and fails if
# anything there is undocumented or a comment is malformed: every warning is
# an error. The contexts' fields are not contract and are left out.
#
# Usage:
#   tools/api_docs.sh [OUT]    OUT defaults to build/api; the HTML is OUT/html/index.html
#
# Doxygen comes from tools/doxygen.sh (pinned, in ~/.cache), installed if missing.
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
out=${1:-$root/build/api}
case $out in /*) ;; *) out=$PWD/$out ;; esac

eval "$("$root/tools/doxygen.sh")"
want=$(sed -n 's/^DOXYGEN_VERSION=//p' "$root/tools/doxygen.sh")
have=$(doxygen --version | cut -d' ' -f1)
if [[ $have != "$want" ]]; then
    echo "api_docs.sh: doxygen is $have; the warnings are checked with $want" >&2
    exit 2
fi

version=$(sed -n 's/^#define OC_VERSION_STRING "\(.*\)".*/\1/p' "$root/portable/j1939/include/opencrank/version.h")
rm -rf "$out"
mkdir -p "$out"
cd "$root"
status=0
OC_API_OUT="$out" OC_API_VERSION="$version" doxygen docs/api-reference/Doxyfile || status=$?
if [[ -s $out/warnings.log ]]; then
    sed "s|$root/||" "$out/warnings.log" >&2
    echo "api_docs.sh: the API has undocumented symbols or malformed comments (above)" >&2
    exit 1
fi
if [[ $status != 0 ]]; then
    echo "api_docs.sh: doxygen failed ($status)" >&2
    exit 1
fi
echo "api_docs.sh: open-crank $version, every symbol documented; $out/html/index.html" >&2
