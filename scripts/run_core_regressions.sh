#!/usr/bin/env bash
# Run the same standalone C++14 checks as GitHub Actions; no ROS needed.
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
build_dir="$(mktemp -d "${TMPDIR:-/tmp}/igo-core-regressions.XXXXXXXX")"
trap 'rm -rf -- "$build_dir"' EXIT
cd "$repo_root"

compiler="${CXX:-c++}"
"$compiler" -std=c++14 -O2 -Iinclude -c src/core.cpp -o "$build_dir/core.o"
for test in rotated_contact footprint_contact_probe scenarios; do
  "$compiler" -std=c++14 -O2 -Iinclude "test/$test.cpp" "$build_dir/core.o" -o "$build_dir/$test"
done

"$build_dir/rotated_contact"
"$build_dir/footprint_contact_probe" > "$build_dir/contacts.csv"
if ! grep -Fx 'matrix,3888,0,0' "$build_dir/contacts.csv"; then
  echo 'Unexpected axis-aligned footprint result:' >&2
  grep '^matrix,' "$build_dir/contacts.csv" >&2 || true
  exit 1
fi
"$build_dir/scenarios"
