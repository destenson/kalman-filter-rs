#!/usr/bin/env bash
# Run a cargo command once for every combination of a list of features.
#
# Usage: feature-powerset.sh "<base features>" "<optional features>" -- <cargo args...>
#
# The base features (comma-separated, may be empty) are always on; every
# subset of the optional features (space-separated) is added in turn.
# `--no-default-features` and `--features` are passed to cargo for each run.
# Stops at the first failure and prints the combination that failed.
#
# If POWERSET_CLEAN_PACKAGE is set, `cargo clean -p <that package>` runs
# after each combination, so the package's own build outputs (test binaries
# for every combination add up to tens of gigabytes) do not fill the disk.
set -euo pipefail

base="$1"
read -r -a optional <<< "$2"
shift 2
if [ "${1:-}" = "--" ]; then shift; fi

n=${#optional[@]}
total=$((1 << n))
for ((mask = 0; mask < total; mask++)); do
  features="$base"
  for ((i = 0; i < n; i++)); do
    if (( (mask >> i) & 1 )); then
      features="${features:+$features,}${optional[i]}"
    fi
  done
  echo "::group::[$((mask + 1))/$total] --features '$features'"
  if ! cargo "$@" --no-default-features --features "$features"; then
    echo "::endgroup::"
    echo "::error::cargo $* failed with --no-default-features --features '$features'"
    exit 1
  fi
  if [ -n "${POWERSET_CLEAN_PACKAGE:-}" ]; then
    cargo clean --quiet -p "$POWERSET_CLEAN_PACKAGE"
  fi
  echo "::endgroup::"
done
echo "All $total combinations passed."
