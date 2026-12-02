#!/bin/sh
set -eu
repo_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
bin_path="${TMPDIR:-/tmp}/apps_logic_test"
${CC:-cc} -std=c11 -Wall -Wextra -Werror \
  -I"$repo_dir/Core/Inc" \
  "$repo_dir/Core/Src/apps_logic.c" \
  "$repo_dir/tests/apps_logic_test.c" \
  -o "$bin_path"
"$bin_path"
