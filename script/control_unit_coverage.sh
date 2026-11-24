#!/bin/bash
set -euo pipefail

BUILD_DIR="${1:-${PNC_BUILD_DIR:-build/pavaro_alog/build}}"
COVERAGE_DIR="${2:-coverage/control}"

if ! command -v gcov >/dev/null 2>&1; then
  echo "gcov not found" >&2
  exit 1
fi

cmake --build "${BUILD_DIR}" --target control_unit_tests -- -j5

TEST_BIN="${BUILD_DIR}/modules/control/control_unit_tests"
if [[ ! -x "${TEST_BIN}" ]]; then
  TEST_BIN="${BUILD_DIR}/control_unit_tests"
fi
if [[ ! -x "${TEST_BIN}" ]]; then
  echo "control_unit_tests binary not found: ${TEST_BIN}" >&2
  exit 1
fi

"${TEST_BIN}"
mkdir -p "${COVERAGE_DIR}"

gcda_count=0
while IFS= read -r gcda; do
  gcda_count=$((gcda_count + 1))
  (
    cd "${COVERAGE_DIR}"
    gcov -b -c -o "$(dirname "/${gcda}")" "/${gcda}"
  )
done < <(find "${BUILD_DIR}" -type f -name '*.gcda' -print)

if [[ ${gcda_count} -eq 0 ]]; then
  echo "No gcda coverage data found under ${BUILD_DIR}" >&2
  exit 1
fi

python3 - "${COVERAGE_DIR}" <<'PY'
import glob
import os
import re
import sys

root = sys.argv[1]
line_total = line_hit = 0
function_total = function_hit = 0
branch_total = branch_hit = 0

for path in glob.glob(os.path.join(root, "*.gcov")):
    source = ""
    with open(path, "r", encoding="utf-8", errors="replace") as stream:
        first = stream.readline()
        match = re.search(r"Source:(.+)$", first)
        if match:
            source = match.group(1).strip()
    if not source.startswith("/workspace/modules/control/"):
        continue
    if not source.endswith(".cc"):
        continue
    if source.endswith("_test.cc"):
        continue
    with open(path, "r", encoding="utf-8", errors="replace") as stream:
        for raw in stream:
            line = raw.rstrip("\n")
            if not line:
                continue
            fields = line.split(":", 2)
            prefix = fields[0].strip()
            if len(fields) >= 2 and fields[1].strip().isdigit():
                if prefix == "-":
                    continue
                line_total += 1
                if prefix.isdigit() and int(prefix) > 0:
                    line_hit += 1
            elif "function " in line and " called " in line:
                function_total += 1
                match = re.search(r" called (\d+) ", line)
                if match and int(match.group(1)) > 0:
                    function_hit += 1
            elif line.startswith("branch "):
                branch_total += 1
                if "taken 0%" not in line and "never executed" not in line:
                    branch_hit += 1

def pct(hit, total):
    return 100.0 * hit / total if total else 100.0

print("Control gcov summary")
print("Lines:     {:d}/{:d} ({:.2f}%)".format(line_hit, line_total, pct(line_hit, line_total)))
print("Functions: {:d}/{:d} ({:.2f}%)".format(function_hit, function_total, pct(function_hit, function_total)))
print("Branches:  {:d}/{:d} ({:.2f}%)".format(branch_hit, branch_total, pct(branch_hit, branch_total)))
PY
