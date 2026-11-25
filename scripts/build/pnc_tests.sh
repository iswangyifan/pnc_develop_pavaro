#!/bin/bash
# build.sh -T runner override for pnc: planning + control + safety_guardian gtest cases.
# Modules register their tests under BUILD_TEST=ON.
# -L is a regex; every planning test binary is labelled planning_<area>_test,
# control binaries carry control/<area> labels,
# and every safety_guardian binary carries the safety_guardian label.

pnc_ut_main() {
    if [[ -n "${PROJECT_LOCAL_THRLIB:-}" && -n "${TARGET_DESTDIR:-}" ]]; then
        local d
        for d in "${PROJECT_LOCAL_THRLIB}/${TARGET_DESTDIR}"/*/lib; do
            [[ -d "${d}" ]] && export LD_LIBRARY_PATH="${d}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
        done
    fi
    ut_run_ctest --output-on-failure -L "(planning|control|safety_guardian)" -LE "known_failure"
}

pnc_ut_main
