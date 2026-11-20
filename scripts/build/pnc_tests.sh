#!/bin/bash
# build.sh -T runner override for pnc: only planning-labelled gtest cases.
# safety_guardian's add_test binaries are EXCLUDE_FROM_ALL and never built by -U.
# -L is a regex; every planning test binary is labelled planning_<area>_test.

pnc_ut_main() {
    if [[ -n "${PROJECT_LOCAL_THRLIB:-}" && -n "${TARGET_DESTDIR:-}" ]]; then
        local d
        for d in "${PROJECT_LOCAL_THRLIB}/${TARGET_DESTDIR}"/*/lib; do
            [[ -d "${d}" ]] && export LD_LIBRARY_PATH="${d}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
        done
    fi
    ut_run_ctest --output-on-failure -L planning
}

pnc_ut_main
