#!/bin/bash
echo "DEBUG: Running pnc.sh"

build_install=${PROJECT_LOCAL_DEPENDENCY}/${TARGET_ENV_TYPE}/${BUILD_TYPE,,}
[ -d ${build_install} ] && rm -rf ${build_install}
mkdir -p ${build_install}

# Change build directory to match what build.sh expects (pavaro_alog/build)
build_dir="${PROJECT_ROOT_DIR}/build/pavaro_alog/build"
mkdir -p ${build_dir}
cd ${build_dir} && cmake ${gcmake_options} -DCMAKE_BUILD_TYPE=${BUILD_TYPE} \
    -DCMAKE_INSTALL_PREFIX=${build_install} ${PROJECT_ROOT_DIR} && \
    ${GUSE_COVERITY_MAKE} make -j${COMPILE_CORE} ${USER_COMPILE_FLAGS} install
if [ $? -ne 0 ]; then
    echo "build failed"
    exit -1
fi
return 0
