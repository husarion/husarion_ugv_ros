# Copyright 2024 Husarion S.A.
#
# Licensed under the Apache License, Version 2.0 (the "License"); you may not
# use this file except in compliance with the License. You may obtain a copy of
# the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the
# License for the specific language governing permissions and limitations under
# the License.

include(ExternalProject)

set(DEPENDENCIES ep_liblely ep_libgpiod)

file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/ep_liblely/include)
ExternalProject_Add(
  ep_liblely
  SOURCE_DIR ${CMAKE_CURRENT_BINARY_DIR}/ep_liblely/upstream
  INSTALL_DIR ${CMAKE_INSTALL_PREFIX}
  GIT_REPOSITORY https://gitlab.com/lely_industries/lely-core.git
  GIT_TAG v2.3.3
  PREFIX ${CMAKE_CURRENT_BINARY_DIR}/ep_liblely
  # Skipped when already applied, so a re-configure does not fail. Check that
  # the patch still applies when GIT_TAG changes. Upstream:
  # https://gitlab.com/lely_industries/lely-core/-/merge_requests/153
  PATCH_COMMAND
    sh -c
    "git apply --reverse --check '${PROJECT_SOURCE_DIR}/patches/lely-loop-driver-teardown-throw.patch' 2>/dev/null || git apply '${PROJECT_SOURCE_DIR}/patches/lely-loop-driver-teardown-throw.patch'"
  CONFIGURE_COMMAND autoreconf -i <SOURCE_DIR>
  # lely 2.3.3 is C17 code: GCC 15 defaults to C23, which drops ATOMIC_VAR_INIT,
  # and turns a 64-char table in print.c into a NUL-truncation error.
  COMMAND
    env "CFLAGS=-DNDEBUG -std=gnu17 -Wno-unterminated-string-initialization"
    CXXFLAGS=-DNDEBUG <SOURCE_DIR>/configure --prefix=<INSTALL_DIR>
    --disable-python --disable-tests --disable-static
  BUILD_COMMAND $(MAKE) -C <BINARY_DIR>
  INSTALL_COMMAND make install INSTALL_PREFIX=<INSTALL_DIR>)

file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/ep_libgpiod/include)
ExternalProject_Add(
  ep_libgpiod
  # v2.0.2 from the maintainer's GitHub mirror, the same tree as the
  # git.kernel.org tag: the GitHub arm64 runners cannot reach git.kernel.org,
  # and the mirror no longer has the v2.0.x branch to clone.
  URL https://github.com/brgl/libgpiod/archive/9068bb08dc3bf183eee6de2577ad266fe6b8f434.tar.gz
  URL_HASH
    SHA256=c092a2dea6a23a24d8534be07460302c527e81e42fa437e2633c04b091700315
  PREFIX ${CMAKE_CURRENT_BINARY_DIR}/ep_libgpiod
  INSTALL_DIR ${CMAKE_INSTALL_PREFIX}
  CONFIGURE_COMMAND
    sh -c
    "<SOURCE_DIR>/autogen.sh --prefix=<INSTALL_DIR> --enable-tools=no --enable-bindings-cxx"
  BUILD_COMMAND make -j ${N}
  INSTALL_COMMAND make install INSTALL_PREFIX=<INSTALL_DIR>
  BUILD_IN_SOURCE 1)

ExternalProject_Add(
  ep_husarion_ugv_hardware_interfaces
  DEPENDS ${DEPENDENCIES}
  SOURCE_DIR ${PROJECT_SOURCE_DIR}
  CMAKE_ARGS -DUSE_SUPERBUILD=OFF
  INSTALL_COMMAND ""
  BINARY_DIR ${CMAKE_CURRENT_BINARY_DIR})
