#!/usr/bin/env bash
set -euo pipefail
export PATH="/c/Program Files/CMake/bin:/usr/bin:/bin:$PATH"
export CMAKE_POLICY_VERSION_MINIMUM=3.5
cd /c/Users/futur/git/openmw-vr/MSVC2022_64
cmake .. \
  -G "Visual Studio 17 2022" -A x64 \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
  -DOPENMW_LTO_BUILD=True \
  -DCMAKE_TOOLCHAIN_FILE="C:/Users/futur/git/openmw-vr/deps/vcpkg-x64-windows-2022-2026-02-24/scripts/buildsystems/vcpkg.cmake" \
  -DLuaJit_INCLUDE_DIR="C:/Users/futur/git/openmw-vr/deps/vcpkg-x64-windows-2022-2026-02-24/installed/x64-windows/include/luajit" \
  -DLuaJit_LIBRARY="C:/Users/futur/git/openmw-vr/deps/vcpkg-x64-windows-2022-2026-02-24/installed/x64-windows/lib/lua51.lib" \
  -DCMAKE_PREFIX_PATH="C:/Users/futur/git/openmw-vr/MSVC2022_64/deps/Qt/6.6.3/msvc2019_64" \
  -DOPENMW_MP_BUILD=on \
  -DCMAKE_INSTALL_PREFIX=. \
  -DOPENMW_USE_SYSTEM_SQLITE3=OFF \
  -DOPENMW_USE_SYSTEM_YAML_CPP=OFF
echo "CMAKE CONFIGURE OK"
