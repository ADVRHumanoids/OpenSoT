message("**** Creating target release_deb to generate .deb for ${PROJECT_NAME}, to use it type: make release_deb ****")
include (InstallRequiredSystemLibraries)

set(CPACK_PACKAGING_INSTALL_PREFIX "/opt/xbot" CACHE PATH "Deb package install prefix")
set(CPACK_GENERATOR "DEB")
set(CPACK_PACKAGE_NAME ${PROJECT_NAME})
set(CPACK_PACKAGE_VERSION ${PROJECT_VERSION})

set(CPACK_DEBIAN_PACKAGE_DEPENDS "xbot2_interface, matlogger2")

#set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS ON)
set(CPACK_DEBIAN_PACKAGE_GENERATE_SHLIBS ON)

set(CPACK_DEBIAN_PACKAGE_MAINTAINER "enrico.mingo@iit.it")
set(CPACK_DEBIAN_PACKAGE_DESCRIPTION "A Task Solving library with Constraints")

# architecture
find_program(DPKG_PROGRAM dpkg)
set(_arch "amd64")
if(DPKG_PROGRAM)
    execute_process(COMMAND ${DPKG_PROGRAM} --print-architecture
        OUTPUT_VARIABLE _arch OUTPUT_STRIP_TRAILING_WHITESPACE)
endif()
set(CPACK_DEBIAN_PACKAGE_ARCHITECTURE "${_arch}")

# short sha1 and commit date (uses .git as dir or file; empty if unavailable)
set(GIT_SHA1_SHORT "")
set(GIT_DATE "")
find_package(Git QUIET)
if(GIT_FOUND AND EXISTS "${CMAKE_SOURCE_DIR}/.git")
    execute_process(
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        COMMAND ${GIT_EXECUTABLE} log -1 "--pretty=format:%h"
        OUTPUT_VARIABLE GIT_SHA1_SHORT
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET)
    execute_process(
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        COMMAND ${CMAKE_COMMAND} -E env TZ=UTC
                ${GIT_EXECUTABLE} log -1 "--pretty=format:%cd" --date=format-local:%Y%m%dT%H%M%S
        OUTPUT_VARIABLE GIT_DATE
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET)
endif()

# distro codename (empty if lsb_release is missing)
set(LINUX_DISTRO_NAME "")
find_program(LSB_RELEASE_PROGRAM lsb_release)
if(LSB_RELEASE_PROGRAM)
    execute_process(COMMAND ${LSB_RELEASE_PROGRAM} -cs
        OUTPUT_VARIABLE LINUX_DISTRO_NAME OUTPUT_STRIP_TRAILING_WHITESPACE)
endif()

# debian version: 1.0.0+git<commit UTC time>.<sha>~<distro>
# (date first so versions order by time; sha only disambiguates)
set(_ver "${CPACK_PACKAGE_VERSION}")
if(GIT_SHA1_SHORT AND GIT_DATE)
    set(_ver "${_ver}+git${GIT_DATE}.${GIT_SHA1_SHORT}")
elseif(GIT_SHA1_SHORT)
    set(_ver "${_ver}+git${GIT_SHA1_SHORT}")
endif()
if(LINUX_DISTRO_NAME)
    set(_ver "${_ver}~${LINUX_DISTRO_NAME}")
endif()
set(CPACK_DEBIAN_PACKAGE_VERSION "${_ver}")
set(CPACK_PACKAGE_FILE_NAME "${CPACK_PACKAGE_NAME}_${_ver}_${_arch}")

message(STATUS "Will generate package '${CPACK_PACKAGE_FILE_NAME}.deb'")

include(CPack)

add_custom_target(release_deb
                  COMMAND "${CMAKE_CPACK_COMMAND}"
                  COMMENT "Generating .deb using Cpack"
                  DEPENDS ${PROJECT_NAME}
                  )
