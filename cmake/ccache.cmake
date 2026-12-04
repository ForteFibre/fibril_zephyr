# SPDX-License-Identifier: Apache-2.0
#
# Make the ccache that Zephyr puts in front of the compiler actually cache.
#
# Zephyr's cmake/modules/ccache.cmake launches every compile through a bare
# `ccache` when one is installed. With the Zephyr SDK that caches nothing:
# picolibc adds `-specs=picolibc.specs`, ccache looks for that file relative to
# the working directory, does not find it, and gives up on every compile as
# "bad compiler arguments". Zephyr's own CI works around this with
# CCACHE_IGNOREOPTIONS (.github/workflows/twister.yaml); this does the same for
# a local `west build`, and makes the cache shareable between west topdirs:
#
#   CCACHE_IGNOREOPTIONS  -specs=* --specs=*, as Zephyr's CI does.
#   CCACHE_BASEDIR        the west topdir. Paths inside it are hashed relative
#                         to the build directory, so two topdirs holding the
#                         same tree (a worktree per piece of work) share
#                         results when their build directories sit at the same
#                         place in each.
#   -fdebug-prefix-map    <build dir>=<the build dir relative to where
#                         `west build` ran>, `build` by default, so the
#                         working directory ccache hashes, and the
#                         DW_AT_comp_dir it caches, are the same in every
#                         topdir. A debugger started where `west build` ran
#                         (as `west debug` is) finds the sources; elsewhere,
#                         point it at the build directory
#                         (gdb: `directory <build dir>`).
#
# Settings already in the environment win, so a ccache.conf or CCACHE_*
# variable of the user's own is not overridden.
# -DFIBRIL_CCACHE_TUNING=OFF leaves Zephyr's launcher as it is.

option(FIBRIL_CCACHE_TUNING "Configure ccache so that it caches Zephyr SDK builds" ON)

get_property(_fibril_launcher GLOBAL PROPERTY RULE_LAUNCH_COMPILE)
if(NOT FIBRIL_CCACHE_TUNING OR NOT _fibril_launcher STREQUAL "ccache")
  return()
endif()

set(_fibril_ccache_env "")

set(_fibril_ignore "-specs=* --specs=*")
if(DEFINED ENV{CCACHE_IGNOREOPTIONS} AND NOT "$ENV{CCACHE_IGNOREOPTIONS}" STREQUAL "")
  set(_fibril_ignore "$ENV{CCACHE_IGNOREOPTIONS} ${_fibril_ignore}")
endif()
list(APPEND _fibril_ccache_env "CCACHE_IGNOREOPTIONS=${_fibril_ignore}")

if(WEST_TOPDIR AND NOT DEFINED ENV{CCACHE_BASEDIR})
  list(APPEND _fibril_ccache_env "CCACHE_BASEDIR=${WEST_TOPDIR}")
  # Fixed at the first configure: a later re-run from another directory must
  # not change every compile command and so rebuild everything.
  if(NOT DEFINED FIBRIL_DEBUG_COMP_DIR)
    set(_fibril_comp_dir ".")
    if(DEFINED ENV{PWD} AND IS_ABSOLUTE "$ENV{PWD}")
      file(RELATIVE_PATH _fibril_comp_dir "$ENV{PWD}" "${CMAKE_BINARY_DIR}")
      if(_fibril_comp_dir STREQUAL "")
        set(_fibril_comp_dir ".")
      endif()
    endif()
    set(FIBRIL_DEBUG_COMP_DIR "${_fibril_comp_dir}" CACHE INTERNAL
      "DW_AT_comp_dir of the image, relative to where west build first ran")
  endif()
  zephyr_compile_options(-fdebug-prefix-map=${CMAKE_BINARY_DIR}=${FIBRIL_DEBUG_COMP_DIR})
endif()

# Through `cmake -E env` rather than ccache's own KEY=VALUE arguments, which
# older ccache releases do not take. The launcher is pasted into the command
# line as text, so each assignment is quoted: the ignore list has spaces and
# globs.
list(TRANSFORM _fibril_ccache_env PREPEND "\"")
list(TRANSFORM _fibril_ccache_env APPEND "\"")
string(JOIN " " _fibril_ccache_env ${_fibril_ccache_env})
set_property(GLOBAL PROPERTY RULE_LAUNCH_COMPILE
  "\"${CMAKE_COMMAND}\" -E env ${_fibril_ccache_env} ccache")
