# Warning, sanitizer and portability policy for project-owned targets (never third-party).
#   rso_apply_policy(<target>)    base warnings, warnings-as-errors        (tests, tools)
#   rso_strict_policy(<target>)   + implicit-conversion warnings           (production code)
#   rso_firmware_policy(<target>) strict + firmware-core definitions       (firmware/, protocol/)

function(rso_apply_policy target)
  if(MSVC)
    # /W4 already reports narrowing conversions (C4244, C4267) and signed/unsigned mismatch.
    target_compile_options(${target} PRIVATE /W4 /permissive- /utf-8 /Zc:preprocessor)
    if(RSO_WERROR)
      target_compile_options(${target} PRIVATE /WX)
    endif()
  else()
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
    if(RSO_WERROR)
      target_compile_options(${target} PRIVATE -Werror)
    endif()
  endif()
endfunction()

function(rso_strict_policy target)
  rso_apply_policy(${target})
  if(NOT MSVC)
    target_compile_options(${target} PRIVATE
      -Wconversion -Wsign-conversion -Wdouble-promotion -Wcast-align -Wformat=2 -Wundef)
  endif()
endfunction()

function(rso_firmware_policy target)
  rso_strict_policy(${target})
  target_compile_definitions(${target} PRIVATE RSO_FIRMWARE_CORE=1)
endfunction()

# Sanitizers apply to EVERY target in the build (including GoogleTest): MSVC's STL container
# annotations make instrumented and non-instrumented objects fail to link (LNK2038/LNK1319).
if(RSO_SANITIZE)
  if(MSVC)
    add_compile_options(/fsanitize=address /Zi)
    add_link_options(/INCREMENTAL:NO)
  else()
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer
                        -fno-sanitize-recover=all)
    add_link_options(-fsanitize=address,undefined)
  endif()
endif()
