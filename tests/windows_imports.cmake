# Fails when BINARY needs a DLL that neither Windows nor its own folder has.
# The VC++ runtime counts as missing even when found: this machine has it installed, a user's PC may not.
file(GET_RUNTIME_DEPENDENCIES LIBRARIES "${BINARY}"
    RESOLVED_DEPENDENCIES_VAR found UNRESOLVED_DEPENDENCIES_VAR missing
    PRE_EXCLUDE_REGEXES "^(api|ext)-ms-"
    POST_INCLUDE_REGEXES "[/\\](msvcp|vcruntime|concrt|vcomp)[0-9][^/\\]*$"
    POST_EXCLUDE_REGEXES "[/\\][Ss]ystem32[/\\]")
cmake_path(GET BINARY PARENT_PATH shipped)
list(FILTER found EXCLUDE REGEX "^${shipped}/")
if(found OR missing)
    message(FATAL_ERROR "${BINARY} needs DLLs that are not shipped: ${found} ${missing}")
endif()
message(STATUS "${BINARY} needs only Windows and what it ships")
