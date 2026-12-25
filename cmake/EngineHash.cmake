# Writes ENGINE_HASH_HEADER with one hash over the sources that decide what a load-time probe answers, so a sheet's
# compiled block goes stale by itself when the engine changes. Line endings do not count: Windows checks out CRLF.
file(GLOB_RECURSE sources RELATIVE "${SOURCE_DIR}" "${SOURCE_DIR}/wdf/*" "${SOURCE_DIR}/devices/*" "${SOURCE_DIR}/spice/*")
list(SORT sources)
set(hashes "")
foreach(source IN LISTS sources)
    file(READ "${SOURCE_DIR}/${source}" text)
    string(REPLACE "\r" "" text "${text}")
    string(SHA256 hash "${text}")
    string(APPEND hashes "${source} ${hash}\n")
endforeach()
string(SHA256 hash "${hashes}")
string(SUBSTRING "${hash}" 0 16 hash)
file(WRITE "${ENGINE_HASH_HEADER}" "#define LIVEWDF_ENGINE_HASH \"cd4954f8368e3baa\"\n")
