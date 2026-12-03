add_library(phoxal_oak_stream STATIC "${PHOXAL_OAK_SHIM}")
target_link_libraries(phoxal_oak_stream PRIVATE depthai-core)

file(GENERATE OUTPUT "${CMAKE_BINARY_DIR}/phoxal-archives" CONTENT
"$<TARGET_FILE:phoxal_oak_stream>\n$<TARGET_FILE:depthai-core>\n$<TARGET_FILE:depthai-resources>\n$<TARGET_FILE:XLink>\n$<TARGET_FILE:BZip2::bz2>\n$<TARGET_FILE:archive_static>\n$<TARGET_FILE:lzma::lzma>\n$<TARGET_FILE:spdlog::spdlog>\n$<TARGET_FILE:ZLIB::zlib>\n")
