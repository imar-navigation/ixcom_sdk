
include_directories(
    ../include)
set(src
    ../src/crc16.cpp
    ../src/ixcom.cpp
    ../src/tcp_client.cpp
    ../src/xcom_parser.cpp
)
add_library(xcom ${src})
#target_include_directories(xcom PUBLIC
#        ${CMAKE_CURRENT_LIST_DIR}/include/
#)
add_executable(ixcom_client_src_build xcom_client.cpp
               ${src})
add_executable(ixcom_client_lib_build xcom_client.cpp)
target_link_libraries(ixcom_client_lib_build PRIVATE xcom)
