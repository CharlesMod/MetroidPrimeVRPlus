cmake_minimum_required(VERSION 3.22)
project(primevr_quest_client LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(PRIMEVR_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../engine")

set(PRIMEVR_QUEST_SOURCES
    src/atw_reprojector.cpp
    src/av1_decoder.cpp
    src/quest_session.cpp
    "${PRIMEVR_ENGINE_DIR}/stream_protocol/packetizer.cpp"
    "${PRIMEVR_ENGINE_DIR}/stream_protocol/udp_transport.cpp"
)

if(ANDROID)
    add_library(primevr_quest SHARED ${PRIMEVR_QUEST_SOURCES})

    target_include_directories(primevr_quest PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
        "${PRIMEVR_ENGINE_DIR}"
    )

    target_compile_options(primevr_quest PRIVATE
        -O3
        -Wall
        -Wextra
        -Wpedantic
        -fvisibility=hidden
    )

    find_library(ANDROID_LIB android REQUIRED)
    find_library(LOG_LIB log REQUIRED)
    find_library(MEDIANDK_LIB mediandk REQUIRED)
    find_library(EGL_LIB EGL REQUIRED)
    find_library(GLESV3_LIB GLESv3 REQUIRED)

    target_link_libraries(primevr_quest PRIVATE
        ${ANDROID_LIB}
        ${LOG_LIB}
        ${MEDIANDK_LIB}
        ${EGL_LIB}
        ${GLESV3_LIB}
    )
else()
    # Host-side static library + unit test target for Linux/desktop verification.
    add_library(primevr_quest_host STATIC ${PRIMEVR_QUEST_SOURCES})

    target_include_directories(primevr_quest_host PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
        "${PRIMEVR_ENGINE_DIR}"
    )

    target_compile_options(primevr_quest_host PRIVATE
        -O2
        -Wall
        -Wextra
        -Wpedantic
    )

    add_executable(quest_client_test tests/quest_client_test.cpp)
    target_link_libraries(quest_client_test PRIVATE primevr_quest_host)
    target_compile_options(quest_client_test PRIVATE
        -O2
        -Wall
        -Wextra
        -Wpedantic
    )
endif()
