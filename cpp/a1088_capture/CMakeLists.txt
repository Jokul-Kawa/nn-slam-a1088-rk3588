set(CARINA_SDK_DIR "${CMAKE_CURRENT_LIST_DIR}/../../carina_SDK_2.5.13/Ubuntu20.04/x86_64" CACHE PATH "Carina A1088 SDK directory")
find_package(OpenCV REQUIRED COMPONENTS core highgui imgproc)

add_library(a1088_capture_core
  src/callback_state.cpp
  src/dataset_writer.cpp
)

target_include_directories(a1088_capture_core PUBLIC
  include
  "${CARINA_SDK_DIR}/include"
)

target_link_directories(a1088_capture_core PUBLIC "${CARINA_SDK_DIR}/lib")
target_link_libraries(a1088_capture_core PUBLIC
  pthread
)

set_target_properties(a1088_capture_core PROPERTIES
  BUILD_RPATH "${CARINA_SDK_DIR}/lib"
)

add_executable(a1088_smoke_test src/a1088_smoke_test.cpp)
target_link_libraries(a1088_smoke_test PRIVATE a1088_capture_core dl)

add_executable(a1088_capture src/a1088_capture.cpp)
target_link_libraries(a1088_capture PRIVATE a1088_capture_core dl ${OpenCV_LIBS})
