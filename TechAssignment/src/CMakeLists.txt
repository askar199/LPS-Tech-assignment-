add_library(LaserHeadLib STATIC
    SensorMeas.cpp
    LaserHeadLogic.cpp
)
target_include_directories(LaserHeadLib PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)
