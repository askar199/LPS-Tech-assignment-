add_executable(LaserHeadTests LaserHeadLogicTest.cpp)
target_link_libraries(LaserHeadTests PRIVATE LaserHeadLib)

foreach(test_name IN ITEMS ValidDistance Boundaries InvalidDistance
        EStop Timeout InvalidCurrent Priority StuckSensor NoisySensor
        SmoothChange Recovery HistoryReset)
    add_test(NAME ${test_name} COMMAND LaserHeadTests ${test_name})
endforeach()
