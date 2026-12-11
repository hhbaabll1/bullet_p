INCLUDE_DIRECTORIES(${BULLET_PHYSICS_SOURCE_DIR}/src)

ADD_EXECUTABLE(Test_NativeCartDoublePendulum native_cart_double_pendulum.cpp)
SET_TARGET_PROPERTIES(Test_NativeCartDoublePendulum PROPERTIES
    CXX_STANDARD 11 CXX_STANDARD_REQUIRED YES)
TARGET_LINK_LIBRARIES(Test_NativeCartDoublePendulum
    BulletDynamics BulletCollision LinearMath)
