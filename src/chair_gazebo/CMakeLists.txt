cmake_minimum_required(VERSION 3.8)
project(chair_gazebo)
find_package(ament_cmake REQUIRED)
# CMake 4 では古い jsoncpp の設定（ignition-gazebo6 が読む）が通らないので，古い書き方を許す
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)

# 人のメッシュを sim の人に合わせて動かすプラグイン（worlds/arena_human.sdf）
add_library(chair_person_actor SHARED src/person_actor.cpp)
target_compile_features(chair_person_actor PRIVATE cxx_std_17)
target_link_libraries(chair_person_actor ignition-gazebo6::ignition-gazebo6 ignition-plugin1::register)
install(TARGETS chair_person_actor LIBRARY DESTINATION lib)

install(DIRECTORY worlds launch config DESTINATION share/${PROJECT_NAME})
ament_package()
