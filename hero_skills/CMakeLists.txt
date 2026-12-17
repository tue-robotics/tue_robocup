cmake_minimum_required(VERSION 3.5)
project(hero_skills)

find_package(catkin REQUIRED COMPONENTS
  robot_skills
)

catkin_python_setup()

catkin_package()

if (CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  find_package(hero_description REQUIRED)
  add_rostest(test/test_hero.test)
  catkin_add_nosetests(test/nosetest)
endif()

