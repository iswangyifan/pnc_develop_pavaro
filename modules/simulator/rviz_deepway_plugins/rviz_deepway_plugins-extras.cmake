# find package Qt5 because otherwise using the
# rviz_deepway_plugins::rviz_deepway_plugins exported target will complain
# that the Qt5::Widgets target does not exist
find_package(Qt5 REQUIRED QUIET COMPONENTS Widgets)
