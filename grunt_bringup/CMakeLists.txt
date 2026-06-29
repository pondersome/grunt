cmake_minimum_required(VERSION 3.5)
project(grunt_bringup)

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

install(DIRECTORY
   launch
   DESTINATION share/${PROJECT_NAME}
   PATTERN "__pycache__" EXCLUDE
)

install(DIRECTORY
   config
   DESTINATION share/${PROJECT_NAME}

)

install(DIRECTORY
   systemd
   DESTINATION share/${PROJECT_NAME}

)

install(PROGRAMS
  scripts/localization_supervisor
  scripts/joy_estop
  scripts/waypoint_recorder
  scripts/play_latest_mission
  scripts/kml_import
  scripts/mission_overlay
  scripts/diagnostic_bagger
  scripts/navpvt_to_imu
  scripts/grunt_health
  scripts/add_interstitials
  scripts/system_metrics
  scripts/l2_self_filter
  scripts/l2_ground_filter
  scripts/costmap_snapshot
  scripts/groundgrid_bag
  scripts/groundgrid_eval
  scripts/groundgrid_sweep
  scripts/usb_sentinel
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
