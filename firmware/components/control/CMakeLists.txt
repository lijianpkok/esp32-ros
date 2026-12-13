idf_component_register(SRCS "closed_loop.c"
  INCLUDE_DIRS "include"
  REQUIRES battery_monitor board motor transport)
