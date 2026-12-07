idf_component_register(
    SRCS "main.cpp" 
         "host_link.cpp"
	 "tracking.cpp"
  INCLUDE_DIRS "."
  PRIV_REQUIRES driver
		esp_timer
		esp_hw_support
                galvo_system
                optical_link
                i2c_bus
                lsm6ds3)
