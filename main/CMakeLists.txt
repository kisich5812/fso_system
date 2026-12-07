idf_component_register(
    SRCS "main.cpp" 
         "host_link.cpp"
	 "tracking.cpp"
  INCLUDE_DIRS "."
  PRIV_REQUIRES esp_driver_gpio
		esp_driver_i2c
		esp_driver_spi
		esp_driver_uart
		esp_driver_usb_serial_jtag
		esp_timer
		esp_hw_support
		hal
                galvo_system
                optical_link
                i2c_bus
                lsm6ds3)

option(FSO_HOST_USB_JTAG "Use native USB Serial/JTAG instead of CH343/UART0 for PC packets" OFF)
if(FSO_HOST_USB_JTAG)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE FSO_HOST_USB_JTAG)
endif()
