# Compilacion para la Pico 2 W con el Pico SDK (extension "Raspberry Pi Pico" de VS Code)
cmake_minimum_required(VERSION 3.13)
set(PICO_BOARD pico2_w CACHE STRING "Placa")
include(pico_sdk_import.cmake)
project(nave_sonido C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()

add_executable(nave_sonido
  main.cpp Juego.cpp Boton.cpp Perilla.cpp Inclinacion.cpp Pantalla.cpp
  MotorAudio.cpp Nave.cpp Dificultad.cpp Amenaza.cpp GestorAmenazas.cpp)

target_link_libraries(nave_sonido
  pico_stdlib pico_rand hardware_i2c hardware_adc hardware_pwm
  hardware_pio hardware_dma hardware_irq hardware_clocks)

pico_enable_stdio_usb(nave_sonido 1)
pico_enable_stdio_uart(nave_sonido 0)
pico_add_extra_outputs(nave_sonido)
