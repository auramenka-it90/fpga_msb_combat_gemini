vlib work
vlog -work work +incdir+src tb\tb_spi_stm32_fpga_bridge.v src\stm32_2_fpga_spi_bridge\spi_stm32_fpga_bridge.v
vsim work.tb_spi_stm32_fpga_bridge -L work
run -all
quit
