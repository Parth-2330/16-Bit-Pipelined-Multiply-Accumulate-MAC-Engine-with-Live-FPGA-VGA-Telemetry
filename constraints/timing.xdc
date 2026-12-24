create_clock -period 4.500 -name clk -waveform {0.000 2.250} [get_ports clk]

set_switching_activity -toggle_rate 12.500 -static_probability 0.500 [get_ports -filter {DIRECTION == IN}]


