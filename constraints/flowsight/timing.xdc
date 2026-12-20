set_clock_groups -asynchronous -group [get_clocks clk_pl_0] -group [get_clocks clk_pl_1]
set_clock_groups -asynchronous -group [get_clocks clk_pl_0] -group [get_clocks clk_300mhz_clk_p]
set_clock_groups -asynchronous -group [get_clocks clk_pl_1] -group [get_clocks clk_300mhz_clk_p]
