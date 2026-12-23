# Frame visibility and vertical blank cross through two-flop synchronizers.
# The UI reset/calibration level also enters a two-stage pixel synchronizer.
# Bound only the route into stage 1, independently of pixel/UI clock phase.
# Stage 1 -> stage 2 and all logic after stage 2 retain normal setup/hold timing.
set_max_delay -datapath_only 4.000 -from [get_cells {video/blank_reg}] -to [get_cells {video/blank_sync_reg[0]}]
set_max_delay -datapath_only 4.000 -from [get_cells {video/rendered_reg}] -to [get_cells {video/done_sync_reg[0]}]
set_max_delay -datapath_only 4.000 -from [get_clocks clk_pll_i] -to [get_cells {video/reset_sync_reg[0]}]
