# ------------------------------------------------------------------
# Q4 - Systeme complet PS7 + accelerateur HLS du downdate (Zybo Z7-20)
#
#   vivado -mode batch -source build_hw.tcl -tclargs <ip_dir> <fclk_mhz> <out_dir> <prj_dir>
#
#   ip_dir   : dossier de l'IP HLS empaquetee (Q3_HLS/runs/<cfg>/w/hls/impl/ip)
#   fclk_mhz : horloge de la PL (100 ou 150 ; meme valeur que la synthese HLS)
#   out_dir  : dossier des sorties (bit, xsa, rapports)
#   prj_dir  : dossier du projet Vivado, HORS du dossier synchronise par Google Drive
#              (Drive marque les dossiers ReadOnly et Vivado refuse d'y ecrire), chemin court
#
# Block design :
#   ps7/M_AXI_GP0 --(interconnect)--> acc/s_axi_control   (registres : start, n, ld, adresses)
#   acc/m_axi_gmem0 (lecture P)  \
#   acc/m_axi_gmem1 (K, PH^T)     >--(SmartConnect)--> ps7/S_AXI_HP0 (64 bits) --> DDR
#   acc/m_axi_gmem2 (ecriture P) /
# Sorties dans out_dir : system.bit, system.xsa, ps7_init.tcl, util.rpt, timing.rpt, power.rpt
# ------------------------------------------------------------------
if {$argc != 4} {
    puts "usage : vivado -mode batch -source build_hw.tcl -tclargs <ip_dir> <fclk_mhz> <out_dir> <prj_dir>"
    exit 1
}
set ip_dir [file normalize [lindex $argv 0]]
set fclk   [lindex $argv 1]
set out    [file normalize [lindex $argv 2]]
set prj    [file normalize [lindex $argv 3]]
file mkdir $out

# en mode batch, Vivado ne charge pas tout seul les cartes installees par le Vivado Store
set ver [version -short]
set store [file join $::env(APPDATA) Xilinx Vivado $ver xhub board_store xilinx_board_store \
               XilinxBoardStore Vivado $ver boards]
if {[file isdirectory $store]} { set_param board.repoPaths [list $store] }

create_project q4 $prj -part xc7z020clg400-1 -force
set_property board_part digilentinc.com:zybo-z7-20:part0:1.2 [current_project]
set_property ip_repo_paths $ip_dir [current_project]
update_ip_catalog

# ---- block design ----
create_bd_design system

create_bd_cell -type ip -vlnv xilinx.com:ip:processing_system7:5.5 ps7
apply_bd_automation -rule xilinx.com:bd_rule:processing_system7 \
    -config {make_external "FIXED_IO, DDR" apply_board_preset "1" Master "Disable" Slave "Disable"} \
    [get_bd_cells ps7]
set_property -dict [list \
    CONFIG.PCW_USE_M_AXI_GP0 {1} \
    CONFIG.PCW_USE_S_AXI_HP0 {1} \
    CONFIG.PCW_S_AXI_HP0_DATA_WIDTH {64} \
    CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ $fclk] [get_bd_cells ps7]

create_bd_cell -type ip -vlnv xilinx.com:hls:downdate_accel:1.0 acc

# commande : ARM (maitre) -> accelerateur (esclave AXI-Lite)
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config [list \
    Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
    Master {/ps7/M_AXI_GP0} Slave {/acc/s_axi_control} \
    ddr_seg {Auto} intc_ip {New AXI Interconnect} master_apm {0}] \
    [get_bd_intf_pins acc/s_axi_control]

# donnees : accelerateur (maitre) -> DDR par le port HP0
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config [list \
    Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
    Master {/acc/m_axi_gmem0} Slave {/ps7/S_AXI_HP0} \
    ddr_seg {Auto} intc_ip {New AXI SmartConnect} master_apm {0}] \
    [get_bd_intf_pins ps7/S_AXI_HP0]
set smc [get_bd_cells -filter {VLNV =~ "*smartconnect*"}]
foreach m {m_axi_gmem1 m_axi_gmem2} {
    apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config [list \
        Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
        Master /acc/$m Slave {/ps7/S_AXI_HP0} \
        ddr_seg {Auto} intc_ip /$smc master_apm {0}] \
        [get_bd_intf_pins acc/$m]
}

assign_bd_address
validate_bd_design
save_bd_design

# adresse de l'accelerateur vue par l'ARM (a recopier dans le logiciel si elle change)
set seg [get_bd_addr_segs -of_objects [get_bd_addr_spaces ps7/Data] -filter {NAME =~ "*acc*"}]
set base [get_property OFFSET $seg]
puts "ACC_BASEADDR=$base"

make_wrapper -files [get_files system.bd] -top
add_files -norecurse [glob $prj/q4.gen/sources_1/bd/system/hdl/system_wrapper.v]
set_property top system_wrapper [current_fileset]

# ---- synthese, implementation, bitstream ----
launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} {
    puts "ERREUR : implementation incomplete"
    exit 1
}

open_run impl_1
report_utilization    -file $out/util.rpt
report_timing_summary -file $out/timing.rpt
report_power          -file $out/power.rpt

file copy -force [glob $prj/q4.runs/impl_1/system_wrapper.bit] $out/system.bit
file copy -force [glob $prj/q4.gen/sources_1/bd/system/ip/system_ps7_0/ps7_init.tcl] $out/ps7_init.tcl
# write_hw_platform verifie aussi les droits du dossier : XSA ecrit hors du Drive puis copie
write_hw_platform -fixed -include_bit -force $prj/system.xsa
file copy -force $prj/system.xsa $out/system.xsa

set f [open $out/acc_baseaddr.txt w]
puts $f $base
close $f
puts "BUILD_OK"
exit 0
