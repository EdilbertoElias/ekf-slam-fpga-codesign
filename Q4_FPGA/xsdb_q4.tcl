# Q4 : programme la PL (bitstream), initialise le PS avec le ps7_init du design Q4, charge et lance l'ELF.
# Appele par run_q4_board.sh :  BIT=<system.bit> PS7_INIT=<ps7_init.tcl> ELF=<elf> xsdb xsdb_q4.tcl
# Meme sequence que le bouton Run de Vitis, avec le bitstream en plus.
connect
targets -set -nocase -filter {name =~ "APU*"}
rst -system
after 3000
targets -set -nocase -filter {name =~ "xc7z020*"}
fpga -file $::env(BIT)
targets -set -nocase -filter {name =~ "APU*"}
source $::env(PS7_INIT)
ps7_init
# ps7_post_config ouvre les "level shifters" PS <-> PL : sans lui, l'ARM ne voit pas l'accelerateur
ps7_post_config
targets -set -nocase -filter {name =~ "*A9*#0"}
rst -processor
dow $::env(ELF)
con
disconnect
