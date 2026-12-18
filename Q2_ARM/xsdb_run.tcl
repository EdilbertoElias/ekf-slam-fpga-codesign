# Charge et lance l'ELF sur le Cortex-A9 #0 (meme sequence que le bouton Run de Vitis).
# Appele par campanha_q2.sh :  ELF=<elf> PS7_INIT=<ps7_init.tcl> xsdb xsdb_run.tcl
connect
targets -set -nocase -filter {name =~ "APU*"}
rst -system
after 3000
targets -set -nocase -filter {name =~ "APU*"}
source $::env(PS7_INIT)
ps7_init
ps7_post_config
targets -set -nocase -filter {name =~ "*A9*#0"}
rst -processor
dow $::env(ELF)
con
disconnect
