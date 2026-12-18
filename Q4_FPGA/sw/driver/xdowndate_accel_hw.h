// ==============================================================
// Vitis HLS - High-Level Synthesis from C, C++ and OpenCL v2026.1 (64-bit)
// Tool Version Limit: 2026.06
// Copyright 1986-2022 Xilinx, Inc. All Rights Reserved.
// Copyright 2022-2026 Advanced Micro Devices, Inc. All Rights Reserved.
// 
// ==============================================================
// control
// 0x00 : Control signals
//        bit 0  - ap_start (Read/Write/COH)
//        bit 1  - ap_done (Read/COR)
//        bit 2  - ap_idle (Read)
//        bit 3  - ap_ready (Read/COR)
//        bit 7  - auto_restart (Read/Write)
//        bit 9  - interrupt (Read)
//        others - reserved
// 0x04 : Global Interrupt Enable Register
//        bit 0  - Global Interrupt Enable (Read/Write)
//        others - reserved
// 0x08 : IP Interrupt Enable Register (Read/Write)
//        bit 0 - enable ap_done interrupt (Read/Write)
//        bit 1 - enable ap_ready interrupt (Read/Write)
//        others - reserved
// 0x0c : IP Interrupt Status Register (Read/TOW)
//        bit 0 - ap_done (Read/TOW)
//        bit 1 - ap_ready (Read/TOW)
//        others - reserved
// 0x10 : Data signal of Pin
//        bit 31~0 - Pin[31:0] (Read/Write)
// 0x14 : Data signal of Pin
//        bit 31~0 - Pin[63:32] (Read/Write)
// 0x18 : reserved
// 0x1c : Data signal of Pout
//        bit 31~0 - Pout[31:0] (Read/Write)
// 0x20 : Data signal of Pout
//        bit 31~0 - Pout[63:32] (Read/Write)
// 0x24 : reserved
// 0x28 : Data signal of K
//        bit 31~0 - K[31:0] (Read/Write)
// 0x2c : Data signal of K
//        bit 31~0 - K[63:32] (Read/Write)
// 0x30 : reserved
// 0x34 : Data signal of PHt
//        bit 31~0 - PHt[31:0] (Read/Write)
// 0x38 : Data signal of PHt
//        bit 31~0 - PHt[63:32] (Read/Write)
// 0x3c : reserved
// 0x40 : Data signal of n
//        bit 31~0 - n[31:0] (Read/Write)
// 0x44 : reserved
// 0x48 : Data signal of ld
//        bit 31~0 - ld[31:0] (Read/Write)
// 0x4c : reserved
// (SC = Self Clear, COR = Clear on Read, TOW = Toggle on Write, COH = Clear on Handshake)

#define XDOWNDATE_ACCEL_CONTROL_ADDR_AP_CTRL   0x00
#define XDOWNDATE_ACCEL_CONTROL_ADDR_GIE       0x04
#define XDOWNDATE_ACCEL_CONTROL_ADDR_IER       0x08
#define XDOWNDATE_ACCEL_CONTROL_ADDR_ISR       0x0c
#define XDOWNDATE_ACCEL_CONTROL_ADDR_PIN_DATA  0x10
#define XDOWNDATE_ACCEL_CONTROL_BITS_PIN_DATA  64
#define XDOWNDATE_ACCEL_CONTROL_ADDR_POUT_DATA 0x1c
#define XDOWNDATE_ACCEL_CONTROL_BITS_POUT_DATA 64
#define XDOWNDATE_ACCEL_CONTROL_ADDR_K_DATA    0x28
#define XDOWNDATE_ACCEL_CONTROL_BITS_K_DATA    64
#define XDOWNDATE_ACCEL_CONTROL_ADDR_PHT_DATA  0x34
#define XDOWNDATE_ACCEL_CONTROL_BITS_PHT_DATA  64
#define XDOWNDATE_ACCEL_CONTROL_ADDR_N_DATA    0x40
#define XDOWNDATE_ACCEL_CONTROL_BITS_N_DATA    32
#define XDOWNDATE_ACCEL_CONTROL_ADDR_LD_DATA   0x48
#define XDOWNDATE_ACCEL_CONTROL_BITS_LD_DATA   32

