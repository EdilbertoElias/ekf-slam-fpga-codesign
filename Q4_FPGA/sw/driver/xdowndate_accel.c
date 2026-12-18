// ==============================================================
// Vitis HLS - High-Level Synthesis from C, C++ and OpenCL v2026.1 (64-bit)
// Tool Version Limit: 2026.06
// Copyright 1986-2022 Xilinx, Inc. All Rights Reserved.
// Copyright 2022-2026 Advanced Micro Devices, Inc. All Rights Reserved.
// 
// ==============================================================
/***************************** Include Files *********************************/
#include "xdowndate_accel.h"

/************************** Function Implementation *************************/
#ifndef __linux__
int XDowndate_accel_CfgInitialize(XDowndate_accel *InstancePtr, XDowndate_accel_Config *ConfigPtr) {
    Xil_AssertNonvoid(InstancePtr != NULL);
    Xil_AssertNonvoid(ConfigPtr != NULL);

    InstancePtr->Control_BaseAddress = ConfigPtr->Control_BaseAddress;
    InstancePtr->IsReady = XIL_COMPONENT_IS_READY;

    return XST_SUCCESS;
}
#endif

void XDowndate_accel_Start(XDowndate_accel *InstancePtr) {
    u32 Data;

    Xil_AssertVoid(InstancePtr != NULL);
    Xil_AssertVoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    Data = XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_AP_CTRL) & 0x80;
    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_AP_CTRL, Data | 0x01);
}

u32 XDowndate_accel_IsDone(XDowndate_accel *InstancePtr) {
    u32 Data;

    Xil_AssertNonvoid(InstancePtr != NULL);
    Xil_AssertNonvoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    Data = XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_AP_CTRL);
    return (Data >> 1) & 0x1;
}

u32 XDowndate_accel_IsIdle(XDowndate_accel *InstancePtr) {
    u32 Data;

    Xil_AssertNonvoid(InstancePtr != NULL);
    Xil_AssertNonvoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    Data = XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_AP_CTRL);
    return (Data >> 2) & 0x1;
}

u32 XDowndate_accel_IsReady(XDowndate_accel *InstancePtr) {
    u32 Data;

    Xil_AssertNonvoid(InstancePtr != NULL);
    Xil_AssertNonvoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    Data = XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_AP_CTRL);
    // check ap_start to see if the pcore is ready for next input
    return !(Data & 0x1);
}

void XDowndate_accel_EnableAutoRestart(XDowndate_accel *InstancePtr) {
    Xil_AssertVoid(InstancePtr != NULL);
    Xil_AssertVoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_AP_CTRL, 0x80);
}

void XDowndate_accel_DisableAutoRestart(XDowndate_accel *InstancePtr) {
    Xil_AssertVoid(InstancePtr != NULL);
    Xil_AssertVoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_AP_CTRL, 0);
}

void XDowndate_accel_Set_Pin(XDowndate_accel *InstancePtr, u64 Data) {
    Xil_AssertVoid(InstancePtr != NULL);
    Xil_AssertVoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_PIN_DATA, (u32)(Data));
    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_PIN_DATA + 4, (u32)(Data >> 32));
}

u64 XDowndate_accel_Get_Pin(XDowndate_accel *InstancePtr) {
    u64 Data;

    Xil_AssertNonvoid(InstancePtr != NULL);
    Xil_AssertNonvoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    Data = XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_PIN_DATA);
    Data += (u64)XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_PIN_DATA + 4) << 32;
    return Data;
}

void XDowndate_accel_Set_Pout(XDowndate_accel *InstancePtr, u64 Data) {
    Xil_AssertVoid(InstancePtr != NULL);
    Xil_AssertVoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_POUT_DATA, (u32)(Data));
    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_POUT_DATA + 4, (u32)(Data >> 32));
}

u64 XDowndate_accel_Get_Pout(XDowndate_accel *InstancePtr) {
    u64 Data;

    Xil_AssertNonvoid(InstancePtr != NULL);
    Xil_AssertNonvoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    Data = XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_POUT_DATA);
    Data += (u64)XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_POUT_DATA + 4) << 32;
    return Data;
}

void XDowndate_accel_Set_K(XDowndate_accel *InstancePtr, u64 Data) {
    Xil_AssertVoid(InstancePtr != NULL);
    Xil_AssertVoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_K_DATA, (u32)(Data));
    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_K_DATA + 4, (u32)(Data >> 32));
}

u64 XDowndate_accel_Get_K(XDowndate_accel *InstancePtr) {
    u64 Data;

    Xil_AssertNonvoid(InstancePtr != NULL);
    Xil_AssertNonvoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    Data = XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_K_DATA);
    Data += (u64)XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_K_DATA + 4) << 32;
    return Data;
}

void XDowndate_accel_Set_PHt(XDowndate_accel *InstancePtr, u64 Data) {
    Xil_AssertVoid(InstancePtr != NULL);
    Xil_AssertVoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_PHT_DATA, (u32)(Data));
    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_PHT_DATA + 4, (u32)(Data >> 32));
}

u64 XDowndate_accel_Get_PHt(XDowndate_accel *InstancePtr) {
    u64 Data;

    Xil_AssertNonvoid(InstancePtr != NULL);
    Xil_AssertNonvoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    Data = XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_PHT_DATA);
    Data += (u64)XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_PHT_DATA + 4) << 32;
    return Data;
}

void XDowndate_accel_Set_n(XDowndate_accel *InstancePtr, u32 Data) {
    Xil_AssertVoid(InstancePtr != NULL);
    Xil_AssertVoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_N_DATA, Data);
}

u32 XDowndate_accel_Get_n(XDowndate_accel *InstancePtr) {
    u32 Data;

    Xil_AssertNonvoid(InstancePtr != NULL);
    Xil_AssertNonvoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    Data = XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_N_DATA);
    return Data;
}

void XDowndate_accel_Set_ld(XDowndate_accel *InstancePtr, u32 Data) {
    Xil_AssertVoid(InstancePtr != NULL);
    Xil_AssertVoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_LD_DATA, Data);
}

u32 XDowndate_accel_Get_ld(XDowndate_accel *InstancePtr) {
    u32 Data;

    Xil_AssertNonvoid(InstancePtr != NULL);
    Xil_AssertNonvoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    Data = XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_LD_DATA);
    return Data;
}

void XDowndate_accel_InterruptGlobalEnable(XDowndate_accel *InstancePtr) {
    Xil_AssertVoid(InstancePtr != NULL);
    Xil_AssertVoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_GIE, 1);
}

void XDowndate_accel_InterruptGlobalDisable(XDowndate_accel *InstancePtr) {
    Xil_AssertVoid(InstancePtr != NULL);
    Xil_AssertVoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_GIE, 0);
}

void XDowndate_accel_InterruptEnable(XDowndate_accel *InstancePtr, u32 Mask) {
    u32 Register;

    Xil_AssertVoid(InstancePtr != NULL);
    Xil_AssertVoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    Register =  XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_IER);
    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_IER, Register | Mask);
}

void XDowndate_accel_InterruptDisable(XDowndate_accel *InstancePtr, u32 Mask) {
    u32 Register;

    Xil_AssertVoid(InstancePtr != NULL);
    Xil_AssertVoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    Register =  XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_IER);
    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_IER, Register & (~Mask));
}

void XDowndate_accel_InterruptClear(XDowndate_accel *InstancePtr, u32 Mask) {
    Xil_AssertVoid(InstancePtr != NULL);
    Xil_AssertVoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    XDowndate_accel_WriteReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_ISR, Mask);
}

u32 XDowndate_accel_InterruptGetEnabled(XDowndate_accel *InstancePtr) {
    Xil_AssertNonvoid(InstancePtr != NULL);
    Xil_AssertNonvoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    return XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_IER);
}

u32 XDowndate_accel_InterruptGetStatus(XDowndate_accel *InstancePtr) {
    Xil_AssertNonvoid(InstancePtr != NULL);
    Xil_AssertNonvoid(InstancePtr->IsReady == XIL_COMPONENT_IS_READY);

    return XDowndate_accel_ReadReg(InstancePtr->Control_BaseAddress, XDOWNDATE_ACCEL_CONTROL_ADDR_ISR);
}

