// ==============================================================
// Vitis HLS - High-Level Synthesis from C, C++ and OpenCL v2026.1 (64-bit)
// Tool Version Limit: 2026.06
// Copyright 1986-2022 Xilinx, Inc. All Rights Reserved.
// Copyright 2022-2026 Advanced Micro Devices, Inc. All Rights Reserved.
// 
// ==============================================================
#ifndef XDOWNDATE_ACCEL_H
#define XDOWNDATE_ACCEL_H

#ifdef __cplusplus
extern "C" {
#endif

/***************************** Include Files *********************************/
#ifndef __linux__
#include "xil_types.h"
#include "xil_assert.h"
#include "xstatus.h"
#include "xil_io.h"
#else
#include <stdint.h>
#include <assert.h>
#include <dirent.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>
#include <stddef.h>
#endif
#include "xdowndate_accel_hw.h"

/**************************** Type Definitions ******************************/
#ifdef __linux__
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#else
typedef struct {
#ifdef SDT
    char *Name;
#else
    u16 DeviceId;
#endif
    u64 Control_BaseAddress;
} XDowndate_accel_Config;
#endif

typedef struct {
    u64 Control_BaseAddress;
    u32 IsReady;
} XDowndate_accel;

typedef u32 word_type;

/***************** Macros (Inline Functions) Definitions *********************/
#ifndef __linux__
#define XDowndate_accel_WriteReg(BaseAddress, RegOffset, Data) \
    Xil_Out32((BaseAddress) + (RegOffset), (u32)(Data))
#define XDowndate_accel_ReadReg(BaseAddress, RegOffset) \
    Xil_In32((BaseAddress) + (RegOffset))
#else
#define XDowndate_accel_WriteReg(BaseAddress, RegOffset, Data) \
    *(volatile u32*)((BaseAddress) + (RegOffset)) = (u32)(Data)
#define XDowndate_accel_ReadReg(BaseAddress, RegOffset) \
    *(volatile u32*)((BaseAddress) + (RegOffset))

#define Xil_AssertVoid(expr)    assert(expr)
#define Xil_AssertNonvoid(expr) assert(expr)

#define XST_SUCCESS             0
#define XST_DEVICE_NOT_FOUND    2
#define XST_OPEN_DEVICE_FAILED  3
#define XIL_COMPONENT_IS_READY  1
#endif

/************************** Function Prototypes *****************************/
#ifndef __linux__
#ifdef SDT
int XDowndate_accel_Initialize(XDowndate_accel *InstancePtr, UINTPTR BaseAddress);
XDowndate_accel_Config* XDowndate_accel_LookupConfig(UINTPTR BaseAddress);
#else
int XDowndate_accel_Initialize(XDowndate_accel *InstancePtr, u16 DeviceId);
XDowndate_accel_Config* XDowndate_accel_LookupConfig(u16 DeviceId);
#endif
int XDowndate_accel_CfgInitialize(XDowndate_accel *InstancePtr, XDowndate_accel_Config *ConfigPtr);
#else
int XDowndate_accel_Initialize(XDowndate_accel *InstancePtr, const char* InstanceName);
int XDowndate_accel_Release(XDowndate_accel *InstancePtr);
#endif

void XDowndate_accel_Start(XDowndate_accel *InstancePtr);
u32 XDowndate_accel_IsDone(XDowndate_accel *InstancePtr);
u32 XDowndate_accel_IsIdle(XDowndate_accel *InstancePtr);
u32 XDowndate_accel_IsReady(XDowndate_accel *InstancePtr);
void XDowndate_accel_EnableAutoRestart(XDowndate_accel *InstancePtr);
void XDowndate_accel_DisableAutoRestart(XDowndate_accel *InstancePtr);

void XDowndate_accel_Set_Pin(XDowndate_accel *InstancePtr, u64 Data);
u64 XDowndate_accel_Get_Pin(XDowndate_accel *InstancePtr);
void XDowndate_accel_Set_Pout(XDowndate_accel *InstancePtr, u64 Data);
u64 XDowndate_accel_Get_Pout(XDowndate_accel *InstancePtr);
void XDowndate_accel_Set_K(XDowndate_accel *InstancePtr, u64 Data);
u64 XDowndate_accel_Get_K(XDowndate_accel *InstancePtr);
void XDowndate_accel_Set_PHt(XDowndate_accel *InstancePtr, u64 Data);
u64 XDowndate_accel_Get_PHt(XDowndate_accel *InstancePtr);
void XDowndate_accel_Set_n(XDowndate_accel *InstancePtr, u32 Data);
u32 XDowndate_accel_Get_n(XDowndate_accel *InstancePtr);
void XDowndate_accel_Set_ld(XDowndate_accel *InstancePtr, u32 Data);
u32 XDowndate_accel_Get_ld(XDowndate_accel *InstancePtr);

void XDowndate_accel_InterruptGlobalEnable(XDowndate_accel *InstancePtr);
void XDowndate_accel_InterruptGlobalDisable(XDowndate_accel *InstancePtr);
void XDowndate_accel_InterruptEnable(XDowndate_accel *InstancePtr, u32 Mask);
void XDowndate_accel_InterruptDisable(XDowndate_accel *InstancePtr, u32 Mask);
void XDowndate_accel_InterruptClear(XDowndate_accel *InstancePtr, u32 Mask);
u32 XDowndate_accel_InterruptGetEnabled(XDowndate_accel *InstancePtr);
u32 XDowndate_accel_InterruptGetStatus(XDowndate_accel *InstancePtr);

#ifdef __cplusplus
}
#endif

#endif
