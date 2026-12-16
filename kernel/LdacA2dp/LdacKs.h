// ============================================================================
//  LdacKs.h - PortCls 音频端点（KS 层）共享声明
//  数据流：音频引擎 -> Wave pin0(流) -> DAC -> Wave pin1(桥接)
//          -> PhysConn -> Topology pin0 -> Topology pin1(扬声器)
// ============================================================================
#pragma once

#include <ntddk.h>
#include <portcls.h>
#include <stdunk.h>
#include <ksmedia.h>

#include "Log.h"

// 非聚合 miniport 使用无委托 IUnknown（stdunk.h 的 DECLARE_STD_UNKNOWN 会解引用 NULL outer）
#define DECLARE_STD_UNKNOWN_NODEL()                                            \
    STDMETHODIMP NonDelegatingQueryInterface(_In_ REFIID riid,                 \
                                             _COM_Outptr_ void **ppv);         \
    STDMETHODIMP QueryInterface(_In_ REFIID riid, _COM_Outptr_ void **ppv)     \
    {                                                                          \
        return NonDelegatingQueryInterface(riid, ppv);                         \
    }                                                                          \
    STDMETHODIMP_(ULONG) AddRef()  { return NonDelegatingAddRef(); }           \
    STDMETHODIMP_(ULONG) Release() { return NonDelegatingRelease(); }

#define LDAC_POOL_TAG     'yTSV'      // 'VSTy'
#define LDAC_MAX_SUBDEV   2           // Wave + Topology

// 可选 PCM 观察器编译开关（默认关闭；置 1 启用异步电平与 WAV 捕获）
#ifndef LDAC_PCM_MONITOR
#define LDAC_PCM_MONITOR  0
#endif

// 每实例适配器设备扩展（由 PcAddAdapterDevice 分配，紧接在 PortCls 扩展头之后）
typedef struct _VS_ADAPTER_EXT {
    PDEVICE_OBJECT  DeviceObject;
    PUNKNOWN        WaveUnknown;
    PUNKNOWN        TopoUnknown;
    PPORT           WavePort;
    PPORT           TopoPort;
    volatile LONG   Started;
    // 1 = 端点已安装；每次安装新建 miniport 与 port，移除时全部释放不复用
    volatile LONG   EndpointInstalled;
} LDAC_ADAPTER_EXT, *PLDAC_ADAPTER_EXT;

// PortCls 私有设备扩展位于其内部 ADAPTER_DEVICE_EXTENSION（0x1A8 字节）之后，
// 传给 PcAddAdapterDevice 的 DeviceExtensionSize 须包含该前缀大小。
#define LDAC_PC_EXT_SIZE  0x1A8
#define LDAC_EXT_TOTAL            (LDAC_PC_EXT_SIZE + sizeof(LDAC_ADAPTER_EXT))
#define LDAC_EXT_FROM_DEVOBJ(d)   \
    ((PLDAC_ADAPTER_EXT)((PBYTE)((d)->DeviceExtension) + LDAC_PC_EXT_SIZE))

// 两个 miniport 的工厂
NTSTATUS NewMiniportWaveRT(_Out_ PUNKNOWN *Out);
NTSTATUS NewMiniportTopology(_Out_ PUNKNOWN *Out);

// 供 C 编译单元链接的 PortCls 桥接接口（extern "C" 禁止 C++ 符号修饰）
extern "C" {
#include "LdacBridge.h"
}

// PCM 观察器接口（实现在 KsAdapter.cpp）：须在 PASSIVE_LEVEL 启停，释放缓冲前必须停止
extern "C" NTSTATUS  LdacPcmStart(_In_ PVOID Buffer, _In_ ULONG Size,
                                _In_ ULONG BytesPerSec, _In_ ULONG Channels,
                                _In_ ULONG BitsPerSample, _In_ BOOLEAN IsFloat);
// 返回 TRUE 表示线程已退出可安全解映射；FALSE 时调用方须跳过释放以防 UAF
extern "C" BOOLEAN   LdacPcmStop(VOID);

// 蓝牙链路在位状态变更：触发端点动态安装或移除
extern "C" VOID      LdacKsSetLinkPresent(_In_ BOOLEAN Present);

// PnP 设备节点到达/移除通知
extern "C" VOID      LdacKsSetDevicePresent(_In_ BOOLEAN Present);

// 查询链路当前是否在位（供拓扑插孔属性使用）
extern "C" BOOLEAN   LdacKsIsLinkPresent(VOID);
