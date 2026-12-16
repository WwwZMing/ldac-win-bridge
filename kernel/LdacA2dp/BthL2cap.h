// ============================================================================
//  BthL2cap.h — 基于 bthport BRB 接口的 L2CAP 传输层
// ============================================================================
#pragma once

#include <ntddk.h>
#include <bthdef.h>
#include <bthddi.h>
#include <bthioctl.h>

// 日志回调（由 Log.c 实现）；跨 C/C++ 链接使用 extern "C"
#ifdef __cplusplus
extern "C" {
#endif

typedef VOID (*PPROBE_LOG)(_In_ PCSTR fmt, ...);
extern PPROBE_LOG g_LogFn;

//  逐包日志开关（默认关；注册表 Parameters\VerboseLog=1 打开）
extern BOOLEAN g_VerboseLog;

#define BTHL2CAP_TAG  '2LCB'

typedef struct _BTH_L2CAP_CHAN {
    BTH_ADDR             BtAddress;
    L2CAP_CHANNEL_HANDLE Handle;
    USHORT               Mtu;
    BOOLEAN              Open;
} BTH_L2CAP_CHAN, *PBTH_L2CAP_CHAN;

// 对 BTHENUM 子设备 PDO 发送 IRP_MN_QUERY_INTERFACE 获取 BRB 接口（须在设备栈上下文调用）
NTSTATUS
BthL2capAttach(_In_ PDEVICE_OBJECT BthPdo);

// 解析 "33:DB:8A:C7:E6:7A" → BTH_ADDR
NTSTATUS
BthParseAddress(_In_ PCSTR Str, _Out_ PBTH_ADDR Out);

//  等所有在飞的 BRB 完成（卸载/拆通道前必须调；超时返回 STATUS_TIMEOUT）
NTSTATUS
BthL2capWaitIdle(_In_ ULONG TimeoutMs);

// 卸载栅栏：拒绝后续 BRB 提交，配合 BthL2capWaitIdle 等待在飞请求完成
VOID
BthL2capBeginShutdown(VOID);

BOOLEAN
BthL2capIsShuttingDown(VOID);

// 检查 BRB 接口是否就绪且函数指针仍有效
BOOLEAN
BthL2capIsAttached(VOID);

//  设备移除时调用：作废 PDO 与接口（防止对悬空 PDO 发 IRP）
VOID
BthL2capDetach(VOID);

NTSTATUS
BthL2capOpen(_In_ BTH_ADDR Addr, _In_ USHORT Psm, _Out_ PBTH_L2CAP_CHAN Chan);

// 按墙上时间上限（PollMs）轮询等待 L2CAP 通道打开完成
NTSTATUS
BthL2capOpenEx(_In_ BTH_ADDR Addr, _In_ USHORT Psm, _Out_ PBTH_L2CAP_CHAN Chan,
               _In_ ULONG PollMs);

// 服务端：接收对端主动拨入的 AVDTP 通道（PSM 25）。
// RefDevice 用于回调引用计数（传控制设备）；指定特定远端地址可与通配注册共存。
NTSTATUS
BthL2capRegisterServer(_In_ PDEVICE_OBJECT RefDevice, _In_ BTH_ADDR RemoteAddr);

VOID
BthL2capUnregisterServer(VOID);

// 查询 PSM 25 服务端是否已注册；主动拨出 PSM 25 前须先注销本地服务端，避免本地环回
BOOLEAN
BthL2capIsServerRegistered(VOID);

// 关闭对端拨入的通道，释放其持有的 ReferenceObject 引用
VOID
BthL2capCloseInbound(VOID);

// 判断通道句柄是否为对端拨入（inbound）通道
BOOLEAN
BthL2capIsInbound(_In_ L2CAP_CHANNEL_HANDLE Handle);

// 获取信令通道：优先复用已拨入通道，否则主动拨出 PSM 25
NTSTATUS
BthL2capAcquireSignaling(_In_ BTH_ADDR Addr, _Out_ PBTH_L2CAP_CHAN Chan);

// 获取媒体传输通道：优先复用对端拨入的第二条 PSM 25 通道，否则主动拨出
NTSTATUS
BthL2capAcquireMedia(_In_ BTH_ADDR Addr, _Out_ PBTH_L2CAP_CHAN Chan);

// 关闭旧信令通道并重新拨出一条新通道
NTSTATUS
BthL2capReopenSignaling(_In_ BTH_ADDR Addr, _Out_ PBTH_L2CAP_CHAN Chan);

// 对端断链计数（在 indication 回调中累加）
extern volatile LONG g_L2capDrops;

// 通道打开标志（CF_LINK_*），默认 CF_LINK_NOTHING，可由注册表 Parameters\ChannelFlags 覆盖
extern ULONG g_L2capChannelFlags;

// 非 0 时拒绝入站 PSM 25 连接（由注册表 Parameters\RejectInbound 控制）
extern ULONG g_L2capRejectInbound;

// 获取本机蓝牙地址（可用于验证 BRB 提交路径）
NTSTATUS
BthL2capGetLocalAddress(_Out_ PBTH_ADDR Out);

// 发送 L2CAP Echo 探针
NTSTATUS
BthL2capPing(_In_ BTH_ADDR Addr, _Out_ PULONG RespLen);

NTSTATUS
BthL2capSend(_In_ PBTH_L2CAP_CHAN Chan, _In_reads_(Len) const UCHAR* Buf, _In_ ULONG Len);

NTSTATUS
BthL2capRecv(_In_ PBTH_L2CAP_CHAN Chan, _Out_writes_(Cap) UCHAR* Buf,
             _In_ ULONG Cap, _In_ ULONG TimeoutMs, _Out_ PULONG Got);

VOID
BthL2capClose(_In_ PBTH_L2CAP_CHAN Chan);

#ifdef __cplusplus
}
#endif
