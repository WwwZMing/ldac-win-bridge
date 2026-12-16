// ============================================================================
//  BthL2cap.cpp — BRB 接口与 L2CAP 传输层
// ============================================================================
//  通过 IRP_MJ_INTERNAL_DEVICE_CONTROL / IOCTL_INTERNAL_BTH_SUBMIT_BRB 向
//  BTHENUM PDO 提交 BRB（指针位于 Parameters.Others.Argument1）。
// ============================================================================

#include "BthL2cap.h"
#include "Raii.h"
#include <aux_klib.h>

PPROBE_LOG g_LogFn = NULL;

// 逐包日志开关（默认关闭；注册表 Parameters\VerboseLog=1 开启，避免流媒体高频写盘）
BOOLEAN g_VerboseLog = FALSE;

// BTHENUM A2DP PDO（AddDevice 缓存，设备移除时由 BthL2capDetach 清空）
extern "C" PDEVICE_OBJECT g_LdacBthPdo;


static BTH_PROFILE_DRIVER_INTERFACE g_If;
static BOOLEAN                      g_IfReady = FALSE;
static PDEVICE_OBJECT               g_Pdo = NULL;

// 回调与入站通道复用的 ReferenceObject（通常为控制设备）
static PDEVICE_OBJECT               g_RefDo = NULL;

#define L2CAP_MTU_DEFAULT 1500
// 信令通道 MTU 使用 679（对齐常规 A2DP 信令协商）
#define L2CAP_MTU_SIGNALING 679
#define OPEN_TIMEOUT_MS   15000

#ifndef AVDTP_SIGNAL_PSM
#define AVDTP_SIGNAL_PSM 25
#endif

// 前向声明：客户端与服务端通道共用 indication 回调
static VOID
LdacL2capIndication(_In_opt_ PVOID Context,
                    _In_ INDICATION_CODE Code,
                    _In_ PINDICATION_PARAMETERS Params);

// 对端断链次数（由 indication 回调累加，用于检测通道断开）
volatile LONG g_L2capDrops = 0;

// 在飞 BRB 计数；卸载或拆通道前须等待归零，防止 0xCE
static volatile LONG g_PendingBrbs = 0;
static volatile LONG g_Shutdown = 0;      // 1 = 正在卸载：新 BRB 一律拒绝

VOID
BthL2capBeginShutdown(VOID)
{
    InterlockedExchange(&g_Shutdown, 1);
}

// 通过 aux_klib 校验 BRB 接口函数指针仍位于已加载内核模块地址范围内，
// 防止设备移除后对失效指针发起间接调用触发 CFG 异常。
static BOOLEAN
IfPointersAlive(VOID)
{
    ULONG                    size = 0;
    ULONG                    count;
    PAUX_MODULE_EXTENDED_INFO mods;
    ULONG                    i;
    ULONG_PTR                target;
    BOOLEAN                  alive = FALSE;

    if (g_If.BthAllocateBrb == NULL) return FALSE;

    if (!NT_SUCCESS(AuxKlibInitialize())) return TRUE;   // 查不了就别误杀

    if (!NT_SUCCESS(AuxKlibQueryModuleInformation(&size, sizeof(AUX_MODULE_EXTENDED_INFO), NULL))
        || size == 0) {
        return TRUE;
    }

    PoolGuard modsMem(ExAllocatePoolWithTag(NonPagedPool, size, 'modL'), 'modL');
    if (modsMem.Get() == NULL) return TRUE;
    mods = static_cast<PAUX_MODULE_EXTENDED_INFO>(modsMem.Get());

    count = size / sizeof(AUX_MODULE_EXTENDED_INFO);
    if (NT_SUCCESS(AuxKlibQueryModuleInformation(&size, sizeof(AUX_MODULE_EXTENDED_INFO), mods))) {
        target = (ULONG_PTR)g_If.BthAllocateBrb;
        for (i = 0; i < count; i++) {
            ULONG_PTR base = (ULONG_PTR)mods[i].BasicInfo.ImageBase;
            ULONG_PTR end  = base + mods[i].ImageSize;
            if (target >= base && target < end) { alive = TRUE; break; }
        }
    } else {
        alive = TRUE;       // 查不到就放行，不要因为诊断失败把功能锁死
    }

    return alive;   // mods 由 guard 释放
}

// 检查接口是否就绪且函数指针仍有效（仅在建链前调用，不在高频发包热路径调用）
BOOLEAN
BthL2capIsAttached(VOID)
{
    if (g_Shutdown != 0) return FALSE;
    if (!g_IfReady) return FALSE;
    return IfPointersAlive();
}

// 设备移除时调用：置卸载标志并清空 PDO、ReferenceObject 与 BRB 接口，
// 防止后续路径向已释放的设备对象提交 IRP。
VOID
BthL2capDetach(VOID)
{
    InterlockedExchange(&g_Shutdown, 1);
    InterlockedExchangePointer((PVOID volatile*)&g_Pdo, NULL);
    InterlockedExchangePointer((PVOID volatile*)&g_RefDo, NULL);
    // 同步清空全局缓存的 BTHENUM PDO
    InterlockedExchangePointer((PVOID volatile*)&g_LdacBthPdo, NULL);
    g_IfReady = FALSE;
    RtlZeroMemory(&g_If, sizeof(g_If));
    if (g_LogFn) g_LogFn("BthL2capDetach: interface and PDO released");
}

// IfPointersAlive 仅在建链前调用，绝不放在 SubmitBrb 热路径上，
// 避免高频枚举系统模块引起 PsLoadedModuleResource 争用。

BOOLEAN
BthL2capIsShuttingDown(VOID)
{
    return g_Shutdown != 0;
}

// 通道打开标志（CF_LINK_*），默认 CF_LINK_NOTHING，可在注册表 Parameters\ChannelFlags 覆盖
ULONG g_L2capChannelFlags = CF_LINK_NOTHING;

// 非 0 时拒绝入站 PSM 25 连接（由注册表 Parameters\RejectInbound 控制）
ULONG g_L2capRejectInbound = 0;

// 客户端通道必须注册的 indication 标志：
// 缺少 CONFIG_QOS/CONFIG_EXTRA_IN/RECONFIG 会导致 bthport 拒绝配置并拆链，
// 缺少 DISCONNECT 则无法感知对端断链。
#define L2CAP_CB_FLAGS  (CALLBACK_DISCONNECT     | \
                         CALLBACK_CONFIG_QOS     | \
                         CALLBACK_CONFIG_EXTRA_IN| \
                         CALLBACK_RECONFIG)

// ------------------------------------------------------------- QI 取接口 ---
// 完成上下文分配于非分页池并配合有界等待；取消超时则放弃所有权避免 UAF。
typedef struct _QI_CTX {
    KEVENT Done;
} QI_CTX, *PQI_CTX;

#define QI_CTX_TAG 'xCIQ'

static NTSTATUS
QiComplete(_In_ PDEVICE_OBJECT DeviceObject, _In_ PIRP Irp, _In_ PVOID Context)
{
    PQI_CTX c = (PQI_CTX)Context;
    UNREFERENCED_PARAMETER(DeviceObject);
    UNREFERENCED_PARAMETER(Irp);
    KeSetEvent(&c->Done, IO_NO_INCREMENT, FALSE);
    return STATUS_MORE_PROCESSING_REQUIRED;
}

static const GUID g_ProfileIfGuid =
    { 0x94a59aa8, 0x4383, 0x4286, { 0xaa, 0x4f, 0x34, 0xa1, 0x60, 0xf4, 0x00, 0x04 } };

NTSTATUS
BthL2capAttach(_In_ PDEVICE_OBJECT BthPdo)
{
    NTSTATUS           st;
    PIRP               irp;
    PIO_STACK_LOCATION sp;
    PQI_CTX            ctx;
    LARGE_INTEGER      wait;

    // 仅同一 PDO 复用接口；PDO 变更后须重新查询
    if (g_IfReady && g_Pdo == BthPdo) return STATUS_SUCCESS;
    if (BthPdo == NULL) return STATUS_INVALID_PARAMETER;

    g_IfReady = FALSE;       // PDO 变了，旧接口作废

    RtlZeroMemory(&g_If, sizeof(g_If));
    g_If.Interface.Size    = sizeof(BTH_PROFILE_DRIVER_INTERFACE);
    g_If.Interface.Version = BTHDDI_PROFILE_DRIVER_INTERFACE_VERSION_FOR_QI;

    // ctx 与 IRP 由 RAII 守卫管理，取消超时无法收回所有权时再 Detach
    PoolGuard ctxMem(ExAllocatePoolWithTag(NonPagedPool, sizeof(QI_CTX), QI_CTX_TAG), QI_CTX_TAG);
    if (ctxMem.Get() == NULL) return STATUS_INSUFFICIENT_RESOURCES;
    ctx = static_cast<PQI_CTX>(ctxMem.Get());
    RtlZeroMemory(ctx, sizeof(*ctx));
    KeInitializeEvent(&ctx->Done, NotificationEvent, FALSE);

    // Bthenum 向下转发 QI IRP 需要额外栈层，分配 StackSize + 2 并夹紧到 [4, 120]
    {
        int stackSize = (int)BthPdo->StackSize + 2;
        if (stackSize < 4) stackSize = 4;
        if (stackSize > 120) stackSize = 120;
        irp = IoAllocateIrp((CCHAR)stackSize, FALSE);
    }
    IrpGuard irpMem(irp);
    if (irp == NULL) return STATUS_INSUFFICIENT_RESOURCES;   // ctxMem 自动释放

    sp = IoGetNextIrpStackLocation(irp);
    sp->MajorFunction = IRP_MJ_PNP;
    sp->MinorFunction = IRP_MN_QUERY_INTERFACE;
    sp->Parameters.QueryInterface.InterfaceType = (PGUID)&g_ProfileIfGuid;
    sp->Parameters.QueryInterface.Size          = sizeof(BTH_PROFILE_DRIVER_INTERFACE);
    sp->Parameters.QueryInterface.Version       = BTHDDI_PROFILE_DRIVER_INTERFACE_VERSION_FOR_QI;
    sp->Parameters.QueryInterface.Interface     = (PINTERFACE)&g_If;
    sp->Parameters.QueryInterface.InterfaceSpecificData = NULL;

    irp->IoStatus.Status = STATUS_NOT_SUPPORTED;
    IoSetCompletionRoutine(irp, QiComplete, ctx, TRUE, TRUE, TRUE);

    st = IoCallDriver(BthPdo, irp);
    if (st == STATUS_PENDING) {
        // 有界等待 10s；超时后取消并再等 2s，仍未完成则放弃所有权避免 UAF
        wait.QuadPart = -100000000LL;               // 10s
        st = KeWaitForSingleObject(&ctx->Done, Executive, KernelMode, FALSE, &wait);
        if (st == STATUS_TIMEOUT) {
            IoCancelIrp(irp);
            wait.QuadPart = -20000000LL;            // 2s
            if (KeWaitForSingleObject(&ctx->Done, Executive, KernelMode, FALSE,
                                      &wait) == STATUS_TIMEOUT) {
                if (g_LogFn) {
                    g_LogFn("attach: QI cancel got no completion -> LEAK irp=%p ctx=%p",
                            irp, ctx);
                }
                // 协议栈可能仍持有内存，放弃所有权避免 UAF
                (VOID)irpMem.Detach();
                (VOID)ctxMem.Detach();
                return STATUS_IO_TIMEOUT;
            }
        }
        st = irp->IoStatus.Status;
    }
    IoSetCancelRoutine(irp, NULL);
    IoSetCompletionRoutine(irp, NULL, NULL, FALSE, FALSE, FALSE);
    //  irpMem / ctxMem 出作用域自动释放

    if (!NT_SUCCESS(st)) {
        if (g_LogFn) g_LogFn("BthL2capAttach: QI failed 0x%08X", st);
        return st;
    }
    if (g_If.BthAllocateBrb == NULL || g_If.BthFreeBrb == NULL) {
        if (g_LogFn) g_LogFn("BthL2capAttach: interface incomplete");
        return STATUS_INVALID_DEVICE_STATE;
    }

    g_Pdo = BthPdo;
    g_IfReady = TRUE;

    // 重新挂载时清除 BthL2capDetach 置位的卸载标志，恢复 BRB 提交
    InterlockedExchange(&g_Shutdown, 0);
    if (g_LogFn) {
        g_LogFn("BthL2capAttach OK: version=0x%04X size=%u",
                g_If.Interface.Version, g_If.Interface.Size);
    }
    return STATUS_SUCCESS;
}

// --------------------------------------------------------- 提交 BRB 同步等 ---
// 完成上下文必须分配于非分页池并随 IRP 管理，避免栈槽失效后被完成例程写入。
typedef struct _BRB_CTX {
    KEVENT Done;
    PIRP   Irp;
    PBRB   Brb;
    volatile LONG Completions;  // 完成例程调用次数，用于检测重复完成
} BRB_CTX, *PBRB_CTX;

#define BRB_CTX_TAG 'xCRB'

static NTSTATUS
BrbComplete(_In_ PDEVICE_OBJECT DevObj, _In_ PIRP Irp, _In_ PVOID Ctx)
{
    PBRB_CTX c = (PBRB_CTX)Ctx;
    UNREFERENCED_PARAMETER(DevObj);
    UNREFERENCED_PARAMETER(Irp);

    // 返回 STATUS_MORE_PROCESSING_REQUIRED 保留 IRP 所有权，确保释放与完成例程不竞态
    {
        LONG n = InterlockedIncrement(&c->Completions);
        if (n > 1 && g_LogFn) {
            g_LogFn("!!! BRB completed TWICE (n=%ld) irp=%p brb=%p type=0x%04X",
                    n, Irp, c->Brb, c->Brb ? (ULONG)c->Brb->BrbHeader.Type : 0);
        }
    }
    KeSetEvent(&c->Done, IO_NO_INCREMENT, FALSE);
    return STATUS_MORE_PROCESSING_REQUIRED;
}

// 同步提交 BRB 并带超时等待；Leak=TRUE 时保留 IRP/ctx 不释放（诊断开关）。
static NTSTATUS
SubmitBrb(_In_ PBRB Brb, _In_ ULONG TimeoutMs, _In_ BOOLEAN Leak)
{
    NTSTATUS           st;
    NTSTATUS           iocall;
    PIRP               irp;
    PIO_STACK_LOCATION sp;
    PBRB_CTX           ctx;
    LARGE_INTEGER      timeout;
    PDEVICE_OBJECT     pdo;
    int                stackSize;

    // 卸载中直接拒绝提交
    if (g_Shutdown != 0 || !g_IfReady) return STATUS_DEVICE_NOT_READY;

    pdo = (PDEVICE_OBJECT)InterlockedCompareExchangePointer((PVOID volatile*)&g_Pdo, NULL, NULL);
    if (pdo == NULL) return STATUS_INVALID_DEVICE_STATE;

    // bthport 会继续向下转发 BRB IRP，预留 StackSize + 2 层并夹紧到 [4, 120]
    stackSize = (int)pdo->StackSize + 2;
    if (stackSize < 4) stackSize = 4;
    if (stackSize > 120) stackSize = 120;

    // ctx 与 IRP 由 RAII 守卫管理；仅在无法确认协议栈已归还时 Detach
    PoolGuard ctxMem(ExAllocatePoolWithTag(NonPagedPool, sizeof(BRB_CTX), BRB_CTX_TAG), BRB_CTX_TAG);
    if (ctxMem.Get() == NULL) return STATUS_INSUFFICIENT_RESOURCES;
    ctx = static_cast<PBRB_CTX>(ctxMem.Get());
    RtlZeroMemory(ctx, sizeof(*ctx));
    KeInitializeEvent(&ctx->Done, NotificationEvent, FALSE);
    ctx->Brb = Brb;

    IrpGuard irpMem(IoAllocateIrp((CCHAR)stackSize, FALSE));
    if (irpMem.Get() == NULL) return STATUS_INSUFFICIENT_RESOURCES;  // ctxMem 自动释放
    irp = irpMem.Get();
    ctx->Irp = irp;
    InterlockedIncrement(&g_PendingBrbs);

    if (g_VerboseLog && g_LogFn) {
        g_LogFn("brb enter: type=0x%04X stack=%d pdo=%p irp=%p ctx=%p",
                Brb ? Brb->BrbHeader.Type : 0, stackSize, pdo, irp, ctx);
    }

    sp = IoGetNextIrpStackLocation(irp);
    sp->MajorFunction = IRP_MJ_INTERNAL_DEVICE_CONTROL;
    sp->Parameters.Others.Argument1 = Brb;      // 偏移 0
    sp->Parameters.DeviceIoControl.IoControlCode = IOCTL_INTERNAL_BTH_SUBMIT_BRB;  // 偏移 8

    irp->IoStatus.Status = STATUS_PENDING;
    IoSetCompletionRoutine(irp, BrbComplete, ctx, TRUE, TRUE, TRUE);

    iocall = IoCallDriver(pdo, irp);
    st = iocall;
    if (st == STATUS_PENDING) {
        // 相对时间：负数，单位 100ns
        timeout.QuadPart = -((LONGLONG)TimeoutMs * 10000);
        st = KeWaitForSingleObject(&ctx->Done, Executive, KernelMode, FALSE,
                                   (TimeoutMs == 0) ? NULL : &timeout);
        if (st == STATUS_TIMEOUT) {
            // 取消后有界等待 2s 确认完成例程已运行；仍未完成则放弃 IRP/ctx 所有权
            // 且不递减 g_PendingBrbs，防止 UAF 与带在飞请求卸载。
            LARGE_INTEGER ct;
            NTSTATUS      w2;

            IoCancelIrp(irp);
            ct.QuadPart = -20000000LL;          // 相对 2s
            w2 = KeWaitForSingleObject(&ctx->Done, Executive, KernelMode, FALSE, &ct);
            if (w2 == STATUS_TIMEOUT) {
                if (g_LogFn) {
                    g_LogFn("brb: cancel no completion in 2s -> LEAK irp=%p ctx=%p (type=0x%04X)",
                            irp, ctx, Brb ? Brb->BrbHeader.Type : 0);
                }
                // 放弃所有权且不递减 g_PendingBrbs，避免释放协议栈仍可能访问的内存
                (VOID)irpMem.Detach();
                (VOID)ctxMem.Detach();
                return STATUS_IO_TIMEOUT;
            }
            // STATUS_TIMEOUT 为正值（NT_SUCCESS 为真），必须转为错误码 STATUS_IO_TIMEOUT
            st = STATUS_IO_TIMEOUT;
        } else {
            st = irp->IoStatus.Status;
        }
    }
    if (g_VerboseLog && g_LogFn) {
        // 注：部分异步 BRB 的 IRP 可能先于结果写回完成，须同时关注 BRB 头状态
        g_LogFn("brb submit: iocall=0x%08X irp=0x%08X brb=0x%08X bt=0x%02X",
                iocall, irp->IoStatus.Status,
                Brb ? Brb->BrbHeader.Status : 0,
                Brb ? Brb->BrbHeader.BtStatus : 0);
    }
    // 至此完成例程已运行（STATUS_MORE_PROCESSING_REQUIRED 保证 IRP 未被系统回收）
    if (Leak) {
        static volatile LONG leaked = 0;
        LONG n = InterlockedIncrement(&leaked);
        if (g_LogFn && (n % 2000) == 0) {
            g_LogFn("brb: LEAK experiment -- %ld irp/ctx kept alive (send path)", n);
        }
        // Leak 模式：故意保留 IRP/ctx 与在飞计数
        (VOID)irpMem.Detach();
        (VOID)ctxMem.Detach();
        return st;
    }

    IoSetCancelRoutine(irp, NULL);
    IoSetCompletionRoutine(irp, NULL, NULL, FALSE, FALSE, FALSE);
    //  irpMem / ctxMem 出作用域自动释放（IoFreeIrp + ExFreePoolWithTag）
    InterlockedDecrement(&g_PendingBrbs);

    // 关键：bthport 把真实结果放在 BRB 头里，IRP 状态可能仍是 SUCCESS
    if (NT_SUCCESS(st) && Brb != NULL && !NT_SUCCESS(Brb->BrbHeader.Status)) {
        st = Brb->BrbHeader.Status;
    }
    return st;
}

// 卸载或拆通道前等待所有在飞 BRB 归零，避免 0xCE
NTSTATUS
BthL2capWaitIdle(_In_ ULONG TimeoutMs)
{
    LARGE_INTEGER iv;
    LONGLONG t0 = (LONGLONG)KeQueryInterruptTime();
    LONGLONG budget = (LONGLONG)TimeoutMs * 10000LL;

    iv.QuadPart = -10000LL;                 // 相对 1ms

    for (;;) {
        LONG pending = InterlockedCompareExchange(&g_PendingBrbs, 0, 0);
        if (pending == 0) return STATUS_SUCCESS;

        if ((LONGLONG)KeQueryInterruptTime() - t0 >= budget) {
            if (g_LogFn) {
                g_LogFn("wait idle: TIMEOUT with %ld BRB(s) still in flight", pending);
            }
            return STATUS_TIMEOUT;
        }
        // 让出 CPU 等待完成路径递减 g_PendingBrbs
        KeDelayExecutionThread(KernelMode, FALSE, &iv);
    }
}

// ------------------------------------------------------------- 地址解析 ---
NTSTATUS
BthParseAddress(_In_ PCSTR Str, _Out_ PBTH_ADDR Out)
{
    BTH_ADDR v = 0;
    ULONG    nibbles = 0;

    if (Str == NULL || Out == NULL) return STATUS_INVALID_PARAMETER;

    while (*Str && nibbles < 12) {
        CHAR c = *Str++;
        ULONG d;
        if (c == ':' || c == '-') continue;
        if (c >= '0' && c <= '9')      d = (ULONG)(c - '0');
        else if (c >= 'a' && c <= 'f') d = (ULONG)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') d = (ULONG)(c - 'A' + 10);
        else return STATUS_INVALID_PARAMETER;

        v = (v << 4) | d;
        nibbles++;
    }
    if (nibbles != 12) return STATUS_INVALID_PARAMETER;

    *Out = v;
    return STATUS_SUCCESS;
}

// ------------------------------------------------------------------ RAII --
// BRB RAII 守卫：析构时自动调用 BthFreeBrb；无法确认协议栈已归还时调用 Detach。
namespace {

class BrbGuard final {
public:
    BrbGuard() = default;
    BrbGuard(const BrbGuard&) = delete;
    BrbGuard& operator=(const BrbGuard&) = delete;
    ~BrbGuard() { Release(); }

    //  接管刚分配出来的 BRB，返回同一个指针，方便写成一行
    PBRB Adopt(_In_opt_ PBRB Brb) noexcept
    {
        Release();
        Owned_ = Brb;
        return Owned_;
    }

    //  放弃所有权：协议栈可能还会往这块内存里写，宁可泄漏也不释放
    PBRB Detach() noexcept
    {
        PBRB p = Owned_;
        Owned_ = NULL;
        return p;
    }

private:
    void Release() noexcept
    {
        if (Owned_ != NULL) {
            if (g_If.BthFreeBrb != NULL) g_If.BthFreeBrb(Owned_);
            Owned_ = NULL;
        }
    }

    PBRB Owned_ = NULL;
};

} // namespace

// ------------------------------------------------------------- 自检 BRB ---
// L2CAP Echo 探针
NTSTATUS
BthL2capPing(_In_ BTH_ADDR Addr, _Out_ PULONG RespLen)
{
    NTSTATUS st;
    PBRB brb;
    BrbGuard guard;

    *RespLen = 0;
    if (!g_IfReady) return STATUS_INVALID_DEVICE_STATE;

    brb = guard.Adopt(g_If.BthAllocateBrb(BRB_L2CA_PING, BTHL2CAP_TAG));
    if (brb == NULL) return STATUS_INSUFFICIENT_RESOURCES;

    brb->BrbL2caPing.BtAddress         = Addr;
    brb->BrbL2caPing.PingRequestLength = 4;
    brb->BrbL2caPing.PingRequestData[0] = 'L';
    brb->BrbL2caPing.PingRequestData[1] = 'D';
    brb->BrbL2caPing.PingRequestData[2] = 'A';
    brb->BrbL2caPing.PingRequestData[3] = 'C';

    st = SubmitBrb(brb, 6000, FALSE);
    if (NT_SUCCESS(st)) {
        *RespLen = brb->BrbL2caPing.PingResponseLength;
        if (g_LogFn) {
            g_LogFn("ping OK: respLen=%u ok0=%u type=MIRROR?0x%02X",
                    *RespLen,
                    (ULONG)((*RespLen >= 1) ? brb->BrbL2caPing.PingResponseData[0] : 0),
                    (ULONG)((*RespLen >= 2) ? brb->BrbL2caPing.PingResponseData[1] : 0));
        }
    } else if (g_LogFn) {
        g_LogFn("ping FAIL: st=0x%08X brb=0x%08X bt=0x%02X",
                st, brb->BrbL2caPing.Hdr.Status, brb->BrbL2caPing.Hdr.BtStatus);
    }
    return st;
}

NTSTATUS
BthL2capGetLocalAddress(_Out_ PBTH_ADDR Out)
{
    NTSTATUS st;
    PBRB brb;
    BrbGuard guard;

    *Out = 0;
    if (!g_IfReady) return STATUS_INVALID_DEVICE_STATE;

    brb = guard.Adopt(g_If.BthAllocateBrb(BRB_HCI_GET_LOCAL_BD_ADDR, BTHL2CAP_TAG));
    if (brb == NULL) return STATUS_INSUFFICIENT_RESOURCES;

    st = SubmitBrb(brb, 5000, FALSE);
    if (NT_SUCCESS(st)) {
        *Out = brb->BrbGetLocalBdAddress.BtAddress;
    } else if (g_LogFn) {
        g_LogFn("local addr FAIL: status=0x%08X btStatus=0x%02X",
                brb->BrbGetLocalBdAddress.Hdr.Status,
                brb->BrbGetLocalBdAddress.Hdr.BtStatus);
    }
    return st;
}

// ------------------------------------------------------------- 打开通道 ---
NTSTATUS
BthL2capOpenEx(_In_ BTH_ADDR Addr, _In_ USHORT Psm, _Out_ PBTH_L2CAP_CHAN Chan,
              _In_ ULONG PollMs)
{
    NTSTATUS st;
    PBRB brb;
    BrbGuard guard;
    USHORT   mtu;

    if (!g_IfReady) return STATUS_INVALID_DEVICE_STATE;
    if (Chan == NULL) return STATUS_INVALID_PARAMETER;

    RtlZeroMemory(Chan, sizeof(*Chan));
    Chan->BtAddress = Addr;

    // 信令通道使用 679 MTU，其它通道使用默认 1500
    mtu = (Psm == AVDTP_SIGNAL_PSM) ? L2CAP_MTU_SIGNALING : L2CAP_MTU_DEFAULT;

    brb = guard.Adopt(g_If.BthAllocateBrb(BRB_L2CA_OPEN_CHANNEL, BTHL2CAP_TAG));
    if (brb == NULL) return STATUS_INSUFFICIENT_RESOURCES;

    brb->BrbL2caOpenChannel.BtAddress    = Addr;
    brb->BrbL2caOpenChannel.Psm          = Psm;
    brb->BrbL2caOpenChannel.ChannelFlags = g_L2capChannelFlags;

    brb->BrbL2caOpenChannel.ConfigOut.Flags = CFG_MTU;
    brb->BrbL2caOpenChannel.ConfigOut.Mtu.Min       = 48;
    brb->BrbL2caOpenChannel.ConfigOut.Mtu.Preferred = mtu;
    brb->BrbL2caOpenChannel.ConfigOut.Mtu.Max       = mtu;

    brb->BrbL2caOpenChannel.ConfigIn.Flags = CFG_MTU;
    brb->BrbL2caOpenChannel.ConfigIn.Mtu.Min       = 48;
    brb->BrbL2caOpenChannel.ConfigIn.Mtu.Preferred = mtu;
    brb->BrbL2caOpenChannel.ConfigIn.Mtu.Max       = mtu;

    // 注册断链与配置协商回调，不设 CALLBACK_RECV_PACKET（数据统一由 ACL_TRANSFER IN 读取）
    brb->BrbL2caOpenChannel.CallbackFlags    = L2CAP_CB_FLAGS;
    brb->BrbL2caOpenChannel.Callback         = LdacL2capIndication;
    brb->BrbL2caOpenChannel.CallbackContext  = NULL;
    // CallbackFlags 非 0 时 bthddi 强制要求 ReferenceObject 非空，否则同步返回 STATUS_INVALID_PARAMETER
    brb->BrbL2caOpenChannel.ReferenceObject  = (g_RefDo != NULL) ? (PVOID)g_RefDo : (PVOID)g_Pdo;
    brb->BrbL2caOpenChannel.IncomingQueueDepth = 4;

    st = SubmitBrb(brb, OPEN_TIMEOUT_MS, FALSE);

    // BRB_L2CA_OPEN_CHANNEL 异步写回 ChannelHandle/OutResults：按墙上时间轮询等待，
    // 超时未拿到句柄时必须 Detach 泄漏 BRB，防止协议栈后续写回引发 UAF。
    {
        LARGE_INTEGER iv;
        ULONG i = 0;
        LONGLONG t0 = (LONGLONG)KeQueryInterruptTime();   // 100ns
        LONGLONG budget = (LONGLONG)PollMs * 10000LL;

        // 按墙上时间（KeQueryInterruptTime）控制预算，避免 1ms 相对延时被系统 tick 放大
        iv.QuadPart = -10000LL;                 // 相对 1ms
        for (;;) {
            if (brb->BrbL2caOpenChannel.ChannelHandle != NULL) break;
            // BtStatus 离开 0xFF 哨兵说明协议栈已写入结果
            if (brb->BrbL2caOpenChannel.Hdr.BtStatus != 0xFF &&
                brb->BrbL2caOpenChannel.Hdr.BtStatus != 0x00) break;
            if (!NT_SUCCESS(brb->BrbL2caOpenChannel.Hdr.Status) &&
                brb->BrbL2caOpenChannel.Hdr.Status != 0) break;
            if ((LONGLONG)KeQueryInterruptTime() - t0 >= budget) break;
            KeDelayExecutionThread(KernelMode, FALSE, &iv);
            i++;
        }

        if (g_LogFn) {
            // Response 与 Psm 在 bthddi 中共用 union，主动 open 时该位置为 Psm
            g_LogFn("open poll: %u ms  handle=0x%X mtu=%u outMtu=%u brb=0x%08X bt=0x%02X psm=%u respSt=%u cf=0x%X",
                    i, (ULONG)(ULONG_PTR)brb->BrbL2caOpenChannel.ChannelHandle,
                    brb->BrbL2caOpenChannel.OutResults.Params.Mtu,
                    brb->BrbL2caOpenChannel.InResults.Params.Mtu,
                    brb->BrbL2caOpenChannel.Hdr.Status,
                    brb->BrbL2caOpenChannel.Hdr.BtStatus,
                    (ULONG)brb->BrbL2caOpenChannel.Psm,
                    (ULONG)brb->BrbL2caOpenChannel.ResponseStatus,
                    g_L2capChannelFlags);
        }

        if (brb->BrbL2caOpenChannel.ChannelHandle == NULL) {
            if (NT_SUCCESS(st)) {
                st = NT_SUCCESS(brb->BrbL2caOpenChannel.Hdr.Status)
                         ? STATUS_IO_TIMEOUT
                         : brb->BrbL2caOpenChannel.Hdr.Status;
            }
            if (g_LogFn) {
                g_LogFn("open FAILED: st=0x%08X (BRB leaked on purpose)", st);
            }
            // 协议栈可能仍会写回 ChannelHandle，放弃所有权避免 UAF
            guard.Detach();
            return st;
        }

        Chan->Handle = brb->BrbL2caOpenChannel.ChannelHandle;
        Chan->Mtu    = brb->BrbL2caOpenChannel.OutResults.Params.Mtu;
        Chan->Open   = TRUE;
        if (g_LogFn) {
            g_LogFn("open OK: handle=0x%X mtu=%u outFlags=0x%X inFlags=0x%X outMtu=%u inMtu=%u",
                    (ULONG)(ULONG_PTR)Chan->Handle, Chan->Mtu,
                    brb->BrbL2caOpenChannel.OutResults.Params.Flags,
                    brb->BrbL2caOpenChannel.InResults.Params.Flags,
                    brb->BrbL2caOpenChannel.OutResults.Params.Mtu,
                    brb->BrbL2caOpenChannel.InResults.Params.Mtu);
        }
    }
    return STATUS_SUCCESS;
}

// 默认 8 秒等待预算
NTSTATUS
BthL2capOpen(_In_ BTH_ADDR Addr, _In_ USHORT Psm, _Out_ PBTH_L2CAP_CHAN Chan)
{
    return BthL2capOpenEx(Addr, Psm, Chan, 8000);
}

// --------------------------------------------------------------- 发送 ---
// ACL_TRANSFER 的 Buffer 必须位于非分页内存（NonPagedPoolNx），
// 以供 HCI 层在 DISPATCH_LEVEL/DPC 直接访问，不能直接传入可分页的内核栈缓冲。
static PVOID
AclAlloc(_In_ ULONG Len)
{
    if (Len == 0) return NULL;
    return ExAllocatePoolWithTag(NonPagedPoolNx, (SIZE_T)Len, BTHL2CAP_TAG);
}

NTSTATUS
BthL2capSend(_In_ PBTH_L2CAP_CHAN Chan, _In_reads_(Len) const UCHAR* Buf, _In_ ULONG Len)
{
    NTSTATUS st;
    PBRB brb;
    BrbGuard guard;
    PUCHAR   tmp;

    if (!g_IfReady || Chan == NULL || !Chan->Open) return STATUS_INVALID_DEVICE_STATE;
    if (Buf == NULL || Len == 0) return STATUS_INVALID_PARAMETER;

    PoolGuard acl(AclAlloc(Len), BTHL2CAP_TAG);
    tmp = static_cast<PUCHAR>(acl.Get());
    if (tmp == NULL) return STATUS_INSUFFICIENT_RESOURCES;
    RtlCopyMemory(tmp, Buf, Len);

    brb = guard.Adopt(g_If.BthAllocateBrb(BRB_L2CA_ACL_TRANSFER, BTHL2CAP_TAG));
    if (brb == NULL) return STATUS_INSUFFICIENT_RESOURCES;   // acl 自动释放

    brb->BrbL2caAclTransfer.BtAddress     = Chan->BtAddress;
    brb->BrbL2caAclTransfer.ChannelHandle = Chan->Handle;
    brb->BrbL2caAclTransfer.TransferFlags = ACL_TRANSFER_DIRECTION_OUT;
    brb->BrbL2caAclTransfer.BufferSize    = Len;
    brb->BrbL2caAclTransfer.Buffer        = tmp;
    brb->BrbL2caAclTransfer.BufferMDL     = NULL;
    brb->BrbL2caAclTransfer.Timeout       = 0;

    st = SubmitBrb(brb, 5000, FALSE);
    {
        static volatile LONG s_SendFailCnt = 0;
        if (NT_SUCCESS(st)) {
            InterlockedExchange(&s_SendFailCnt, 0);
        } else {
            LONG n = InterlockedIncrement(&s_SendFailCnt);
            //  节流写盘：避免链路抖动时每包同步 FILE_WRITE_THROUGH 把音频彻底拖死
            if (g_LogFn && (n == 1 || (n & 63) == 0)) {
                g_LogFn("send FAIL (#%ld): status=0x%08X btStatus=0x%02X handle=0x%X len=%u",
                        n, brb->BrbL2caAclTransfer.Hdr.Status,
                        brb->BrbL2caAclTransfer.Hdr.BtStatus,
                        (ULONG)(ULONG_PTR)Chan->Handle, Len);
            }
        }
    }
    return st;   // acl 出作用域释放
}

// --------------------------------------------------------------- 接收 ---
NTSTATUS
BthL2capRecv(_In_ PBTH_L2CAP_CHAN Chan, _Out_writes_(Cap) UCHAR* Buf,
             _In_ ULONG Cap, _In_ ULONG TimeoutMs, _Out_ PULONG Got)
{
    NTSTATUS st;
    PBRB brb;
    BrbGuard guard;
    PUCHAR   tmp;
    ULONG    got = 0;

    *Got = 0;
    if (!g_IfReady || Chan == NULL || !Chan->Open) return STATUS_INVALID_DEVICE_STATE;
    if (Buf == NULL || Cap == 0) return STATUS_INVALID_PARAMETER;

    PoolGuard acl(AclAlloc(Cap), BTHL2CAP_TAG);
    tmp = static_cast<PUCHAR>(acl.Get());
    if (tmp == NULL) return STATUS_INSUFFICIENT_RESOURCES;

    brb = guard.Adopt(g_If.BthAllocateBrb(BRB_L2CA_ACL_TRANSFER, BTHL2CAP_TAG));
    if (brb == NULL) return STATUS_INSUFFICIENT_RESOURCES;   // acl 自动释放

    brb->BrbL2caAclTransfer.BtAddress     = Chan->BtAddress;
    brb->BrbL2caAclTransfer.ChannelHandle = Chan->Handle;
    brb->BrbL2caAclTransfer.TransferFlags =
        ACL_TRANSFER_DIRECTION_IN | ACL_SHORT_TRANSFER_OK | ACL_TRANSFER_TIMEOUT;
    brb->BrbL2caAclTransfer.BufferSize    = Cap;
    brb->BrbL2caAclTransfer.Buffer        = tmp;
    brb->BrbL2caAclTransfer.BufferMDL     = NULL;
    brb->BrbL2caAclTransfer.Timeout       = (LONGLONG)TimeoutMs;

    if (g_VerboseLog && g_LogFn) {
        g_LogFn("recv submit: type=0x%04X len=%u addr=%p handle=0x%X flags=0x%X size=%u to=%d cap=%u",
                (ULONG)brb->BrbL2caAclTransfer.Hdr.Type,
                (ULONG)brb->BrbL2caAclTransfer.Hdr.Length,
                (PVOID)(ULONG_PTR)Chan->BtAddress,
                (ULONG)(ULONG_PTR)Chan->Handle,
                brb->BrbL2caAclTransfer.TransferFlags,
                brb->BrbL2caAclTransfer.BufferSize,
                (LONG)brb->BrbL2caAclTransfer.Timeout,
                Cap);
    }

    st = SubmitBrb(brb, TimeoutMs + 2000, FALSE);
    if (NT_SUCCESS(st)) {
        // WDK：BufferSize 为 [IN/OUT]，成功时返回实际读取字节数
        got = brb->BrbL2caAclTransfer.BufferSize;
        if (got > Cap) got = Cap;
        RtlCopyMemory(Buf, tmp, got);
        *Got = got;
    } else if (g_LogFn) {
        // 注：Log.c 格式化器中 l 修饰符按 64 位取参，32 位字段使用 %u/%d
        g_LogFn("recv FAIL: st=0x%08X brb=0x%08X bt=0x%02X cap=%u inBufSz=%u rem=%u handle=0x%X flags=0x%X to=%d",
                st,
                brb->BrbL2caAclTransfer.Hdr.Status,
                brb->BrbL2caAclTransfer.Hdr.BtStatus,
                Cap,
                brb->BrbL2caAclTransfer.BufferSize,
                brb->BrbL2caAclTransfer.RemainingBufferSize,
                (ULONG)(ULONG_PTR)Chan->Handle,
                brb->BrbL2caAclTransfer.TransferFlags,
                (LONG)brb->BrbL2caAclTransfer.Timeout);
    }
    return st;   // acl 出作用域释放
}

// ===================================================== 服务端：接住拨入 ===
// 监听特定远端的 PSM 25 入站连接，接管设备主动发起的 AVDTP 信令/传输通道。

static L2CAP_SERVER_HANDLE g_SrvHandle = NULL;
static BTH_ADDR            g_SrvAddr   = 0;      // 注册时用的远端地址（注销必须原样传回）
static PDEVICE_OBJECT      g_WorkDo    = NULL;
static BTH_L2CAP_CHAN      g_Inbound;            // 设备拨入的第 1 条（AVDTP 信令）
static KEVENT              g_InboundEvent;
static BOOLEAN             g_SrvEventsInit = FALSE;   // 事件对象只许初始化一次
static BTH_L2CAP_CHAN      g_Inbound2;           // 设备拨入的第 2 条（媒体传输通道）
static KEVENT              g_Inbound2Event;
static BOOLEAN             g_SrvInit = FALSE;

struct ACCEPT_WORK {
    PIO_WORKITEM         Item;      // 注册时预分配，终生复用（不在 DISPATCH 上分配/释放）
    BTH_ADDR             Addr;
    L2CAP_CHANNEL_HANDLE Handle;
    LONG                 Queued;    // 1 = 工作项正在排队/执行
};
static struct ACCEPT_WORK g_Accept;

static VOID
LdacL2capIndication(_In_opt_ PVOID Context,
                    _In_ INDICATION_CODE Code,
                    _In_ PINDICATION_PARAMETERS Params);

#ifndef AVDTP_SIGNAL_PSM
#define AVDTP_SIGNAL_PSM 25
#endif

// --------------------------------------------------------------- 关闭 ---
VOID
BthL2capClose(_In_ PBTH_L2CAP_CHAN Chan)
{
    NTSTATUS st;
    PBRB brb;
    BrbGuard guard;

    if (!g_IfReady || Chan == NULL || !Chan->Open) return;

    // 若关的是拨入通道，同步服务端状态
    if (g_SrvInit && g_Inbound.Open && Chan->Handle == g_Inbound.Handle) {
        g_Inbound.Open   = FALSE;
        g_Inbound.Handle = NULL;
    }

    brb = guard.Adopt(g_If.BthAllocateBrb(BRB_L2CA_CLOSE_CHANNEL, BTHL2CAP_TAG));
    if (brb != NULL) {
        brb->BrbL2caCloseChannel.BtAddress     = Chan->BtAddress;
        brb->BrbL2caCloseChannel.ChannelHandle = Chan->Handle;
        st = SubmitBrb(brb, 5000, FALSE);
        UNREFERENCED_PARAMETER(st);
    }
    Chan->Open = FALSE;
    Chan->Handle = 0;
}

// 关闭对端拨入通道，释放其持有的 ReferenceObject 引用以允许驱动卸载
VOID
BthL2capCloseInbound(VOID)
{
    if (g_Inbound.Open) {
        if (g_LogFn)
            g_LogFn("close inbound: handle=0x%X", (ULONG)(ULONG_PTR)g_Inbound.Handle);
        BthL2capClose(&g_Inbound);
    }
}

// ===================================================== 服务端：接住拨入 ===
//  （全局变量与回调实现见上方；此处为注册/接受/取通道的逻辑）

// 系统工作项（PASSIVE_LEVEL）：异步发 OPEN_CHANNEL_RESPONSE 接受拨入。
// 绝不能在 indication 回调里同步等 BRB——那会卡死整个蓝牙栈线程。
static VOID
LdacAcceptWorker(_In_ PDEVICE_OBJECT DeviceObject, _In_opt_ PVOID Context)
{
    PBRB                 brb;
    BrbGuard             guard;
    NTSTATUS             st;
    PIO_WORKITEM         item   = g_Accept.Item;
    BTH_ADDR             addr   = g_Accept.Addr;
    L2CAP_CHANNEL_HANDLE handle = g_Accept.Handle;

    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(DeviceObject);

    //  先把参数拷到局部变量，再放开 Queued 标志，杜绝第二条入站连接覆盖正在用的句柄/地址。
    InterlockedExchange(&g_Accept.Queued, 0);

    if (!g_IfReady || item == NULL) {
        return;
    }

    brb = guard.Adopt(g_If.BthAllocateBrb(BRB_L2CA_OPEN_CHANNEL_RESPONSE, BTHL2CAP_TAG));
    if (brb != NULL) {
        brb->BrbL2caOpenChannel.ChannelHandle  = handle; // = indication 的 ConnectionHandle
        brb->BrbL2caOpenChannel.BtAddress      = addr;
        // RejectInbound 非 0 时返回 NO_RESOURCES 拒绝入站
        brb->BrbL2caOpenChannel.Response       = g_L2capRejectInbound
                                                   ? CONNECT_RSP_RESULT_NO_RESOURCES
                                                   : CONNECT_RSP_RESULT_SUCCESS; // union 覆盖 Psm
        brb->BrbL2caOpenChannel.ChannelFlags   = 0;
        brb->BrbL2caOpenChannel.ConfigIn.Flags = 0;   // 全盘接受远端配置
        brb->BrbL2caOpenChannel.CallbackFlags  = L2CAP_CB_FLAGS;
        brb->BrbL2caOpenChannel.Callback       = LdacL2capIndication;
        brb->BrbL2caOpenChannel.CallbackContext = NULL;
        brb->BrbL2caOpenChannel.ReferenceObject = DeviceObject;
        brb->BrbL2caOpenChannel.IncomingQueueDepth = 10;

        st = SubmitBrb(brb, 5000, FALSE);
        if (NT_SUCCESS(st) && g_L2capRejectInbound) {
            if (g_LogFn)
                g_LogFn("inbound REJECTED on purpose (RejectInbound=1) addr=0x%X%08X",
                        (ULONG)(addr >> 32), (ULONG)(addr & 0xFFFFFFFF));
        } else if (NT_SUCCESS(st)) {
            PBTH_L2CAP_CHAN slot;
            PKEVENT         evt;

            //  第一条 = 信令；第二条 = 传输通道（sink 自己拨进来的）
            if (!g_Inbound.Open) {
                slot = &g_Inbound;
                evt  = &g_InboundEvent;
            } else {
                slot = &g_Inbound2;
                evt  = &g_Inbound2Event;
            }
            slot->BtAddress = addr;
            slot->Handle    = brb->BrbL2caOpenChannel.ChannelHandle;
            slot->Mtu       = (USHORT)brb->BrbL2caOpenChannel.OutResults.Params.Mtu;
            slot->Open      = TRUE;
            KeSetEvent(evt, IO_NO_INCREMENT, FALSE);
            if (g_LogFn)
                g_LogFn("inbound ACCEPTED (%s): handle=0x%p mtu=%u addr=0x%X%08X",
                        (slot == &g_Inbound) ? "signaling" : "transport",
                        (ULONG)(ULONG_PTR)slot->Handle, slot->Mtu,
                        (ULONG)(addr >> 32), (ULONG)(addr & 0xFFFFFFFF));
        } else if (g_LogFn) {
            g_LogFn("inbound accept FAILED 0x%08X btStatus=0x%02X", st,
                    brb->BrbL2caOpenChannel.Hdr.BtStatus);
        }
    }
    // 工作项终生复用，此处不释放
}

//  Driver.cpp 里的会话通道（断开指示里要按 handle 清掉）
extern "C" {
extern BTH_L2CAP_CHAN g_SigChan;
extern BTH_L2CAP_CHAN g_MediaChan;
extern LONG           g_State;        // 0 = IDLE
VOID LdacOnL2capDisconnect(_In_ L2CAP_CHANNEL_HANDLE Handle);
}

// L2CAP 指示回调：可能在 DISPATCH_LEVEL，绝不阻塞
static VOID
LdacL2capIndication(_In_opt_ PVOID Context,
                    _In_ INDICATION_CODE Code,
                    _In_ PINDICATION_PARAMETERS Params)
{
    UNREFERENCED_PARAMETER(Context);

    switch (Code) {
    case IndicationRemoteConnect:
        if (g_LogFn)
            g_LogFn("indication: REMOTE CONNECT addr=0x%X%08X handle=0x%p psm=%u",
                    (ULONG)(Params->BtAddress >> 32),
                    (ULONG)(Params->BtAddress & 0xFFFFFFFF),
                    (ULONG)(ULONG_PTR)Params->ConnectionHandle,
                    (ULONG)Params->Parameters.Connect.Request.PSM);
        //  先抢占 Queued 标志再写 Addr/Handle，防止覆盖仍在读取中的上一次请求
        if (g_WorkDo != NULL && g_Accept.Item != NULL) {
            if (InterlockedCompareExchange(&g_Accept.Queued, 1, 0) == 0) {
                g_Accept.Addr   = Params->BtAddress;
                g_Accept.Handle = Params->ConnectionHandle;
                IoQueueWorkItem(g_Accept.Item, LdacAcceptWorker,
                                DelayedWorkQueue, NULL);
            } else if (g_LogFn) {
                g_LogFn("indication: connect IGNORED (worker busy)");
            }
        } else if (g_LogFn) {
            g_LogFn("indication: connect IGNORED (no work item / no device)");
        }
        break;

    case IndicationRemoteDisconnect:
        // 递增断链计数并清理所有匹配句柄的通道与用户态槽位
        InterlockedIncrement(&g_L2capDrops);
        if (g_LogFn)
            g_LogFn("indication: DISCONNECT handle=0x%p reason=%d closeNow=%u drops=%d",
                    (ULONG)(ULONG_PTR)Params->ConnectionHandle,
                    (LONG)Params->Parameters.Disconnect.Reason,
                    (ULONG)Params->Parameters.Disconnect.CloseNow,
                    (LONG)g_L2capDrops);
        //  所有通道（含用户态槽位）都要按 handle 清！
        {
            PBTH_L2CAP_CHAN chans[4];
            ULONG i;
            chans[0] = &g_Inbound;
            chans[1] = &g_Inbound2;
            chans[2] = &g_SigChan;
            chans[3] = &g_MediaChan;
            for (i = 0; i < 4; i++) {
                if (chans[i]->Open && chans[i]->Handle == Params->ConnectionHandle) {
                    chans[i]->Open   = FALSE;
                    chans[i]->Handle = NULL;
                    if (g_LogFn) g_LogFn("indication: cleared %u-th channel (handle=0x%p)",
                                         i, (ULONG_PTR)Params->ConnectionHandle);
                }
            }
            LdacOnL2capDisconnect(Params->ConnectionHandle);
            InterlockedExchange(&g_State, 0);
            if (g_LogFn) g_LogFn("indication: state -> IDLE");
        }
        break;

    case IndicationRemoteConfigRequest:
        //  远端（耳机）发来的 L2CAP 配置请求。带 QOS 时如果不设
        //  CALLBACK_CONFIG_QOS，bthddi 会直接拆链。
        if (g_LogFn)
            g_LogFn("indication: CONFIG REQ handle=0x%p askedFlags=0x%X resp=%u",
                    (ULONG)(ULONG_PTR)Params->ConnectionHandle,
                    Params->Parameters.ConfigRequest.RequestedParams.Flags,
                    (ULONG)Params->Parameters.ConfigRequest.Response);
        break;

    case IndicationRemoteConfigResponse:
        if (g_LogFn)
            g_LogFn("indication: CONFIG RSP handle=0x%p resp=%u rejectedFlags=0x%X unknown=%u",
                    (ULONG)(ULONG_PTR)Params->ConnectionHandle,
                    (ULONG)Params->Parameters.ConfigResponse.Response,
                    Params->Parameters.ConfigResponse.RejectedParams.Flags,
                    Params->Parameters.ConfigResponse.NumUnknownTypes);
        break;

    case IndicationRecvPacket:
        // 未启用 CALLBACK_RECV_PACKET 时不应触发
        if (g_LogFn)
            g_LogFn("indication: RECV PACKET handle=0x%p len=%u qlen=%u",
                    (ULONG)(ULONG_PTR)Params->ConnectionHandle,
                    Params->Parameters.RecvPacket.PacketLength,
                    Params->Parameters.RecvPacket.TotalQueueLength);
        break;

    default:
        // AddReference/ReleaseReference：引用已由 ReferenceObject 托管
        break;
    }
}

BOOLEAN
BthL2capIsServerRegistered(VOID)
{
    return g_SrvInit ? TRUE : FALSE;
}

NTSTATUS
BthL2capRegisterServer(_In_ PDEVICE_OBJECT RefDevice, _In_ BTH_ADDR RemoteAddr)
{
    PBRB brb;
    BrbGuard guard;
    NTSTATUS st;

    if (!g_IfReady) return STATUS_INVALID_DEVICE_STATE;

    // RefDevice 应传入与驱动同生命周期的控制设备，避免绑定到随重枚举销毁的 FDO
    if (g_SrvHandle != NULL) {
        if (g_RefDo == RefDevice) {
            if (g_LogFn) g_LogFn("server already registered, skip duplicate (srv=0x%p)",
                                 (ULONG)(ULONG_PTR)g_SrvHandle);
            return STATUS_SUCCESS;
        }
        // reference 变更时先注销旧注册再重挂
        if (g_LogFn) g_LogFn("server reference changed, re-registering");
        BthL2capUnregisterServer();
    }
    g_RefDo = RefDevice;

    g_WorkDo = RefDevice;

    // 在 PASSIVE_LEVEL 预分配工作项并复用，避免在 DISPATCH_LEVEL indication 回调中分配
    if (g_Accept.Item == NULL) {
        g_Accept.Item = IoAllocateWorkItem(RefDevice);
        if (g_LogFn) g_LogFn("accept work item preallocated = 0x%p", g_Accept.Item);
    }
    RtlZeroMemory(&g_Inbound, sizeof(g_Inbound));
    RtlZeroMemory(&g_Inbound2, sizeof(g_Inbound2));
    // 事件对象只初始化一次：重复 KeInitializeEvent 会重置 WaitListHead，
    // 若已有线程阻塞等待会导致等待链表损坏（0x139_3）；重注册时仅调用 KeResetEvent。
    if (!g_SrvEventsInit) {
        KeInitializeEvent(&g_InboundEvent,  NotificationEvent, FALSE);
        KeInitializeEvent(&g_Inbound2Event, NotificationEvent, FALSE);
        g_SrvEventsInit = TRUE;
    } else {
        KeResetEvent(&g_InboundEvent);
        KeResetEvent(&g_Inbound2Event);
    }
    g_SrvInit = TRUE;

    // 「特定远端 + PSM」注册：通配 PSM 25 可能被 inbox btha2dp 占着，
    // 特定配对可与其它驱动的通配注册共存（MS 文档明确允许）
    brb = guard.Adopt(g_If.BthAllocateBrb(BRB_L2CA_REGISTER_SERVER, BTHL2CAP_TAG));
    if (brb == NULL) return STATUS_INSUFFICIENT_RESOURCES;

    brb->BrbL2caRegisterServer.BtAddress   = RemoteAddr;
    brb->BrbL2caRegisterServer.PSM         = AVDTP_SIGNAL_PSM;
    brb->BrbL2caRegisterServer.IndicationFlags = 0;
    brb->BrbL2caRegisterServer.IndicationCallback = LdacL2capIndication;
    brb->BrbL2caRegisterServer.IndicationCallbackContext = NULL;
    brb->BrbL2caRegisterServer.ReferenceObject = RefDevice;

    st = SubmitBrb(brb, 5000, FALSE);

    if (NT_SUCCESS(st)) {
        g_SrvAddr   = RemoteAddr;          // 注销时要原样传回，别丢
        g_SrvHandle = brb->BrbL2caRegisterServer.ServerHandle;
        if (g_LogFn)
            g_LogFn("server registered: specific remote PSM %u, srv=0x%p",
                    AVDTP_SIGNAL_PSM, (ULONG)(ULONG_PTR)g_SrvHandle);

        // REGISTER_SERVER 之后必须调用 BRB_REGISTER_PSM 向协议栈登记 PSM，否则入站连接会被拒
        {
            BrbGuard psmGuard;
            PBRB     psmBrb;
            NTSTATUS stPsm;

            psmBrb = psmGuard.Adopt(g_If.BthAllocateBrb(BRB_REGISTER_PSM, BTHL2CAP_TAG));
            if (psmBrb == NULL) {
                st = STATUS_INSUFFICIENT_RESOURCES;
            } else {
                psmBrb->BrbPsm.Psm = AVDTP_SIGNAL_PSM;
                stPsm = SubmitBrb(psmBrb, 5000, FALSE);
                if (NT_SUCCESS(stPsm)) {
                    if (g_LogFn) g_LogFn("PSM %u registered with stack", AVDTP_SIGNAL_PSM);
                } else {
                    if (g_LogFn) g_LogFn("register PSM %u FAILED 0x%08X",
                                         AVDTP_SIGNAL_PSM, stPsm);
                    st = stPsm;
                }
            }
        }
    } else if (g_LogFn) {
        g_LogFn("register server FAILED 0x%08X", st);
    }
    return st;
}

VOID
BthL2capUnregisterServer(VOID){
    PBRB brb;
    BrbGuard guard;
    NTSTATUS st;

    if (!g_SrvInit || !g_IfReady) {
        if (g_LogFn) g_LogFn("unregister: skipped (srvInit=%u ifReady=%u)",
                             (ULONG)g_SrvInit, (ULONG)g_IfReady);
        return;
    }

    brb = guard.Adopt(g_If.BthAllocateBrb(BRB_L2CA_UNREGISTER_SERVER, BTHL2CAP_TAG));
    if (brb != NULL) {
        // 注销必须传入注册时的原远端地址（g_SrvAddr），否则 bthport 无法匹配记录并会残留对象引用
        brb->BrbL2caUnregisterServer.BtAddress    = g_SrvAddr;
        brb->BrbL2caUnregisterServer.ServerHandle = g_SrvHandle;
        brb->BrbL2caUnregisterServer.Psm          = AVDTP_SIGNAL_PSM;
        st = SubmitBrb(brb, 5000, FALSE);
        if (g_LogFn)
            g_LogFn("unregister server: st=0x%08X brb=0x%08X addr=0x%X%08X",
                    st, brb->BrbL2caUnregisterServer.Hdr.Status,
                    (ULONG)(g_SrvAddr >> 32), (ULONG)(g_SrvAddr & 0xFFFFFFFF));
    }

    // 对应 RegisterServer 的 BRB_REGISTER_PSM
    brb = guard.Adopt(g_If.BthAllocateBrb(BRB_UNREGISTER_PSM, BTHL2CAP_TAG));
    if (brb != NULL) {
        brb->BrbPsm.Psm = AVDTP_SIGNAL_PSM;
        st = SubmitBrb(brb, 5000, FALSE);
        if (g_LogFn) g_LogFn("unregister PSM %u: st=0x%08X", AVDTP_SIGNAL_PSM, st);
    }

    // 仅清服务端句柄，保留 g_SrvAddr/g_RefDo，以便主动拨出完成后重新注册服务端
    g_SrvHandle = NULL;
    g_SrvInit   = FALSE;
}

BOOLEAN
BthL2capIsInbound(_In_ L2CAP_CHANNEL_HANDLE Handle)
{
    return (g_Inbound.Open && Handle != NULL && g_Inbound.Handle == Handle) ? TRUE : FALSE;
}

NTSTATUS
BthL2capAcquireSignaling(_In_ BTH_ADDR Addr, _Out_ PBTH_L2CAP_CHAN Chan)
{
    NTSTATUS st;

    // 1) 优先复用对端已拨入的信令通道
    if (g_Inbound.Open && g_Inbound.BtAddress == Addr) {
        *Chan = g_Inbound;
        if (g_LogFn)
            g_LogFn("signaling: using inbound channel (mtu=%u)", g_Inbound.Mtu);
        return STATUS_SUCCESS;
    }

    // 2) 无可用入站通道时主动拨出
    st = BthL2capOpen(Addr, AVDTP_SIGNAL_PSM, Chan);
    return st;
}

// 获取传输通道：优先复用对端拨入的第二条 PSM 25 通道，否则主动拨出
NTSTATUS
BthL2capAcquireMedia(_In_ BTH_ADDR Addr, _Out_ PBTH_L2CAP_CHAN Chan)
{
    NTSTATUS st;

    RtlZeroMemory(Chan, sizeof(*Chan));

    if (g_Inbound2.Open && g_Inbound2.BtAddress == Addr) {
        *Chan = g_Inbound2;
        if (g_LogFn)
            g_LogFn("transport: using sink-dialed channel (mtu=%u)", g_Inbound2.Mtu);
        return STATUS_SUCCESS;
    }

    if (g_LogFn) g_LogFn("transport: opening outbound channel");

    // 本地注册着 PSM 25 服务端时，client open 会被 bthport 本地环回而不发空口请求，
    // 因此主动拨出前须先注销本地服务端。
    BthL2capUnregisterServer();

    st = BthL2capOpen(Addr, AVDTP_SIGNAL_PSM, Chan);

    // 无论 open 成败均重新挂回服务端，避免后续对端重连无人监听
    if (g_SrvAddr != 0 && g_RefDo != NULL) {
        NTSTATUS rs = BthL2capRegisterServer(g_RefDo, g_SrvAddr);
        if (g_LogFn)
            g_LogFn("server re-registered after media open attempt: 0x%08X (open=0x%08X)",
                    rs, st);
    }
    return st;
}

// 显式关闭旧信令通道并重试主动拨出新通道（未关闭旧通道前同 PSM 拨出会冲突）
NTSTATUS
BthL2capReopenSignaling(_In_ BTH_ADDR Addr, _Out_ PBTH_L2CAP_CHAN Chan)
{
    NTSTATUS      st = STATUS_IO_TIMEOUT;
    LARGE_INTEGER d;
    ULONG         i;

    BthL2capClose(Chan);
    RtlZeroMemory(Chan, sizeof(*Chan));

    d.QuadPart = -2000000LL;        // 相对 200ms

    for (i = 0; i < 12; i++) {      // 最多约 6 秒
        st = BthL2capOpen(Addr, AVDTP_SIGNAL_PSM, Chan);
        if (NT_SUCCESS(st)) {
            if (g_LogFn)
                g_LogFn("reopen: signaling OK after %u try(s), handle=0x%X mtu=%u",
                        i, (ULONG)(ULONG_PTR)Chan->Handle, Chan->Mtu);
            return STATUS_SUCCESS;
        }
        if (g_LogFn) g_LogFn("reopen: try %u failed 0x%08X", i, st);
        KeDelayExecutionThread(KernelMode, FALSE, &d);
        RtlZeroMemory(Chan, sizeof(*Chan));
    }
    return st;
}


