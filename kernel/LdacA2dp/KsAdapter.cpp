// ============================================================================
//  KsAdapter.cpp - PortCls 适配器入口、动态子设备管理与可选 PCM 观察器
// ============================================================================
//  PortCls 关键约定：
//    1) PcNewPort 须传 CLSID_Port*（非 IID_IPort*）；
//    2) PcRegisterSubdevice 第三参须传 IPort*（非 miniport IUnknown）。
// ============================================================================
#include "LdacKs.h"
#include "Raii.h"

// BTHENUM A2DP 子设备 PDO，供 C 编译单元查询 BDIF 接口（extern "C" 禁止符号修饰）。
extern "C" PDEVICE_OBJECT g_LdacBthPdo = NULL;

// ============================================================================
//  可选 PCM 观察线程（由 LDAC_PCM_MONITOR 控制）
//  在 PASSIVE_LEVEL 轮询环形缓冲，释放音频缓冲前必须停净以避免 UAF。
// ============================================================================
#if LDAC_PCM_MONITOR
typedef struct _VS_PCM {

    PVOID       ThreadObject;      // PKTHREAD
    KEVENT      StopEvent;
    PVOID       Buffer;
    ULONG       Size;
    ULONG       BytesPerSec;
    ULONG       Channels;
    ULONG       Bits;
    BOOLEAN     IsFloat;
    BOOLEAN     Running;
    ULONGLONG   RunStart;          // 100ns，和 GetPosition 同一个锚点

    // 线程内仅更新内存统计，落盘由 LdacPcmStop 在 PASSIVE_LEVEL 执行
    volatile LONG Ticks;           // 轮询计数
    volatile LONG Samples;         // 累计采样数
    LONG          PeakL, PeakR;    // 历史峰值 0..1000
    LONG          LastL, LastR;    // 最近一次采样电平

    // 线性录音缓冲：停止时导出 WAV，满后丢弃以保持时间连续
    PBYTE         CapBuf;          // NonPagedPool
    ULONG         CapSize;         // 字节
    ULONG         CapWritten;      // 已写入字节
    ULONG         LastPos;         // 上次读取位置（帧对齐字节偏移）
    BOOLEAN       CapOverflow;     // 缓冲满标志
} LDAC_PCM;

static LDAC_PCM g_Pcm;
static KSPIN_LOCK g_PcmLock;

#define LDAC_CAP_PATH  L"\\??\\C:\\Users\\Public\\vs-toy-capture.wav"

// 将环形缓冲中新增的完整帧拷贝至线性录音缓冲
static VOID
LdacCaptureNew(_Inout_ LDAC_PCM *pcm, _In_ ULONG head, _In_ ULONG frame)
{
    ULONG delta, first, room;

    if (pcm->CapBuf == NULL || pcm->CapOverflow || frame == 0) return;

    // 自上次轮询以来新写入的字节数
    delta = (head + pcm->Size - pcm->LastPos) % pcm->Size;
    if (delta == 0) return;
    if (delta > pcm->Size) delta = pcm->Size;

    room = pcm->CapSize - pcm->CapWritten;
    if (delta > room) {
        delta = room;
        pcm->CapOverflow = TRUE;                    // 满后停止写入，保持时间连续
    }

    delta -= delta % frame;                         // 仅拷贝整帧
    if (delta == 0) return;

    // 处理环形回绕
    first = pcm->Size - pcm->LastPos;
    if (first > delta) first = delta;

    RtlCopyMemory(pcm->CapBuf + pcm->CapWritten,
                  (PBYTE)pcm->Buffer + pcm->LastPos, first);
    if (delta > first) {
        RtlCopyMemory(pcm->CapBuf + pcm->CapWritten + first,
                      (PBYTE)pcm->Buffer, delta - first);
    }

    pcm->CapWritten += delta;
    pcm->LastPos     = (pcm->LastPos + delta) % pcm->Size;
}

// 读取单样本（16bit PCM / 32bit PCM / 32bit float）并归一化到 0..1000。
// 内核禁用浮点指令，float32 按 IEEE754 正数位模式单调性以纯整数估算。
static LONG
LdacSampleLevel(_In_ PBYTE p, _In_ BOOLEAN IsFloat, _In_ ULONG Bits)
{
    LONG v;

    if (IsFloat && Bits == 32) {
        ULONG bits = *(ULONG *)p;
        bits &= 0x7FFFFFFFUL;                   // 清符号位 == 取绝对值
        if (bits >= 0x3F800000UL) {             // >= 1.0f，已经削顶
            v = 1000;
        } else {
            v = (LONG)(((ULONGLONG)bits * 1000ULL) / 0x3F800000UL);
        }
    } else if (!IsFloat && Bits == 32) {
        // 32bit 整数 PCM
        LONG s = *(LONG *)p;
        if (s < 0) s = -s;
        v = (LONG)(((LONGLONG)s * 1000LL) / 0x80000000LL);
    } else {
        SHORT s = *(SHORT *)p;
        v = s;
        if (v < 0) v = -v;
        v = (v * 1000) / 32768;
    }
    return v;
}

static VOID
LdacPcmThread(_In_ PVOID Context)
{
    LDAC_PCM        *pcm = (LDAC_PCM *)Context;
    LARGE_INTEGER  timeout;

    // 系统线程内禁止文件/注册表 I/O，仅更新内存统计；落盘交由 LdacPcmStop 执行。
    for (;;) {
        LONG  peakL = 0, peakR = 0;

        // 50ms 周期轮询（小于 250ms 环形缓冲时长，避免覆盖）
        timeout.QuadPart = -500000LL;       // 相对 50ms
        if (KeWaitForSingleObject(&pcm->StopEvent, Executive, KernelMode,
                                  FALSE, &timeout) != STATUS_TIMEOUT) {
            break;                          // 收到停止信号
        }

        InterlockedIncrement(&pcm->Ticks);

        // 按帧号取模寻址（o + frame <= Size 恒成立），避免跨过 MDL 映射末尾
        {
            ULONG frame  = (pcm->Bits / 8) * pcm->Channels;
            ULONG frames = frame ? (pcm->Size / frame) : 0;

            if (frames != 0) {
                ULONGLONG elapsed = KeQueryInterruptTime() - pcm->RunStart;
                ULONGLONG written = elapsed * pcm->BytesPerSec / 10000000ULL;
                ULONG     head    = (ULONG)(written % pcm->Size);
                ULONG     window  = pcm->BytesPerSec / 50;      // 20ms
                ULONG     want, startFrame, k;

                head -= head % frame;       // 帧对齐：抓帧和看电平共用同一个指针

                LdacCaptureNew(pcm, head, frame);

                if (window > pcm->Size) window = pcm->Size;
                want = window / frame;
                if (want == 0)  want = 1;
                if (want > frames) want = frames;

                startFrame = ((head + pcm->Size - want * frame) % pcm->Size) / frame;

                for (k = 0; k < want; k++) {
                    ULONG fi = (startFrame + k) % frames;       // 帧号，恒 < frames
                    ULONG o  = fi * frame;                      // o + frame <= Size
                    LONG  l  = LdacSampleLevel((PBYTE)pcm->Buffer + o,
                                             pcm->IsFloat, pcm->Bits);
                    LONG  r  = (pcm->Channels >= 2)
                                 ? LdacSampleLevel((PBYTE)pcm->Buffer + o + pcm->Bits / 8,
                                                 pcm->IsFloat, pcm->Bits)
                                 : l;
                    if (l > peakL) peakL = l;
                    if (r > peakR) peakR = r;
                }

                InterlockedExchangeAdd(&pcm->Samples, (LONG)want);
            }
        }

        pcm->LastL = peakL;
        pcm->LastR = peakR;
        if (peakL > pcm->PeakL) pcm->PeakL = peakL;
        if (peakR > pcm->PeakR) pcm->PeakR = peakR;
    }

    PsTerminateSystemThread(STATUS_SUCCESS);
}

extern "C" NTSTATUS
LdacPcmStart(_In_ PVOID Buffer, _In_ ULONG Size, _In_ ULONG BytesPerSec,
           _In_ ULONG Channels, _In_ ULONG BitsPerSample, _In_ BOOLEAN IsFloat)
{
    HANDLE   h = NULL;
    NTSTATUS st;

    // PsCreateSystemThread / ObReferenceObjectByHandle / ZwClose 均要求 PASSIVE_LEVEL
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        ProbeMark("vs-pcmstart-bad-irql");
        return STATUS_INVALID_DEVICE_STATE;
    }

    if (g_Pcm.Running) {
        return STATUS_ALREADY_REGISTERED;
    }

    RtlZeroMemory(&g_Pcm, sizeof(g_Pcm));
    KeInitializeSpinLock(&g_PcmLock);
    KeInitializeEvent(&g_Pcm.StopEvent, NotificationEvent, FALSE);

    g_Pcm.Buffer      = Buffer;
    g_Pcm.Size        = Size;
    g_Pcm.BytesPerSec = BytesPerSec;
    g_Pcm.Channels    = Channels;
    g_Pcm.Bits        = BitsPerSample;
    g_Pcm.IsFloat     = IsFloat;
    g_Pcm.RunStart    = KeQueryInterruptTime();

    // 预分配约 8 秒录音缓冲，失败则仅统计电平
    {
        ULONG cap = BytesPerSec * 8;
        if (cap > (8u * 1024u * 1024u)) cap = 8u * 1024u * 1024u;
        if (cap != 0) {
            g_Pcm.CapBuf = (PBYTE)ExAllocatePool2(POOL_FLAG_NON_PAGED, cap, LDAC_POOL_TAG);
            if (g_Pcm.CapBuf != NULL) {
                g_Pcm.CapSize = cap;
            } else {
                ProbeLog("pcm: capture buffer alloc(%lu) failed, levels only", cap);
            }
        }
    }

    st = PsCreateSystemThread(&h, THREAD_ALL_ACCESS, NULL, NULL, NULL,
                              LdacPcmThread, &g_Pcm);
    if (!NT_SUCCESS(st)) {
        ProbeLog("pcm: PsCreateSystemThread failed 0x%08X", st);
        return st;
    }

    //  线程句柄 -> 对象指针，句柄用完即关
    st = ObReferenceObjectByHandle(h, THREAD_ALL_ACCESS, NULL, KernelMode,
                                   &g_Pcm.ThreadObject, NULL);
    ZwClose(h);
    if (!NT_SUCCESS(st)) {
        g_Pcm.ThreadObject = NULL;
        return st;
    }

    g_Pcm.Running = TRUE;
    ProbeLog("pcm: monitor thread up  buf=%p size=%lu  %luHz %luch %lubit%s  bps=%lu",
          Buffer, Size,
          BytesPerSec / ((BitsPerSample / 8) * Channels), Channels, BitsPerSample,
          IsFloat ? " float" : "", BytesPerSec);
    return STATUS_SUCCESS;
}

// IEEE754 float32 转 int16（纯整数实现，避免内核触碰 FPU/SSE 上下文）
static SHORT
LdacFloatToS16(_In_ ULONG bits)
{
    ULONG sign = bits >> 31;
    ULONG exp  = (bits >> 23) & 0xFFUL;
    ULONG mant = bits & 0x7FFFFFUL;
    LONG  v;

    if (exp == 0)   return 0;                                   // 0 / denormal
    if (exp >= 150) return sign ? -32767 : 32767;               // >=1.0 或 inf/nan
    if (exp < 120)  return 0;                                   // < 2^-7，当 0

    mant |= 0x800000UL;                                         // 补隐含位
    v = (LONG)(((ULONGLONG)mant * 32767ULL) >> (150 - exp));
    return (SHORT)(sign ? -v : v);
}

#pragma pack(push, 1)
typedef struct _VS_WAV_HDR {
    CHAR  Riff[4];
    ULONG RiffSize;
    CHAR  Wave[4];
    CHAR  Fmt[4];
    ULONG FmtSize;
    WORD  Format;
    WORD  Channels;
    ULONG SampleRate;
    ULONG AvgBytes;
    WORD  BlockAlign;
    WORD  Bits;
    CHAR  Data[4];
    ULONG DataSize;
} LDAC_WAV_HDR;
#pragma pack(pop)

// 将录音缓冲降位宽导出为 16bit PCM WAV 文件
static VOID
LdacWriteWavFile(_In_ LDAC_PCM *pcm)
{
    LDAC_WAV_HDR          hdr;
    UNICODE_STRING      path;
    OBJECT_ATTRIBUTES   oa;
    IO_STATUS_BLOCK     iosb;
    HANDLE              h = NULL;
    NTSTATUS            st;
    ULONG               frame, srcBytes, samples, outBytes, i, sampleRate;
    PBYTE               out, src;

    if (pcm->CapBuf == NULL) return;

    frame = (pcm->Bits / 8) * pcm->Channels;
    if (frame == 0) return;

    srcBytes = pcm->CapWritten - (pcm->CapWritten % frame);     // 只取整帧
    if (srcBytes == 0) {
        ProbeLog("pcm capture: nothing captured (ticks=%ld)", pcm->Ticks);
        return;
    }

    samples    = srcBytes / (pcm->Bits / 8);
    outBytes   = samples * 2;
    sampleRate = pcm->BytesPerSec / frame;
    src        = pcm->CapBuf;

    out = (PBYTE)ExAllocatePool2(POOL_FLAG_NON_PAGED, outBytes, LDAC_POOL_TAG);
    if (out == NULL) {
        ProbeLog("pcm capture: out of memory for %lu bytes", outBytes);
        return;
    }

    for (i = 0; i < samples; i++) {
        SHORT s;
        if (pcm->Bits == 16) {
            s = *(SHORT *)(src + i * 2);
        } else if (pcm->IsFloat) {
            s = LdacFloatToS16(*(ULONG *)(src + i * 4));
        } else {
            s = (SHORT)(*(LONG *)(src + i * 4) >> 16);          // 32bit int，取高 16 位
        }
        *(SHORT *)(out + i * 2) = s;
    }

    RtlZeroMemory(&hdr, sizeof(hdr));
    RtlCopyMemory((PVOID)hdr.Riff, "RIFF", 4);
    RtlCopyMemory((PVOID)hdr.Wave, "WAVE", 4);
    RtlCopyMemory((PVOID)hdr.Fmt,  "fmt ", 4);
    RtlCopyMemory((PVOID)hdr.Data, "data", 4);
    hdr.FmtSize    = 16;
    hdr.Format     = 1;                                          // WAVE_FORMAT_PCM
    hdr.Channels   = (WORD)pcm->Channels;
    hdr.SampleRate = sampleRate;
    hdr.Bits       = 16;
    hdr.BlockAlign = (WORD)(pcm->Channels * 2);
    hdr.AvgBytes   = sampleRate * hdr.BlockAlign;
    hdr.DataSize   = outBytes;
    hdr.RiffSize   = 36 + outBytes;

    RtlInitUnicodeString(&path, LDAC_CAP_PATH);
    InitializeObjectAttributes(&oa, &path,
                               OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

    st = ZwCreateFile(&h, FILE_WRITE_DATA | SYNCHRONIZE, &oa, &iosb, NULL,
                      FILE_ATTRIBUTE_NORMAL, 0, FILE_OVERWRITE_IF,
                      FILE_SYNCHRONOUS_IO_NONALERT | FILE_WRITE_THROUGH, NULL, 0);
    if (!NT_SUCCESS(st)) {
        ProbeLog("pcm capture: ZwCreateFile failed 0x%08X", st);
    } else {
        (VOID)ZwWriteFile(h, NULL, NULL, NULL, &iosb, &hdr, sizeof(hdr), NULL, NULL);
        (VOID)ZwWriteFile(h, NULL, NULL, NULL, &iosb, out, outBytes, NULL, NULL);
        ZwClose(h);
        ProbeLog("pcm capture: %lu samples (%lu bytes, %luch %luHz)%s -> vs-toy-capture.wav",
              samples, outBytes, pcm->Channels, sampleRate,
              pcm->CapOverflow ? " [TRUNCATED]" : "");
    }

    ExFreePoolWithTag(out, LDAC_POOL_TAG);
}

extern "C" BOOLEAN
LdacPcmStop(VOID)
{
    LARGE_INTEGER timeout;
    NTSTATUS      st;

    if (!g_Pcm.Running) {
        return TRUE;
    }

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        // KeWaitForSingleObject 仅允许在 PASSIVE_LEVEL 调用；返回 FALSE 由调用方保留映射防 UAF
        ProbeMark("vs-pcmstop-bad-irql");
        return FALSE;
    }

    KeSetEvent(&g_Pcm.StopEvent, IO_NO_INCREMENT, FALSE);

    if (g_Pcm.ThreadObject != NULL) {
        // 有界等待线程退出；超时则返回 FALSE，调用方跳过解映射以避免 UAF
        timeout.QuadPart = -100000000LL;        // 相对 10 秒
        st = KeWaitForSingleObject(g_Pcm.ThreadObject, Executive, KernelMode,
                                   FALSE, &timeout);
        if (st == STATUS_TIMEOUT) {
            ProbeLog("!!! pcm: thread did not exit in 10s (ticks=%ld); leaving buffer mapped",
                  g_Pcm.Ticks);
            return FALSE;                       // 不清 Running，也不解引用
        }
        ObDereferenceObject(g_Pcm.ThreadObject);
        g_Pcm.ThreadObject = NULL;
    }

    g_Pcm.Running = FALSE;
    g_Pcm.Buffer  = NULL;

    // 当前位于 FreeAudioBuffer 的 PASSIVE_LEVEL 上下文，可安全写日志与文件
    {
        LONG pl = g_Pcm.PeakL, pr = g_Pcm.PeakR;
        LONG ll = g_Pcm.LastL, lr = g_Pcm.LastR;
        CHAR bar[20];
        ULONG k, cells = (ULONG)((pl * 16) / 1000);

        if (cells > 16) cells = 16;
        for (k = 0; k < 16; k++) {
            bar[k] = (k < cells) ? '#' : '.';
        }
        bar[16] = '\0';

        ProbeLog("pcm summary: ticks=%ld samples=%ld peakL=%ld.%ld%% peakR=%ld.%ld%%",
              g_Pcm.Ticks, g_Pcm.Samples,
              pl / 10, pl % 10, pr / 10, pr % 10);
        ProbeLog("pcm |%s| last L=%ld.%ld%% R=%ld.%ld%%  %luHz %luch %lubit%s",
              bar, ll / 10, ll % 10, lr / 10, lr % 10,
              g_Pcm.BytesPerSec / ((g_Pcm.Bits / 8) * g_Pcm.Channels),
              g_Pcm.Channels, g_Pcm.Bits,
              g_Pcm.IsFloat ? " float" : "");
    }

    // 线程已退出，安全导出 WAV
    LdacWriteWavFile(&g_Pcm);

    if (g_Pcm.CapBuf != NULL) {
        ExFreePoolWithTag(g_Pcm.CapBuf, LDAC_POOL_TAG);
        g_Pcm.CapBuf  = NULL;
        g_Pcm.CapSize = 0;
    }

    return TRUE;
}

#else   // !LDAC_PCM_MONITOR -----------------------------------------------------

// 编译关闭时的空桩实现
extern "C" NTSTATUS
LdacPcmStart(_In_ PVOID Buffer, _In_ ULONG Size, _In_ ULONG BytesPerSec,
           _In_ ULONG Channels, _In_ ULONG BitsPerSample, _In_ BOOLEAN IsFloat)
{
    UNREFERENCED_PARAMETER(Buffer);
    UNREFERENCED_PARAMETER(BytesPerSec);
    UNREFERENCED_PARAMETER(Channels);
    UNREFERENCED_PARAMETER(BitsPerSample);
    UNREFERENCED_PARAMETER(IsFloat);

    ProbeLog("pcm: monitor DISABLED by build switch (buf=%lu)", Size);
    return STATUS_NOT_SUPPORTED;
}

extern "C" BOOLEAN
LdacPcmStop(VOID)
{
    return TRUE;
}

#endif  // LDAC_PCM_MONITOR

// ============================================================================
//  动态 PortCls 子设备生命周期管理（按蓝牙链路状态安装/移除）
//  PortCls 子设备注销后 IPort 与 miniport 绑定失效，不可复用：每次安装须新建
//  miniport + port（动态路径 Init 传 NULL IRP），移除时注销并全部释放。
// ============================================================================
static PLDAC_ADAPTER_EXT g_LinkExt     = NULL;
static PIO_WORKITEM      g_LinkWork    = NULL;
static volatile LONG     g_LinkPresent = 0;
static volatile LONG     g_LinkPending = -1;   // -1 无请求 / 0 移除 / 1 安装

extern "C" BOOLEAN
LdacKsIsLinkPresent(VOID)
{
    return (InterlockedCompareExchange(&g_LinkPresent, 0, 0) != 0) ? TRUE : FALSE;
}

static VOID
LdacKsRemoveEndpoint(_In_ PLDAC_ADAPTER_EXT Ext)
{
    if (Ext == NULL || Ext->EndpointInstalled == 0) return;

    // 1) 断开物理连接
    if (Ext->WavePort != NULL && Ext->TopoPort != NULL) {
        PUNREGISTERPHYSICALCONNECTION raw = NULL;
        if (NT_SUCCESS(Ext->WavePort->QueryInterface(IID_IUnregisterPhysicalConnection,
                                                     (PVOID *)&raw)) && raw != NULL) {
            ComRef<IUnregisterPhysicalConnection> upc(raw);
            upc->UnregisterPhysicalConnection(Ext->DeviceObject, Ext->WavePort, 1,
                                              Ext->TopoPort, 0);
        }
    }

    // 2) 注销子设备（必须在 Release 之前）
    {
        PUNREGISTERSUBDEVICE raw = NULL;
        if (Ext->WavePort != NULL &&
            NT_SUCCESS(Ext->WavePort->QueryInterface(IID_IUnregisterSubdevice,
                                                     (PVOID *)&raw)) && raw != NULL) {
            ComRef<IUnregisterSubdevice> usd(raw);
            usd->UnregisterSubdevice(Ext->DeviceObject, Ext->WavePort);
        }
    }
    {
        PUNREGISTERSUBDEVICE raw = NULL;
        if (Ext->TopoPort != NULL &&
            NT_SUCCESS(Ext->TopoPort->QueryInterface(IID_IUnregisterSubdevice,
                                                     (PVOID *)&raw)) && raw != NULL) {
            ComRef<IUnregisterSubdevice> usd(raw);
            usd->UnregisterSubdevice(Ext->DeviceObject, Ext->TopoPort);
        }
    }

    // 3) 释放所有 COM 对象（不复用已注销的 port）
    if (Ext->TopoPort    != NULL) { Ext->TopoPort->Release();    Ext->TopoPort    = NULL; }
    if (Ext->WavePort    != NULL) { Ext->WavePort->Release();    Ext->WavePort    = NULL; }
    if (Ext->TopoUnknown != NULL) { Ext->TopoUnknown->Release(); Ext->TopoUnknown = NULL; }
    if (Ext->WaveUnknown != NULL) { Ext->WaveUnknown->Release(); Ext->WaveUnknown = NULL; }

    InterlockedExchange(&Ext->EndpointInstalled, 0);
    ProbeLog("link-down: endpoint removed");
}

static NTSTATUS
LdacKsInstallEndpoint(_In_ PLDAC_ADAPTER_EXT Ext)
{
    PUNKNOWN wave = NULL, topo = NULL;
    PPORT    wavePort = NULL, topoPort = NULL;
    NTSTATUS st;

    if (Ext == NULL || Ext->DeviceObject == NULL) return STATUS_INVALID_DEVICE_STATE;
    if (InterlockedCompareExchange(&Ext->EndpointInstalled, 1, 0) != 0) return STATUS_SUCCESS;

    st = NewMiniportWaveRT(&wave);
    if (!NT_SUCCESS(st)) { ProbeLog("install: NewMiniportWaveRT 0x%08X", st); goto fail; }
    st = NewMiniportTopology(&topo);
    if (!NT_SUCCESS(st)) { ProbeLog("install: NewMiniportTopology 0x%08X", st); goto fail; }
    st = PcNewPort(&wavePort, CLSID_PortWaveRT);
    if (!NT_SUCCESS(st)) { ProbeLog("install: PcNewPort(WaveRT) 0x%08X", st); goto fail; }
    st = PcNewPort(&topoPort, CLSID_PortTopology);
    if (!NT_SUCCESS(st)) { ProbeLog("install: PcNewPort(Topology) 0x%08X", st); goto fail; }

    // 动态注册路径无 StartDevice IRP，按 PortCls 约定传 NULL
    st = topoPort->Init(Ext->DeviceObject, NULL, topo, NULL, NULL);
    if (!NT_SUCCESS(st)) { ProbeLog("install: topoPort->Init 0x%08X", st); goto fail; }
    st = wavePort->Init(Ext->DeviceObject, NULL, wave, NULL, NULL);
    if (!NT_SUCCESS(st)) { ProbeLog("install: wavePort->Init 0x%08X", st); goto fail; }

    st = PcRegisterSubdevice(Ext->DeviceObject, L"Topology", topoPort);
    if (!NT_SUCCESS(st)) { ProbeLog("install: register Topology 0x%08X", st); goto fail; }
    st = PcRegisterSubdevice(Ext->DeviceObject, L"Wave", wavePort);
    if (!NT_SUCCESS(st)) { ProbeLog("install: register Wave 0x%08X", st); goto fail; }
    st = PcRegisterPhysicalConnection(Ext->DeviceObject, wavePort, 1, topoPort, 0);
    if (!NT_SUCCESS(st)) { ProbeLog("install: PhysConn 0x%08X", st); goto fail; }

    Ext->WaveUnknown = wave;  wave = NULL;
    Ext->TopoUnknown = topo;  topo = NULL;
    Ext->WavePort    = wavePort; wavePort = NULL;
    Ext->TopoPort    = topoPort; topoPort = NULL;
    ProbeLog("link-up: endpoint installed (fresh port+miniport)");
    return STATUS_SUCCESS;

fail:
    if (topoPort != NULL) topoPort->Release();
    if (wavePort != NULL) wavePort->Release();
    if (topo     != NULL) topo->Release();
    if (wave     != NULL) wave->Release();
    InterlockedExchange(&Ext->EndpointInstalled, 0);
    return st;
}

// 端点装卸统一在工作项（PASSIVE_LEVEL）执行，且必须晚于 StartDevice 完成（g_AdapterReady == 1）。
static volatile LONG g_AdapterReady = 0;

static VOID
LdacLinkWorkItem(_In_ PDEVICE_OBJECT DeviceObject, _In_opt_ PVOID Context);

static VOID
LdacKsQueueLinkUpdate(VOID)
{
    if (g_LinkWork == NULL) return;
    InterlockedExchange(&g_LinkPending, g_LinkPresent ? 1 : 0);
    IoQueueWorkItem(g_LinkWork, LdacLinkWorkItem, DelayedWorkQueue, NULL);
}

static VOID
LdacLinkWorkItem(_In_ PDEVICE_OBJECT DeviceObject, _In_opt_ PVOID Context)
{
    LONG want = InterlockedExchange(&g_LinkPending, -1);
    PLDAC_ADAPTER_EXT ext = g_LinkExt;

    UNREFERENCED_PARAMETER(DeviceObject);
    UNREFERENCED_PARAMETER(Context);

    if (ext == NULL || want < 0) return;
    if (InterlockedCompareExchange(&g_AdapterReady, 0, 0) == 0) {
        ProbeLog("link: adapter not started yet, defer to StartDevice");
        return;
    }
    if (want == 1)      (VOID)LdacKsInstallEndpoint(ext);
    else if (want == 0) LdacKsRemoveEndpoint(ext);
}

// 根据蓝牙链路在位状态触发端点异步安装或移除
extern "C" VOID
LdacKsSetLinkPresent(_In_ BOOLEAN Present)
{
    BOOLEAN changed = (InterlockedExchange(&g_LinkPresent, Present ? 1 : 0) == (Present ? 1 : 0)) ? FALSE : TRUE;

    if (!changed) return;
    ProbeLog("link: %s  jack.IsConnected=%lu", Present ? "up" : "down",
             (ULONG)(Present ? 1 : 0));
    LdacKsQueueLinkUpdate();
}

// PnP 设备节点到达/移除通知：移除时清链路标志并排队拆除端点
extern "C" VOID
LdacKsSetDevicePresent(_In_ BOOLEAN Present)
{
    ProbeLog("device: %s", Present ? "arrived" : "removed");
    if (!Present) {
        InterlockedExchange(&g_LinkPresent, 0);
        LdacKsQueueLinkUpdate();
    }
}

extern "C" VOID
LdacKsOnDeviceRemove(VOID)
{
    PLDAC_ADAPTER_EXT ext = g_LinkExt;

    // PnP 移除运行在 PASSIVE_LEVEL，可直接拆除端点
    InterlockedExchange(&g_AdapterReady, 0);
    if (ext != NULL) {
        LdacKsRemoveEndpoint(ext);
        InterlockedExchange(&ext->Started, 0);
    }
    g_LinkExt = NULL;

    // 仅在无排队请求时释放工作项，避免释放仍在队列中的 IO_WORKITEM
    if (g_LinkWork != NULL) {
        if (InterlockedCompareExchange(&g_LinkPending, -1, -1) == -1) {
            IoFreeWorkItem(g_LinkWork);
            g_LinkWork = NULL;
        } else {
            ProbeLog("remove: work item still queued, leaked");
        }
    }
}


// ============================================================================
//  StartDevice
// ============================================================================
static NTSTATUS
LdacKsStartDevice(
    _In_ PDEVICE_OBJECT DeviceObject,
    _In_ PIRP           Irp,
    _In_ PRESOURCELIST  ResourceList)
{
    PLDAC_ADAPTER_EXT ext = LDAC_EXT_FROM_DEVOBJ(DeviceObject);
    UNREFERENCED_PARAMETER(ResourceList);
    UNREFERENCED_PARAMETER(Irp);

    ProbeMark("vs-10-startdevice");
    ProbeLog("=== PortCls StartDevice ===");

    if (ext == NULL) {
        ProbeLog("!! StartDevice: 没有设备扩展（PcAddAdapterDevice 第五参没给大小？）");
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    if (InterlockedCompareExchange(&ext->Started, 1, 0) != 0) {
        ProbeLog("StartDevice: 本实例已启动过，忽略重复调用");
        return STATUS_SUCCESS;
    }
    ext->DeviceObject = DeviceObject;

    // 仅初始化设备扩展与工作项；音频端点待链路在位后异步安装
    g_LinkExt = ext;
    if (g_LinkWork == NULL) {
        g_LinkWork = IoAllocateWorkItem(DeviceObject);
        ProbeLog("StartDevice: link work item = %p", g_LinkWork);
    }

    // StartDevice 完成后标记适配器就绪，并触发挂起的链路状态同步
    InterlockedExchange(&g_AdapterReady, 1);
    LdacKsQueueLinkUpdate();

    ProbeLog("=== PortCls StartDevice OK（端点等链路在位再装）===" );
    ProbeMark("vs-19-startdevice-ok");
    return STATUS_SUCCESS;
}

// ============================================================================
//  AddDevice（PortCls 适配器入口，DriverEntry 定义在 Driver.cpp）
// ============================================================================

// 判断 PDO 是否来自 BTHENUM 枚举器，避免非蓝牙测试实例覆盖全局蓝牙 PDO
static BOOLEAN
LdacIsBthEnumNode(_In_ PDEVICE_OBJECT Pdo)
{
    WCHAR           buf[64];
    ULONG           len = 0;
    UNICODE_STRING  a, b;
    NTSTATUS        st;

    RtlZeroMemory(buf, sizeof(buf));
    st = IoGetDeviceProperty(Pdo, DevicePropertyEnumeratorName,
                             sizeof(buf) - sizeof(WCHAR), buf, &len);
    if (!NT_SUCCESS(st)) {
        return FALSE;
    }
    buf[(sizeof(buf) / sizeof(WCHAR)) - 1] = UNICODE_NULL;

    RtlInitUnicodeString(&a, buf);
    RtlInitUnicodeString(&b, L"BTHENUM");
    return RtlEqualUnicodeString(&a, &b, TRUE);
}

extern "C"
NTSTATUS
LdacKsAddDevice(
    _In_ PDRIVER_OBJECT DriverObject,
    _In_ PDEVICE_OBJECT PhysicalDeviceObject)
{
    NTSTATUS  st;
    BOOLEAN   isBth = LdacIsBthEnumNode(PhysicalDeviceObject);

    ProbeMark("ad-01-adddevice");
    ProbeLog("=== AddDevice (PortCls adapter) pdo=%p bthenum=%u ===",
             PhysicalDeviceObject, (ULONG)isBth);

    // 仅记录 BTHENUM PDO，供后续查询 BTH_PROFILE_DRIVER_INTERFACE
    if (isBth) {
        g_LdacBthPdo = PhysicalDeviceObject;
    }

    // 第 5 参须预留 PortCls 扩展头（LDAC_PC_EXT_SIZE），私有扩展紧随其后
    st = PcAddAdapterDevice(DriverObject, PhysicalDeviceObject,
                            LdacKsStartDevice, LDAC_MAX_SUBDEV, LDAC_EXT_TOTAL);
    ProbeLog("PcAddAdapterDevice -> 0x%08X (ext total=%lu, ours=%lu @0x%X)",
             st, (ULONG)LDAC_EXT_TOTAL, (ULONG)sizeof(LDAC_ADAPTER_EXT),
             (ULONG)LDAC_PC_EXT_SIZE);
    if (!NT_SUCCESS(st)) {
        return st;
    }

    // 仅对蓝牙节点提前挂接 BRB 与 L2CAP 服务端，承接对端主动连入的 PSM 25
    if (isBth) {
        LdacBthBoot(PhysicalDeviceObject);
    }

    return STATUS_SUCCESS;
}
