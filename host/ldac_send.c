// ldac_send.c — 用户态 A2DP 音频发送端（LDAC / AAC-LC / SBC）。
// 负责 WASAPI loopback 采集或 WAV/LATM 读取、编码、A2DP RTP 聚包、样本时钟节拍与 IOCTL 发包；
// 采集、编码、发送分三线程运行，通过字节环与发包队列解耦。

#include <windows.h>
#include <io.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

#include "../common/ldac_io.h"
#include <mmsystem.h>
#include <avrt.h>
#pragma comment(lib, "winmm.lib")
#pragma comment(lib, "avrt.lib")
#include "ldacBT.h"
#include "sbc_encoder.h"        // AOSP SBC 编码器（--codec sbc）
#include "aac_latm.h"           // Media Foundation AAC-LC + LATM 封帧（--codec aac）
#include "wasapi_loop.h"

// ------------------------------------------------------------- 全局/工具 ----
static volatile LONG g_stop = 0;

static BOOL WINAPI CtrlHandler(DWORD type)
{
    (void)type;
    InterlockedExchange(&g_stop, 1);
    return TRUE;
}

static void Die(const char* msg, unsigned long code)
{
    fprintf(stderr, "FATAL: %s (0x%08lX)\n", msg, code);
    exit(1);
}

// --log 镜像日志文件（每次输出立即 fflush，避免重定向管道缓冲延迟）
static FILE* g_Log = NULL;

static void LogNote(const char* fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fflush(stderr);

    if (g_Log != NULL) {
        va_start(ap, fmt);
        vfprintf(g_Log, fmt, ap);
        va_end(ap);
        fflush(g_Log);
    }
}

static int HexByte(const char* s)
{
    int v;
    if (*s >= '0' && *s <= '9') v = *s - '0';
    else if (*s >= 'a' && *s <= 'f') v = *s - 'a' + 10;
    else if (*s >= 'A' && *s <= 'F') v = *s - 'A' + 10;
    else return -1;
    v <<= 4;
    s++;
    if (*s >= '0' && *s <= '9') v |= *s - '0';
    else if (*s >= 'a' && *s <= 'f') v |= *s - 'a' + 10;
    else if (*s >= 'A' && *s <= 'F') v |= *s - 'A' + 10;
    else return -1;
    return v;
}

// ------------------------------------------------------------------ WAV ----
typedef struct {
    unsigned formatTag;
    unsigned rate;
    unsigned channels;
    unsigned bits;
    unsigned char* pcm;
    long long bytes;
} WavFile;

static void LoadWav(const char* path, WavFile* w)
{
    FILE* f = fopen(path, "rb");
    unsigned char hdr[12];
    char id[4];
    unsigned size;
    int haveFmt = 0;

    if (!f) Die("cannot open wav file", 0);
    if (fread(hdr, 1, 12, f) != 12 || memcmp(hdr, "RIFF", 4) || memcmp(hdr + 8, "WAVE", 4))
        Die("not a RIFF/WAVE file", 0);

    memset(w, 0, sizeof(*w));
    while (fread(id, 1, 4, f) == 4 && fread(&size, 4, 1, f) == 1) {
        if (!memcmp(id, "fmt ", 4)) {
            unsigned char fmt[40];
            unsigned take = size < 40 ? size : 40;
            unsigned char pad = (unsigned char)(size & 1);
            if (fread(fmt, 1, take, f) != take) Die("truncated fmt", 0);
            if (pad) fgetc(f);
            w->formatTag  = fmt[0] | (fmt[1] << 8);
            w->channels   = fmt[2] | (fmt[3] << 8);
            w->rate       = fmt[4] | (fmt[5] << 8) | (fmt[6] << 16) | ((unsigned)fmt[7] << 24);
            w->bits       = fmt[14] | (fmt[15] << 8);
            haveFmt = 1;
        } else if (!memcmp(id, "data", 4)) {
            long long avail;
            long pos = ftell(f);
            fseek(f, 0, SEEK_END);
            avail = ftell(f) - (long long)pos;
            w->bytes = ((long long)size < avail) ? (long long)size : avail;
            fseek(f, pos, SEEK_SET);
            w->pcm = (unsigned char*)calloc((size_t)w->bytes + 8, 1);
            if (!w->pcm) Die("out of memory for pcm", 0);
            if (fread(w->pcm, 1, (size_t)w->bytes, f) != (size_t)w->bytes)
                Die("truncated data", 0);
        } else {
            unsigned char pad = (unsigned char)(size & 1);
            fseek(f, (long)size, SEEK_CUR);
            if (pad) fgetc(f);
        }
        if (w->pcm && haveFmt) break;
    }
    fclose(f);

    if (!haveFmt || !w->pcm || w->bytes == 0) Die("wav missing fmt/data", 0);
    if (w->formatTag != 1) Die("wav is not PCM", 0);
    if (w->channels != 2) Die("wav must be stereo (2ch)", 0);
    if (w->bits != 16) Die("wav must be 16-bit", 0);
}

// ---- L2CAP 媒体发包模式 ----
// g_MediaSlot != 0 时通过 IOCTL_LDAC_L2CAP_SEND 向指定通道槽位发包；
// 0 表示使用内核托管的 AVDTP 媒体通道（IOCTL_LDAC_SEND）。
static unsigned long g_MediaSlot = 0;
static unsigned long g_MediaMtuOverride = 0;

static BOOL SendPacket(HANDLE dev, const unsigned char* data, int len)
{
    DWORD br;

    if (g_MediaSlot == 0)
        return DeviceIoControl(dev, IOCTL_LDAC_SEND, (LPVOID)data, (DWORD)len,
                               NULL, 0, &br, NULL);

    if (len <= 0 || len > LDAC_SEND_MAX) return FALSE;
    {
        unsigned char buf[LDAC_SEND_MAX + 8];
        unsigned long l = (unsigned long)len;
        memcpy(buf, &g_MediaSlot, 4);
        memcpy(buf + 4, &l, 4);
        memcpy(buf + 8, data, (size_t)len);
        return DeviceIoControl(dev, IOCTL_LDAC_L2CAP_SEND, buf, (DWORD)(8 + len),
                               NULL, 0, &br, NULL);
    }
}

// ------------------------------------------------------- RTP 聚包发送器 ----
typedef struct {
    HANDLE Dev;
    unsigned long MediaMtu;
    unsigned char Pkt[LDAC_SEND_MAX];
    int Len;                    // 当前包总字节数（RTP 头 + 可选媒体负载头 + 编码帧）
    int Frames;
    int LastPeak;               // 最近一批 PCM 峰值（供状态日志输出）
    unsigned short Seq;
    unsigned int Ts;
    unsigned int Ssrc;
    int Marker;
    long long PacketsSent;
    long long BytesSent;
    // 发送节拍基准：按 t0 + samples/freq 的样本时间轴匀速发包
    long long   T0;             // QPC 节拍起点
    long long   Qpf;
    long long   SamplesSent;
    int         Freq;           // 协商采样率
    int         NoMediaHdr;     // 1 = 无 1 字节帧数负载头（AAC/LATM）
    int         Pacing;         // 1 = 启用节拍
    long        Fails;          // 连续发送失败计数
} RtpSender;

// A2DP RTP 固定头（12B）与媒体负载头（1B，低 4 位为帧数，仅 SBC/LDAC 使用；AAC 直接跟 LATM）。
#define RTP_HDR 12
#define MEDIA_HDR 1

// 单编码帧每声道采样数（LDAC 44.1/48k 与 SBC 为 128，LDAC 88.2/96k 为 256，AAC-LC 为 1024）。
// RTP 时间戳递增、发包节拍与队列时长换算均以此为基准。
static int g_SamplesPerFrame = 128;

// ---- 预封装 LATM 文件回放（--latm，从 LOAS 流提取 AudioMuxElement 直接发送）----
static unsigned char* g_LatmBuf = NULL;
static int            g_LatmLen = 0;
static int            g_LatmPos = 0;

static int LoadLatmFile(const char* path)
{
    FILE* f = fopen(path, "rb");
    long n;
    if (!f) return -1;
    fseek(f, 0, SEEK_END);
    n = ftell(f);
    fseek(f, 0, SEEK_SET);
    g_LatmBuf = (unsigned char*)malloc((size_t)n);
    if (!g_LatmBuf) { fclose(f); return -1; }
    g_LatmLen = (int)fread(g_LatmBuf, 1, (size_t)n, f);
    fclose(f);
    g_LatmPos = 0;
    return g_LatmLen;
}

// 解析 LOAS 封装（11 位同步字 0x2B7 + 13 位长度）并输出下一帧。
// bit0: 保留 3 字节 LOAS 头；bit1: 前置 1 字节媒体帧数头；0 表示标准 A2DP 裸 AudioMuxElement。
static int g_LatmStyle = 0;

static int LatmNext(unsigned char* out, int cap)
{
    int len, keep, total = 0;
    if (g_LatmPos + 3 > g_LatmLen) return 0;
    if ((g_LatmBuf[g_LatmPos] != 0x56) || ((g_LatmBuf[g_LatmPos + 1] & 0xE0) != 0xE0)) return -1;
    len  = ((g_LatmBuf[g_LatmPos + 1] & 0x1F) << 8) | g_LatmBuf[g_LatmPos + 2];
    keep = (g_LatmStyle & 1) ? 3 : 0;
    if (g_LatmPos + 3 + len > g_LatmLen) return 0;
    if (len + keep + 1 > cap) return -1;
    if (g_LatmStyle & 2) out[total++] = 0x01;              // 1 帧
    memcpy(out + total, g_LatmBuf + g_LatmPos + (3 - keep), (size_t)(keep + len));
    total += keep + len;
    g_LatmPos += 3 + len;
    return total;
}

// ---- 采集字节环（CapThread -> 主编码线程）----
// 256KB（2 的幂，位掩码回绕），约 0.68s @48kHz/float32/2ch；64 位绝对读写游标由 SRWLOCK 保护。
#define CAP_RING_BYTES (256 * 1024)
#define CAP_RING_MASK  (CAP_RING_BYTES - 1)
static unsigned char     g_CapRing[CAP_RING_BYTES];
static SRWLOCK           g_CapLock = SRWLOCK_INIT;
static CONDITION_VARIABLE g_CapNotEmpty = CONDITION_VARIABLE_INIT;
static ULONGLONG         g_CapW = 0, g_CapR = 0;
static volatile LONG     g_CapStop = 0;
static volatile LONG     g_CapFatal = 0;              // 1 = WASAPI 采集端点失效
static WasapiCap*        g_CapObj = NULL;

static volatile LONGLONG g_CapSilence = 0;  // 空闲期补入的静音字节累计
static volatile LONG     g_GapMaxUs  = 0;   // 最近 100 包最大发包间隔（us）
static volatile LONG     g_TxMaxUs   = 0;   // 最近 100 包单次发包最大耗时（us）
static volatile LONG     g_QMax      = 0;   // 最近 100 包发包队列峰值深度
static LONGLONG          g_ProgStartMs = 0;

#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
#ifndef PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION
#define PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION 0x4UL
#endif

static void AtomicMaxLong(volatile LONG* target, LONG val)
{
    LONG cur = InterlockedCompareExchange(target, 0, 0);
    while (val > cur) {
        LONG prev = InterlockedCompareExchange(target, val, cur);
        if (prev == cur) break;
        cur = prev;
    }
}

// 抬高进程优先级并关闭 Win11 后台电源节流（EcoQoS 与忽略定时器精度），避免 Session 0 定时退化。
static void BoostProcessForAudio(void)
{
    BOOL prioOk = SetPriorityClass(GetCurrentProcess(), HIGH_PRIORITY_CLASS);
    PROCESS_POWER_THROTTLING_STATE pt;
    BOOL ptOk;

    memset(&pt, 0, sizeof(pt));
    pt.Version = PROCESS_POWER_THROTTLING_CURRENT_VERSION;
    pt.ControlMask = PROCESS_POWER_THROTTLING_EXECUTION_SPEED |
                     PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION;
    pt.StateMask = 0;
    ptOk = SetProcessInformation(GetCurrentProcess(), ProcessPowerThrottling, &pt, sizeof(pt));
    LogNote("proc: HIGH_PRIORITY=%d powerThrottleOff=%d (err=%lu)\n",
            prioOk ? 1 : 0, ptOk ? 1 : 0, ptOk ? 0UL : (unsigned long)GetLastError());
}

// 注册 MMCSS 音频任务以获取实时调度优先级与配额，失败时回退至 THREAD_PRIORITY_HIGHEST。
static void BoostAudioThread(const wchar_t* name)
{
    DWORD task = 0;
    HANDLE h = AvSetMmThreadCharacteristicsW((LPWSTR)name, &task);
    if (h) {
        AvSetMmThreadPriority(h, AVRT_PRIORITY_CRITICAL);
        LogNote("mmcss: '%ls' ok (task=%lu)\n", name, (unsigned long)task);
        return;
    }
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
    LogNote("mmcss: '%ls' failed (%lu), fallback HIGHEST\n", name, (unsigned long)GetLastError());
}
static int               g_CapFreq = 48000;
static int               g_CapAlign = 4;    // 采集帧字节对齐（channels * bytesPerSample）

// 连续超过该时长未收到 WASAPI 数据包才按流速率补静音，避免正常 10ms 批次间隙误插零值。
#define CAP_IDLE_SILENCE_MS 40

static ULONGLONG CapRingQueued(void)
{
    ULONGLONG n;
    AcquireSRWLockShared(&g_CapLock);
    n = g_CapW - g_CapR;
    ReleaseSRWLockShared(&g_CapLock);
    return n;
}

static void CapRingTrimToLatest(ULONGLONG keepBytes)
{
    int align = (g_CapAlign > 0) ? g_CapAlign : 4;
    keepBytes -= keepBytes % (ULONGLONG)align;
    AcquireSRWLockExclusive(&g_CapLock);
    if (g_CapW - g_CapR > keepBytes) {
        ULONGLONG drop = (g_CapW - g_CapR) - keepBytes;
        drop -= drop % (ULONGLONG)align;
        g_CapR += drop;
    }
    ReleaseSRWLockExclusive(&g_CapLock);
}

static void CapRingWrite(const unsigned char* data, int len)
{
    int align = (g_CapAlign > 0) ? g_CapAlign : 4;
    len -= len % align;
    if (len <= 0) return;
    if (len > CAP_RING_BYTES) {
        data += (len - CAP_RING_BYTES);
        len = CAP_RING_BYTES;
        len -= len % align;
    }

    AcquireSRWLockExclusive(&g_CapLock);
    {
        ULONGLONG used = g_CapW - g_CapR;
        if (used + (ULONGLONG)len > (ULONGLONG)CAP_RING_BYTES) {
            // 环满时按整帧对齐丢弃最旧数据，保持声道与采样边界完整
            ULONGLONG drop = (used + (ULONGLONG)len) - (ULONGLONG)CAP_RING_BYTES;
            ULONGLONG rem = drop % (ULONGLONG)align;
            if (rem != 0) drop += (ULONGLONG)align - rem;
            if (drop > used) drop = used;
            g_CapR += drop;
        }
        {
            size_t off = (size_t)(g_CapW & (ULONGLONG)CAP_RING_MASK);
            size_t first = (size_t)CAP_RING_BYTES - off;
            if (first > (size_t)len) first = (size_t)len;
            memcpy(g_CapRing + off, data, first);
            if ((size_t)len > first) {
                memcpy(g_CapRing, data + first, (size_t)len - first);
            }
        }
        g_CapW += (ULONGLONG)len;
    }
    ReleaseSRWLockExclusive(&g_CapLock);
    WakeConditionVariable(&g_CapNotEmpty);
}

static int CapRingRead(unsigned char* out, int cap, DWORD waitMs)
{
    int align = (g_CapAlign > 0) ? g_CapAlign : 4;
    int take = 0;

    AcquireSRWLockExclusive(&g_CapLock);
    if ((g_CapW - g_CapR) < (ULONGLONG)align && waitMs > 0 && !g_stop && !g_CapStop) {
        SleepConditionVariableSRW(&g_CapNotEmpty, &g_CapLock, waitMs, 0);
    }
    {
        ULONGLONG avail = g_CapW - g_CapR;
        if (avail > (ULONGLONG)cap) avail = (ULONGLONG)cap;
        take = (int)avail;
        take -= take % align;
        if (take > 0) {
            size_t off = (size_t)(g_CapR & (ULONGLONG)CAP_RING_MASK);
            size_t first = (size_t)CAP_RING_BYTES - off;
            if (first > (size_t)take) first = (size_t)take;
            memcpy(out, g_CapRing + off, first);
            if ((size_t)take > first) {
                memcpy(out + first, g_CapRing, (size_t)take - first);
            }
            g_CapR += (ULONGLONG)take;
        }
    }
    ReleaseSRWLockExclusive(&g_CapLock);
    return take;
}

static DWORD WINAPI CapThread(LPVOID p)
{
    static unsigned char buf[32768];    // ~85ms @48kHz/float32/2ch
    LARGE_INTEGER qpf, lastDataQpc, silStartQpc, now;
    LONGLONG      idleTicks;
    LONGLONG      silBytesSent = 0;
    int           inIdle = 0;
    (void)p;

    BoostAudioThread(L"Pro Audio");
    QueryPerformanceFrequency(&qpf);
    QueryPerformanceCounter(&lastDataQpc);
    silStartQpc = lastDataQpc;
    idleTicks = (qpf.QuadPart * CAP_IDLE_SILENCE_MS) / 1000;

    while (!g_CapStop && !g_stop)
    {
        int got = WasapiRead(g_CapObj, buf, (int)sizeof(buf));
        QueryPerformanceCounter(&now);

        if (got < 0) {
            LogNote("wasapi: capture device invalidated/failed, exiting for restart\n");
            InterlockedExchange(&g_CapFatal, 1);
            InterlockedExchange(&g_stop, 1);
            break;
        }

        if (got > 0) {
            lastDataQpc = now;
            inIdle = 0;
            silBytesSent = 0;
            CapRingWrite(buf, got);
            continue;
        }

        // 无新包时等待超过空闲阈值后，再按实际流速率精确补齐静音字节
        if (now.QuadPart - lastDataQpc.QuadPart < idleTicks) {
            continue;
        }

        if (!inIdle) {
            inIdle = 1;
            silStartQpc = now;
            silBytesSent = 0;
        }

        {
            LONGLONG elapsed = now.QuadPart - silStartQpc.QuadPart;
            LONGLONG bytesPerSec = (LONGLONG)g_CapFreq * (LONGLONG)g_CapAlign;
            LONGLONG secs = elapsed / qpf.QuadPart;
            LONGLONG rem  = elapsed % qpf.QuadPart;
            LONGLONG target = secs * bytesPerSec + (rem * bytesPerSec) / qpf.QuadPart;
            LONGLONG shortfall = target - silBytesSent;

            if (shortfall < (LONGLONG)g_CapAlign) {
                Sleep(1);
                continue;
            }
            got = (int)(shortfall > (LONGLONG)sizeof(buf) ? (LONGLONG)sizeof(buf) : shortfall);
            got -= got % g_CapAlign;
            if (got <= 0) {
                Sleep(1);
                continue;
            }
            memset(buf, 0, (size_t)got);
            silBytesSent += got;
            InterlockedExchangeAdd64(&g_CapSilence, (LONGLONG)got);
            CapRingWrite(buf, got);
        }
    }
    return 0;
}

// ---- 发包队列（主编码线程 -> SenderThread，SRWLOCK 保护环形队列）----
#define QCAP 256
typedef struct {
    int   Len;
    int   Frames;
    unsigned char Data[LDAC_SEND_MAX];
} QPkt;

static QPkt          g_Q[QCAP];
static SRWLOCK       g_QLock = SRWLOCK_INIT;
static CONDITION_VARIABLE g_QNotEmpty = CONDITION_VARIABLE_INIT;
static int           g_QH = 0, g_QT = 0;      // 有效区间 [H, T)，在 g_QLock 下访问
static volatile LONG g_ProdDone = 0;
static volatile LONG g_QStop = 0;
static volatile LONG g_SendErr = 0;
static volatile LONG g_SendFatal = 0;
static volatile LONG g_SentOk = 0;            // 实际发送成功的包数（区别于入队计数）
static volatile LONG g_DroppedPkts = 0;

static int QueuedCountLocked(void) { return (g_QT - g_QH + QCAP) % QCAP; }

static int QueuedCount(void)
{
    int n;
    AcquireSRWLockShared(&g_QLock);
    n = QueuedCountLocked();
    ReleaseSRWLockShared(&g_QLock);
    return n;
}

static void QueuePut(const RtpSender* r)
{
    if (r->Len <= 0 || r->Len > LDAC_SEND_MAX) return;
    for (;;) {
        if (g_QStop || g_stop) return;
        AcquireSRWLockExclusive(&g_QLock);
        if (((g_QT + 1) % QCAP) != g_QH) {
            g_Q[g_QT].Len = r->Len;
            g_Q[g_QT].Frames = r->Frames;
            memcpy(g_Q[g_QT].Data, r->Pkt, (size_t)r->Len);
            g_QT = (g_QT + 1) % QCAP;
            ReleaseSRWLockExclusive(&g_QLock);
            WakeConditionVariable(&g_QNotEmpty);
            return;
        }
        ReleaseSRWLockExclusive(&g_QLock);
        Sleep(1);
    }
}

// ---- 发送线程 ----
// 同步 IOCTL 发包可能因射频或控制器排队阻塞，故独立线程消费队列；
// 使用高精度可等待定时器按样本时间轴匀速发包，拥塞超限时裁剪积压并重对齐时钟。
#define SENDER_PREBUFFER_MS     60
#define SENDER_BACKLOG_MAX_MS   450
#define SENDER_BACKLOG_TRIM_MS  120

static DWORD WINAPI SenderThread(LPVOID p)
{
    RtpSender* r = (RtpSender*)p;
    long long  samples = 0;
    LONGLONG   lastSendQpc = 0;
    QPkt       cur;
    int        freq = (r->Freq > 0) ? r->Freq : 48000;
    HANDLE     hWaitTimer = CreateWaitableTimerExW(
                    NULL, NULL, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    BoostAudioThread(L"Pro Audio");

    while (!g_QStop && !g_stop)
    {
        LARGE_INTEGER now, txStart, txEnd;
        long long due;
        int hasPkt = 0;
        int droppedNow = 0;
        int qDepth = 0;

        // 空队列时在条件变量上等待入队唤醒
        AcquireSRWLockExclusive(&g_QLock);
        if (g_QH == g_QT && !g_QStop && !g_stop) {
            SleepConditionVariableSRW(&g_QNotEmpty, &g_QLock, 10, 0);
        }
        qDepth = QueuedCountLocked();
        ReleaseSRWLockExclusive(&g_QLock);
        if (qDepth == 0) continue;

        due = r->T0 + (samples / freq) * r->Qpf + ((samples % freq) * r->Qpf) / freq;
        QueryPerformanceCounter(&now);
        if (now.QuadPart < due) {
            long long waitUs = ((due - now.QuadPart) * 1000000) / r->Qpf;
            if (waitUs > 350) {
                if (hWaitTimer != NULL) {
                    LARGE_INTEGER rel;
                    rel.QuadPart = -(waitUs * 10LL);   // 100ns 相对到期时间
                    if (SetWaitableTimerEx(hWaitTimer, &rel, 0, NULL, NULL, NULL, 0)) {
                        WaitForSingleObject(hWaitTimer, 50);
                    } else {
                        Sleep(1);
                    }
                } else {
                    Sleep(waitUs > 1500 ? 1 : 0);
                }
                continue;
            }
            // 距目标时刻 <= 350us 时直接发送，避免短时自旋浪费 CPU 与 MMCSS 配额
        }

        // 按样本时长换算队列上限；持续拥塞超过 SENDER_BACKLOG_MAX_MS 时裁剪至 TRIM 并重对齐 T0
        AcquireSRWLockExclusive(&g_QLock);
        {
            int qn = QueuedCountLocked();
            AtomicMaxLong(&g_QMax, (LONG)qn);
            if (qn > 0) {
                int pktSamples = (g_Q[g_QH].Frames > 0)
                                     ? (g_Q[g_QH].Frames * g_SamplesPerFrame)
                                     : (2 * g_SamplesPerFrame);
                int maxQ = (int)(((long long)SENDER_BACKLOG_MAX_MS * freq) / (1000LL * pktSamples));
                int trimQ = (int)(((long long)SENDER_BACKLOG_TRIM_MS * freq) / (1000LL * pktSamples));
                if (maxQ < 24) maxQ = 24;
                if (maxQ > QCAP - 16) maxQ = QCAP - 16;
                if (trimQ < 8) trimQ = 8;
                if (trimQ >= maxQ) trimQ = maxQ / 2;

                if (qn > maxQ) {
                    while (qn > trimQ) {
                        g_QH = (g_QH + 1) % QCAP;
                        qn--;
                        droppedNow++;
                    }
                }
                if (qn > 0) {
                    cur = g_Q[g_QH];
                    hasPkt = 1;
                }
            }
        }
        ReleaseSRWLockExclusive(&g_QLock);

        if (droppedNow > 0) {
            InterlockedExchangeAdd(&g_DroppedPkts, droppedNow);
            QueryPerformanceCounter(&now);
            r->T0 = now.QuadPart - ((samples / freq) * r->Qpf + ((samples % freq) * r->Qpf) / freq);
        }

        if (!hasPkt) continue;

        QueryPerformanceCounter(&txStart);
        if (!SendPacket(r->Dev, cur.Data, cur.Len)) {
            DWORD err = GetLastError();
            r->Fails++;
            if ((r->Fails % 50) == 1) {
                LogNote("SEND failed err=%lu (consecutive=%ld), waiting for link\n",
                        err, (long)r->Fails);
            }
            // 连续失败超限后退出，交由上层服务按最新链路参数重新拉起
            if (r->Fails > 300) {
                LogNote("SEND failed %ld times in a row, giving up\n", (long)r->Fails);
                InterlockedExchange(&g_SendFatal, 1);
                InterlockedExchange(&g_stop, 1);
                break;
            }
            InterlockedExchange(&g_SendErr, (LONG)err);
            Sleep(3);
            continue;
        }
        QueryPerformanceCounter(&txEnd);

        // 仅在发包成功后出队并推进样本时间轴
        AcquireSRWLockExclusive(&g_QLock);
        if (g_QH != g_QT) g_QH = (g_QH + 1) % QCAP;
        ReleaseSRWLockExclusive(&g_QLock);

        InterlockedIncrement(&g_SentOk);
        {
            long long txUs = (txEnd.QuadPart - txStart.QuadPart) * 1000000 / r->Qpf;
            AtomicMaxLong(&g_TxMaxUs, (LONG)txUs);
            if (lastSendQpc) {
                long long us = (txEnd.QuadPart - lastSendQpc) * 1000000 / r->Qpf;
                AtomicMaxLong(&g_GapMaxUs, (LONG)us);
            }
            lastSendQpc = txEnd.QuadPart;
        }
        if (r->Fails > 0) {
            LARGE_INTEGER now2;
            QueryPerformanceCounter(&now2);
            r->T0 = now2.QuadPart - ((samples / freq) * r->Qpf + ((samples % freq) * r->Qpf) / freq);
            LogNote("link back after %ld failed sends, pacing resynced\n", (long)r->Fails);
            r->Fails = 0;
        }
        samples += (long long)cur.Frames * g_SamplesPerFrame;
    }
    if (hWaitTimer != NULL) CloseHandle(hWaitTimer);
    return 0;
}

static void RtpFlush(RtpSender* r)
{
    if (r->Frames == 0) return;

    // SBC/LDAC 在 RTP 头后携带 1 字节帧数负载头；AAC/LATM 无此字节，RTP 头后直接跟 AudioMuxElement
    if (!r->NoMediaHdr) {
        r->Pkt[RTP_HDR] = (unsigned char)(r->Frames & 0x0F);
    }

    r->Pkt[0] = 0x80;                                        /* V=2 P=0 X=0 CC=0 */
    r->Pkt[1] = (unsigned char)(96 | (r->Marker ? 0x80 : 0));
    r->Pkt[2] = (unsigned char)(r->Seq >> 8);
    r->Pkt[3] = (unsigned char)(r->Seq & 0xFF);
    r->Pkt[4] = (unsigned char)(r->Ts >> 24);
    r->Pkt[5] = (unsigned char)((r->Ts >> 16) & 0xFF);
    r->Pkt[6] = (unsigned char)((r->Ts >> 8) & 0xFF);
    r->Pkt[7] = (unsigned char)(r->Ts & 0xFF);
    r->Pkt[8]  = (unsigned char)(r->Ssrc >> 24);
    r->Pkt[9]  = (unsigned char)((r->Ssrc >> 16) & 0xFF);
    r->Pkt[10] = (unsigned char)((r->Ssrc >> 8) & 0xFF);
    r->Pkt[11] = (unsigned char)(r->Ssrc & 0xFF);

    if ((r->PacketsSent % 100) == 0) {
        LogNote("[pkt %lld] peak=%d frames=%d len=%d fill=%lld t=%lld gap=%ld tx=%ld q=%ld drop=%ld\n",
                (long long)r->PacketsSent, r->LastPeak, r->Frames, r->Len,
                (long long)InterlockedCompareExchange64(&g_CapSilence, 0, 0),
                (long long)(GetTickCount64() - (ULONGLONG)g_ProgStartMs),
                (long)InterlockedExchange(&g_GapMaxUs, 0),
                (long)InterlockedExchange(&g_TxMaxUs, 0),
                (long)InterlockedExchange(&g_QMax, 0),
                (long)InterlockedCompareExchange(&g_DroppedPkts, 0, 0));
    }
    QueuePut(r);

    r->Seq++;
    r->Ts += (unsigned)(g_SamplesPerFrame * r->Frames);
    r->Marker = 0;
    r->PacketsSent++;
    r->BytesSent += r->Len;
    r->Len = RTP_HDR + (r->NoMediaHdr ? 0 : MEDIA_HDR);
    r->Frames = 0;
}

// 追加编码帧到当前 RTP 包（超出 MediaMtu 先冲刷）；frames 必须为实际编码帧数以正确推进 RTP 时间戳。
static void RtpAppend(RtpSender* r, const unsigned char* frame, int frameSz, int frames)
{
    if (r->Len + frameSz > (int)r->MediaMtu) RtpFlush(r);
    memcpy(r->Pkt + r->Len, frame, (size_t)frameSz);
    r->Len += frameSz;
    r->Frames += frames;
}

// ------------------------------------------------------------- 主流程 ------
int main(int argc, char** argv)
{
    const char* wavPath = NULL;
    int loopback = 0;
    int unloadOnly = 0;
    unsigned char addr[6];
    int haveAddr = 0;
    int eqmid = LDACBT_EQMID_HQ;
    const char* matchName = NULL;   // --match: 按端点名称子串选择采集源
    const char* logPath = NULL;     // --log: 日志镜像文件路径
    int probeRate = 0;              // --probe-rate: 仅探测混音采样率并退出
    double gain = 1.0;              // --gain: 编码前数字增益（带限幅）
    int useSbc = 0;                 // --codec sbc
    int useAac = 0;                 // --codec aac
    int forceRate = 0;              // --rate <hz>: 指定协商采样率
    const char* latmPath = NULL;    // --latm <file>: 直接回放 LOAS/LATM 文件
    int latmMode = 0;
    AacLatm* aac = NULL;
    static SBC_ENC_PARAMS sbc;
    static unsigned char  sbcFrame[1024];
    int i;

    HANDLE_LDAC_BT hLdac = NULL;
    HANDLE hDev = INVALID_HANDLE_VALUE;
    HANDLE hCapThread = NULL;
    HANDLE hSendThread = NULL;
    int    timerBoosted = 0;
    WasapiCap* cap = NULL;
    LDAC_STATUS st;
    DWORD bytesRet;

    int freq = 0, cm = 0;
    unsigned mixRate = 0;
    unsigned char enc[8192];
    unsigned char s16[16384];
    unsigned char acc[1 << 16];         /* PCM 累积缓冲（S32 或 S16 立体声） */
    int accPos = 0;                     /* 已消费读游标（避免每帧 memmove） */
    int accLen = 0;                     /* 已写入总长度（有效区间 [accPos, accLen)） */
    unsigned capBits = 16;              /* loopback 混音格式位深 */
    int ldacUseS32 = 0;                 /* 1 = float32 混音直转 32-bit S32 喂给 libldac */
    int encFrameBytes = 512;            /* 单次编码输入字节数（AAC=4096, LDAC-S32=1024, 其余=512） */
    int encSampleBytes = 2;             /* 累积缓冲单声道采样字节数（S32=4, S16=2） */
    RtpSender snd;
    long long framesOut = 0;
    int rc;
    LARGE_INTEGER qpf, t0;
    WavFile wav;
    int wavMode;

    memset(&wav, 0, sizeof(wav));
    memset(&snd, 0, sizeof(snd));

    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--addr") && i + 1 < argc) {
            const char* s = argv[++i];
            int k, v;
            for (k = 0; k < 6; k++) {
                v = HexByte(s);
                if (v < 0) Die("bad --addr (expect AA:BB:CC:DD:EE:FF)", 0);
                addr[k] = (unsigned char)v;
                s += 2;
                if (k < 5 && (*s == ':' || *s == '-')) s++;
            }
            haveAddr = 1;
        } else if (!strcmp(argv[i], "--eqmid") && i + 1 < argc) {
            const char* s = argv[++i];
            if (!_stricmp(s, "hq")) eqmid = LDACBT_EQMID_HQ;
            else if (!_stricmp(s, "sq")) eqmid = LDACBT_EQMID_SQ;
            else if (!_stricmp(s, "mq")) eqmid = LDACBT_EQMID_MQ;
            else Die("--eqmid must be hq|sq|mq", 0);
        } else if (!strcmp(argv[i], "--gain") && i + 1 < argc) {
            gain = atof(argv[++i]);
            if (gain <= 0.0) gain = 1.0;
            if (gain > 32.0) gain = 32.0;
        } else if (!strcmp(argv[i], "--codec") && i + 1 < argc) {
            const char* c = argv[++i];
            if (!_stricmp(c, "sbc")) useSbc = 1;
            else if (!_stricmp(c, "ldac")) useSbc = 0;
            else if (!_stricmp(c, "aac")) useAac = 1;
            else Die("--codec must be ldac|aac|sbc", 0);
        } else if (!strcmp(argv[i], "--rate") && i + 1 < argc) {
            forceRate = atoi(argv[++i]);
        } else if (!strcmp(argv[i], "--latm") && i + 1 < argc) {
            latmPath = argv[++i];
        } else if (!strcmp(argv[i], "--latm-style") && i + 1 < argc) {
            g_LatmStyle = atoi(argv[++i]);
        } else if (!strcmp(argv[i], "--log") && i + 1 < argc) {
            logPath = argv[++i];
        } else if (!strcmp(argv[i], "--probe-rate")) {
            probeRate = 1;
        } else if (!strcmp(argv[i], "--media-slot") && i + 1 < argc) {
            g_MediaSlot = strtoul(argv[++i], NULL, 0);
        } else if (!strcmp(argv[i], "--media-mtu") && i + 1 < argc) {
            g_MediaMtuOverride = strtoul(argv[++i], NULL, 0);
        } else if (!strcmp(argv[i], "--match") && i + 1 < argc) {
            matchName = argv[++i];
        } else if (!strcmp(argv[i], "--loopback")) {
            loopback = 1;
        } else if (!strcmp(argv[i], "--unload")) {
            unloadOnly = 1;
        } else if (!wavPath) {
            wavPath = argv[i];
        } else {
            Die("too many arguments", 0);
        }
    }
    wavMode = (wavPath != NULL);
    latmMode = (latmPath != NULL);
    if (!unloadOnly && !probeRate && !wavMode && !loopback && !latmMode) {
        fprintf(stderr,
            "usage: ldac-send.exe <file.wav> [opts]   WAV mode\n"
            "       ldac-send.exe --loopback [opts]   stream system audio\n"
            "       ldac-send.exe --probe-rate        print the loopback mix rate only\n"
            "       ldac-send.exe --unload            tear down + delete the control\n"
            "                                         device so the driver image can\n"
            "                                         actually unload (dev only)\n"
            "  opts: [--addr AA:BB:CC:DD:EE:FF] [--eqmid hq|sq|mq] [--gain N]\n"
            "        [--codec ldac|sbc] [--match <endpoint name substring>]\n"
            "  --match: pick the loopback source by endpoint name instead of the\n"
            "           default render device (SSH runs in session 0, whose default\n"
            "           endpoint is not the one the user hears)\n");
        return 1;
    }
    if (!unloadOnly && wavMode && loopback) Die("--loopback and wav file are mutually exclusive", 0);

    // 全局单实例互斥，防止多发送端并发写入同一 A2DP 通道导致 RTP 序号冲突
    {
        HANDLE hOne = CreateMutexA(NULL, FALSE, "Global\\LdacSendSingle");
        if (hOne != NULL && GetLastError() == ERROR_ALREADY_EXISTS) {
            fprintf(stderr, "another ldac-send is already running; exiting\n");
            return 3;
        }
        // 进程退出时由系统自动释放句柄
    }

    if (logPath != NULL) {
        g_Log = fopen(logPath, "w");
        if (g_Log == NULL) {
            fprintf(stderr, "cannot open log '%s'\n", logPath);
        }
        // 依赖 LogNote 逐行 fflush；不调用 setvbuf(NULL, 0) 以避免 MSVC 参数校验异常
    }

    SetConsoleCtrlHandler(CtrlHandler, TRUE);

    // --probe-rate：仅探测混音率并输出 "RATE <hz>"，不打开驱动
    if (probeRate) {
        unsigned pch, pbits;
        if (WasapiStartMatch(matchName, &cap, &mixRate, &pch, &pbits) != 0)
            Die("WasapiStartMatch", 0);
        printf("RATE %u\n", mixRate);
        WasapiStop(cap);
        return 0;
    }

    // ---- 打开内核通道 -----------------------------------------------------
    hDev = CreateFileA("\\\\.\\LdacCtl", GENERIC_READ | GENERIC_WRITE, 0,
                       NULL, OPEN_EXISTING, 0, NULL);
    if (hDev == INVALID_HANDLE_VALUE) {
        fprintf(stderr, "cannot open \\\\.\\LdacCtl — driver loaded? (GetLastError=%lu)\n",
                GetLastError());
        return 1;
    }

    if (unloadOnly) {
        if (!DeviceIoControl(hDev, IOCTL_LDAC_UNLOAD, NULL, 0, NULL, 0, &bytesRet, NULL)) {
            fprintf(stderr, "UNLOAD failed (GetLastError=%lu)\n", GetLastError());
            CloseHandle(hDev);
            return 1;
        }
        CloseHandle(hDev);
        printf("unload armed: control device is being deleted; image unloads once the\n"
               "              A2DP node is removed too\n");
        return 0;
    }

    if (!DeviceIoControl(hDev, IOCTL_LDAC_STATUS, NULL, 0,
                         &st, sizeof(st), &bytesRet, NULL))
        Die("IOCTL_LDAC_STATUS", GetLastError());
    printf("driver: state=%ld lastErr=0x%08lX mediaMtu=%lu\n",
           st.State, (unsigned long)st.LastError, st.MediaMtu);

    // ---- 采集源（loopback 先获取系统混音率，作为 AVDTP 协商偏好）----
    if (loopback) {
        unsigned ch, bits;
        if (WasapiStartMatch(matchName, &cap, &mixRate, &ch, &bits) != 0)
            Die("WasapiStartMatch", 0);
        g_CapObj = cap;
        g_CapStop = 0;
        g_CapFatal = 0;
        g_CapFreq = (int)mixRate;
        g_CapAlign = (int)(2 * (bits / 8));
        capBits = bits;
        hCapThread = CreateThread(NULL, 0, CapThread, NULL, 0, NULL);
        printf("wasapi loopback: mix = %u Hz / %u ch / %u-bit %s\n",
               mixRate, ch, bits, bits == 32 ? "float" : "pcm");
        switch (mixRate) {
        case 96000: i = LDAC_RATE_96000; break;
        case 88200: i = LDAC_RATE_88200; break;
        case 48000: i = LDAC_RATE_48000; break;
        case 44100: i = LDAC_RATE_44100; break;
        default:    i = 0; break;        /* 不在 LDAC 采样率集合内，不指定偏好 */
        }
        if (i == 0) {
            fprintf(stderr,
                "wasapi: mix rate %u Hz is outside LDAC's set (44.1/48/88.2/96k),\n"
                "        negotiating highest supported — audio pitch will be wrong.\n"
                "        (set a matching default format for the sink in mmsys.cpl)\n",
                mixRate);
        }
    }

    // ---- 建流 -------------------------------------------------------------
    if (g_MediaSlot != 0) {
        // 用户态已完成 AVDTP 建链，跳过内核 IOCTL_LDAC_START
        if (g_MediaMtuOverride) st.MediaMtu = g_MediaMtuOverride;
        printf("user-mode AVDTP: media slot=%lu mtu=%lu (kernel START skipped)\n",
               g_MediaSlot, st.MediaMtu);
    } else if (st.State != LDAC_STATE_STREAMING) {
        LDAC_START_REQ req;
        memset(&req, 0, sizeof(req));
        if (haveAddr) memcpy(req.Addr, addr, 6);
        if (loopback && !haveAddr) {
            /* 地址由驱动配置决定，仅填充 RateBit 偏好 */
        }
        // 优先采用 --rate 指定采样率，否则以 loopback 混音率作为协商偏好
        if (forceRate == 44100)      req.RateBit = LDAC_RATE_44100;
        else if (forceRate == 48000) req.RateBit = LDAC_RATE_48000;
        else if (forceRate == 88200) req.RateBit = LDAC_RATE_88200;
        else if (forceRate == 96000) req.RateBit = LDAC_RATE_96000;
        else if (loopback) {
            switch (mixRate) {
            case 96000: req.RateBit = LDAC_RATE_96000; break;
            case 88200: req.RateBit = LDAC_RATE_88200; break;
            case 48000: req.RateBit = LDAC_RATE_48000; break;
            case 44100: req.RateBit = LDAC_RATE_44100; break;
            }
        }
        printf("starting AVDTP session (kernel blocks for a few seconds)...\n");
        if (!DeviceIoControl(hDev, IOCTL_LDAC_START,
                             &req, sizeof(req), NULL, 0, &bytesRet, NULL)) {
            DeviceIoControl(hDev, IOCTL_LDAC_STATUS, NULL, 0,
                            &st, sizeof(st), &bytesRet, NULL);
            fprintf(stderr, "START failed: GetLastError=%lu driverLastErr=0x%08lX\n",
                    GetLastError(), (unsigned long)st.LastError);
            fprintf(stderr, "check log: C:\\Users\\Public\\ldac-probe.log\n");
            if (cap) {
                g_CapStop = 1;
                if (hCapThread) { WaitForSingleObject(hCapThread, 2000); CloseHandle(hCapThread); }
                WasapiStop(cap);
            }
            CloseHandle(hDev);
            return 1;
        }
        if (!DeviceIoControl(hDev, IOCTL_LDAC_STATUS, NULL, 0,
                             &st, sizeof(st), &bytesRet, NULL))
            Die("IOCTL_LDAC_STATUS after start", GetLastError());
        printf("streaming: rateBit=0x%02lX modeBit=0x%02lX seid=%lu mediaMtu=%lu\n",
               st.RateBit, st.ModeBit, st.SinkSeid, st.MediaMtu);
    }

    // ---- 协商结果 → 编码器参数 -------------------------------------------
    switch (st.RateBit) {
    case LDAC_RATE_96000: freq = 96000; break;
    case LDAC_RATE_48000: freq = 48000; break;
    case LDAC_RATE_44100: freq = 44100; break;
    case LDAC_RATE_88200: freq = 88200; break;
    default: Die("unknown negotiated rate bit", 0);
    }
    switch (st.ModeBit) {
    case LDAC_CH_STEREO: cm = LDACBT_CHANNEL_MODE_STEREO; break;
    case LDAC_CH_DUAL:   cm = LDACBT_CHANNEL_MODE_DUAL_CHANNEL; break;
    case LDAC_CH_MONO:   cm = LDACBT_CHANNEL_MODE_MONO; break;
    default: Die("unknown negotiated mode bit", 0);
    }

    if (latmMode) {
        int n = LoadLatmFile(latmPath);
        if (n <= 0) Die("--latm: cannot read file", 0);
        printf("latm mode: %d bytes from %s (will send pre-made AudioMuxElements)\n", n, latmPath);
    }
    if (wavMode) {
        LoadWav(wavPath, &wav);
        if ((int)wav.rate != freq) {
            fprintf(stderr,
                "FATAL: wav is %u Hz but sink negotiated %d Hz (resample not supported;\n"
                "       feed a %d Hz wav)\n", wav.rate, freq, freq);
            DeviceIoControl(hDev, IOCTL_LDAC_STOP, NULL, 0, NULL, 0, &bytesRet, NULL);
            return 1;
        }
    } else if (!latmMode && (int)mixRate != freq) {
        fprintf(stderr,
            "FATAL: system mix rate %u Hz but sink negotiated %d Hz.\n"
            "       The sink doesn't support the mix rate. Set the sink's default\n"
            "       format to 16bit/%u Hz in mmsys.cpl, or accept mismatch is fatal here.\n",
            mixRate, freq, mixRate);
        if (g_MediaSlot == 0) {
            DeviceIoControl(hDev, IOCTL_LDAC_STOP, NULL, 0, NULL, 0, &bytesRet, NULL);
        }
        g_CapStop = 1;
        if (hCapThread) { WaitForSingleObject(hCapThread, 2000); CloseHandle(hCapThread); }
        WasapiStop(cap);
        CloseHandle(hDev);
        return 1;
    }

    // ---- 编码器 -----------------------------------------------------------
    // LDAC 规范：44.1/48kHz 每帧 128 采样，88.2/96kHz 每帧 256 采样；AAC-LC 恒为 1024。
    g_SamplesPerFrame = useAac ? AAC_LATM_FRAME_SAMPLES
                               : ((!useSbc && freq >= 88200) ? 256 : 128);
    if (latmMode) {
        // 负载直接来自预封装 LATM 文件
    } else if (useAac) {
        char errbuf[256];
        int aacCh = (cm == LDACBT_CHANNEL_MODE_MONO) ? 1 : 2;
        aac = AacLatmOpen(freq, aacCh, 128000, errbuf, (int)sizeof(errbuf));
        if (!aac) Die(errbuf, 0);
        printf("encoder: AAC-LC freq=%d ch=%d bitrate=128000 LATM mtu=%lu\n",
               freq, aacCh, st.MediaMtu);
    } else if (useSbc) {
        // SBC 参数：16 blocks / 8 subbands / joint stereo / loudness，u16BitRate 单位为 kbps
        memset(&sbc, 0, sizeof(sbc));
        sbc.s16SamplingFreq     = (freq == 44100) ? SBC_sf44100 : SBC_sf48000;
        sbc.s16ChannelMode      = SBC_JOINT_STEREO;
        sbc.s16NumOfChannels    = 2;
        sbc.s16NumOfSubBands    = 8;
        sbc.s16NumOfBlocks      = 16;
        sbc.s16AllocationMethod = SBC_LOUDNESS;
        sbc.u16BitRate          = 267;
        sbc.u8NumPacketToEncode = 1;
        sbc.pu8Packet           = sbcFrame;
        SBC_Encoder_Init(&sbc);
        printf("encoder: SBC freq=%d bitpool=%d mtu=%lu\n", freq, (int)sbc.s16BitPool, st.MediaMtu);
    } else {
        hLdac = ldacBT_get_handle();
        if (!hLdac) Die("ldacBT_get_handle", 0);
        // 32-bit float 混音直转 S32 送入 libldac（_32BIT_FIXED_POINT），保留 24-bit+ 动态精度
        ldacUseS32 = (!wavMode && capBits == 32) ? 1 : 0;
        encSampleBytes = ldacUseS32 ? 4 : 2;
        encFrameBytes  = LDACBT_ENC_LSU * 2 * encSampleBytes;   // 128 采样/声道 × 2ch × (4 或 2)
        if (ldacBT_init_handle_encode(hLdac, (int)st.MediaMtu, eqmid, cm,
                                      ldacUseS32 ? LDACBT_SMPL_FMT_S32 : LDACBT_SMPL_FMT_S16,
                                      freq) != 0)
            Die("ldacBT_init_handle_encode", (unsigned long)ldacBT_get_error_code(hLdac));
        LogNote("encoder: LDAC fmt=%s eqmid=%d freq=%d cm=%d mtu=%lu\n",
                ldacUseS32 ? "S32(from F32)" : "S16", eqmid, freq, cm, st.MediaMtu);
    }
    if (useAac) {
        encSampleBytes = 2;
        encFrameBytes  = AAC_LATM_FRAME_SAMPLES * 2 * 2;        // 1024 采样/声道 × 2ch × S16 = 4096B
    } else if (useSbc) {
        encSampleBytes = 2;
        encFrameBytes  = 128 * 2 * 2;                           // 128 采样/声道 × 2ch × S16 = 512B
    }

    snd.Dev = hDev;
    snd.MediaMtu = st.MediaMtu;
    if (snd.MediaMtu > LDAC_SEND_MAX) snd.MediaMtu = LDAC_SEND_MAX;
    snd.NoMediaHdr = (latmMode ? ((g_LatmStyle & 2) ? 0 : 1) : useAac);
    snd.Len = RTP_HDR + (snd.NoMediaHdr ? 0 : MEDIA_HDR);
    snd.Marker = 1;
    // 按 RFC 3550 使用非零随机初值初始化 SSRC、序号与时间戳
    snd.Ssrc = (unsigned)GetTickCount() | 1;
    snd.Seq  = (unsigned short)(GetTickCount() * 2654435761u);
    snd.Ts   = (unsigned)(GetTickCount() * 2246822519u);
    QueryPerformanceFrequency(&qpf);
    // 提升进程优先级、关闭后台电源节流并锁页核心环形缓冲
    BoostProcessForAudio();
    VirtualLock(g_CapRing, sizeof(g_CapRing));
    VirtualLock(g_Q, sizeof(g_Q));

    // 将系统定时器粒度提升至 1ms，作为高精度可等待定时器的兜底
    timeBeginPeriod(1);
    timerBoosted = 1;
    g_ProgStartMs = (LONGLONG)GetTickCount64();
    // 启动预缓冲：丢弃协商期陈旧数据，蓄积最新 SENDER_PREBUFFER_MS 音频以吸收初始抖动
    if (!wavMode && !latmMode) {
        ULONGLONG need = (ULONGLONG)freq * 2 * (capBits / 8) * SENDER_PREBUFFER_MS / 1000;
        int waited = 0;
        CapRingTrimToLatest(need);
        while (CapRingQueued() < need && waited < 3000 && !g_stop) {
            Sleep(5);
            waited += 5;
        }
        LogNote("prebuffer: %d ms waited, %llu bytes queued\n",
                waited, (unsigned long long)CapRingQueued());
    }
    // 预缓冲完成后再采样节拍起点 T0，避免启动瞬间追赶发包
    QueryPerformanceCounter(&t0);
    snd.Pacing = 1;
    snd.Qpf = qpf.QuadPart;
    snd.T0 = t0.QuadPart;
    snd.Freq = freq;
    hSendThread = CreateThread(NULL, 0, SenderThread, &snd, 0, NULL);
    BoostAudioThread(L"Pro Audio");

    if (wavMode) {
        printf("streaming %.1f s of audio ...\n",
               (double)wav.bytes / (freq * 4.0));
    } else {
        printf("streaming system audio (Ctrl+C to stop)...\n");
    }

    // ---- 主循环：读源 → 格式转换与累积 → 逐帧编码 → RTP 聚包入队 ----------
    for (;;) {
        unsigned char* src = NULL;
        long long availBytes = 0;
        int chunk = 4096;
        int got;

        if (g_stop) break;

        // --latm：直接从 LOAS 文件逐帧取出 AudioMuxElement
        if (latmMode) {
            unsigned char elem[2048];
            int n;
            while (QueuedCount() > 20 && !g_stop) Sleep(2);
            n = LatmNext(elem, (int)sizeof(elem));
            if (n < 0) Die("--latm: bad LOAS framing", 0);
            if (n == 0) break;
            RtpAppend(&snd, elem, n, 1);
            framesOut += 1;
            continue;
        }

        // WAV 文件读取快于实时播放，按队列深度限流以防触发发送线程拥塞裁剪
        if (wavMode) {
            while (QueuedCount() > 20 && !g_stop) Sleep(2);
        }

        /* --- 读取源数据 --- */
        if (wavMode) {
            static long long wavPos = 0;
            if (wavPos >= wav.bytes && (accLen - accPos) < encFrameBytes) break;
            if (wavPos < wav.bytes) {
                if (chunk > (int)(wav.bytes - wavPos)) chunk = (int)(wav.bytes - wavPos);
                src = wav.pcm + wavPos;
                availBytes = chunk;
                wavPos += chunk;
            }
        } else {
            got = CapRingRead(s16, (int)sizeof(s16), 10);
            if (got <= 0) continue;
            src = s16;
            availBytes = got;
        }

        /* --- 格式转换、增益限幅、峰值统计并推入累积缓冲 --- */
        {
            static unsigned char tmp[16384];
            const unsigned char* p = src;
            long long n = availBytes;
            int pk = 0;
            int stereoAlign = encSampleBytes * 2;

            if (!wavMode && capBits == 32 && ldacUseS32) {
                /* float32 -> S32：单遍应用增益、四舍五入限幅并统计峰值 */
                const float* f = (const float*)src;
                int* o = (int*)tmp;
                long long ns = n / 4;
                long long k;
                for (k = 0; k < ns; k++) {
                    double v = (double)f[k] * gain;
                    double scaled;
                    int iv;
                    unsigned int mag;
                    if (v > 1.0)  v = 1.0;
                    if (v < -1.0) v = -1.0;
                    scaled = v * 2147483647.0;
                    iv = (int)(scaled >= 0.0 ? (scaled + 0.5) : (scaled - 0.5));
                    o[k] = iv;
                    mag = (iv < 0) ? (unsigned int)(-(long long)iv) : (unsigned int)iv;
                    if ((int)(mag >> 16) > pk) pk = (int)(mag >> 16);
                }
                p = tmp;
                n = ns * 4;
            } else if (!wavMode && capBits == 32) {
                /* float32 -> S16：单遍应用增益、四舍五入限幅并统计峰值 */
                const float* f = (const float*)src;
                short* o = (short*)tmp;
                long long ns = n / 4;
                long long k;
                for (k = 0; k < ns; k++) {
                    double v = (double)f[k] * gain;
                    double scaled;
                    int iv, a;
                    if (v > 1.0)  v = 1.0;
                    if (v < -1.0) v = -1.0;
                    scaled = v * 32767.0;
                    iv = (int)(scaled >= 0.0 ? (scaled + 0.5) : (scaled - 0.5));
                    if (iv > 32767)  iv = 32767;
                    if (iv < -32768) iv = -32768;
                    o[k] = (short)iv;
                    a = iv < 0 ? -iv : iv;
                    if (a > pk) pk = a;
                }
                p = tmp;
                n = ns * 2;
            } else {
                /* 源数据为 S16（WAV 或 16-bit loopback） */
                const short* s = (const short*)src;
                long long ns = n / 2, k;
                if (gain != 1.0) {
                    short* o = (short*)tmp;
                    for (k = 0; k < ns; k++) {
                        double v = (double)s[k] * gain;
                        int iv, a;
                        if (v > 32767.0)  v = 32767.0;
                        if (v < -32768.0) v = -32768.0;
                        iv = (int)(v >= 0.0 ? (v + 0.5) : (v - 0.5));
                        o[k] = (short)iv;
                        a = iv < 0 ? -iv : iv;
                        if (a > pk) pk = a;
                    }
                    p = tmp;
                } else {
                    for (k = 0; k < ns; k++) {
                        int a = s[k] < 0 ? -s[k] : s[k];
                        if (a > pk) pk = a;
                    }
                }
            }
            snd.LastPeak = pk;

            /* 尾部空间不足时将有效区段压缩回缓冲起点 */
            if (accLen + n > (long long)sizeof(acc)) {
                int remain = accLen - accPos;
                if (accPos > 0) {
                    if (remain > 0) memmove(acc, acc + accPos, (size_t)remain);
                    accPos = 0;
                    accLen = remain;
                }
            }
            if (accLen + n > (long long)sizeof(acc)) {
                /* 压缩后仍溢出时按整帧对齐丢弃最旧数据 */
                int dropTo = (int)(sizeof(acc) - n);
                if (dropTo < 0) dropTo = 0;
                dropTo -= dropTo % encFrameBytes;
                if (dropTo > accLen) dropTo = accLen;
                {
                    int drop = accLen - dropTo;
                    drop -= drop % stereoAlign;
                    dropTo = accLen - drop;
                    fprintf(stderr, "warn: pcm backlog, dropping %d oldest bytes\n", drop);
                    if (dropTo > 0) {
                        memmove(acc, acc + drop, (size_t)dropTo);
                        accLen = dropTo;
                    } else {
                        accLen = 0;
                    }
                }
            }
            memcpy(acc + accLen, p, (size_t)n);
            accLen += (int)n;
        }

        /* --- 逐帧编码（推进读游标，避免每帧 memmove）--- */
        while ((accLen - accPos) >= encFrameBytes) {
            int inLen = encFrameBytes, streamSz = 0, frameNum = 0;
            unsigned char* framePtr = acc + accPos;

            if (useAac) {
                // 每次输入 1024 采样/声道；MFT 内部有缓冲，产出帧数按 frameNum 实际累计
                int got = AacLatmEncode(aac, (const short*)framePtr, AAC_LATM_FRAME_SAMPLES,
                                        enc, (int)sizeof(enc), &frameNum);
                if (got < 0) Die("AacLatmEncode failed", (unsigned long)(-got));
                accPos += encFrameBytes;
                if (got > 0) {
                    RtpAppend(&snd, enc, got, frameNum);
                    framesOut += frameNum;
                }
                if (g_stop) break;
                continue;
            }

            if (useSbc) {
                /* 一帧 SBC = 16 blocks × 8 subbands = 128 采样/声道 = 512 字节 */
                if (framesOut == 0) {
                    const short* d = (const short*)framePtr;
                    printf("pcm[0..7] = %d %d %d %d %d %d %d %d\n",
                           d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
                }
                memcpy(sbc.as16PcmBuffer, framePtr, 512);
                accPos += 512;
                sbc.pu8Packet = sbcFrame;
                // SBC_Encoder 结束后会推进 ps16NextPcmBuffer，单帧编码前必须重置回缓冲起点
                sbc.ps16NextPcmBuffer = sbc.as16PcmBuffer;
                SBC_Encoder(&sbc);
                if (sbc.u16PacketLength > 0) {
                    RtpAppend(&snd, sbcFrame, (int)sbc.u16PacketLength, 1);
                    framesOut += 1;
                }
                if (g_stop) break;
                continue;
            }

            rc = ldacBT_encode(hLdac, framePtr, &inLen, enc, &streamSz, &frameNum);
            if (rc != 0) Die("ldacBT_encode", (unsigned long)ldacBT_get_error_code(hLdac));
            accPos += inLen;

            if (streamSz > 0) {
                RtpAppend(&snd, enc, streamSz, frameNum);
                framesOut += frameNum;
            }
            if (g_stop) break;
        }
        /* 有效数据消费完毕后重置游标 */
        if (accPos == accLen) {
            accPos = 0;
            accLen = 0;
        }
    }

    /* 冲刷 LDAC 编码器内部残留帧 */
    if (!useAac && !useSbc && !latmMode && hLdac != NULL) {
        for (i = 0; i < 32; i++) {
            int inLen = 0, streamSz = 0, frameNum = 0;
            if (ldacBT_encode(hLdac, NULL, &inLen, enc, &streamSz, &frameNum) != 0
                || streamSz <= 0)
                break;
            RtpAppend(&snd, enc, streamSz, frameNum);
            framesOut += frameNum;
        }
    }
    RtpFlush(&snd);

    // 离线回放模式需等待发送队列完全排空后再退出
    if ((wavMode || latmMode) && !g_stop) {
        int waited = 0;
        while (QueuedCount() > 0 && waited < 20000 && !g_stop) { Sleep(5); waited += 5; }
        printf("drained in %d ms\n", waited);
    }

    if (wavMode || latmMode) {
        double secs = (double)framesOut * (double)g_SamplesPerFrame / freq;
        printf("\n=== done ===\n");
        printf("frames=%lld queued=%lld sent=%ld bytes=%lld (%.1f kbps, %.1f s)\n",
               framesOut, snd.PacketsSent, (long)g_SentOk, snd.BytesSent,
               secs > 0 ? (double)snd.BytesSent * 8.0 / secs / 1000.0 : 0.0, secs);
    } else {
        printf("\n=== stopped ===\n");
        printf("frames=%lld queued=%lld sent=%ld dropped=%ld bytes=%lld\n",
               framesOut, snd.PacketsSent, (long)g_SentOk, (long)g_DroppedPkts, snd.BytesSent);
    }

    g_QStop = 1;
    WakeAllConditionVariable(&g_QNotEmpty);
    if (hSendThread) { WaitForSingleObject(hSendThread, 3000); CloseHandle(hSendThread); }
    g_CapStop = 1;
    WakeAllConditionVariable(&g_CapNotEmpty);
    if (hCapThread) { WaitForSingleObject(hCapThread, 2000); CloseHandle(hCapThread); }
    if (timerBoosted) timeEndPeriod(1);

    if (aac != NULL) AacLatmClose(aac);
    if (hLdac != NULL) {
        ldacBT_close_handle(hLdac);
        ldacBT_free_handle(hLdac);
    }
    // 仅在内核托管 AVDTP 且正常退出时发送 STOP，异常重启时保留现有蓝牙链路
    if (g_MediaSlot == 0 && !g_CapFatal && !g_SendFatal) {
        DeviceIoControl(hDev, IOCTL_LDAC_STOP, NULL, 0, NULL, 0, &bytesRet, NULL);
    }
    CloseHandle(hDev);
    if (cap != NULL) WasapiStop(cap);
    free(wav.pcm);
    if (g_Log != NULL) { fclose(g_Log); g_Log = NULL; }
    return g_SendFatal ? 3 : (g_CapFatal ? 2 : 0);
}
