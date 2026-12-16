// ============================================================================
//  Avdtp.c — AVDTP 信令收发、SEP 能力解析与 RTP 封包
// ============================================================================
#include "Avdtp.h"

static UCHAR   g_Tl = 0;              // Transaction Label，4 bit 循环
static LONG    g_SigOff = 0;          // 信号 ID 编号偏移：0 或 1
static BOOLEAN g_SigKnown = FALSE;

static UCHAR
SigId(_In_ UCHAR Base)
{
    return (UCHAR)(Base + g_SigOff);
}

// ------------------------------------------------- ACP：被动服务对端 ---
// 纯串行应答对端命令（收一条回一条，不在同一通道上并发提交 BRB）。
// 首包短超时用于快速识别仅建通道不发 Discover 的对端；后续命令使用长超时等待。
#define AVDTP_ACP_TIMEOUT_MS 12000
#define AVDTP_ACP_FIRST_TIMEOUT_MS 300

static VOID
DumpPkt(_In_reads_(Len) const UCHAR* P, _In_ ULONG Len);

static VOID
AvdtpParseConfigured(_In_reads_(Len) const UCHAR* Cap, _In_ ULONG Len,
                     _Inout_ PAVDTP_ACP_RESULT Res)
{
    ULONG i = 0;

    while (i + 1 < Len) {
        UCHAR  b0   = Cap[i];
        UCHAR  cat  = (UCHAR)(b0 & 0x3F);
        UCHAR  losc = (UCHAR)((b0 >> 6) & 0x03);
        ULONG  hdr  = (losc != 0) ? 1 : 2;
        ULONG  cln  = (losc != 0) ? losc : Cap[i + 1];

        if (i + hdr + cln > Len) break;

        if (cat == AVDTP_CAT_MEDIA_CODEC && cln >= 10) {
            const UCHAR* v = Cap + i + hdr;
            if (v[0] == 0x00 && v[1] == 0xFF &&
                v[2] == 0x2D && v[3] == 0x01 && v[4] == 0x00 && v[5] == 0x00 &&
                v[6] == 0xAA && v[7] == 0x00) {
                Res->IsLdac  = TRUE;
                Res->RateBit = v[8];
                Res->ModeBit = v[9];
            }
        }
        i += hdr + cln;
    }
}

NTSTATUS
AvdtpServeAcp(_In_ PBTH_L2CAP_CHAN Chan, _Out_ PAVDTP_ACP_RESULT Res)
{
    UCHAR    pkt[768];
    UCHAR    out[96];
    ULONG    got;
    ULONG    guard = 0;
    LONG     drops0;
    NTSTATUS st;

    RtlZeroMemory(Res, sizeof(*Res));
    drops0 = g_L2capDrops;

    while (guard++ < 64) {
        // indication 已报告断链则立即退出，避免空等超时
        if (g_L2capDrops != drops0) {
            if (g_LogFn)
                g_LogFn("ACP: peer tore the channel down after %u msg(s)", guard - 1);
            return STATUS_CONNECTION_ABORTED;
        }
        got = 0;
        st = BthL2capRecv(Chan, pkt, sizeof(pkt),
                          (guard == 1) ? AVDTP_ACP_FIRST_TIMEOUT_MS : AVDTP_ACP_TIMEOUT_MS,
                          &got);
        if (!NT_SUCCESS(st)) {
            if (g_LogFn) g_LogFn("ACP: recv end 0x%08X (handled %u msgs)", st, guard - 1);
            return st;
        }
        if (got < 2) continue;
        DumpPkt(pkt, got);

        {
            UCHAR hdr = pkt[0];
            UCHAR pt  = (UCHAR)((hdr >> 2) & 0x03);
            UCHAR mt  = (UCHAR)(hdr & 0x03);
            UCHAR tl  = (UCHAR)(hdr >> 4);
            UCHAR raw = (UCHAR)(pkt[1] & 0x3F);
            // 信号 ID 归一化后分派，回包原样回填 raw
            UCHAR sig = (UCHAR)((raw - g_SigOff) & 0x3F);
            ULONG o   = 0;

            //  只处理「单包命令」；响应/分片跳过
            if (pt != AVDTP_PKT_SINGLE || mt != AVDTP_MT_CMD) continue;

            out[o++] = (UCHAR)((tl << 4) | (AVDTP_PKT_SINGLE << 2) | AVDTP_MT_ACCEPT);
            out[o++] = raw;

            switch (sig) {
            case AVDTP_MSG_DISCOVER:
                // SEP info（2B）：b0 = SEID<<2 | InUse<<1，b1 = MediaType(0=audio)<<4 | TSEP(0=SRC)<<3
                out[o++] = (UCHAR)(1 << 2);                     // SEID 1
                out[o++] = 0x00;                                // audio | SOURCE
                Res->Discovered = TRUE;
                break;

            case AVDTP_MSG_GET_CAPABILITIES:
            case AVDTP_MSG_GET_ALL_CAPS:
                // 能力列表：Media Transport(01 00) + Media Codec(07 0A, LDAC)
                out[o++] = AVDTP_CAT_MEDIA_TRANSPORT; out[o++] = 0;
                out[o++] = AVDTP_CAT_MEDIA_CODEC;     out[o++] = 10;
                out[o++] = 0x00; out[o++] = 0xFF;
                out[o++] = 0x2D; out[o++] = 0x01; out[o++] = 0x00; out[o++] = 0x00;
                out[o++] = 0xAA; out[o++] = 0x00;
                out[o++] = (UCHAR)(LDAC_RATE_44100 | LDAC_RATE_48000);
                out[o++] = (UCHAR)(LDAC_CH_MONO | LDAC_CH_DUAL | LDAC_CH_STEREO);
                break;

            case AVDTP_MSG_SET_CONFIGURATION:
                // 载荷布局：ACP SEID(1B) + INT SEID(1B) + 能力元素列表
                if (got > 4) {
                    Res->IntSeid = (UCHAR)((pkt[3] >> 2) & 0x3F);
                    AvdtpParseConfigured(pkt + 4, got - 4, Res);
                }
                Res->Configured = TRUE;
                break;

            case AVDTP_MSG_OPEN:
                Res->Opened = TRUE;
                break;

            case AVDTP_MSG_START:
                Res->Started = TRUE;
                break;

            case AVDTP_MSG_CLOSE:
            case AVDTP_MSG_SUSPEND:
                break;

            default:
                out[0] = (UCHAR)((tl << 4) | (AVDTP_PKT_SINGLE << 2) | AVDTP_MT_REJECT);
                break;
            }

            if (g_LogFn) {
                g_LogFn("ACP: sig=0x%02X tl=%u reply=%u disc=%u cfg=%u open=%u start=%u ldac=%u rate=0x%02X mode=0x%02X",
                        sig, tl, o, Res->Discovered, Res->Configured,
                        Res->Opened, Res->Started, Res->IsLdac, Res->RateBit, Res->ModeBit);
            }

            st = BthL2capSend(Chan, out, o);
            if (!NT_SUCCESS(st)) {
                if (g_LogFn) g_LogFn("ACP: reply send failed 0x%08X", st);
                return st;
            }

            if (Res->Started) return STATUS_SUCCESS;

            // 应答完对端 Discover 后交回控制权，由本机作为 INT 驱动后续协商
            if (Res->Discovered && !Res->Configured) {
                if (g_LogFn)
                    g_LogFn("ACP: discovery answered; peer is a sink, handing back to source");
                return STATUS_SUCCESS;
            }
        }
    }
    return STATUS_IO_TIMEOUT;
}

// 打印收包前 16 字节十六进制摘要
static VOID
DumpPkt(_In_reads_(Len) const UCHAR* P, _In_ ULONG Len)
{
    static const char kHex[] = "0123456789ABCDEF";
    CHAR   hex[3 * 16 + 1];
    ULONG  i, o = 0;
    ULONG  n = (Len < 16) ? Len : 16;

    if (g_LogFn == NULL || Len == 0) return;
    for (i = 0; i < n; i++) {
        hex[o++] = kHex[P[i] >> 4];
        hex[o++] = kHex[P[i] & 0x0F];
        hex[o++] = ' ';
    }
    if (o > 0 && hex[o - 1] == ' ') o--;
    hex[o] = '\0';
    g_LogFn("AVDTP recv: len=%u dump=%s%s", Len, hex, (Len > 16) ? " .." : "");
}

// 信令事务默认超时与同 TL 催发（nudge）参数：每轮按墙上时间等待 250ms，最多 6 轮
#define AVDTP_XACT_TIMEOUT_MS 12000
#define AVDTP_NUDGE_WAIT_MS 250
#define AVDTP_NUDGES        6

static ULONG g_XactTimeoutMs = AVDTP_XACT_TIMEOUT_MS;

//  单条 AVDTP 事务 ---
NTSTATUS
AvdtpXact(_In_ PBTH_L2CAP_CHAN Chan, _In_ UCHAR Sig,
          _In_reads_opt_(Len) const UCHAR* Payload, _In_ USHORT Len,
          _Out_ PAVDTP_REPLY Reply)
{
    UCHAR        buf[320];
    UCHAR        pkt[1600];
    UCHAR        tl;
    ULONG        got = 0;
    ULONG        used = 0;
    UCHAR        respSig = 0;
    UCHAR        msgType = 0;
    BOOLEAN      gotHead = FALSE;
    BOOLEAN      done = FALSE;
    ULONG        nudge;
    NTSTATUS     st;

    Reply->MsgType = 0;
    Reply->Sig     = 0;
    Reply->Len     = 0;

    if (Len > sizeof(buf) - 2) return STATUS_BUFFER_TOO_SMALL;

    tl = (UCHAR)(g_Tl & 0x0F);
    g_Tl = (UCHAR)((g_Tl + 1) & 0x0F);

    // 单包：只有头 + 信号 ID + 载荷，没有长度字段
    buf[0] = (UCHAR)((tl << 4) | (AVDTP_PKT_SINGLE << 2) | AVDTP_MT_CMD);
    buf[1] = Sig;
    if (Len) RtlCopyMemory(buf + 2, Payload, Len);

    if (g_LogFn) g_LogFn("AVDTP send: sig=0x%02X tl=%u len=%u", Sig, tl, (ULONG)Len);

    st = BthL2capSend(Chan, buf, 2u + Len);
    if (!NT_SUCCESS(st)) return st;

    // 保持同一 Transaction Label 催发，确保迟到应答仍与当前事务匹配而不发生错位
    for (nudge = 0; nudge < AVDTP_NUDGES && !done; nudge++) {
        LONGLONG t0;
        LONGLONG budget;

        if (nudge != 0) {
            if (g_LogFn)
                g_LogFn("AVDTP nudge %u/%u: resend sig=0x%02X tl=%u",
                        nudge, AVDTP_NUDGES - 1, Sig, tl);
            (VOID)BthL2capSend(Chan, buf, 2u + Len);
        }

        t0     = (LONGLONG)KeQueryInterruptTime();          // 100ns
        budget = (LONGLONG)AVDTP_NUDGE_WAIT_MS * 10000LL;

        while (!done) {
            LARGE_INTEGER poll;

            poll.QuadPart = -10LL * 10000LL;                // 相对 10ms

            st = BthL2capRecv(Chan, pkt, sizeof(pkt), 50, &got);
            if (!NT_SUCCESS(st)) {
                //  其他状态码 = 通道本身出问题，直接收工。
                if (st != STATUS_IO_TIMEOUT) {
                    if (g_LogFn)
                        g_LogFn("AVDTP recv fail: 0x%08X (sig=0x%02X tl=%u)", st, Sig, tl);
                    break;
                }
                // 部分蓝牙栈在无数据时 ACL_TRANSFER IN 会立即返回 STATUS_IO_TIMEOUT，
                // 因此按墙上时间（KeQueryInterruptTime）控制预算并辅以 10ms 轮询睡眠。
                if ((LONGLONG)KeQueryInterruptTime() - t0 >= budget) break;
                KeDelayExecutionThread(KernelMode, FALSE, &poll);
                continue;
            }
            if (got < 1) return STATUS_DATA_ERROR;
            DumpPkt(pkt, got);

        UCHAR hdr = pkt[0];
        UCHAR pt  = (UCHAR)((hdr >> 2) & 0x03);
        UCHAR mt  = (UCHAR)(hdr & 0x03);
        UCHAR rtl = (UCHAR)(hdr >> 4);

        if (pt == AVDTP_PKT_SINGLE) {
            if (got < 2) return STATUS_DATA_ERROR;

            // 事务模式下不并发应答对端命令，直接丢弃继续等待本事务响应
            if (mt == AVDTP_MT_CMD) {
                if (g_LogFn) g_LogFn("AVDTP: peer CMD sig=0x%02X dropped (xact mode)", pkt[1] & 0x3F);
                continue;
            }

            // 严格按 Transaction Label 匹配响应，丢弃旧事务残余包以防 SEID 与能力错位
            if (rtl != tl) {
                if (g_LogFn)
                    g_LogFn("AVDTP: stale response sig=0x%02X tl=%u (waiting %u) dropped",
                            (ULONG)(pkt[1] & 0x3F), rtl, tl);
                continue;
            }
            respSig = pkt[1];
            msgType = mt;
            used = got - 2;
            if (used > sizeof(Reply->Body)) used = sizeof(Reply->Body);
            RtlCopyMemory(Reply->Body, pkt + 2, used);
            gotHead = TRUE;
            done = TRUE;
        } else if (pt == AVDTP_PKT_START) {
            if (got < 3) return STATUS_DATA_ERROR;
            if (mt == AVDTP_MT_CMD) {
                continue;                                 // 同上：xact 模式下不并发应答
            }
            if (rtl != tl) continue;
            respSig = pkt[2];                         // [1] 是 NOSP(高4位)
            msgType = mt;
            used = got - 3;
            if (used > sizeof(Reply->Body)) used = sizeof(Reply->Body);
            RtlCopyMemory(Reply->Body, pkt + 3, used);
            gotHead = TRUE;
        } else {                                      // CONTINUE / END
            if (!gotHead) continue;                   // 分片中间，先不管
            ULONG add = got - 1;
            if (used + add > sizeof(Reply->Body)) add = sizeof(Reply->Body) - used;
            RtlCopyMemory(Reply->Body + used, pkt + 1, add);
            used += add;
            if (pt == AVDTP_PKT_END) done = TRUE;
            }
        }
    }

    if (!gotHead) return STATUS_IO_TIMEOUT;

    Reply->MsgType = msgType;
    Reply->Sig     = respSig;
    Reply->Len     = used;

    if (msgType == AVDTP_MT_ACCEPT) {
        return STATUS_SUCCESS;
    }

    if (g_LogFn) {
        g_LogFn("AVDTP sig=0x%02X rejected: mt=0x%02X err=0x%02X len=%u",
                Sig, msgType, used ? Reply->Body[0] : 0, used);
    }
    return (msgType == AVDTP_MT_GENERAL) ? STATUS_NOT_SUPPORTED : STATUS_INVALID_DEVICE_REQUEST;
}

// ------------------------------------------------------------ 信号 ID 校准 ---
// 按 AVDTP 1.3 规范信号基址（Discover = 0x01）验证信令通道
LONG
AvdtpCalibrate(_In_ PBTH_L2CAP_CHAN Chan)
{
    AVDTP_REPLY r;
    NTSTATUS    st;

    g_SigOff = 0;
    g_Tl     = 0;

    st = AvdtpXact(Chan, AVDTP_MSG_DISCOVER, NULL, 0, &r);
    if (NT_SUCCESS(st) && r.Len >= 2) {
        g_SigKnown = TRUE;
        if (g_LogFn)
            g_LogFn("AVDTP signal base = 0x01 (discover ok, %u SEP(s))", r.Len / 2);
        return 0;
    }
    if (g_LogFn) g_LogFn("AVDTP calibrate: discover(0x01) failed 0x%08X", st);
    return -1;
}

// ------------------------------------------------------------------ 能力 ---
static UCHAR
CodecName(_In_ UCHAR MediaType, _In_ UCHAR CodecType)
{
    if (MediaType != 0x00) return '?';
    switch (CodecType) {
    case 0x00: return 'S';      // SBC
    case 0x01: return 'M';      // MPEG-1/2
    case 0x02: return 'A';      // AAC
    case 0x03: return 'T';      // ATRAC
    case 0x0F: return 'V';      // Vendor（低 4 位）
    case 0xFF: return 'V';
    default:   return '?';
    }
}

//  在给定缓冲里找 Sony vendor id（两种字节序都试，因为 A2DP 的 Vendor ID 字节序
//  各家实现有差异，硬编码一种会漏）。找到返回索引，否则 -1。
static LONG
FindPattern(_In_reads_(Len) const UCHAR* B, _In_ ULONG Len,
            _In_reads_(N) const UCHAR* Pat, _In_ ULONG N)
{
    ULONG i;
    if (Len < N) return -1;
    for (i = 0; i + N <= Len; i++) {
        if (RtlEqualMemory(B + i, Pat, N)) return (LONG)i;
    }
    return -1;
}

VOID
AvdtpParseSep(_Inout_ PAVDTP_SEP Sep, _In_reads_(Len) const UCHAR* Body, _In_ ULONG Len)
{
    static const UCHAR sonyBe[4] = { 0x00, 0x00, 0x01, 0x2D };
    static const UCHAR sonyLe[4] = { 0x2D, 0x01, 0x00, 0x00 };
    ULONG i = 0;

    Sep->HasCodec    = FALSE;
    Sep->CapLen      = (Len > AVDTP_MAX_CAPS) ? AVDTP_MAX_CAPS : Len;
    Sep->CodecSpecOff = 0;
    RtlCopyMemory(Sep->Caps, Body, Sep->CapLen);

    if (g_LogFn) g_LogFn("  caps[%u]: %u bytes", Sep->Seid, Len);

    while (i + 1 < Len) {
        UCHAR        b0   = Body[i];
        UCHAR        cat  = (UCHAR)(b0 & 0x3F);
        UCHAR        losc = (UCHAR)((b0 >> 6) & 0x03);
        ULONG        hdr  = 2;
        ULONG        cln;
        const UCHAR* v;

        if (losc != 0) {                 // LOSC 非 0：长度就是 LOSC 本身，没有长度字节
            cln = losc;
            hdr = 1;
        } else {
            cln = Body[i + 1];
        }
        if (i + hdr + cln > Len) break;
        v = Body + i + hdr;

        if (cat == AVDTP_CAT_MEDIA_CODEC && cln >= 6) {
            LONG vi = FindPattern(v, cln, sonyBe, 4);
            ULONG after = 4;

            Sep->HasCodec  = TRUE;
            // Media Codec 载荷：[0]=MediaType(0=audio)，[1]=CodecType(0xFF=vendor)，后续为 Vendor/Codec/Spec
            Sep->MediaType = v[0];
            Sep->CodecType = v[1];
            Sep->VendorId  = 0;
            Sep->CodecId   = 0;

            //  Vendor ID / Codec ID 在线上都是小端（0x2d 0x01 0x00 0x00 = 0x0000012D）
            if (vi < 0) {
                vi = FindPattern(v, cln, sonyLe, 4);
                if (vi >= 0) {
                    Sep->VendorId = ((ULONG)v[vi]) | ((ULONG)v[vi + 1] << 8) |
                                    ((ULONG)v[vi + 2] << 16) | ((ULONG)v[vi + 3] << 24);
                }
            } else {
                Sep->VendorId = ((ULONG)v[vi] << 24) | ((ULONG)v[vi + 1] << 16) |
                                ((ULONG)v[vi + 2] << 8) | v[vi + 3];
            }

            if (g_LogFn) {
                g_LogFn("  codec: mediaType=%u codecType=0x%X first=0x%02X",
                        Sep->MediaType, Sep->CodecType, v[0]);
            }

            if (vi >= 0) {
                ULONG p = (ULONG)vi + after;              // 跳过 Vendor ID
                if (p + 2 <= cln) {
                    Sep->CodecId = (USHORT)(v[p] | (v[p + 1] << 8));   // 小端：aa 00 = 0x00AA
                    p += 2;
                }
                Sep->CodecSpecOff = (ULONG)(i + hdr) + p;  // 相对 Caps 的偏移

                if (p + 2 <= cln) {
                    Sep->Rates = v[p];
                    Sep->Modes = v[p + 1];
                }
                if (g_LogFn) {
                    g_LogFn("  vendor=0x%08X codecId=0x%04X specOff=%u rates=0x%02X modes=0x%02X",
                            Sep->VendorId, Sep->CodecId, Sep->CodecSpecOff,
                            Sep->Rates, Sep->Modes);
                }
            }
        } else if (cat == AVDTP_CAT_MEDIA_TRANSPORT) {
            if (g_LogFn) g_LogFn("  MediaTransport");
        } else if (cat == AVDTP_CAT_REPORTING) {
            if (g_LogFn) g_LogFn("  Reporting");
        } else if (cat == AVDTP_CAT_CONTENT_PROTECTION) {
            if (g_LogFn) g_LogFn("  ContentProtection");
        } else {
            if (g_LogFn) g_LogFn("  cat=0x%02X len=%u", cat, cln);
        }

        i += hdr + cln;
    }
}

// --------------------------------------------------------------- DISCOVER ---
// 单次 Discover 事务并留足等待预算，避免多事务重发导致后续能力应答错位
#define AVDTP_DISCOVER_TRIES 1
#define AVDTP_DISCOVER_TRY_TIMEOUT_MS 12000

NTSTATUS
AvdtpDiscover(_In_ PBTH_L2CAP_CHAN Chan,
              _Out_writes_(Max) PAVDTP_SEP Seps, _In_ ULONG Max, _Out_ PULONG Count)
{
    AVDTP_REPLY   r;
    ULONG         n = 0;
    ULONG         attempt;
    LARGE_INTEGER gap;
    NTSTATUS      st = STATUS_IO_TIMEOUT;
    ULONG         savedTimeout;

    *Count = 0;
    RtlZeroMemory(&r, sizeof(r));

    // 未校准前重置信号偏移与事务号
    if (!g_SigKnown) {
        g_SigOff = 0;
        g_Tl     = 0;
    }

    gap.QuadPart = -1500000LL;              // 相对 1.5s

    savedTimeout = g_XactTimeoutMs;
    g_XactTimeoutMs = AVDTP_DISCOVER_TRY_TIMEOUT_MS;

    for (attempt = 0; attempt < AVDTP_DISCOVER_TRIES; attempt++) {
        st = AvdtpXact(Chan, SigId(AVDTP_MSG_DISCOVER), NULL, 0, &r);
        if (NT_SUCCESS(st) && r.Len >= 2) {
            g_SigKnown = TRUE;
            if (g_LogFn)
                g_LogFn("AVDTP discover ok (attempt %u, %u SEP(s))", attempt, r.Len / 2);
            break;
        }
        if (g_LogFn) {
            g_LogFn("AVDTP discover attempt %u/%u failed 0x%08X%s",
                    attempt + 1, AVDTP_DISCOVER_TRIES, st,
                    (attempt + 1 < AVDTP_DISCOVER_TRIES) ? " -> retry" : "");
        }
        if (attempt + 1 < AVDTP_DISCOVER_TRIES) {
            KeDelayExecutionThread(KernelMode, FALSE, &gap);
        }
    }

    g_XactTimeoutMs = savedTimeout;

    if (!NT_SUCCESS(st) || r.Len < 2) {
        return NT_SUCCESS(st) ? STATUS_NOT_SUPPORTED : st;
    }

    for (ULONG i = 0; i + 1 < r.Len && n < Max; i += 2) {
        RtlZeroMemory(&Seps[n], sizeof(AVDTP_SEP));
        Seps[n].Seid  = (UCHAR)(r.Body[i] >> 2);
        Seps[n].InUse = (BOOLEAN)((r.Body[i] >> 1) & 0x01);
        // 第二字节 bit3 为 TSEP（0=SRC，1=SNK）
        Seps[n].Tsep  = (UCHAR)((r.Body[i + 1] >> 3) & 0x01);
        if (g_LogFn) {
            g_LogFn("SEP seid=%u %s inUse=%u",
                    Seps[n].Seid,
                    Seps[n].Tsep == AVDTP_TSEP_SNK ? "SNK" : "SRC",
                    Seps[n].InUse);
        }
        n++;
    }

    *Count = n;
    return STATUS_SUCCESS;
}

// ---------------------------------------------------- GET_CAPABILITIES ---
// 缓存上一笔 GetCapabilities 载荷；若同 TL 催发导致对端重复回传上一 SEP 能力则重试
static UCHAR g_LastCaps[AVDTP_MAX_CAPS];
static ULONG g_LastCapsLen;

NTSTATUS
AvdtpGetCapabilities(_In_ PBTH_L2CAP_CHAN Chan, _Inout_ PAVDTP_SEP Sep)
{
    AVDTP_REPLY r;
    UCHAR       p[1];
    NTSTATUS    st;
    ULONG       tries;

    p[0] = (UCHAR)(Sep->Seid << 2);

    for (tries = 0; tries < 4; tries++) {
        st = AvdtpXact(Chan, SigId(AVDTP_MSG_GET_CAPABILITIES), p, 1, &r);
        if (!NT_SUCCESS(st)) return st;

        if (g_LastCapsLen != 0 && g_LastCapsLen == r.Len &&
            RtlEqualMemory(g_LastCaps, r.Body, r.Len)) {
            if (g_LogFn)
                g_LogFn("  caps duplicate of previous SEP (%u bytes) -> retry", r.Len);
            continue;               // 重复包：不是这个 SEID 的能力，再问一次
        }
        break;                      // 内容变了，就是本 SEID 的真实能力
    }
    if (!NT_SUCCESS(st)) return st;

    if (r.Len <= sizeof(g_LastCaps)) {
        RtlCopyMemory(g_LastCaps, r.Body, r.Len);
        g_LastCapsLen = r.Len;
    }

    // GetCapabilities 响应体直接为能力元素列表（不含 ACP SEID）
    AvdtpParseSep(Sep, r.Body, r.Len);
    return STATUS_SUCCESS;
}

// ------------------------------------------------------ SET_CONFIGURATION ---
NTSTATUS
AvdtpSetConfiguration(_In_ PBTH_L2CAP_CHAN Chan, _In_ const PAVDTP_SEP Sep,
                      _In_ UCHAR IntSeid, _In_ UCHAR RateBit, _In_ UCHAR ModeBit)
{
    AVDTP_REPLY  r;
    UCHAR        p[AVDTP_MAX_CAPS + 4];
    ULONG        o = 0;
    ULONG        i = 0;
    NTSTATUS     st;

    //  告诉对端：ACP SEID（耳机那个）配给我们的 INT SEID（本机源端点）
    p[o++] = (UCHAR)(Sep->Seid << 2);
    p[o++] = (UCHAR)((IntSeid & 0x3F) << 2);

    //  回放对端自己上报的能力元素，只留 Media Transport + Media Codec，
    //  并把 codec specific 的两个字节改成「单比特」的实际配置。
    while (i + 1 < Sep->CapLen && o + 8 < sizeof(p)) {
        UCHAR  b0   = Sep->Caps[i];
        UCHAR  cat  = (UCHAR)(b0 & 0x3F);
        UCHAR  losc = (UCHAR)((b0 >> 6) & 0x03);
        ULONG  hdr  = (losc != 0) ? 1 : 2;
        ULONG  cln  = (losc != 0) ? losc : Sep->Caps[i + 1];

        if (i + hdr + cln > Sep->CapLen) break;
        if (o + hdr + cln > sizeof(p)) break;

        if (cat == AVDTP_CAT_MEDIA_TRANSPORT || cat == AVDTP_CAT_MEDIA_CODEC) {
            RtlCopyMemory(p + o, Sep->Caps + i, hdr + cln);

            if (cat == AVDTP_CAT_MEDIA_CODEC && Sep->Rates != 0) {
                ULONG rel = Sep->CodecSpecOff - (i + hdr);      // codec spec 在元素内的偏移
                if (Sep->CodecSpecOff >= i + hdr && rel + 2 <= cln) {
                    p[o + hdr + rel]     = RateBit;
                    p[o + hdr + rel + 1] = ModeBit;
                }
            }
            o += hdr + cln;
        }
        i += hdr + cln;
    }

    if (g_LogFn) {
        g_LogFn("SET_CONFIGURATION acp=%u int=%u capBytes=%u (rate=0x%02X mode=0x%02X)",
                Sep->Seid, IntSeid, o, RateBit, ModeBit);
    }

    st = AvdtpXact(Chan, SigId(AVDTP_MSG_SET_CONFIGURATION), p, (USHORT)o, &r);
    return st;
}

// ------------------------------------------------- SBC SET_CONFIGURATION ---
// 按指定频率/声道/bitpool 组装 SBC 配置（16 blocks / 8 subbands / Loudness）
NTSTATUS
AvdtpSetSbcConfiguration(_In_ PBTH_L2CAP_CHAN Chan, _In_ UCHAR AcpSeid, _In_ UCHAR IntSeid,
                         _In_ UCHAR FreqNibble, _In_ UCHAR ModeNibble,
                         _In_ UCHAR MinBp, _In_ UCHAR MaxBp)
{
    AVDTP_REPLY r;
    UCHAR       p[12];
    ULONG       o = 0;

    p[o++] = (UCHAR)(AcpSeid << 2);
    p[o++] = (UCHAR)((IntSeid & 0x3F) << 2);

    p[o++] = AVDTP_CAT_MEDIA_TRANSPORT; p[o++] = 0;

    p[o++] = AVDTP_CAT_MEDIA_CODEC;     p[o++] = 6;
    p[o++] = 0x00;                                  // Media Type: audio
    p[o++] = 0x00;                                  // Codec Type: SBC
    p[o++] = (UCHAR)(((FreqNibble & 0x0F) << 4) | (ModeNibble & 0x0F));
    p[o++] = (UCHAR)((3 << 4) | (1 << 2) | 1);      // 16 blocks, 8 subbands, Loudness
    p[o++] = MinBp;
    p[o++] = MaxBp;

    if (g_LogFn)
        g_LogFn("SET_CONFIGURATION(SBC) acp=%u int=%u freq=%u mode=%u bp=%u..%u",
                AcpSeid, IntSeid, FreqNibble, ModeNibble, MinBp, MaxBp);

    return AvdtpXact(Chan, SigId(AVDTP_MSG_SET_CONFIGURATION), p, (USHORT)o, &r);
}

// ------------------------------------------------- AAC SET_CONFIGURATION ---
// AAC codec specific（8B）：[2]ObjectType，[3]SfLow(8k..44.1k)，
// [4]SfHigh(48k..96k)|ChMode，[5..7]VBR|23b BitRate；各项配置均须为单比特。
NTSTATUS
AvdtpSetAacConfiguration(_In_ PBTH_L2CAP_CHAN Chan, _In_ UCHAR AcpSeid, _In_ UCHAR IntSeid,
                         _In_ UCHAR ObjType, _In_ UCHAR SfLow, _In_ UCHAR SfHigh,
                         _In_ UCHAR ChMode, _In_ BOOLEAN Vbr, _In_ ULONG BitRate)
{
    AVDTP_REPLY r;
    UCHAR       p[16];
    ULONG       o = 0;

    p[o++] = (UCHAR)(AcpSeid << 2);
    p[o++] = (UCHAR)((IntSeid & 0x3F) << 2);

    p[o++] = AVDTP_CAT_MEDIA_TRANSPORT; p[o++] = 0;

    p[o++] = AVDTP_CAT_MEDIA_CODEC;     p[o++] = 8;      // AAC 的 LOSC 固定 8
    p[o++] = 0x00;                                       // Media Type: audio
    p[o++] = 0x02;                                       // Codec Type: AAC
    p[o++] = ObjType;                                    // MPEG-2/4 LC
    p[o++] = SfLow;                                      // 8k..44.1k 选一
    p[o++] = (UCHAR)((SfHigh & 0xF0) | (ChMode & 0x0C)); // 48k..96k | 声道
    p[o++] = (UCHAR)((Vbr ? 0x80 : 0x00) |
                     ((BitRate >> 16) & 0x7F));
    p[o++] = (UCHAR)((BitRate >> 8) & 0xFF);
    p[o++] = (UCHAR)(BitRate & 0xFF);

    if (g_LogFn) {
        g_LogFn("SET_CONFIGURATION(AAC) acp=%u int=%u obj=0x%02X sf=%02X/%02X ch=0x%02X vbr=%u br=%u",
                AcpSeid, IntSeid, ObjType, SfLow, SfHigh, ChMode,
                (ULONG)Vbr, BitRate);
    }

    return AvdtpXact(Chan, SigId(AVDTP_MSG_SET_CONFIGURATION), p, (USHORT)o, &r);
}

// ------------------------------------------------------------------ OPEN ---
NTSTATUS
AvdtpOpen(_In_ PBTH_L2CAP_CHAN Chan, _In_ UCHAR Seid)
{
    AVDTP_REPLY r;
    UCHAR       p[1];

    p[0] = (UCHAR)(Seid << 2);
    return AvdtpXact(Chan, SigId(AVDTP_MSG_OPEN), p, 1, &r);
}

// ----------------------------------------------------------------- START ---
NTSTATUS
AvdtpStart(_In_ PBTH_L2CAP_CHAN Chan, _In_ UCHAR Seid)
{
    AVDTP_REPLY r;
    UCHAR       p[1];

    p[0] = (UCHAR)(Seid << 2);
    return AvdtpXact(Chan, SigId(AVDTP_MSG_START), p, 1, &r);
}

// ===========================================================================
//  媒体传输：RTP 头 + 编码帧
// ===========================================================================
static VOID
PutBe16(_Out_writes_(2) UCHAR* p, _In_ USHORT v)
{
    p[0] = (UCHAR)(v >> 8);
    p[1] = (UCHAR)(v & 0xFF);
}

static VOID
PutBe32(_Out_writes_(4) UCHAR* p, _In_ ULONG v)
{
    p[0] = (UCHAR)(v >> 24);
    p[1] = (UCHAR)(v >> 16);
    p[2] = (UCHAR)(v >> 8);
    p[3] = (UCHAR)(v);
}

VOID
AvdtpMediaReset(_Out_ PAVDTP_MEDIA_STATE St, _In_ ULONG Ssrc)
{
    St->Seq           = 0;
    St->Timestamp     = 0;
    St->Ssrc          = Ssrc;
    St->PayloadType   = AVDTP_RTP_PT_LDAC;
    //  新流的第一包必须带 marker：耳机把「M=1 且序列号不连续」当成新的
    //  talk spurt 起点。漏置的话部分 Sink 会把第一帧当不完整帧丢掉。
    St->MarkerPending = TRUE;
}

VOID
AvdtpMediaBeginTalkSpurt(_Inout_ PAVDTP_MEDIA_STATE St)
{
    St->MarkerPending = TRUE;
}

ULONG
AvdtpMediaBuildPacket(_Inout_ PAVDTP_MEDIA_STATE St,
                      _In_reads_(PayloadLen) const UCHAR* Payload,
                      _In_ ULONG PayloadLen,
                      _In_ ULONG SamplesInPayload,
                      _Out_writes_(OutCap) UCHAR* Out,
                      _In_ ULONG OutCap)
{
    ULONG need;

    if (St == NULL || Out == NULL || Payload == NULL || PayloadLen == 0) {
        return 0;
    }

    need = AVDTP_RTP_HDR_LEN + PayloadLen;
    if (OutCap < need) {
        return 0;
    }

    Out[0] = 0x80;                          // V=2, P=0, X=0, CC=0
    Out[1] = (UCHAR)((St->PayloadType & 0x7F) |
                     (St->MarkerPending ? 0x80 : 0x00));
    PutBe16(&Out[2], St->Seq);
    PutBe32(&Out[4], St->Timestamp);
    PutBe32(&Out[8], St->Ssrc);

    RtlCopyMemory(Out + AVDTP_RTP_HDR_LEN, Payload, PayloadLen);

    //  只在成功时推进状态。容量不足/参数非法时提前返回，序列号不会凭空跳一格
    //  ——RTP 序列号空洞会让对端认为是丢包并触发重传或抖动缓冲重置。
    St->Seq++;
    St->Timestamp    += SamplesInPayload;
    St->MarkerPending = FALSE;

    return need;
}
