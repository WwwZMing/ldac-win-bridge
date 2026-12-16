// ============================================================================
//  Driver.cpp — LdacA2dp 驱动入口、控制设备（\\.\LdacCtl）与 L2CAP/AVDTP 编排
// ============================================================================
//  职责：作为 BTHENUM A2DP FDO 承载 PortCls 渲染端点与控制设备 IOCTL；
//  编码、封帧、时钟与重连策略均位于用户态。
//  控制设备与 PortCls 音频设备共用驱动 IRP 派发表，须按目标 DeviceObject 分流。
// ============================================================================

#include <ntddk.h>
#include <initguid.h>
#include <portcls.h>
#include <wdmsec.h>      // IoCreateDeviceSecure：控制设备的 DACL 由我们自己定

#include "Log.h"
#include "BthL2cap.h"
#include "Avdtp.h"
#include "ldac_io.h"
#include "LdacBridge.h"
#include "Raii.h"

// PortCls 动态端点在位通知（实现于 KsAdapter.cpp）
extern "C" VOID LdacKsSetLinkPresent(_In_ BOOLEAN Present);

#define DEFAULT_BD_ADDR_STR "33:DB:8A:C7:E6:7A"
#define INT_SEID            1          // 本机源端点 SEID（惯例值）
#define OPEN_TIMEOUT_MS     15000

// 驱动构建时间戳标记，加载时写入日志以便核对运行版本
#if defined(__DATE__) && defined(__TIME__)
#define LDAC_BUILD_TAG      __DATE__ " " __TIME__
#else
#define LDAC_BUILD_TAG      "Release-repro"
#endif

// ------------------------------------------------------------- 全局状态 ---
static PDEVICE_OBJECT g_CtlDevice = NULL;   // 控制设备（IOCTL 入口）
static BOOLEAN        g_CtlSymLink = FALSE; // \DosDevices\LdacCtl 是否已建（卸载时要删）
//  0 = LDAC，1 = SBC，2 = AAC。运行时由 IOCTL_LDAC_SET_CODEC 改，
//  注册表 Parameters\Codec（DWORD）作为开机默认。只影响下一次会话建立。
static ULONG          g_Codec = LDAC_CODEC_LDAC;
// 跨模块共享的会话通道与状态（BthL2cap.cpp 以 extern "C" 引用）
extern "C" {
BTH_L2CAP_CHAN g_SigChan;                   // AVDTP 信令通道（BthL2cap 断开时要清）
BTH_L2CAP_CHAN g_MediaChan;                 // AVDTP 媒体通道（同上）
LONG                  g_State = LDAC_STATE_IDLE;   // BthL2cap 断开时要复位
}
static LONG           g_LastErr = 0;
static ULONG          g_SigMtu = 0;
static ULONG          g_MediaMtu = 0;
static ULONG          g_RateBit = 0;
static ULONG          g_ModeBit = 0;
static ULONG          g_SinkSeid = 0;

//  累计发出的包数/字节数（v2 STATUS 字段）。两条发送路径共用：
//   - IOCTL_LDAC_SEND      （内核自己的 g_MediaChan）
//   - IOCTL_LDAC_L2CAP_SEND（用户态 AVDTP 的媒体槽位）
static volatile LONG  g_SentPackets = 0;
static volatile LONG  g_SentBytes = 0;

// 解析后的目标蓝牙地址，供 PSM 25 服务端重注册使用
static BTH_ADDR       g_TargetAddr = 0;

// 保存的 PortCls 原始派发函数（DriverEntry 中挂钩）
static PDRIVER_DISPATCH g_OrigCreate        = NULL;
static PDRIVER_DISPATCH g_OrigClose         = NULL;
static PDRIVER_DISPATCH g_OrigCleanup       = NULL;
static PDRIVER_DISPATCH g_OrigDeviceControl = NULL;

// ------------------------------------------------------- 控制设备自毁卸载 ---
// 控制设备持有驱动对象引用；通过 IOCTL_LDAC_UNLOAD 异步销毁控制设备后驱动映像方可卸载。
static VOID
LdacSelfDestructThread(_In_ PVOID Context);

// ------------------------------------------------------------ 小工具函数 ---
static UCHAR PickRate(_In_ UCHAR Rates, _In_ UCHAR Pref)
{
    if (Pref != 0 && (Rates & Pref)) return Pref;
    // 默认按 48k > 44.1k > 96k > 88.2k 选择
    if (Rates & LDAC_RATE_48000) return LDAC_RATE_48000;
    if (Rates & LDAC_RATE_44100) return LDAC_RATE_44100;
    if (Rates & LDAC_RATE_96000) return LDAC_RATE_96000;
    if (Rates & LDAC_RATE_88200) return LDAC_RATE_88200;
    return 0;
}

static UCHAR PickMode(_In_ UCHAR Modes)
{
    if (Modes & LDAC_CH_STEREO) return LDAC_CH_STEREO;
    if (Modes & LDAC_CH_DUAL)   return LDAC_CH_DUAL;
    if (Modes & LDAC_CH_MONO)   return LDAC_CH_MONO;
    return 0;
}

// 解析 AAC Media Codec 能力元素（8 字节）为独立字段
static BOOLEAN
ParseAacCaps(_In_ const PAVDTP_SEP Sep,
             _Out_ UCHAR* ObjType, _Out_ UCHAR* SfLow, _Out_ UCHAR* SfHigh,
             _Out_ UCHAR* ChMask, _Out_ BOOLEAN* Vbr, _Out_ ULONG* BitRate)
{
    ULONG i = 0;

    while (i + 1 < Sep->CapLen) {
        UCHAR        b0   = Sep->Caps[i];
        UCHAR        cat  = (UCHAR)(b0 & 0x3F);
        UCHAR        losc = (UCHAR)((b0 >> 6) & 0x03);
        ULONG        hdr  = (losc != 0) ? 1 : 2;
        ULONG        cln  = (losc != 0) ? losc : Sep->Caps[i + 1];
        const UCHAR* v;

        if (i + hdr + cln > Sep->CapLen) break;
        v = Sep->Caps + i + hdr;

        if (cat == AVDTP_CAT_MEDIA_CODEC && cln >= 8 && v[0] == 0x00 && v[1] == 0x02) {
            *ObjType = v[2];
            *SfLow   = v[3];
            *SfHigh  = v[4];
            *ChMask  = (UCHAR)(v[4] & 0x0C);
            *Vbr     = (BOOLEAN)((v[5] & 0x80) != 0);
            *BitRate = (((ULONG)(v[5] & 0x7F)) << 16) | ((ULONG)v[6] << 8) | v[7];
            return TRUE;
        }
        i += hdr + cln;
    }
    return FALSE;
}

static VOID SetState(_In_ LONG State, _In_ NTSTATUS Err)
{
    InterlockedExchange(&g_State, State);
    InterlockedExchange(&g_LastErr, (LONG)Err);

    // 不在此处切换端点在位状态；端点生命周期与链路在位分别由 PnP 和会话建立/失败控制
}

static VOID FillStatus(_Out_ PLDAC_STATUS S)
{
    RtlZeroMemory(S, sizeof(*S));
    S->Version   = LDAC_STATUS_VERSION;
    S->State     = g_State;
    S->LastError = g_LastErr;
    S->SigMtu    = g_SigMtu;
    S->MediaMtu  = g_MediaMtu;
    S->RateBit   = g_RateBit;
    S->ModeBit   = g_ModeBit;
    S->SinkSeid  = g_SinkSeid;
    S->Packets   = (ULONG)InterlockedCompareExchange(&g_SentPackets, 0, 0);
    S->Codec     = g_Codec;
    S->Bytes     = (ULONG)InterlockedCompareExchange(&g_SentBytes, 0, 0);
}

// 读取注册表 Parameters\TargetBdAddr（REG_SZ）
static BOOLEAN
ReadTargetAddrFromRegistry(_Out_ CHAR Narrow[18])
{
    UNICODE_STRING  keyName, valName;
    OBJECT_ATTRIBUTES oa;
    HANDLE          hKey = NULL;
    NTSTATUS        st;
    UCHAR           buf[128];
    PKEY_VALUE_PARTIAL_INFORMATION pv = (PKEY_VALUE_PARTIAL_INFORMATION)buf;
    ULONG           len = 0, i, chars;
    BOOLEAN         ok = FALSE;

    Narrow[0] = '\0';

    RtlInitUnicodeString(&keyName,
        L"\\Registry\\Machine\\System\\CurrentControlSet\\Services\\LdacA2dp\\Parameters");
    InitializeObjectAttributes(&oa, &keyName,
                               OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

    st = ZwOpenKey(&hKey, KEY_READ, &oa);
    if (!NT_SUCCESS(st)) {
        return FALSE;
    }

    RtlInitUnicodeString(&valName, L"TargetBdAddr");
    st = ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation,
                         pv, sizeof(buf), &len);
    if (NT_SUCCESS(st) && pv->Type == REG_SZ && pv->DataLength >= 17 * sizeof(WCHAR)) {
        PWCHAR w = (PWCHAR)pv->Data;
        chars = pv->DataLength / sizeof(WCHAR);
        if (chars > 17) chars = 17;
        for (i = 0; i < chars; i++) {
            Narrow[i] = (CHAR)w[i];
        }
        Narrow[chars] = '\0';
        ok = TRUE;
    }
    ZwClose(hKey);
    return ok;
}

// 读取 HKLM\SOFTWARE\LdacPanel 下的全局 DWORD 配置
static BOOLEAN
ReadDwordFromSoftwareKey(_In_ PCWSTR ValueName, _Out_ PULONG Out)
{
    UNICODE_STRING  keyName, valName;
    OBJECT_ATTRIBUTES oa;
    HANDLE          hKey = NULL;
    UCHAR           buf[128];
    PKEY_VALUE_PARTIAL_INFORMATION pv = (PKEY_VALUE_PARTIAL_INFORMATION)buf;
    ULONG           len = 0;
    NTSTATUS        st;

    *Out = 0;
    RtlInitUnicodeString(&keyName, L"\\Registry\\Machine\\SOFTWARE\\LdacPanel");
    InitializeObjectAttributes(&oa, &keyName,
                               OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwOpenKey(&hKey, KEY_READ, &oa))) return FALSE;

    RtlInitUnicodeString(&valName, ValueName);
    st = ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, pv, sizeof(buf), &len);
    ZwClose(hKey);
    if (!NT_SUCCESS(st) || pv->Type != REG_DWORD || pv->DataLength < sizeof(ULONG)) return FALSE;

    *Out = *(PULONG)pv->Data;
    return TRUE;
}

// ------------------------------------------------------------- 建流流程 ---
// 读取驱动 Parameters 键下的 DWORD 参数
static BOOLEAN
ReadDwordFromRegistry(_In_ PCWSTR ValueName, _Out_ PULONG Out)
{
    UNICODE_STRING  keyName, valName;
    OBJECT_ATTRIBUTES oa;
    HANDLE          hKey = NULL;
    UCHAR           buf[128];
    PKEY_VALUE_PARTIAL_INFORMATION pv = (PKEY_VALUE_PARTIAL_INFORMATION)buf;
    ULONG           len = 0;
    NTSTATUS        st;

    *Out = 0;
    RtlInitUnicodeString(&keyName,
        L"\\Registry\\Machine\\System\\CurrentControlSet\\Services\\LdacA2dp\\Parameters");
    InitializeObjectAttributes(&oa, &keyName,
                               OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwOpenKey(&hKey, KEY_READ, &oa))) return FALSE;

    RtlInitUnicodeString(&valName, ValueName);
    st = ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, pv, sizeof(buf), &len);
    ZwClose(hKey);
    if (!NT_SUCCESS(st) || pv->Type != REG_DWORD || pv->DataLength < sizeof(ULONG)) return FALSE;

    *Out = *(PULONG)pv->Data;
    return TRUE;
}

static NTSTATUS
LdacSetup(_In_ BTH_ADDR Addr, _In_ UCHAR PrefRate)
{
    AVDTP_SEP  seps[AVDTP_MAX_SEPS];
    PAVDTP_SEP ldac = NULL;
    ULONG      count = 0;
    ULONG      i;
    UCHAR      rate, mode;
    BTH_ADDR   local = 0;
    NTSTATUS   st;

    if (g_LdacBthPdo == NULL) {
        ProbeLog("setup: no BTHENUM PDO yet");
        st = STATUS_NO_SUCH_DEVICE;
        goto fail;      // 走 fail 复位状态，避免停留在 STARTING
    }

    // 不在 IOCTL 路径重新 Attach PDO（设备移除后指针可能悬空）；接口仅在 AddDevice 阶段建立
    if (!BthL2capIsAttached()) {
        ProbeLog("setup: BT interface not attached (device gone or still coming up)");
        st = STATUS_DEVICE_NOT_READY;
        goto fail;
    }

    // 会话建立前从注册表 Parameters 读取可覆盖参数
    {
        ULONG cf = 0;
        if (ReadDwordFromRegistry(L"ChannelFlags", &cf)) {
            g_L2capChannelFlags = cf;
            ProbeLog("setup: ChannelFlags <- registry 0x%X", cf);
        } else {
            ProbeLog("setup: ChannelFlags default 0x%X", g_L2capChannelFlags);
        }
        if (ReadDwordFromRegistry(L"RejectInbound", &cf)) {
            g_L2capRejectInbound = cf;
            ProbeLog("setup: RejectInbound <- registry %u", cf);
        }
        // 兼容旧开关：ForceSbc=1 等价于 Codec=1，Codec 优先
        if (ReadDwordFromRegistry(L"ForceSbc", &cf)) {
            g_Codec = (cf != 0) ? LDAC_CODEC_SBC : LDAC_CODEC_LDAC;
            ProbeLog("setup: ForceSbc <- registry %u (Codec=%u)", cf, g_Codec);
        }
        if (ReadDwordFromRegistry(L"Codec", &cf)) {
            g_Codec = (cf > LDAC_CODEC_AAC) ? LDAC_CODEC_LDAC : cf;
            ProbeLog("setup: Codec <- registry %u", g_Codec);
        }
        // 逐包日志默认关闭，可通过 Parameters\VerboseLog=1 开启
        {
            ULONG vlog = 0;
            if (ReadDwordFromRegistry(L"VerboseLog", &vlog)) {
                g_VerboseLog = (vlog != 0);
            }
            ProbeLog("setup: VerboseLog %s", g_VerboseLog ? "ON" : "off");
        }
    }

    // 自检：验证 BRB 提交路径
    st = BthL2capGetLocalAddress(&local);
    if (NT_SUCCESS(st) && local != 0) {
        ProbeLog("self-test OK, local bd addr = 0x%X%08X",
                 (ULONG)(local >> 32), (ULONG)(local & 0xFFFFFFFF));
    } else {
        ProbeLog("self-test FAILED (st=0x%08X)", st);
    }

    // 关闭上次会话残留的信令通道，避免同 PSM 冲突
    if (g_SigChan.Open) {
        BthL2capClose(&g_SigChan);
        ProbeLog("setup: closed kept signaling channel");
    }
    RtlZeroMemory(&g_SigChan, sizeof(g_SigChan));
    // 获取信令通道（优先复用入站通道，否则主动拨出）
    st = BthL2capAcquireSignaling(Addr, &g_SigChan);
    if (!NT_SUCCESS(st)) {
        ProbeLog("setup: acquire signaling failed 0x%08X", st);
        goto fail;
    }
    g_SigMtu = g_SigChan.Mtu;
    ProbeLog("setup: signaling up, handle=0x%X mtu=%u inbound=%u",
             (ULONG)(ULONG_PTR)g_SigChan.Handle, g_SigChan.Mtu,
             (ULONG)BthL2capIsInbound(g_SigChan.Handle));

    // 对端拨入通道时先串行执行 ACP 应答，不在同一通道上并发收发命令
    if (BthL2capIsInbound(g_SigChan.Handle)) {
        AVDTP_ACP_RESULT res;

        ProbeLog("setup: inbound channel -> ACP mode (peer is INT)");
        st = AvdtpServeAcp(&g_SigChan, &res);
        if (res.Started) {
            ProbeLog("setup: ===== ACP NEGOTIATED ldac=%u rate=0x%02X mode=0x%02X seid=%u =====",
                     (ULONG)res.IsLdac, (ULONG)res.RateBit, (ULONG)res.ModeBit,
                     (ULONG)res.IntSeid);
            g_RateBit  = res.RateBit;
            g_ModeBit  = res.ModeBit;
            g_SinkSeid = res.IntSeid ? res.IntSeid : 1;
            g_MediaMtu = 0;
            SetState(LDAC_STATE_STREAMING, STATUS_SUCCESS);
            return STATUS_SUCCESS;
        }
        // ACP 循环以超时收尾属正常；对端静默或完成 Discover 后，复用该通道由本机作为 INT 协商
        if (!res.Discovered) {
            ProbeLog("setup: ACP silent (st=0x%08X) -> Discover on inbound channel as INT", st);
            ProbeLog("setup: ACP mode ended st=0x%08X disc=%u cfg=%u open=%u start=%u",
                     st, res.Discovered, res.Configured, res.Opened, res.Started);
        } else {
            // 保留对端拨入的信令通道继续作为 INT 使用，以便对端在同一 ACL 上建立传输通道
            ProbeLog("setup: keeping sink-dialed channel as initiator (mtu=%u)", g_SigChan.Mtu);
        }
    }

    // 协商：Discover → GetCaps → 选择目标 codec SEP
    st = AvdtpDiscover(&g_SigChan, seps, AVDTP_MAX_SEPS, &count);
    if (!NT_SUCCESS(st)) {
        ProbeLog("setup: discover failed 0x%08X (drops=%d)", st, (LONG)g_L2capDrops);
        goto fail;
    }
    ProbeLog("setup: %u SEP(s), drops=%d", count, (LONG)g_L2capDrops);

    for (i = 0; i < count; i++) {
        st = AvdtpGetCapabilities(&g_SigChan, &seps[i]);
        if (!NT_SUCCESS(st)) {
            ProbeLog("setup: getcaps seid=%u failed 0x%08X", seps[i].Seid, st);
            continue;
        }
        //  把每个 SEP 的 codec 身份全打出来：一眼看出 sink 到底支持什么
        //  （SBC = media 0/codec 0；AAC = media 0/codec 2；LDAC = vendor 0x012D）。
        ProbeLog("setup: sep seid=%u media=%u codecType=%u vendor=0x%06X codecId=0x%04X hasCaps=%u",
                 (ULONG)seps[i].Seid, (ULONG)seps[i].MediaType, (ULONG)seps[i].CodecType,
                 seps[i].VendorId, (ULONG)seps[i].CodecId, (ULONG)seps[i].HasCodec);
        //  原始能力字节：写 SetConfiguration 时必须逐字节对齐（尤其 AAC 的 bitmask）。
        {
            ULONG c;
            CHAR  hex[80];
            ULONG n = 0, k;
            ULONG lim = seps[i].CapLen > 24 ? 24 : seps[i].CapLen;
            static const CHAR kHex[] = "0123456789ABCDEF";
            for (k = 0; k < lim && n + 3 < sizeof(hex); k++) {
                c = seps[i].Caps[k];
                hex[n++] = kHex[(c >> 4) & 0xF];
                hex[n++] = kHex[c & 0xF];
                hex[n++] = ' ';
            }
            hex[n] = 0;
            ProbeLog("setup:   caps(%u) %s", seps[i].CapLen, hex);
        }

        if (seps[i].HasCodec &&
            seps[i].VendorId == AVDTP_SONY_VENDOR_ID &&
            seps[i].CodecId == AVDTP_SONY_CODEC_LDAC &&
            ldac == NULL) {
            ldac = &seps[i];
        }
    }

    if (g_Codec == LDAC_CODEC_SBC) {
        // SBC 配置：48k / joint stereo / 16 blocks / 8 subbands / bitpool 2..38
        PAVDTP_SEP sbcSep = NULL;
        for (i = 0; i < count; i++) {
            if (seps[i].HasCodec && seps[i].MediaType == 0 &&
                seps[i].CodecType == 0 && seps[i].VendorId == 0) {
                sbcSep = &seps[i];
                break;
            }
        }
        if (sbcSep == NULL) {
            ProbeLog("setup: no SBC SEP on this sink");
            st = STATUS_NOT_SUPPORTED;
            goto fail;
        }
        rate = LDAC_RATE_48000;          // 告诉用户态按 48k 编码
        mode = LDAC_CH_STEREO;
        ProbeLog("setup: SBC SEP seid=%u (force-sbc 对照实验)", sbcSep->Seid);
        st = AvdtpSetSbcConfiguration(&g_SigChan, sbcSep->Seid, INT_SEID,
                                      3 /*48k*/, 3 /*joint*/, 2, 38);
        if (!NT_SUCCESS(st)) {
            ProbeLog("setup: SET_CONFIGURATION(SBC) failed 0x%08X", st);
            goto fail;
        }
        ldac = sbcSep;                   // 后面的 Open/Start 复用这个 SEID
    } else if (g_Codec == LDAC_CODEC_AAC) {
        // AAC 配置：从能力位掩码中逐项选取单比特参数
        PAVDTP_SEP aacSep = NULL;
        UCHAR      objType = 0, sfLo = 0, sfHi = 0, chMask = 0;
        BOOLEAN    vbr = FALSE;
        ULONG      bitRate = 0;

        for (i = 0; i < count; i++) {
            if (seps[i].HasCodec && seps[i].MediaType == 0 &&
                seps[i].CodecType == 2 && seps[i].VendorId == 0) {
                aacSep = &seps[i];
                break;
            }
        }
        if (aacSep == NULL) {
            ProbeLog("setup: no AAC SEP on this sink");
            st = STATUS_NOT_SUPPORTED;
            goto fail;
        }
        if (!ParseAacCaps(aacSep, &objType, &sfLo, &sfHi, &chMask, &vbr, &bitRate)) {
            ProbeLog("setup: AAC caps unparsable (seid=%u)", aacSep->Seid);
            st = STATUS_NOT_SUPPORTED;
            goto fail;
        }
        ProbeLog("setup: AAC SEP seid=%u obj=0x%02X sf=%02X/%02X ch=0x%02X vbr=%u br=%u",
                 aacSep->Seid, objType, sfLo, sfHi, chMask, (ULONG)vbr, bitRate);

        // 优先匹配用户态混音采样率（PrefRate），否则 48k > 44.1k（发送端不做重采样）
        if (PrefRate == LDAC_RATE_44100 && (sfLo & 0x01)) {
            sfLo = 0x01; sfHi = 0x00; rate = LDAC_RATE_44100;
        } else if (PrefRate == LDAC_RATE_48000 && (sfHi & 0x80)) {
            sfLo = 0x00; sfHi = 0x80; rate = LDAC_RATE_48000;
        } else if (sfHi & 0x80) {             // 48000
            sfLo = 0x00; sfHi = 0x80;
            rate = LDAC_RATE_48000;
        } else if (sfLo & 0x01) {             // 44100
            sfLo = 0x01; sfHi = 0x00;
            rate = LDAC_RATE_44100;
        } else {
            ProbeLog("setup: AAC has neither 48k nor 44.1k (sf=%02X/%02X)", sfLo, sfHi);
            st = STATUS_NOT_SUPPORTED;
            goto fail;
        }

        if (chMask & 0x04) { mode = LDAC_CH_STEREO; chMask = 0x04; }
        else if (chMask & 0x08) { mode = LDAC_CH_MONO; chMask = 0x08; }
        else {
            ProbeLog("setup: AAC channel mask unusable (0x%02X)", chMask);
            st = STATUS_NOT_SUPPORTED;
            goto fail;
        }

        //  对象类型也只留一个比特：优先 MPEG-4 LC(0x40)，其次 MPEG-2 LC(0x80)。
        if (objType & 0x40)      objType = 0x40;
        else if (objType & 0x80) objType = 0x80;
        else {
            ProbeLog("setup: AAC object type unusable (0x%02X)", objType);
            st = STATUS_NOT_SUPPORTED;
            goto fail;
        }

        vbr = FALSE;                          // 发送端是 CBR
        if (bitRate == 0) bitRate = 0x020000; // 兜底 128 kbps

        st = AvdtpSetAacConfiguration(&g_SigChan, aacSep->Seid, INT_SEID,
                                      objType, sfLo, sfHi, chMask, vbr, bitRate);
        if (!NT_SUCCESS(st)) {
            ProbeLog("setup: SET_CONFIGURATION(AAC) failed 0x%08X", st);
            goto fail;
        }
        ldac = aacSep;
    } else {

    if (ldac == NULL) {
        ProbeLog("setup: no Sony LDAC SEP on this sink");
        st = STATUS_NOT_SUPPORTED;
        goto fail;
    }

    rate = PickRate(ldac->Rates, PrefRate);
    mode = PickMode(ldac->Modes);
    if (rate == 0 || mode == 0) {
        ProbeLog("setup: LDAC caps unparsable (rates=0x%02X modes=0x%02X)",
                 ldac->Rates, ldac->Modes);
        st = STATUS_NOT_SUPPORTED;
        goto fail;
    }

    ProbeLog("setup: LDAC SEP seid=%u rate=0x%02X mode=0x%02X codecId=0x%04X",
             ldac->Seid, rate, mode, ldac->CodecId);

    st = AvdtpSetConfiguration(&g_SigChan, ldac, INT_SEID, rate, mode);
    if (!NT_SUCCESS(st)) {
        ProbeLog("setup: SET_CONFIGURATION failed 0x%08X", st);
        goto fail;
    }
    }

    st = AvdtpOpen(&g_SigChan, ldac->Seid);
    if (!NT_SUCCESS(st)) {
        ProbeLog("setup: OPEN failed 0x%08X", st);
        goto fail;
    }

    // Open 完成后短暂等待再建立媒体传输通道（AVDTP_MEDIA_PSM）
    RtlZeroMemory(&g_MediaChan, sizeof(g_MediaChan));
    {
        LARGE_INTEGER settle;
        settle.QuadPart = -1000000LL;       // 100ms
        KeDelayExecutionThread(KernelMode, FALSE, &settle);
    }

    st = BthL2capAcquireMedia(Addr, &g_MediaChan);
    if (!NT_SUCCESS(st)) {
        ProbeLog("setup: media channel (PSM %u) failed 0x%08X", AVDTP_MEDIA_PSM, st);
        goto fail;
    }
    g_MediaMtu = g_MediaChan.Mtu;
    ProbeLog("setup: media up, handle=0x%X mtu=%u",
             (ULONG)(ULONG_PTR)g_MediaChan.Handle, g_MediaChan.Mtu);

    // 传输通道就绪后短暂等待再发 START
    {
        LARGE_INTEGER settle2;
        settle2.QuadPart = -1500000LL;      // 150ms
        KeDelayExecutionThread(KernelMode, FALSE, &settle2);
    }

    // 部分 sink 对重复 Start 回 Reject 或无应答；媒体通道已就绪时 START 未确认仍继续进入 STREAMING
    st = AvdtpStart(&g_SigChan, ldac->Seid);
    if (!NT_SUCCESS(st)) {
        ProbeLog("setup: START not acked 0x%08X -> proceed to streaming anyway", st);
    } else {
        ProbeLog("setup: START acked");
    }

    g_RateBit  = rate;
    g_ModeBit  = mode;
    g_SinkSeid = ldac->Seid;
    SetState(LDAC_STATE_STREAMING, STATUS_SUCCESS);
    //  会话真的建立了 => 链路在位（jack 报"已插入"）。
    LdacKsSetLinkPresent(TRUE);
    ProbeLog("setup: ===== STREAMING (rate=0x%02X mode=0x%02X seid=%u mediaMtu=%u) =====",
             rate, mode, ldac->Seid, g_MediaMtu);
    return STATUS_SUCCESS;

fail:
    //  这里可能从很前面的位置跳进来（连通道都没建），所以先看句柄再关。
    if (g_MediaChan.Handle != NULL) BthL2capClose(&g_MediaChan);
    if (g_SigChan.Handle   != NULL) BthL2capClose(&g_SigChan);
    g_SigMtu = 0;
    g_MediaMtu = 0;
    SetState(LDAC_STATE_ERROR, st);
    //  连不上链路（典型是 sink 关机：open 直接 page timeout 0x04）=> jack 报未连接。
    //  端点本身不拆：PnP 节点还在，拆了设备会在系统里闪一下。
    LdacKsSetLinkPresent(FALSE);
    return st;
}

// ------------------------------------------------------- BT 侧早期初始化 ---
extern "C" VOID
LdacBthBoot(_In_ PDEVICE_OBJECT Pdo)
{
    BTH_ADDR addr = 0;
    CHAR     s[18];
    NTSTATUS st;

    ProbeMark("bt-01-boot");

    // 幂等附加 BRB 接口；非蓝牙 PDO（如 root 枚举）失败不影响音频端点运行
    st = BthL2capAttach(Pdo);
    if (!NT_SUCCESS(st)) {
        ProbeLog("BthBoot: BthL2capAttach failed 0x%08X (PDO is not a BT node)", st);
        return;
    }

    if (!ReadTargetAddrFromRegistry(s)) {
        RtlCopyMemory(s, DEFAULT_BD_ADDR_STR, sizeof(DEFAULT_BD_ADDR_STR));
    }
    if (NT_SUCCESS(BthParseAddress(s, &addr))) {
        g_TargetAddr = addr;
        // 优先用控制设备作为 ReferenceObject（与驱动同生命周期，不随重枚举销毁）
        BthL2capRegisterServer(g_CtlDevice ? g_CtlDevice : Pdo, addr);
        ProbeLog("BthBoot: L2CAP server registered for %s", s);
        ProbeMark("bt-02-server");
        // 端点在位状态在会话真正建立时由 LdacKsSetLinkPresent 置位
    } else {
        ProbeLog("BthBoot: bad target addr '%s', server not registered", s);
    }
}

// --------------------------------------------------------- 控制设备自毁 ---
static VOID
LdacSelfDestructThread(_In_ PVOID Context)
{
    PDEVICE_OBJECT ctl;
    LARGE_INTEGER  delay;
    UNICODE_STRING sym;

    UNREFERENCED_PARAMETER(Context);

    // 等待触发它的 IOCTL 完成且用户态关闭句柄
    delay.QuadPart = -2000000LL;                 // 相对 200ms
    KeDelayExecutionThread(KernelMode, FALSE, &delay);

    // 卸载顺序：拒绝新 BRB -> 等待在飞请求排空 -> 注销服务端并关闭通道 -> 删除控制设备
    BthL2capBeginShutdown();
    {
        // 留出退场窗口，等待并发调用方退出通道操作
        LARGE_INTEGER kw;
        kw.QuadPart = -3000000LL;                  // 3 秒退场窗口
        KeDelayExecutionThread(KernelMode, FALSE, &kw);
    }
    ProbeLog("unload: tearing down L2CAP state (build %s)", LDAC_BUILD_TAG);

    // 等待所有在飞 BRB 完成，避免 0xCE
    {
        NTSTATUS wi = BthL2capWaitIdle(10000);
        ProbeLog("unload: wait idle -> 0x%08X", wi);
    }

    // 1) 注销 L2CAP 服务端并关闭所有通道，释放 bthport 持有的回调与控制设备引用
    BthL2capUnregisterServer();
    // 单独关闭对端拨入通道（可能未被 g_SigChan 持有）
    BthL2capCloseInbound();
    if (g_SigChan.Open)   BthL2capClose(&g_SigChan);
    if (g_MediaChan.Open) BthL2capClose(&g_MediaChan);
    {
        LARGE_INTEGER settle;           // 等待 bthport 释放 ReferenceObject
        settle.QuadPart = -3000000LL;   // 300ms
        KeDelayExecutionThread(KernelMode, FALSE, &settle);
    }

    // 2) 删除符号链接与控制设备，使驱动对象引用归零以允许卸载
    if (g_CtlSymLink) {
        RtlInitUnicodeString(&sym, L"\\DosDevices\\LdacCtl");
        IoDeleteSymbolicLink(&sym);
        g_CtlSymLink = FALSE;
    }
    ctl = (PDEVICE_OBJECT)InterlockedExchangePointer((PVOID volatile*)&g_CtlDevice, NULL);
    if (ctl != NULL) {
        ProbeLog("unload: control device deleted -> image may now unload");
        IoDeleteDevice(ctl);
    } else if (g_LogFn) {
        ProbeLog("unload: no control device (already gone)");
    }

    PsTerminateSystemThread(STATUS_SUCCESS);
}

// 映像卸载回调：此时所有设备对象均已销毁，不可再访问 PDO 或提交 BRB
static VOID
LdacUnload(_In_ PDRIVER_OBJECT DriverObject)
{
    UNREFERENCED_PARAMETER(DriverObject);

    if (g_CtlSymLink) {
        UNICODE_STRING sym;
        RtlInitUnicodeString(&sym, L"\\DosDevices\\LdacCtl");
        IoDeleteSymbolicLink(&sym);
        g_CtlSymLink = FALSE;
    }
    DbgPrint("[ldac] image unloaded (build %s)\n", LDAC_BUILD_TAG);
}

// ----------------------------------------------------------- L2CAP 原语 ---
// 向用户态暴露原始 L2CAP 通道槽位（1..LDAC_L2CAP_MAX_SLOTS），供用户态实现 AVDTP。
typedef struct _LDAC_L2CAP_SLOT {
    BTH_L2CAP_CHAN Chan;
    BOOLEAN        Used;
    USHORT         Psm;      // 关的时候要知道是不是 AVDTP 通道
} LDAC_L2CAP_SLOT;

static LDAC_L2CAP_SLOT g_L2capSlots[LDAC_L2CAP_MAX_SLOTS];
static KSPIN_LOCK      g_SlotsLock;

//  安全读取槽位快照：拷出 BTH_L2CAP_CHAN 副本后再在 PASSIVE_LEVEL 发阻塞 BRB，
//  绝不持锁做 I/O，也避免与 CLOSE / PnP remove / DISPATCH 断链回调发生竞态。
static BOOLEAN
LdacCopySlotChan(_In_ ULONG Handle, _Out_ PBTH_L2CAP_CHAN OutChan)
{
    KIRQL   irql;
    BOOLEAN ok = FALSE;

    RtlZeroMemory(OutChan, sizeof(*OutChan));
    if (Handle == 0 || Handle > LDAC_L2CAP_MAX_SLOTS) return FALSE;

    KeAcquireSpinLock(&g_SlotsLock, &irql);
    if (g_L2capSlots[Handle - 1].Used && g_L2capSlots[Handle - 1].Chan.Open) {
        *OutChan = g_L2capSlots[Handle - 1].Chan;
        ok = TRUE;
    }
    KeReleaseSpinLock(&g_SlotsLock, irql);
    return ok;
}

static ULONG
LdacAllocSlot(VOID)
{
    KIRQL irql;
    ULONG i, idx = 0;

    KeAcquireSpinLock(&g_SlotsLock, &irql);
    for (i = 0; i < LDAC_L2CAP_MAX_SLOTS; i++) {
        if (!g_L2capSlots[i].Used) {
            RtlZeroMemory(&g_L2capSlots[i], sizeof(g_L2capSlots[i]));
            g_L2capSlots[i].Used = TRUE;
            idx = i + 1;
            break;
        }
    }
    KeReleaseSpinLock(&g_SlotsLock, irql);
    return idx;
}

static VOID
LdacCloseAllSlots(VOID)
{
    BTH_L2CAP_CHAN toClose[LDAC_L2CAP_MAX_SLOTS];
    ULONG          count = 0, i;
    KIRQL          irql;

    KeAcquireSpinLock(&g_SlotsLock, &irql);
    for (i = 0; i < LDAC_L2CAP_MAX_SLOTS; i++) {
        if (g_L2capSlots[i].Used) {
            if (g_L2capSlots[i].Chan.Open) {
                toClose[count++] = g_L2capSlots[i].Chan;
            }
            RtlZeroMemory(&g_L2capSlots[i], sizeof(g_L2capSlots[i]));
        }
    }
    KeReleaseSpinLock(&g_SlotsLock, irql);

    for (i = 0; i < count; i++) {
        BthL2capClose(&toClose[i]);
    }
}

//  L2CAP 断开指示（DISPATCH_LEVEL 可调用）：同步清空匹配句柄的用户态槽位状态。
extern "C" VOID
LdacOnL2capDisconnect(_In_ L2CAP_CHANNEL_HANDLE Handle)
{
    KIRQL irql;
    ULONG i;

    if (Handle == NULL) return;
    KeAcquireSpinLock(&g_SlotsLock, &irql);
    for (i = 0; i < LDAC_L2CAP_MAX_SLOTS; i++) {
        if (g_L2capSlots[i].Used &&
            g_L2capSlots[i].Chan.Open &&
            g_L2capSlots[i].Chan.Handle == Handle) {
            g_L2capSlots[i].Chan.Open   = FALSE;
            g_L2capSlots[i].Chan.Handle = NULL;
        }
    }
    KeReleaseSpinLock(&g_SlotsLock, irql);
}

//  目标地址：请求里带了就用请求的；全零则回落到注册表/内置默认。
static NTSTATUS
LdacResolveTarget(_In_opt_ const UCHAR Addr[6], _Out_ PBTH_ADDR Out)
{
    CHAR s[18];

    *Out = 0;
    if (Addr != NULL) {
        static const UCHAR zero[6] = { 0 };
        if (RtlCompareMemory(Addr, zero, 6) != 6) {
            *Out = ((BTH_ADDR)Addr[0] << 40) | ((BTH_ADDR)Addr[1] << 32) |
                   ((BTH_ADDR)Addr[2] << 24) | ((BTH_ADDR)Addr[3] << 16) |
                   ((BTH_ADDR)Addr[4] << 8)  |  (BTH_ADDR)Addr[5];
            return STATUS_SUCCESS;
        }
    }
    if (!ReadTargetAddrFromRegistry(s)) {
        RtlCopyMemory(s, DEFAULT_BD_ADDR_STR, sizeof(DEFAULT_BD_ADDR_STR));
    }
    return BthParseAddress(s, Out);
}
// ------------------------------------------------------------ IOCTL 派发 ---
static NTSTATUS
LdacHandleIoctl(_In_ PIRP Irp)
{
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(Irp);
    PVOID   buf    = Irp->AssociatedIrp.SystemBuffer;
    ULONG   inLen  = sp->Parameters.DeviceIoControl.InputBufferLength;
    ULONG   outLen = sp->Parameters.DeviceIoControl.OutputBufferLength;
    ULONG   code   = sp->Parameters.DeviceIoControl.IoControlCode;
    NTSTATUS st    = STATUS_SUCCESS;

    Irp->IoStatus.Information = 0;

    switch (code) {

    case IOCTL_LDAC_START:
    {
        BTH_ADDR addr = 0;
        CHAR     addrStr[18];
        UCHAR    prefRate = 0;

        // 用户态已接管 AVDTP（UserModeAvdtp=1）时拒绝内核 START，避免双会话冲突
        {
            ULONG um = 0;
            if (ReadDwordFromSoftwareKey(L"UserModeAvdtp", &um) && um != 0) {
                ProbeLog("ioctl START: refused -- user-mode AVDTP owns the session "
                         "(HKLM\\SOFTWARE\\LdacPanel\\UserModeAvdtp=1)");
                st = STATUS_NOT_SUPPORTED;
                break;
            }
        }

        //  原子抢占 STARTING 状态，避免两个并发 START IOCTL 同时进入 LdacSetup 踩坏通道句柄
        {
            LONG cur = InterlockedCompareExchange(&g_State, LDAC_STATE_STARTING, LDAC_STATE_IDLE);
            if (cur == LDAC_STATE_ERROR) {
                cur = InterlockedCompareExchange(&g_State, LDAC_STATE_STARTING, LDAC_STATE_ERROR);
            }
            if (cur == LDAC_STATE_STREAMING) {
                ProbeLog("ioctl START: already streaming");
                break;
            }
            if (cur == LDAC_STATE_STARTING || (cur != LDAC_STATE_IDLE && cur != LDAC_STATE_ERROR)) {
                st = STATUS_DEVICE_BUSY;
                break;
            }
            InterlockedExchange(&g_LastErr, (LONG)STATUS_SUCCESS);
        }

        // 输入优先级：LDAC_START_REQ（7B，Addr 全零走注册表/默认）> 6B 裸地址
        if (buf != NULL && inLen >= sizeof(LDAC_START_REQ)) {
            const LDAC_START_REQ* r = (const LDAC_START_REQ*)buf;
            static const UCHAR zero[6] = { 0 };
            prefRate = r->RateBit;
            if (RtlCompareMemory(r->Addr, zero, 6) != 6) {
                addr = ((BTH_ADDR)r->Addr[0] << 40) | ((BTH_ADDR)r->Addr[1] << 32) |
                       ((BTH_ADDR)r->Addr[2] << 24) | ((BTH_ADDR)r->Addr[3] << 16) |
                       ((BTH_ADDR)r->Addr[4] << 8) | (BTH_ADDR)r->Addr[5];
                ProbeLog("ioctl START: target from caller = 0x%X%08X",
                         (ULONG)(addr >> 32), (ULONG)(addr & 0xFFFFFFFF));
            }
        } else if (buf != NULL && inLen >= 6) {
            const UCHAR* p = (const UCHAR*)buf;
            addr = ((BTH_ADDR)p[0] << 40) | ((BTH_ADDR)p[1] << 32) |
                   ((BTH_ADDR)p[2] << 24) | ((BTH_ADDR)p[3] << 16) |
                   ((BTH_ADDR)p[4] << 8) | (BTH_ADDR)p[5];
            ProbeLog("ioctl START: target from caller = 0x%X%08X",
                     (ULONG)(addr >> 32), (ULONG)(addr & 0xFFFFFFFF));
        }

        if (addr == 0) {
            if (!ReadTargetAddrFromRegistry(addrStr)) {
                RtlCopyMemory(addrStr, DEFAULT_BD_ADDR_STR, sizeof(DEFAULT_BD_ADDR_STR));
            }
            st = BthParseAddress(addrStr, &addr);
            if (!NT_SUCCESS(st)) {
                ProbeLog("ioctl START: bad target addr '%s'", addrStr);
                SetState(LDAC_STATE_ERROR, st);
                break;
            }
            ProbeLog("ioctl START: target %s", addrStr);
        }
        if (prefRate) {
            ProbeLog("ioctl START: preferred rate bit 0x%02X", prefRate);
        }

        st = LdacSetup(addr, prefRate);
        if (!NT_SUCCESS(st)) {
            st = g_State == LDAC_STATE_ERROR ? st : STATUS_UNSUCCESSFUL;
        }
        break;
    }

    case IOCTL_LDAC_STOP:
        ProbeLog("ioctl STOP");
        // 彻底回到 IDLE：关闭媒体通道、信令通道及全部用户态 L2CAP 槽位
        BthL2capClose(&g_MediaChan);
        BthL2capClose(&g_SigChan);
        LdacCloseAllSlots();

        g_SigMtu = 0;
        g_MediaMtu = 0;
        SetState(LDAC_STATE_IDLE, STATUS_SUCCESS);
        // 停止播放保留端点在位状态
        break;

    case IOCTL_LDAC_SET_CODEC:
        // 运行时切换编解码器（0=LDAC, 1=SBC, 2=AAC），下次建链生效
        if (buf == NULL || inLen < sizeof(ULONG)) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        {
            ULONG v = *(PULONG)buf;
            g_Codec = (v > LDAC_CODEC_AAC) ? LDAC_CODEC_LDAC : v;
        }
        ProbeLog("ioctl SET_CODEC: %s", g_Codec == LDAC_CODEC_SBC ? "SBC" :
                                        g_Codec == LDAC_CODEC_AAC ? "AAC" : "LDAC");
        break;

    case IOCTL_LDAC_STATUS:
        if (buf == NULL || outLen < sizeof(LDAC_STATUS)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        FillStatus((PLDAC_STATUS)buf);
        Irp->IoStatus.Information = sizeof(LDAC_STATUS);
        break;

    case IOCTL_LDAC_SEND:
    {
        ULONG len;

        if (g_State != LDAC_STATE_STREAMING) {
            st = STATUS_INVALID_DEVICE_STATE;
            break;
        }
        if (buf == NULL || inLen < LDAC_SEND_MIN) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        len = inLen;
        if (len > g_MediaMtu) {
            ProbeLog("ioctl SEND: %u > media MTU %u", len, g_MediaMtu);
            st = STATUS_INVALID_BUFFER_SIZE;
            break;
        }
        // 内核不做任何解释：用户态封好的 RTP+LDAC 原样转发
        st = BthL2capSend(&g_MediaChan, (const UCHAR*)buf, len);
        {
            static volatile LONG s_IoctlSendFail = 0;
            if (!NT_SUCCESS(st)) {
                LONG n = InterlockedIncrement(&s_IoctlSendFail);
                if (n == 1 || (n & 63) == 0) {
                    ProbeLog("ioctl SEND: transfer failed (#%ld) 0x%08X (len=%u)", n, st, len);
                }
            } else {
                InterlockedExchange(&s_IoctlSendFail, 0);
                InterlockedIncrement(&g_SentPackets);
                InterlockedExchangeAdd(&g_SentBytes, (LONG)len);
            }
        }
        break;
    }

    case IOCTL_LDAC_L2CAP_OPEN:
    {
        PLDAC_L2CAP_OPEN_REQ  req;
        PLDAC_L2CAP_OPEN_RSP  rsp;
        BTH_ADDR              addr = 0;
        ULONG                 idx;
        USHORT                psm;
        NTSTATUS              ost;
        BTH_L2CAP_CHAN        chan;
        KIRQL                 irql;

        if (buf == NULL || inLen < sizeof(LDAC_L2CAP_OPEN_REQ) ||
            outLen < sizeof(LDAC_L2CAP_OPEN_RSP)) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        req = (PLDAC_L2CAP_OPEN_REQ)buf;
        st = LdacResolveTarget(req->Addr, &addr);
        if (!NT_SUCCESS(st)) {
            ProbeLog("l2cap open: bad target 0x%08X", st);
            break;
        }
        // 先取出 PSM：METHOD_BUFFERED 复用同一缓冲，后续原地覆写响应
        psm = (USHORT)req->Psm;

        idx = LdacAllocSlot();
        if (idx == 0) { st = STATUS_INSUFFICIENT_RESOURCES; break; }

        RtlZeroMemory(&chan, sizeof(chan));
        // 主动拨出 PSM 25 前须先注销本地服务端，避免被 bthport 本地环回而不发空口请求
        {
            BOOLEAN hadServer = BthL2capIsServerRegistered();

            if (psm == AVDTP_SIGNAL_PSM && hadServer) {
                BthL2capUnregisterServer();
                if (g_LogFn) g_LogFn("l2cap open: server temporarily unregistered (psm 25)");
            }

            ost = BthL2capOpen(addr, psm, &chan);

            // 用户态接管 AVDTP 时不再挂回本地服务端，避免内核接住入站通道却无人读取导致死锁
            if (psm == AVDTP_SIGNAL_PSM && hadServer &&
                g_CtlDevice != NULL && g_TargetAddr != 0) {
                ULONG um = 0;
                BOOLEAN userMode = ReadDwordFromSoftwareKey(L"UserModeAvdtp", &um) && um != 0;
                if (userMode) {
                    if (g_LogFn) g_LogFn("l2cap open: server left unregistered (user-mode AVDTP owns the session)");
                } else {
                    BthL2capRegisterServer(g_CtlDevice, g_TargetAddr);
                    if (g_LogFn) g_LogFn("l2cap open: server re-registered after open -> 0x%08X", ost);
                }
            }
        }

        KeAcquireSpinLock(&g_SlotsLock, &irql);
        if (NT_SUCCESS(ost)) {
            g_L2capSlots[idx - 1].Chan = chan;
            g_L2capSlots[idx - 1].Psm  = psm;
            g_L2capSlots[idx - 1].Used = TRUE;
        } else {
            RtlZeroMemory(&g_L2capSlots[idx - 1], sizeof(g_L2capSlots[idx - 1]));
        }
        KeReleaseSpinLock(&g_SlotsLock, irql);

        // METHOD_BUFFERED 复用缓冲，原地写入响应
        rsp = (PLDAC_L2CAP_OPEN_RSP)buf;
        rsp->Handle = NT_SUCCESS(ost) ? idx : 0;
        rsp->Mtu    = NT_SUCCESS(ost) ? (ULONG)chan.Mtu : 0;
        rsp->Status = ost;
        Irp->IoStatus.Information = sizeof(LDAC_L2CAP_OPEN_RSP);
        ProbeLog("l2cap open: psm=%u handle=%lu mtu=%lu -> 0x%08X",
                 (ULONG)psm, rsp->Handle, rsp->Mtu, ost);
        if (!NT_SUCCESS(ost)) {
            st = ost;
        }
        break;
    }

    case IOCTL_LDAC_L2CAP_SEND:
    {
        PLDAC_L2CAP_IO_REQ r;
        BTH_L2CAP_CHAN     chan;
        ULONG              len;

        if (buf == NULL || inLen < sizeof(LDAC_L2CAP_IO_REQ)) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        r = (PLDAC_L2CAP_IO_REQ)buf;
        if (!LdacCopySlotChan(r->Handle, &chan)) { st = STATUS_INVALID_HANDLE; break; }
        len = r->Length;
        if (len == 0 || len > inLen - sizeof(LDAC_L2CAP_IO_REQ)) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        st = BthL2capSend(&chan, (PUCHAR)buf + sizeof(LDAC_L2CAP_IO_REQ), len);
        {
            static volatile LONG s_L2SendFail = 0;
            if (!NT_SUCCESS(st)) {
                LONG n = InterlockedIncrement(&s_L2SendFail);
                if (n == 1 || (n & 63) == 0) {
                    ProbeLog("l2cap send: handle=%lu len=%lu fail(#%ld) -> 0x%08X",
                             r->Handle, len, n, st);
                }
            } else {
                InterlockedExchange(&s_L2SendFail, 0);
                InterlockedIncrement(&g_SentPackets);
                InterlockedExchangeAdd(&g_SentBytes, (LONG)len);
            }
        }
        break;
    }

    case IOCTL_LDAC_L2CAP_RECV:
    {
        PLDAC_L2CAP_RECV_REQ r;
        BTH_L2CAP_CHAN       chan;
        ULONG                handle, waitMs, cap, got = 0;

        if (buf == NULL || inLen < sizeof(LDAC_L2CAP_RECV_REQ) || outLen == 0) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        r = (PLDAC_L2CAP_RECV_REQ)buf;
        if (!LdacCopySlotChan(r->Handle, &chan)) { st = STATUS_INVALID_HANDLE; break; }

        //  先把请求字段读出来：接收会把这块 buffer 整个覆写成载荷。
        handle = r->Handle;
        waitMs = r->TimeoutMs;
        cap    = (outLen < LDAC_L2CAP_RECV_MAX) ? outLen : LDAC_L2CAP_RECV_MAX;

        st = BthL2capRecv(&chan, (PUCHAR)buf, cap, waitMs, &got);
        if (NT_SUCCESS(st)) {
            Irp->IoStatus.Information = got;
        } else if (g_VerboseLog) {
            ProbeLog("l2cap recv: handle=%lu -> 0x%08X", handle, st);
        }
        break;
    }

    case IOCTL_LDAC_L2CAP_CLOSE:
    {
        PLDAC_L2CAP_HANDLE_REQ r;
        BTH_L2CAP_CHAN         chan;
        BOOLEAN                found = FALSE;
        ULONG                  handle;
        KIRQL                  irql;

        if (buf == NULL || inLen < sizeof(LDAC_L2CAP_HANDLE_REQ)) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        r = (PLDAC_L2CAP_HANDLE_REQ)buf;
        handle = r->Handle;
        RtlZeroMemory(&chan, sizeof(chan));

        if (handle >= 1 && handle <= LDAC_L2CAP_MAX_SLOTS) {
            KeAcquireSpinLock(&g_SlotsLock, &irql);
            if (g_L2capSlots[handle - 1].Used) {
                chan = g_L2capSlots[handle - 1].Chan;
                RtlZeroMemory(&g_L2capSlots[handle - 1], sizeof(g_L2capSlots[handle - 1]));
                found = TRUE;
            }
            KeReleaseSpinLock(&g_SlotsLock, irql);
        }
        if (!found) { st = STATUS_INVALID_HANDLE; break; }
        if (chan.Open) BthL2capClose(&chan);
        ProbeLog("l2cap close: handle=%lu", handle);
        break;
    }
    case IOCTL_LDAC_UNLOAD:
    {
        // 异步销毁控制设备以允许驱动卸载（不可在当前 IOCTL 派发中直接删设备）
        HANDLE th = NULL;
        st = PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL,
                                  LdacSelfDestructThread, NULL);
        if (NT_SUCCESS(st)) {
            ZwClose(th);
            ProbeLog("ioctl UNLOAD: self-destruct thread started");
        } else {
            ProbeLog("ioctl UNLOAD: PsCreateSystemThread failed 0x%08X", st);
        }
        break;
    }

    default:
        st = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    return st;
}

// ------------------------------------------------- 派发（控制设备 / PortCls 分流）---
#define LDAC_DONE(irp, status, info)                     \
    do {                                                 \
        (irp)->IoStatus.Status      = (status);          \
        (irp)->IoStatus.Information = (info);            \
        IoCompleteRequest((irp), IO_NO_INCREMENT);       \
    } while (0)

static NTSTATUS
LdacCtlCreate(_In_ PDEVICE_OBJECT DevObj, _In_ PIRP Irp)
{
    if (DevObj == g_CtlDevice) {
        LDAC_DONE(Irp, STATUS_SUCCESS, 0);
        return STATUS_SUCCESS;
    }
    if (g_OrigCreate) return g_OrigCreate(DevObj, Irp);
    LDAC_DONE(Irp, STATUS_INVALID_DEVICE_REQUEST, 0);
    return STATUS_INVALID_DEVICE_REQUEST;
}

static NTSTATUS
LdacCtlClose(_In_ PDEVICE_OBJECT DevObj, _In_ PIRP Irp)
{
    if (DevObj == g_CtlDevice) {
        LDAC_DONE(Irp, STATUS_SUCCESS, 0);
        return STATUS_SUCCESS;
    }
    if (g_OrigClose) return g_OrigClose(DevObj, Irp);
    LDAC_DONE(Irp, STATUS_INVALID_DEVICE_REQUEST, 0);
    return STATUS_INVALID_DEVICE_REQUEST;
}

static NTSTATUS
LdacCtlCleanup(_In_ PDEVICE_OBJECT DevObj, _In_ PIRP Irp)
{
    if (DevObj == g_CtlDevice) {
        LDAC_DONE(Irp, STATUS_SUCCESS, 0);
        return STATUS_SUCCESS;
    }
    if (g_OrigCleanup) return g_OrigCleanup(DevObj, Irp);
    LDAC_DONE(Irp, STATUS_SUCCESS, 0);
    return STATUS_SUCCESS;
}

static NTSTATUS
LdacCtlDeviceControl(_In_ PDEVICE_OBJECT DevObj, _In_ PIRP Irp)
{
    if (DevObj == g_CtlDevice) {
        NTSTATUS st = LdacHandleIoctl(Irp);
        LDAC_DONE(Irp, st, Irp->IoStatus.Information);
        return st;
    }
    //  不是我们的控制设备 -> 一定是 PortCls 的 KS 属性请求，原样转回去
    if (g_OrigDeviceControl) return g_OrigDeviceControl(DevObj, Irp);
    LDAC_DONE(Irp, STATUS_INVALID_DEVICE_REQUEST, 0);
    return STATUS_INVALID_DEVICE_REQUEST;
}

// -------------------------------------------------- PnP 钩子：设备移除 ---
// 在移除/意外拔出前先关闭通道、清理端点并作废 L2CAP 接口，再转发给 PortCls。
static PDRIVER_DISPATCH g_OrigPnp = NULL;

static NTSTATUS
LdacPnpDispatch(_In_ PDEVICE_OBJECT DevObj, _In_ PIRP Irp)
{
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(Irp);

    if (sp->MinorFunction == IRP_MN_REMOVE_DEVICE ||
        sp->MinorFunction == IRP_MN_SURPRISE_REMOVAL) {
        ProbeLog("pnp: %s -> detaching L2CAP interface",
                 sp->MinorFunction == IRP_MN_REMOVE_DEVICE ? "REMOVE_DEVICE" : "SURPRISE_REMOVAL");
        // 先关用户态槽位并清理端点，再作废接口（顺序不可颠倒）
        LdacCloseAllSlots();
        LdacKsOnDeviceRemove();
        BthL2capDetach();
    }

    if (g_OrigPnp != NULL) return g_OrigPnp(DevObj, Irp);
    Irp->IoStatus.Status = STATUS_INVALID_DEVICE_REQUEST;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return STATUS_INVALID_DEVICE_REQUEST;
}

// -------------------------------------------------------------- 驱动入口 ---
extern "C" NTSTATUS
DriverEntry(_In_ PDRIVER_OBJECT DriverObject, _In_ PUNICODE_STRING RegistryPath)
{
    NTSTATUS       st;
    UNICODE_STRING devName, symName;

    g_LogFn = ProbeLog;
    KeInitializeSpinLock(&g_SlotsLock);

    ProbeMark("de-01-entry");
    // 输出构建时间戳以便确认当前加载的驱动版本
    ProbeLog("===== LdacA2dp build [%s] =====", LDAC_BUILD_TAG);
    ProbeLog("===== DriverEntry: LdacA2dp (PortCls endpoint + AVDTP) =====");

    //  1) PortCls：装 PnP/电源派发，绑定我们的 AddDevice
    st = PcInitializeAdapterDriver(DriverObject, RegistryPath, LdacKsAddDevice);
    ProbeLog("PcInitializeAdapterDriver -> 0x%08X", st);

    //  包一层 PnP 派发：设备移除时先作废 L2CAP 接口（见 LdacPnpDispatch 注释）
    if (NT_SUCCESS(st)) {
        g_OrigPnp = (PDRIVER_DISPATCH)DriverObject->MajorFunction[IRP_MJ_PNP];
        DriverObject->MajorFunction[IRP_MJ_PNP] = LdacPnpDispatch;
        ProbeLog("pnp dispatch hooked (orig=%p)", g_OrigPnp);
    }
    if (!NT_SUCCESS(st)) {
        return st;
    }
    ProbeMark("de-02-portcls");

    //  2) 保存 PortCls 的派发，装我们自己的。表是按驱动的，
    //     所以处理器里必须按目标设备对象分流（见上面的 LdacCtl*）。
    g_OrigCreate        = DriverObject->MajorFunction[IRP_MJ_CREATE];
    g_OrigClose         = DriverObject->MajorFunction[IRP_MJ_CLOSE];
    g_OrigCleanup       = DriverObject->MajorFunction[IRP_MJ_CLEANUP];
    g_OrigDeviceControl = DriverObject->MajorFunction[IRP_MJ_DEVICE_CONTROL];

    DriverObject->MajorFunction[IRP_MJ_CREATE]         = LdacCtlCreate;
    DriverObject->MajorFunction[IRP_MJ_CLOSE]          = LdacCtlClose;
    DriverObject->MajorFunction[IRP_MJ_CLEANUP]        = LdacCtlCleanup;
    DriverObject->MajorFunction[IRP_MJ_DEVICE_CONTROL] = LdacCtlDeviceControl;

    // 3) 控制设备（\\.\LdacCtl）：显式配置 DACL（SYSTEM/BA 全权，Everyone 读写）
    RtlInitUnicodeString(&devName, L"\\Device\\LdacCtl");
    {
        UNICODE_STRING sddl;
        static const GUID devClass =
            { 0x8d1a9c42, 0x6e7b, 0x4e63, { 0x9a, 0x2f, 0x3c, 0x5d, 0x1b, 0x4e, 0x7f, 0x11 } };
        RtlInitUnicodeString(&sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)(A;;GRGW;;;WD)");
        st = IoCreateDeviceSecure(DriverObject, 0, &devName,
                                  FILE_DEVICE_UNKNOWN, FILE_DEVICE_SECURE_OPEN, FALSE,
                                  &sddl, &devClass, &g_CtlDevice);
    }
    if (!NT_SUCCESS(st)) {
        ProbeLog("IoCreateDevice(LdacCtl) failed 0x%08X", st);
        return st;
    }
    g_CtlDevice->Flags |= DO_BUFFERED_IO;
    g_CtlDevice->Flags &= ~DO_DEVICE_INITIALIZING;

    RtlInitUnicodeString(&symName, L"\\DosDevices\\LdacCtl");
    st = IoCreateSymbolicLink(&symName, &devName);
    if (!NT_SUCCESS(st)) {
        ProbeLog("IoCreateSymbolicLink failed 0x%08X", st);
    } else {
        g_CtlSymLink = TRUE;
    }

    // 注册卸载回调以清理符号链接
    DriverObject->DriverUnload = LdacUnload;

    ProbeMark("de-03-ctldevice-ready");
    ProbeLog("control device ready: \\\\.\\LdacCtl");
    return STATUS_SUCCESS;
}
