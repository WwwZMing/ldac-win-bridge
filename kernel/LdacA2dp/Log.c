// ============================================================================
//  Log.c - 内核日志（DbgPrint + 追加写入 C:\Users\Public\ldac-probe.log）
//  内置轻量格式化器（%s %c %p %d %u %x %X），避免内核依赖 UCRT 符号。
// ============================================================================
#include "Log.h"
#include <stdarg.h>

// 写入 Public 目录，便于非提权进程直接读取日志
#define LOG_PATH L"\\??\\C:\\Users\\Public\\ldac-probe.log"

static SIZE_T
KStrLen(_In_opt_ PCSTR s)
{
    SIZE_T n = 0;
    if (s == NULL) return 0;
    while (s[n]) n++;
    return n;
}

static VOID
KPutNum(_Inout_ PCHAR* p, _In_ PCHAR end, _In_ ULONG_PTR v, _In_ ULONG base,
        _In_ BOOLEAN upper, _In_ ULONG width, _In_ BOOLEAN zeroPad)
{
    CHAR  digits[32];
    ULONG n = 0;
    PCSTR alpha = upper ? "0123456789ABCDEF" : "0123456789abcdef";

    do {
        digits[n++] = alpha[v % base];
        v /= base;
    } while (v != 0 && n < sizeof(digits));

    while (zeroPad && width > n && *p < end) { *(*p)++ = '0'; width--; }
    while (n > 0 && *p < end) { *(*p)++ = digits[--n]; }
}

static VOID
KFormat(_Out_writes_(cap) PCHAR buf, _In_ SIZE_T cap, _In_ PCSTR fmt, _In_ va_list ap)
{
    PCHAR p   = buf;
    PCHAR end = buf + cap - 1;

    if (cap == 0) return;

    while (*fmt && p < end) {
        if (*fmt != '%') { *p++ = *fmt++; continue; }
        fmt++;

        BOOLEAN zeroPad = FALSE;
        BOOLEAN big64   = FALSE;
        ULONG   width   = 0;

        if (*fmt == '0') { zeroPad = TRUE; fmt++; }
        while (*fmt >= '0' && *fmt <= '9') { width = width * 10 + (ULONG)(*fmt - '0'); fmt++; }

        // 解析长度修饰符（x64 下 long/long long/size_t/指针按 64 位读取参数）
        for (;;) {
            if (*fmt == 'l') { big64 = TRUE; fmt++; if (*fmt == 'l') fmt++; }
            else if (*fmt == 'z' || *fmt == 'I' || *fmt == 'j' || *fmt == 't') { big64 = TRUE; fmt++; }
            else if (*fmt == 'h') { fmt++; }
            else break;
        }

        switch (*fmt) {
        case 's': {
            PCSTR s = va_arg(ap, PCSTR);
            if (s == NULL) s = "(null)";
            while (*s && p < end) *p++ = *s++;
            break;
        }
        case 'c':
            if (p < end) *p++ = (CHAR)va_arg(ap, int);
            break;
        case 'p': {
            // 按 16 位十六进制输出完整 64 位内核指针
            ULONG_PTR v = (ULONG_PTR)va_arg(ap, PVOID);
            KPutNum(&p, end, v, 16, TRUE, 16, TRUE);
            break;
        }
        case 'd': {
            LONGLONG v = big64 ? va_arg(ap, LONGLONG) : (LONGLONG)va_arg(ap, LONG);
            if (v < 0 && p < end) *p++ = '-';
            KPutNum(&p, end, (ULONG_PTR)(v < 0 ? -v : v), 10, FALSE, width, zeroPad);
            break;
        }
        case 'u': {
            ULONG_PTR v = big64 ? (ULONG_PTR)va_arg(ap, ULONGLONG) : (ULONG_PTR)va_arg(ap, ULONG);
            KPutNum(&p, end, v, 10, FALSE, width, zeroPad);
            break;
        }
        case 'x': {
            ULONG_PTR v = big64 ? (ULONG_PTR)va_arg(ap, ULONGLONG) : (ULONG_PTR)va_arg(ap, ULONG);
            KPutNum(&p, end, v, 16, FALSE, width, zeroPad);
            break;
        }
        case 'X': {
            ULONG_PTR v = big64 ? (ULONG_PTR)va_arg(ap, ULONGLONG) : (ULONG_PTR)va_arg(ap, ULONG);
            KPutNum(&p, end, v, 16, TRUE, width, zeroPad);
            break;
        }
        default:
            if (p < end) *p++ = *fmt;
            break;
        }
        fmt++;
    }

    *p = ANSI_NULL;
}

VOID
ProbeMark(_In_ PCSTR tag)
{
    static const WCHAR kPrefix[] = L"\\??\\C:\\Users\\Public\\ldac-mark-";
    WCHAR             path[160];
    WCHAR*            p = path;
    const WCHAR*      q = kPrefix;
    PCSTR             s = tag;
    UNICODE_STRING    us;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK   iosb;
    HANDLE            h = NULL;

    // ZwCreateFile 要求 PASSIVE_LEVEL，高 IRQL 仅输出 DbgPrint
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        DbgPrint("[ldac-mark!] %s\n", tag);
        return;
    }

    while (*q && p < path + 130) *p++ = *q++;
    while (*s && p < path + 140) *p++ = (WCHAR)(UCHAR)*s++;
    *p++ = L'.'; *p++ = L't'; *p++ = L'x'; *p++ = L't';
    *p = L'\0';

    RtlInitUnicodeString(&us, path);
    InitializeObjectAttributes(&oa, &us, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

    // 覆盖已有标记文件并直写落盘
    if (NT_SUCCESS(ZwCreateFile(&h,
                                FILE_WRITE_DATA | SYNCHRONIZE,
                                &oa, &iosb, NULL,
                                FILE_ATTRIBUTE_NORMAL,
                                FILE_SHARE_READ | FILE_SHARE_WRITE,
                                FILE_OVERWRITE_IF,
                                FILE_SYNCHRONOUS_IO_NONALERT | FILE_WRITE_THROUGH,
                                NULL, 0))) {
        ZwWriteFile(h, NULL, NULL, NULL, &iosb, (PVOID)tag, (ULONG)KStrLen(tag), NULL, NULL);
        ZwClose(h);
    }
    DbgPrint("[ldac-mark] %s\n", tag);
}

// 首次日志时刻基准，用于输出相对时间戳 "[秒.毫秒] "
static volatile LONGLONG g_LogT0 = 0;

VOID
ProbeLog(_In_ PCSTR fmt, ...)
{
    CHAR      body[512];
    SIZE_T    n;
    PCHAR     p    = body;
    PCHAR     bend = body + sizeof(body) - 1;
    ULONGLONG dtms;
    va_list   ap;

    if (g_LogT0 == 0) {
        InterlockedCompareExchange64(&g_LogT0, (LONGLONG)KeQueryInterruptTime(), 0);
    }
    dtms = (ULONGLONG)((LONGLONG)KeQueryInterruptTime() - g_LogT0) / 10000ULL;

    *p++ = '[';
    KPutNum(&p, bend, (ULONG_PTR)(dtms / 1000ULL), 10, FALSE, 0, FALSE);
    *p++ = '.';
    KPutNum(&p, bend, (ULONG_PTR)(dtms % 1000ULL), 10, FALSE, 3, TRUE);
    *p++ = ']';
    *p++ = ' ';

    va_start(ap, fmt);
    KFormat(p, (SIZE_T)(bend - p), fmt, ap);
    va_end(ap);

    // Zw* 文件 I/O 严格要求 PASSIVE_LEVEL（GetPosition/SetState 可能在 DISPATCH_LEVEL 调用）；
    // 高 IRQL 下仅走 DbgPrint。
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        DbgPrint("[ldac!] %s\n", body);
        return;
    }

    DbgPrint("[ldac] %s\n", body);

    UNICODE_STRING    path;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK   iosb;
    HANDLE            h = NULL;

    RtlInitUnicodeString(&path, LOG_PATH);
    InitializeObjectAttributes(&oa, &path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

    // 每 128 次写入检查文件大小，超过 4 MB 时截断重开
    {
        static volatile LONG s_LogWrites = 0;
        ULONG disp = FILE_OPEN_IF;
        ACCESS_MASK access = FILE_APPEND_DATA | SYNCHRONIZE;

        if ((InterlockedIncrement(&s_LogWrites) & 127) == 1) {
            HANDLE hChk = NULL;
            if (NT_SUCCESS(ZwCreateFile(&hChk,
                                        FILE_READ_ATTRIBUTES | SYNCHRONIZE,
                                        &oa, &iosb, NULL,
                                        FILE_ATTRIBUTE_NORMAL,
                                        FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                                        FILE_OPEN,
                                        FILE_SYNCHRONOUS_IO_NONALERT,
                                        NULL, 0))) {
                FILE_STANDARD_INFORMATION fsi;
                if (NT_SUCCESS(ZwQueryInformationFile(hChk, &iosb, &fsi, sizeof(fsi),
                                                      FileStandardInformation)) &&
                    fsi.EndOfFile.QuadPart >= (4LL * 1024LL * 1024LL)) {
                    disp = FILE_OVERWRITE_IF;
                    access = FILE_WRITE_DATA | SYNCHRONIZE;
                }
                ZwClose(hChk);
            }
        }

        if (NT_SUCCESS(ZwCreateFile(&h,
                                    access,
                                    &oa, &iosb, NULL,
                                    FILE_ATTRIBUTE_NORMAL,
                                    FILE_SHARE_READ | FILE_SHARE_WRITE,
                                    disp,
                                    FILE_SYNCHRONOUS_IO_NONALERT | FILE_WRITE_THROUGH,
                                    NULL, 0))) {
            // 直接在栈缓冲尾部追加 CRLF，控制内核栈占用
            n = KStrLen(body);
            if (n > sizeof(body) - 3) n = sizeof(body) - 3;
            body[n++] = '\r';
            body[n++] = '\n';
            body[n]   = ANSI_NULL;
            ZwWriteFile(h, NULL, NULL, NULL, &iosb, body, (ULONG)n, NULL, NULL);
            ZwClose(h);
        }
    }
}
