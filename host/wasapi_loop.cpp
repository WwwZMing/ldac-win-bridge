// wasapi_loop.cpp — 共享模式 WASAPI loopback 音频采集。
// 混音格式通常为 2ch float32（WAVE_FORMAT_EXTENSIBLE + IEEE_FLOAT）或 16-bit PCM；
// 静音帧带 AUDCLNT_BUFFERFLAGS_SILENT，缓冲区内容无效须显式清零。

#include <stdio.h>
#include <string.h>
#include <mmdeviceapi.h>
#include <audioclient.h>

#include "wasapi_loop.h"

// KSDATAFORMAT_SUBTYPE_IEEE_FLOAT（直接内联以避免引入 ksmedia.h）
static const GUID kGuidIeeeFloat =
    { 0x00000003, 0x0000, 0x0010, { 0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b, 0x71 } };

struct WasapiCap {
    IAudioClient*        Client;
    IAudioCaptureClient* Capture;
    WAVEFORMATEX*        Fmt;
};

static int HrFailed(HRESULT hr, const char* what)
{
    if (FAILED(hr)) {
        fprintf(stderr, "wasapi: %s failed 0x%08lX\n", what, (unsigned long)hr);
        return 1;
    }
    return 0;
}

// 按友好名称子串匹配激活的渲染端点，未命中返回 NULL。
static IMMDevice* PickDeviceByName(IMMDeviceEnumerator* enumr, const char* needle)
{
    IMMDeviceCollection* coll = NULL;
    IMMDevice*           pick = NULL;
    UINT32               n = 0, i;

    if (!needle || !*needle) return NULL;
    if (FAILED(enumr->EnumAudioEndpoints(eRender, DEVICE_STATE_ACTIVE, &coll)) || !coll)
        return NULL;

    coll->GetCount(&n);
    for (i = 0; i < n && !pick; ++i) {
        IMMDevice*     dev = NULL;
        IPropertyStore* store = NULL;
        PROPVARIANT     pv;
        BOOL            hit = FALSE;

        if (FAILED(coll->Item(i, &dev)) || !dev) continue;

        PropVariantInit(&pv);
        if (SUCCEEDED(dev->OpenPropertyStore(STGM_READ, &store)) && store) {
            // PKEY_Device_FriendlyName
            const PROPERTYKEY kName = {
                { 0xa45c254e, 0xdf1c, 0x4efd,
                  { 0x80, 0x20, 0x67, 0xd1, 0x46, 0xa8, 0x50, 0xe0 } }, 14 };
            if (SUCCEEDED(store->GetValue(kName, &pv)) && pv.vt == VT_LPWSTR) {
                char utf8[512];
                utf8[0] = 0;
                WideCharToMultiByte(CP_UTF8, 0, pv.pwszVal, -1, utf8, sizeof(utf8) - 1,
                                    NULL, NULL);
                if (strstr(utf8, needle)) hit = TRUE;
            }
            PropVariantClear(&pv);
            store->Release();
        }

        if (hit) pick = dev; else dev->Release();
    }
    coll->Release();
    return pick;
}

int WasapiStartMatch(const char* Match, WasapiCap** Out, unsigned* Rate,
                     unsigned* Channels, unsigned* Bits)
{
    WasapiCap*           c;
    IMMDeviceEnumerator* enumerator = NULL;
    IMMDevice*           device = NULL;
    HRESULT              hr;

    *Out = NULL;

    hr = CoInitializeEx(NULL, COINIT_MULTITHREADED);
    if (HrFailed(hr, "CoInitializeEx")) return 1;

    hr = CoCreateInstance(__uuidof(MMDeviceEnumerator), NULL, CLSCTX_ALL,
                          __uuidof(IMMDeviceEnumerator), (void**)&enumerator);
    if (HrFailed(hr, "CoCreateInstance(MMDeviceEnumerator)")) return 1;

    if (Match && *Match) {
        // Session 0 下默认渲染端点通常与交互会话不同，优先按名称显式选择
        device = PickDeviceByName(enumerator, Match);
        enumerator->Release();
        if (!device) {
            fprintf(stderr, "wasapi: no active render endpoint matches '%s'\n", Match);
            return 1;
        }
        fprintf(stderr, "wasapi: matched endpoint by name '%s'\n", Match);
    } else {
        hr = enumerator->GetDefaultAudioEndpoint(eRender, eConsole, &device);
        enumerator->Release();
        if (HrFailed(hr, "GetDefaultAudioEndpoint")) return 1;
    }

    c = (WasapiCap*)calloc(1, sizeof(*c));
    if (!c) return 1;

    hr = device->Activate(__uuidof(IAudioClient), CLSCTX_ALL, NULL, (void**)&c->Client);
    device->Release();
    if (HrFailed(hr, "IMMDevice::Activate")) goto fail;

    hr = c->Client->GetMixFormat(&c->Fmt);
    if (HrFailed(hr, "GetMixFormat")) goto fail;

    // 仅支持 2 声道 32-bit float 或 16-bit PCM 混音格式
    if (c->Fmt->nChannels != 2) {
        fprintf(stderr, "wasapi: mix format has %d channels, only 2 supported\n",
                c->Fmt->nChannels);
        goto fail;
    }
    if (c->Fmt->wBitsPerSample != 32 && c->Fmt->wBitsPerSample != 16) {
        fprintf(stderr, "wasapi: mix format %d-bit, only 16/32 supported\n",
                c->Fmt->wBitsPerSample);
        goto fail;
    }
    if (c->Fmt->wBitsPerSample == 32) {
        // 校验 32-bit 混音格式为 IEEE float
        BOOLEAN isFloat = (c->Fmt->wFormatTag == WAVE_FORMAT_IEEE_FLOAT);
        if (!isFloat && c->Fmt->wFormatTag == WAVE_FORMAT_EXTENSIBLE && c->Fmt->cbSize >= 22) {
            const WAVEFORMATEXTENSIBLE* ex = (const WAVEFORMATEXTENSIBLE*)c->Fmt;
            isFloat = memcmp(&ex->SubFormat, &kGuidIeeeFloat, sizeof(GUID)) == 0;
        }
        if (!isFloat) {
            fprintf(stderr, "wasapi: 32-bit mix format is not float, unsupported\n");
            goto fail;
        }
    }

    // 共享模式 loopback，200ms 引擎缓冲（单位 100ns），轮询由调用方控制
    hr = c->Client->Initialize(AUDCLNT_SHAREMODE_SHARED,
                               AUDCLNT_STREAMFLAGS_LOOPBACK,
                               2000000, 0, c->Fmt, NULL);
    if (HrFailed(hr, "IAudioClient::Initialize(LOOPBACK)")) goto fail;

    hr = c->Client->GetService(__uuidof(IAudioCaptureClient), (void**)&c->Capture);
    if (HrFailed(hr, "GetService(IAudioCaptureClient)")) goto fail;

    hr = c->Client->Start();
    if (HrFailed(hr, "IAudioClient::Start")) goto fail;

    *Rate     = c->Fmt->nSamplesPerSec;
    *Channels = c->Fmt->nChannels;
    *Bits     = c->Fmt->wBitsPerSample;
    *Out      = c;
    return 0;

fail:
    WasapiStop(c);
    return 1;
}

int WasapiStart(WasapiCap** Out, unsigned* Rate, unsigned* Channels, unsigned* Bits)
{
    return WasapiStartMatch(NULL, Out, Rate, Channels, Bits);
}

int WasapiRead(WasapiCap* Cap, unsigned char* Buf, int Bytes)
{
    int total = 0;

    if (!Cap || !Cap->Capture || !Cap->Fmt) return -1;

    while (total < Bytes) {
        UINT32  packet = 0;
        HRESULT hr = Cap->Capture->GetNextPacketSize(&packet);
        if (FAILED(hr)) {
            if (total > 0) break;
            fprintf(stderr, "wasapi: GetNextPacketSize failed 0x%08lX\n", (unsigned long)hr);
            return -1;
        }
        if (packet == 0) {
            if (total == 0) Sleep(5);       // 当前无待读包，短暂退避后由调用方继续轮询
            break;
        }

        BYTE*    data = NULL;
        UINT32   frames = 0;
        DWORD    flags = 0;
        UINT32   blockAlign = Cap->Fmt->nBlockAlign;
        UINT32   bytes;
        int      want;

        hr = Cap->Capture->GetBuffer(&data, &frames, &flags, NULL, NULL);
        if (FAILED(hr)) {
            if (total > 0) break;
            fprintf(stderr, "wasapi: GetBuffer failed 0x%08lX\n", (unsigned long)hr);
            return -1;
        }
        if (frames == 0) {
            Cap->Capture->ReleaseBuffer(0);
            break;
        }

        bytes = frames * blockAlign;
        want  = Bytes - total;
        if (blockAlign > 0) want -= want % (int)blockAlign;
        if (want <= 0) {
            // 剩余空间不足一帧，ReleaseBuffer(0) 保留该包供下次读取
            Cap->Capture->ReleaseBuffer(0);
            break;
        }
        if ((int)bytes > want) {
            if (total > 0) {
                // 已有已读数据时不截断当前包，留待下次完整消费
                Cap->Capture->ReleaseBuffer(0);
                break;
            }
            // 单包超过整个输出缓冲时按整帧截断兜底
            bytes = (UINT32)want;
        }

        if (flags & AUDCLNT_BUFFERFLAGS_SILENT) {
            memset(Buf + total, 0, bytes);
        } else if (data) {
            memcpy(Buf + total, data, bytes);
        }
        total += (int)bytes;

        Cap->Capture->ReleaseBuffer(frames);
        if ((int)bytes < (int)(frames * blockAlign)) {
            break;
        }
    }
    return total;
}

void WasapiStop(WasapiCap* Cap)
{
    if (!Cap) return;
    if (Cap->Client) Cap->Client->Stop();
    if (Cap->Capture) Cap->Capture->Release();
    if (Cap->Client) Cap->Client->Release();
    if (Cap->Fmt) CoTaskMemFree(Cap->Fmt);
    free(Cap);
}
