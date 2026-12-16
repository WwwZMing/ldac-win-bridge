using System;
using System.Text;
using System.Threading;
using System.Text.RegularExpressions;

namespace LdacPanel;

/// <summary>服务端独占：驱动 IOCTL + 发送端进程 + 实时指标。</summary>
internal sealed class Core
{
    private static readonly Regex PktRx =
        new(@"\[pkt (\d+)\] peak=(\d+) frames=(\d+) len=(\d+)(?: fill=(\d+))?", RegexOptions.Compiled);

    private readonly Sender _sender = new();
    private string _codec = "ldac";   // "ldac" | "aac" | "sbc"
    private readonly object _sync = new();
    private long _lastPackets;
    private long _lastTicks;
    private double _pps;
    private DateTime _started = DateTime.MinValue;

    // 放于 ProgramData，保证 LocalSystem 服务可写且用户态诊断可读
    public string SenderLogPath { get; } = @"C:\ProgramData\LdacPanel\sender.log";

    /// <summary>优先使用同目录 ldac-send.exe，否则回退到开发构建路径。</summary>
    public string SenderExe { get; } =
        System.IO.File.Exists(System.IO.Path.Combine(AppContext.BaseDirectory, "ldac-send.exe"))
            ? System.IO.Path.Combine(AppContext.BaseDirectory, "ldac-send.exe")
            : @"C:\Developer\ldac\bin-host\Debug\ldac-send.exe";

    public string LastError { get; private set; } = "";

    public bool Start()
    {
        lock (_sync)
        {
            EnsureSwitchKey();
            if (_sender.Running) return true;

            // 清理残留发送端进程，避免其全局单实例互斥阻塞新进程启动
            KillStraySenders();
            RotateSenderLog();

            _sender.LogPath = SenderLogPath;
            var args = $"--loopback --match LDAC --codec {EffectiveCodec()} --log \"{SenderLogPath}\" --eqmid {Aeqmid()}";

            for (var attempt = 0; attempt < 2; attempt++)
            {
                if (_sender.Start(SenderExe, args))
                {
                    Thread.Sleep(250);
                    if (_sender.Running)
                    {
                        _started = DateTime.Now;
                        LastError = "";          // 清除上次失败错误
                        PanelLog.Write($"core: sender started {args}");
                        return true;
                    }
                    LastError = $"sender exited immediately (attempt {attempt + 1})";
                    PanelLog.Write($"core: {LastError}");
                    KillStraySenders();
                }
                else
                {
                    LastError = _sender.LastError;
                    PanelLog.Write($"core: start failed: {LastError}");
                }
            }
            return false;
        }
    }

    /// <summary>以内核当前协商的编解码器为准，避免发送端编码格式与链路不一致。</summary>
    private string EffectiveCodec()
    {
        var st = Ctl.Status(out _);
        if (st is { } s)
        {
            var name = s.Codec switch { 1 => "sbc", 2 => "aac", _ => "ldac" };
            if (name != _codec) PanelLog.Write($"core: kernel codec={name} (panel had {_codec})");
            return name;
        }
        return _codec;
    }

    /// <summary>启动前轮转旧 sender.log（发送端以覆盖模式打开），保留最近 10 份。</summary>
    private void RotateSenderLog()
    {
        try
        {
            var path = SenderLogPath;
            if (!System.IO.File.Exists(path)) return;
            if (new System.IO.FileInfo(path).Length == 0) return;
            var dir = System.IO.Path.GetDirectoryName(path) ?? "C:\\ProgramData\\LdacPanel";
            var stem = System.IO.Path.GetFileNameWithoutExtension(path);
            var dst = System.IO.Path.Combine(dir, $"{stem}-{DateTime.Now:yyyyMMdd-HHmmss}.log");
            System.IO.File.Move(path, dst, true);
            var files = new System.IO.DirectoryInfo(dir).GetFiles($"{stem}-*.log");
            Array.Sort(files, (a, b) => b.LastWriteTime.CompareTo(a.LastWriteTime));
            for (var i = 10; i < files.Length; i++) files[i].Delete();
        }
        catch (Exception ex)
        {
            PanelLog.Write($"core: rotate sender log failed: {ex.Message}");
        }
    }

    private static void KillStraySenders()
    {
        foreach (var p in System.Diagnostics.Process.GetProcessesByName("ldac-send"))
        {
            try
            {
                PanelLog.Write($"core: killing stray sender pid={p.Id}");
                p.Kill(entireProcessTree: true);
                p.WaitForExit(1500);
            }
            catch
            {
                // 已经退了
            }
        }
    }

    public void Stop()
    {
        lock (_sync)
        {
            _sender.Stop();
            KillStraySenders();
            _avdtp?.Dispose();
            _avdtp = null;
            Ctl.Stop(out _);
            PanelLog.Write("core: stopped");
        }
    }

    /// <summary>切换编解码器：更新内核偏好、换发送端参数、重建会话。</summary>
    public bool SetCodec(string codec)
    {
        codec = (codec ?? "").Trim().ToLowerInvariant();
        if (codec != "ldac" && codec != "aac" && codec != "sbc")
        {
            LastError = "codec must be ldac, aac or sbc";
            return false;
        }

        var wasRunning = _sender.Running;
        _codec = codec;

        var codecId = codec == "aac" ? 2 : codec == "sbc" ? 1 : 0;
        if (!Ctl.SetCodec(codecId, out var err))
        {
            LastError = $"ioctl set codec failed: {err}";
            return false;
        }

        // 同步写入驱动 Parameters\Codec 作为重启后默认值（IOCTL 仅改运行时状态）
        try
        {
            using var key = Microsoft.Win32.Registry.LocalMachine.OpenSubKey(
                @"SYSTEM\CurrentControlSet\Services\LdacA2dp\Parameters", writable: true);
            key?.SetValue("Codec", codecId, Microsoft.Win32.RegistryValueKind.DWord);
            PanelLog.Write($"core: codec {codec} -> registry Codec={codecId}");
        }
        catch (Exception ex)
        {
            PanelLog.Write($"core: codec {codec} not persisted: {ex.Message}");
        }

        // 编解码器在建链时协商：运行中切换先停机并重置退避，交由看护器异步重建会话，
        // 避免同步重连阻塞调用方或在 L2CAP/ACL 释放完成前误报错误。
        if (wasRunning)
        {
            Stop();
            lock (_sync)
            {
                _backoffMs = BackoffMinMs;
                _nextLinkAttempt = DateTime.MinValue;
            }
        }
        return true;
    }

    public void SetEqmid(string eqmid)
    {
        lock (_sync) { _eqmid = eqmid; }
        if (_sender.Running) { Stop(); Start(); }
    }

    private System.Threading.Timer? _watchdog;
    private DateTime _nextLinkAttempt = DateTime.MinValue;
    private int _backoffMs = BackoffMinMs;
    private int _supervising;

    private const int BackoffMinMs = 1000;
    private const int BackoffMaxMs = 30000;

    /// <summary>
    /// 启动链路看护定时器：负责重连、指数退避与发送端看护（内核仅提供原子 IOCTL，不执行重试）。
    /// </summary>
    public void StartWatchdog()
    {
        _watchdog = new System.Threading.Timer(_ =>
        {
            // 防止阻塞中的重连调用触发定时器重入
            if (Interlocked.Exchange(ref _supervising, 1) != 0) return;
            try { Supervise(); }
            catch (Exception ex) { PanelLog.Write($"supervisor: {ex.Message}"); }
            finally { Interlocked.Exchange(ref _supervising, 0); }
        }, null, 2000, 2000);
    }

    private Avdtp? _avdtp;

    /// <summary>注册表开关：HKLM\SOFTWARE\LdacPanel\UserModeAvdtp（DWORD，默认 0）。</summary>
    private static bool UserModeAvdtpEnabled()
    {
        try
        {
            using var k = Microsoft.Win32.Registry.LocalMachine.OpenSubKey(@"SOFTWARE\LdacPanel");
            if (k == null)
            {
                PanelLog.Write("switch: HKLM\\SOFTWARE\\LdacPanel not visible to this process");
                return false;
            }
            var raw = k.GetValue("UserModeAvdtp");
            var on = raw is int v && v != 0;
            if (_switchLogged != on)
            {
                _switchLogged = on;
                PanelLog.Write($"switch: UserModeAvdtp={raw ?? "(null)"} -> userMode={on} " +
                               $"(proc bits={IntPtr.Size * 8})");
            }
            return on;
        }
        catch (Exception ex)
        {
            PanelLog.Write("switch: read failed: " + ex.Message);
            return false;
        }
    }

    private static bool? _switchLogged;
    private int _lastLoggedState = -1;
    private uint _kmLastPackets;
    private DateTime _kmLastPacketsAt = DateTime.MinValue;

    private void Supervise()
    {
        if (UserModeAvdtpEnabled()) { SuperviseUserModeAvdtp(); return; }

        var st = Ctl.Status(out _);
        if (st is null)
        {
            // 驱动未加载或设备未就绪，等待下次轮询
            return;
        }

        if (st.Value.State != _lastLoggedState)
        {
            PanelLog.Write($"supervisor: state {_lastLoggedState} -> {st.Value.State}");
            _lastLoggedState = st.Value.State;
        }

        if (st.Value.State == (int)LdacState.Streaming)
        {
            _backoffMs = BackoffMinMs;
            _nextLinkAttempt = DateTime.MinValue;
            if (!_sender.Running)
            {
                _kmLastPackets = st.Value.Packets;
                _kmLastPacketsAt = DateTime.UtcNow;
                Start();
                return;
            }

            // 包计数停滞检测：发送端运行但 8 秒无发包视为链路假死，主动拆建恢复
            var packets = st.Value.Packets;
            if (packets != _kmLastPackets || _kmLastPacketsAt == DateTime.MinValue)
            {
                _kmLastPackets = packets;
                _kmLastPacketsAt = DateTime.UtcNow;
                return;
            }
            if ((DateTime.UtcNow - _kmLastPacketsAt).TotalSeconds >= 8)
            {
                PanelLog.Write($"supervisor: no packets for 8s in STREAMING (packets={packets}), rebuilding link");
                Stop();
                _kmLastPacketsAt = DateTime.MinValue;
                _nextLinkAttempt = DateTime.MinValue;
            }
            return;
        }

        _kmLastPacketsAt = DateTime.MinValue;
        if (DateTime.UtcNow < _nextLinkAttempt) return;

        // Addr 全零表示使用驱动默认目标；RateBit=0 表示选择对端支持的最高采样率
        var req = new byte[7];
        var ok = Ctl.Start(req, out var err);
        var after = Ctl.Status(out _)?.State ?? -1;
        _backoffMs = (ok && after == (int)LdacState.Streaming)
            ? BackoffMinMs
            : Math.Min(_backoffMs * 2, BackoffMaxMs);
        _nextLinkAttempt = DateTime.UtcNow.AddMilliseconds(_backoffMs);
        PanelLog.Write($"supervisor: START ok={ok} err={err} state={after} next-attempt-in={_backoffMs}ms");
    }

    /// <summary>用户态 AVDTP 看护路径：服务侧完成建链并将媒体槽位交给发送端。</summary>
    private uint _umLastPackets;
    private DateTime _umLastPacketsAt = DateTime.MinValue;

    private void SuperviseUserModeAvdtp()
    {
        // 包计数停滞检测：6 秒无发包视为链路断开，拆链重建
        if (_avdtp != null && _sender.Running)
        {
            var st0 = Ctl.Status(out _);
            var packets = st0?.Packets ?? 0;
            if (packets != _umLastPackets)
            {
                _umLastPackets = packets;
                _umLastPacketsAt = DateTime.UtcNow;
                return;
            }
            if (_umLastPacketsAt != DateTime.MinValue &&
                (DateTime.UtcNow - _umLastPacketsAt).TotalSeconds < 6)
                return;

            PanelLog.Write($"supervisor(um-avdtp): no packets for 6s (packets={packets}), rebuilding");
            _avdtp.Dispose();
            _avdtp = null;
            _sender.Stop();
            KillStraySenders();
            _umLastPacketsAt = DateTime.UtcNow;
            _nextLinkAttempt = DateTime.MinValue;
        }

        if (_avdtp != null) { _avdtp.Dispose(); _avdtp = null; _sender.Stop(); }
        if (DateTime.UtcNow < _nextLinkAttempt) return;

        var a = new Avdtp(new CtlL2cap());
        if (a.Connect(null, 1, ProbeMixRateBit, out var err))
        {
            _avdtp = a;
            _backoffMs = BackoffMinMs;
            _umLastPackets = Ctl.Status(out _)?.Packets ?? 0;
            _umLastPacketsAt = DateTime.UtcNow;
            StartSenderThroughSlot(a);
        }
        else
        {
            PanelLog.Write($"supervisor(um-avdtp): failed: {err}");
            a.Dispose();
            _backoffMs = Math.Min(_backoffMs * 2, BackoffMaxMs);
        }
        _nextLinkAttempt = DateTime.UtcNow.AddMilliseconds(_backoffMs);
    }

    /// <summary>确保 HKLM\SOFTWARE\LdacPanel\UserModeAvdtp 存在（默认 0），不覆盖已有值。</summary>
    private static void EnsureSwitchKey()
    {
        try
        {
            using var k = Microsoft.Win32.Registry.LocalMachine.CreateSubKey(@"SOFTWARE\LdacPanel");
            if (k == null) return;
            if (k.GetValue("UserModeAvdtp") == null)
                k.SetValue("UserModeAvdtp", 0, Microsoft.Win32.RegistryValueKind.DWord);
        }
        catch (Exception ex) { PanelLog.Write("core: switch key: " + ex.Message); }
    }

    /// <summary>探测音频端点系统混音率并映射为 LDAC 采样率位，使协商率与混音率一致。</summary>
    private byte ProbeMixRateBit()
    {
        // 端点刚注册后音频栈需要短暂初始化，重试等待就绪
        for (var attempt = 0; attempt < 4; attempt++)
        {
            var bit = ProbeMixRateBitOnce();
            if (bit != 0) return bit;
            System.Threading.Thread.Sleep(400);
        }
        PanelLog.Write("supervisor(um-avdtp): mix-rate probe failed (endpoint not ready?)");
        return 0;
    }

    private byte ProbeMixRateBitOnce()
    {
        try
        {
            var psi = new System.Diagnostics.ProcessStartInfo(SenderExe, "--probe-rate --match LDAC")
            {
                RedirectStandardOutput = true,
                RedirectStandardError = true,
                UseShellExecute = false,
                CreateNoWindow = true,
            };
            using var p = System.Diagnostics.Process.Start(psi);
            if (p == null) return 0;
            var outp = p.StandardOutput.ReadToEnd();
            p.WaitForExit(8000);
            foreach (var line in outp.Split((char)10))
            {
                var t = line.Trim();
                if (!t.StartsWith("RATE ")) continue;
                if (!int.TryParse(t.Substring(5).Trim(), out var hz)) continue;
                var bit = hz switch { 96000 => (byte)0x04, 88200 => (byte)0x08, 48000 => (byte)0x10, 44100 => (byte)0x20, _ => (byte)0 };
                PanelLog.Write($"supervisor(um-avdtp): mix rate {hz} Hz -> rate bit 0x{bit:X2}");
                return bit;
            }
        }
        catch (Exception ex) { PanelLog.Write($"supervisor(um-avdtp): probe failed: {ex.Message}"); }
        return 0;
    }

    private void StartSenderThroughSlot(Avdtp a)
    {
        lock (_sync)
        {
            if (_sender.Running) return;
            KillStraySenders();
            _sender.LogPath = SenderLogPath;
            var args = $"--loopback --match LDAC --codec {EffectiveCodec()} --media-slot {a.MediaSlot} " +
                       $"--media-mtu {a.MediaMtu} --log \"{SenderLogPath}\" --eqmid {Aeqmid()}";
            for (var attempt = 0; attempt < 2; attempt++)
            {
                if (_sender.Start(SenderExe, args))
                {
                    Thread.Sleep(250);
                    if (_sender.Running)
                    {
                        _started = DateTime.Now;
                        PanelLog.Write($"core: sender started (um-avdtp slot={a.MediaSlot} mtu={a.MediaMtu})");
                        return;
                    }
                    LastError = $"sender exited immediately (attempt {attempt + 1})";
                    PanelLog.Write($"core: {LastError}");
                    KillStraySenders();
                }
                else
                {
                    LastError = _sender.LastError;
                    PanelLog.Write($"core: start failed: {LastError}");
                }
            }
        }
    }

    public void StopWatchdog() => _watchdog?.Dispose();

    private string _eqmid = "hq";
    private string Aeqmid() => _eqmid is "hq" or "sq" or "mq" ? _eqmid : "hq";

    public Snapshot Status()
    {
        var snap = new Snapshot { SenderLog = SenderLogPath, Error = LastError };

        var status = Ctl.Status(out var error);
        if (status is null)
        {
            snap.Ok = false;
            snap.DriverError = error;
        }
        else
        {
            snap.Ok = true;
            snap.State = status.Value.State;
            snap.DriverError = status.Value.LastError;
            snap.SigMtu = status.Value.SigMtu;
            snap.MediaMtu = status.Value.MediaMtu;
            snap.RateBit = status.Value.RateBit;
            snap.ModeBit = status.Value.ModeBit;
            snap.Seid = status.Value.SinkSeid;
            snap.Codec = status.Value.Codec;
        }

        // 用户态 AVDTP 模式下内核不参与协商，需以服务侧会话状态覆盖快照字段
        snap.UserModeAvdtp = UserModeAvdtpEnabled();
        if (snap.UserModeAvdtp)
        {
            snap.State = (_avdtp != null && _sender.Running)
                ? (int)LdacState.Streaming
                : (int)LdacState.Idle;
            snap.SigMtu = _avdtp?.SigMtu ?? 0;
            snap.MediaMtu = _avdtp?.MediaMtu ?? 0;
            snap.RateBit = _avdtp?.ChosenRateBit ?? 0;
            snap.ModeBit = _avdtp?.ChosenModeBit ?? 0;
            snap.Seid = _avdtp?.LdacSep?.Id ?? 0;
            snap.UmMediaSlot = _avdtp?.MediaSlot ?? 0;
        }

        snap.SenderRunning = _sender.Running;
        snap.UptimeSec = _started == DateTime.MinValue ? 0 : (int)(DateTime.Now - _started).TotalSeconds;

        if (_sender.Running)
        {
            var line = ReadLastPacketLine(SenderLogPath);
            if (line is not null)
            {
                var m = PktRx.Match(line);
                if (m.Success)
                {
                    var packets = long.Parse(m.Groups[1].Value);
                    snap.Peak = int.Parse(m.Groups[2].Value);
                    snap.Frames = int.Parse(m.Groups[3].Value);
                    snap.Length = int.Parse(m.Groups[4].Value);
                    snap.Fill = m.Groups[5].Success ? long.Parse(m.Groups[5].Value) : 0;
                    snap.Packets = packets;

                    var now = System.Diagnostics.Stopwatch.GetTimestamp();
                    var seconds = (now - _lastTicks) / (double)System.Diagnostics.Stopwatch.Frequency;
                    if (seconds > 0.2 && packets >= _lastPackets)
                    {
                        _pps = _pps * 0.6 + (packets - _lastPackets) / seconds * 0.4;
                        _lastPackets = packets;
                        _lastTicks = now;
                    }
                    snap.Pps = _pps;
                    snap.Kbps = _pps * snap.Length * 8 / 1000.0;
                }
            }
        }

        return snap;
    }

    private static string? ReadLastPacketLine(string path)
    {
        try
        {
            using var fs = new System.IO.FileStream(path, System.IO.FileMode.Open, System.IO.FileAccess.Read,
                System.IO.FileShare.ReadWrite | System.IO.FileShare.Delete);
            var take = (int)Math.Min(fs.Length, 16 * 1024);
            if (take <= 0) return null;
            fs.Seek(-take, System.IO.SeekOrigin.End);
            var buffer = new byte[take];
            var read = fs.Read(buffer, 0, take);
            var text = Encoding.UTF8.GetString(buffer, 0, read);
            for (var i = text.Length - 1; i >= 0; i--)
            {
                var end = i;
                while (i >= 0 && text[i] != '\n') i--;
                var line = text.Substring(i + 1, end - i).Trim();
                if (line.StartsWith("[pkt ", StringComparison.Ordinal)) return line;
            }
        }
        catch
        {
            // 还没写出来
        }
        return null;
    }
}
