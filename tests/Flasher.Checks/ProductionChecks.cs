using System;
using System.Buffers.Binary;
using System.IO;
using System.IO.Ports;
using System.Linq;
using System.Net;
using System.Net.Http;
using System.Security.Cryptography;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;

namespace WpfApp1;

internal static partial class RegressionChecks
{
    private static void Until(Window w, Func<bool> done, int seconds = 12)
    {
        var limit = DateTime.UtcNow.AddSeconds(seconds);
        do
        {
            Pump(w);
            if (done()) return;
            Thread.Sleep(10);
        } while (DateTime.UtcNow < limit);
        throw new TimeoutException("Timed out waiting for a test result");
    }

    private static void CheckServer(string root)
    {
        var w = new MainWindow(root, root, ProductionFirmware.CreateClient());
        Open(w);
        Until(w, () => !w.serverProgress.IsVisible, 150);
        Console.WriteLine(w.serverPanel.ToolTip);
        var profiles = ((FlashInfo)w.lb.Items[0]).DirectoryProject;
        foreach (var board in Board.All)
        {
            var profile = profiles.SingleOrDefault(p => p.NameDir == board.Name);
            if (profile == null || profile.Release == null && board.Test == null) continue;
            Check(profile.FromServer && profile.Release != null && profile.ValidationError == null, "production kit " + board.Name);
            if (board.Test != null)
            {
                using var kit = profiles.Single(p => p.NameDir == board.Test).Prepare(root, "COM91", false, profile.Release);
                Check(!kit.Command.ArgumentList.Contains("--erase-all"), "image fits " + board.Test);
            }
        }
        w.Close();
    }

    private sealed class FactoryApi : HttpMessageHandler
    {
        internal int ConfigRequests;
        internal string ChildType = "fensteropen";
        internal bool WrongConfig;
        internal bool BadHash;
        internal bool WrongModel;
        internal TaskCompletionSource<HttpResponseMessage> Paused;

        protected override Task<HttpResponseMessage> SendAsync(HttpRequestMessage request, CancellationToken token)
        {
            var uri = request.RequestUri;
            if (request.Method != HttpMethod.Get || uri.Scheme != "https")
                throw new InvalidOperationException("Only HTTPS GET allowed");
            if (uri.PathAndQuery is "/api/app/v1.0/device/getConfig?id=GN_aabbccddee01" or
                "/api/app/v1.0/device/getConfig?id=GN_aabbccddee03")
            {
                ConfigRequests++;
                if (Paused != null) return Paused.Task.WaitAsync(token);
                var type = WrongConfig && uri.Host == "aventasmartsys.ru" ? "other" : ChildType;
                var body = "{\"GN_aabbccddee01_1\":{\"id\":\"GN_aabbccddee01_1\",\"parameters\":[],\"type\":\"" + type + "\"}}";
                if (uri.Query.EndsWith("03")) body = body.Replace("aabbccddee01", "aabbccddee03");
                return Task.FromResult(new HttpResponseMessage { Content = new StringContent(body) });
            }
            if (uri.Host != "aventasmartsys.ru" || uri.AbsolutePath is not ("/ota/legacy/fenster.bin" or "/ota/legacy/teplica2.bin"))
                return Task.FromResult(new HttpResponseMessage(HttpStatusCode.NotFound));
            string model = WrongModel ? "other" : Path.GetFileNameWithoutExtension(uri.AbsolutePath);
            var bytes = new byte[176];
            bytes[0] = 0xe9;
            bytes[1] = 1;
            BinaryPrimitives.WriteUInt32LittleEndian(bytes.AsSpan(28), 128);
            Encoding.ASCII.GetBytes("aventasmartsys.ru\0/ota/first-binding/" + model + ".bin?build=2.3.4\0").CopyTo(bytes, 32);
            bytes[^1] = 0xef;
            foreach (byte value in bytes.AsSpan(32, 128)) bytes[^1] ^= value;
            var response = new HttpResponseMessage { Content = new ByteArrayContent(bytes) };
            response.Headers.Add("X-SHA256", BadHash ? new string('0', 64) : Convert.ToHexString(SHA256.HashData(bytes)));
            return Task.FromResult(response);
        }
    }

    private static void CheckProduction(string root)
    {
        Properties.Settings.Default.Reset();
        var api = new FactoryApi();
        var home = Path.Combine(root, "station");
        var w = new MainWindow(root, home, new HttpClient(api));
        Open(w);
        Until(w, () => !w.serverProgress.IsVisible);
        var row = (FlashInfo)w.lb.Items[0];
        row.Port = "COM91";
        row.Path = "fenster2";
        w.chk_erase.IsChecked = true;
        w.chk_erase_Copy.IsChecked = false;
        w.chk_noClose.IsChecked = false;
        void Record(string data) { SerialPort.Active["COM91"].Feed(data); Pump(w); }
        void Flash() => Write(w, Buttons(w.lb).Single(b => b.Content as string == "Прошить" && b.DataContext == row));
        void Refresh()
        {
            Press(w.Update);
            Until(w, () => !w.serverProgress.IsVisible);
        }
        const string parent = "GN_aabbccddee01";
        static string Registration(string model = "fenster", string child = "fensteropen") =>
            parent + "\r\n[HTTPS] begin...\n[HTTPS] GET...\n{\"parrent\":\"" + parent + "\",\"type\":\"" + model +
            "\",\"devices\":[{\"id\":\"" + parent + "_1\",\"type\":\"" + child + "\"}]}\n[HTTPS] GET... code: 200\r\nOK\nOK\n";

        Check(row.Ready && row.SelectedProfile.Title.Contains("2.3.4") && w.serverProgress.Value == 100 &&
            row.DirectoryProject.Where(p => p.Kind == "test").All(p => p.DisplayName.EndsWith("_test")),
            "startup downloads typed releases and preserves old queue keys");
        Flash();
        Check(File.ReadAllText(row.LastLog).Contains(Path.Combine(home, "firmware", "fenster.bin")), "manual production defaults to verified download");
        row.Path = "Fan";
        Check(!row.Ready, "missing online image never falls back to local factory automatically");
        w.localFactory.IsChecked = true;
        w.localFactory.RaiseEvent(new RoutedEventArgs(CheckBox.ClickEvent));
        Check(row.Ready && !row.SelectedProfile.FromServer, "explicit local factory choice works offline");
        w.localFactory.IsChecked = false;
        w.localFactory.RaiseEvent(new RoutedEventArgs(CheckBox.ClickEvent));
        row.Path = "fenster2";
        api.BadHash = true;
        Refresh();
        Check(!row.Ready && w.serverPanel.ToolTip.ToString().Contains("SHA-256"), "bad server digest blocks previous cache");
        api.BadHash = false;
        api.WrongModel = true;
        Refresh();
        Check(!row.Ready && w.serverPanel.ToolTip.ToString().Contains("другой модели"), "wrong board refused even with correct digest");
        api.WrongModel = false;
        Refresh();
        var release = row.SelectedProfile.Release;
        row.Path = "testfenster";
        w.autoProduction.IsChecked = true;
        row.Path = "testgreen2";
        Check(!row.Ready, "partial Green2 test cannot arm production");
        row.Path = "testirovanieFan";
        Check(!row.Ready, "Fan firmware's own updater cannot race desktop production");
        row.Path = "testfenster";
        Flash();
        Check(SerialPort.Active.ContainsKey("COM91"), "automatic mode monitors the freshly written test even when monitor option is off");
        Record("OK\nOK\n");
        Check(row.Stage == FlashStage.Failure && api.ConfigRequests == 0, "OK without registration evidence cannot start production");
        Flash();
        Record(Registration().Replace("code: 200", "code: 403"));
        Check(row.Stage == FlashStage.Failure && api.ConfigRequests == 0, "failed registration followed by OK cannot trigger production");
        Flash();
        Record(Registration().Replace(parent, "GN_aabbccddee05"));
        Check(row.Stage == FlashStage.Failure && api.ConfigRequests == 0, "different serial MAC cannot trigger production");
        Flash();
        api.WrongConfig = true;
        Record(Registration());
        Until(w, () => row.Stage == FlashStage.Failure);
        Check(api.ConfigRequests == 2 && row.DisplayStatus.Contains("aventasmartsys"), "production domain must also confirm the correct child type");
        api.WrongConfig = false;
        Flash();
        api.Paused = new();
        Record(Registration());
        Until(w, () => api.ConfigRequests == 3);
        var testLog = row.LastLog;
        Press(w.btn_Close_COM);
        api.Paused.SetResult(new HttpResponseMessage());
        api.Paused = null;
        Pump(w);
        Check(row.LastLog == testLog && row.DisplayStatus.Contains("отменена") && SerialPort.Active.Count == 0,
            "closing monitor cancels a pending conf check");
        Flash();
        var correct = File.ReadAllBytes(release.FilePath);
        File.Copy(Path.Combine(home, "firmware", "teplica2.bin"), release.FilePath, true);
        Record(Registration());
        Until(w, () => row.Stage == FlashStage.Failure);
        Check(row.DisplayStatus.Contains("изменён"), "cache replacement with valid but different image detected before write");
        File.WriteAllBytes(release.FilePath, correct);
        Flash();
        Environment.SetEnvironmentVariable("FLASHER_SWAP", "1");
        Record(Registration());
        Until(w, () => row.Stage == FlashStage.Failure && w.queuePanel.IsEnabled);
        Environment.SetEnvironmentVariable("FLASHER_SWAP", null);
        Check(row.DisplayStatus.Contains("MAC") && !File.ReadAllText(row.LastLog).Contains("write_flash"), "replaced board refused before issuing write_flash");
        foreach (var board in Board.All.Where(b => b.Test != null))
        {
            row.Path = board.Test;
            api.ChildType = board.ChildType;
            Flash();
            int start = api.ConfigRequests;
            var message = Registration(board.Type, board.ChildType);
            Record(message[..24]);
            Record(message[24..]);
            Until(w, () => row.DisplayStatus.StartsWith("Боевая ·") && w.queuePanel.IsEnabled);
            string log = File.ReadAllText(row.LastLog);
            Check(row.Stage == FlashStage.Success && row.Path == board.Test && !SerialPort.Active.Any() &&
                api.ConfigRequests == start + 2 && log.Contains("read_mac") && log.Contains("write_flash") &&
                log.Contains("0x10000 " + Path.Combine(home, "firmware", board.Type + ".bin")) &&
                !log.Contains("--erase-all") && !log.Contains("0x8000") && !log.Contains("boot_app0"),
                board.Name + " writes only the production app once after a split registration and repeated OK");
        }
        var second = (FlashInfo)w.lb.Items[1];
        row.Path = second.Path = "testfenster";
        second.Port = "COM92";
        row.chk = second.chk = true;
        api.ChildType = "fensteropen";
        Write(w, w.flash_all);
        Check(!row.Ready && !second.Ready && !w.flash_all.IsEnabled, "active tests cannot be overwritten by a second batch click");
        SerialPort.Active["COM91"].Feed(Registration());
        SerialPort.Active["COM92"].Feed(Registration().Replace(parent, "GN_aabbccddee03"));
        Until(w, () => row.RecordedProduction != null && second.RecordedProduction != null && w.queuePanel.IsEnabled);
        Check(row.flMAC == "AABBCCDDEE01" && second.flMAC == "AABBCCDDEE03" && row.LastLog != second.LastLog &&
            !SerialPort.Active.Any(), "two simultaneous confirmations drain in sequence with their own MAC and log");
        w.Close();
    }
}
