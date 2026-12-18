using System;
using System.Diagnostics;
using System.IO;
using System.IO.Ports;
using System.Linq;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;

namespace WpfApp1;

public partial class MainWindow
{
    private enum RegistrationStep { Identity, Request, Response, Acknowledgement, Checking, Ready }

    private sealed class AutomaticTest(ReleaseImage image, string mac)
    {
        internal readonly ReleaseImage Image = image;
        internal readonly string Mac = mac;
        internal readonly CancellationTokenSource Stop = new();
        internal RegistrationStep Step;
        private readonly string parent = "GN_" + mac.ToLowerInvariant();

        // Both existing sketches print the device ID and the POST body after all checks pass.
        // They then print the HTTP status (labelled GET) followed by a repeating OK.
        internal bool Accept(string line)
        {
            if (Step != RegistrationStep.Identity && TestOutput.FailedRegistration(line))
                throw new InvalidDataException("Ошибка регистрации · " + line);
            if (line.StartsWith("GN_", StringComparison.Ordinal))
            {
                if (line != parent || Step != RegistrationStep.Identity)
                    throw new InvalidDataException("Изменился MAC или тест был перезапущен.");
                Step = RegistrationStep.Request;
            }
            else if (line.StartsWith('{') && Step == RegistrationStep.Request)
            {
                using var doc = JsonDocument.Parse(line);
                var request = doc.RootElement;
                var devices = request.GetProperty("devices");
                if (!request.GetProperty("parrent").ValueEquals(parent) ||
                    !request.GetProperty("type").ValueEquals(Image.Board.Type) ||
                    devices.GetArrayLength() != 1 || !devices[0].GetProperty("id").ValueEquals(parent + "_1") ||
                    !devices[0].GetProperty("type").ValueEquals(Image.Board.ChildType))
                    throw new InvalidDataException("Запрос регистрации не соответствует плате.");
                Step = RegistrationStep.Response;
            }
            else if (line == "[HTTPS] GET... code: 200" && Step == RegistrationStep.Response)
                Step = RegistrationStep.Acknowledgement;
            else if (line == "OK" && Step < RegistrationStep.Checking)
            {
                if (Step != RegistrationStep.Acknowledgement)
                    throw new InvalidDataException("Неполный ответ теста. MAC и регистрация не подтверждены.");
                Step = RegistrationStep.Checking;
                return true;
            }
            else if (Step >= RegistrationStep.Checking && line != "OK")
                throw new InvalidDataException("После регистрации вывод платы изменился.");
            return false;
        }
    }

    private void ProcessTestLine(MonitorSession session, string line)
    {
        var test = session.Automatic;
        if (test == null) return;
        try
        {
            if (test.Accept(line.Trim()))
            {
                session.Row.SetStage(FlashStage.Testing, "Проверка conf на сервере…");
                _ = VerifyRegistrationAsync(session, test);
            }
        }
        catch (Exception ex) { StopAutomatic(session, ex.Message); }
    }

    private async Task VerifyRegistrationAsync(MonitorSession session, AutomaticTest test)
    {
        // Finish processing this serial packet before accepting a response.
        await Task.Yield();
        if (session.Automatic != test || !IsCurrent(session)) return;
        try
        {
            await firmware.VerifyConfigAsync(test.Image.Board, test.Mac, test.Stop.Token);
            if (session.Automatic != test || !IsCurrent(session)) return;
            test.Step = RegistrationStep.Ready;
            session.Row.SetStage(FlashStage.Testing, "conf проверена · в очереди");
            LogTest(session, $"Регистрация и conf подтверждены для GN_{test.Mac.ToLowerInvariant()}");
            StartNextAutomatic();
        }
        catch (Exception ex)
        {
            if (session.Automatic == test) StopAutomatic(session, "Проверка conf: " + ex.Message);
        }
    }

    private void LogTest(MonitorSession session, string detail)
    {
        AppendLog($"[{session.Label}] {detail}");
        try { File.AppendAllText(session.Row.LastLog, $"{DateTimeOffset.Now:O} · {detail}{Environment.NewLine}"); }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            AppendLog("Не удалось дополнить журнал теста · " + ex.Message);
        }
    }

    private void StopAutomatic(MonitorSession session, string reason = null)
    {
        var test = session.Automatic;
        if (test == null) return;
        session.Automatic = null;
        test.Stop.Cancel();
        test.Stop.Dispose();
        if (reason != null)
        {
            string detail = "Боевая не записана · " + reason;
            session.Row.SetStage(FlashStage.Failure, detail);
            LogTest(session, detail);
            session.AutomaticError = detail;
            ShowResults();
        }
        else if (session.Row.Stage == FlashStage.Testing)
            session.Row.SetStage(FlashStage.Success, "Тестовая записана · автозапись отменена");
    }

    private void AutomaticChanged(object sender, RoutedEventArgs e)
    {
        if (autoProduction.IsChecked != true)
            foreach (var session in monitors.Values) StopAutomatic(session);
        foreach (var profile in rows[0].DirectoryProject) SetAutomaticAvailability(profile);
        foreach (var row in rows) row.CatalogChanged();
    }

    private void SetAutomaticAvailability(FirmwareProfile profile)
    {
        var board = Board.ForTest(profile.NameDir);
        profile.AutomaticBlock = autoProduction.IsChecked != true ? null :
            board == null ? "Отключите автозапись для этого профиля" :
            downloading ? "Идёт загрузка заводской версии" :
            !releases.ContainsKey(board.Name) ? "Нет заводской версии с сервера" : null;
    }

    private void StartNextAutomatic()
    {
        if (flashing || closing.IsCancellationRequested || autoProduction.IsChecked != true) return;
        var session = monitors.Values.FirstOrDefault(s => s.Automatic?.Step == RegistrationStep.Ready);
        if (session != null) _ = WriteProductionAsync(session);
    }

    private async Task WriteProductionAsync(MonitorSession session)
    {
        SetBusy(true);
        var row = session.Row;
        var test = session.Automatic;
        try
        {
            if (row.Port != session.Port || row.flMAC != test.Mac || row.Path != test.Image.Board.Test ||
                !SerialPort.GetPortNames().Contains(row.Port, StringComparer.OrdinalIgnoreCase))
                throw new IOException("Изменились плата, порт или профиль.");
            using var package = row.SelectedProfile.Prepare(root, row.Port, false, test.Image);
            await FlashRow(row, package.Command, test.Image);
        }
        catch (Exception ex) { StopAutomatic(session, ex.Message); }
        finally { SetBusy(false); }
    }

    private async Task CheckConnectedMac(FlashInfo row, string tool, StreamWriter log, string expectedMac)
    {
        var command = new ProcessStartInfo(tool)
        {
            UseShellExecute = false, CreateNoWindow = true,
            RedirectStandardOutput = true, RedirectStandardError = true
        };
        foreach (var arg in new[] { "--chip", "esp32", "--port", row.Port, "--after", "no_reset", "read_mac" })
            command.ArgumentList.Add(arg);
        if (await RunTool(row, command, log) != 0 || !LocalPreset.ValidMac(expectedMac) || row.flMAC != expectedMac)
            throw new IOException("Не удалось подтвердить MAC. Боевая прошивка не записана.");
        row.flMAC = null;
    }
}
