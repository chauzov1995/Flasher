using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Net.Http;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;

namespace WpfApp1;

public partial class MainWindow
{
    private readonly CancellationTokenSource closing = new();
    private readonly Dictionary<string, ReleaseImage> releases = new();
    private HttpClient client;
    private ProductionFirmware firmware;
    private bool downloading;
    private bool refreshPending;

    private void SetupServer(HttpClient http)
    {
        client = http;
        if (client == null)
        {
            serverPanel.Visibility = Visibility.Collapsed;
            localFactory.IsChecked = true;
            localFactory.IsEnabled = autoProduction.IsEnabled = false;
            return;
        }
        firmware = new ProductionFirmware(client, Path.Combine(dataDirectory, "firmware"));
        Loaded += StartDownloads;
    }

    private async void StartDownloads(object sender, RoutedEventArgs e)
    {
        Loaded -= StartDownloads;
        await DownloadReleasesAsync();
    }

    private async Task DownloadReleasesAsync()
    {
        if (firmware == null || downloading || closing.IsCancellationRequested) return;
        if (monitors.Values.Any(s => s.Automatic != null))
        {
            AppendLog("Обновлены порты. Текущие версии прошивок сохранены до завершения тестов.");
            return;
        }
        downloading = true;
        releases.Clear();
        serverProgress.Value = 0;
        serverProgress.Visibility = Visibility.Visible;
        serverStatus.Text = "Загрузка заводских прошивок…";
        serverPanel.ToolTip = null;
        RefreshCatalog();
        var fractions = new double[Board.All.Length];
        var details = new string[Board.All.Length];
        var limiter = new SemaphoreSlim(3);
        void Report(int index, double fraction)
        {
            if (!downloading || closing.IsCancellationRequested) return;
            fractions[index] = Math.Max(fractions[index], fraction);
            serverProgress.Value = 100 * fractions.Average();
            serverStatus.Text = $"Загрузка заводских прошивок · {serverProgress.Value:0}%";
        }
        async Task Fetch(Board board, int index)
        {
            await limiter.WaitAsync(closing.Token);
            try
            {
                double previous = 0;
                void Progress(double value)
                {
                    if (value - previous < 0.025) return;
                    previous = value;
                    Dispatcher.InvokeAsync(() => Report(index, value));
                }
                var release = await firmware.DownloadAsync(board, Progress, closing.Token);
                releases.Add(board.Name, release);
                details[index] = $"{board.Name} · {release.Tag}";
            }
            catch (Exception ex) when (!closing.IsCancellationRequested)
            {
                details[index] = $"{board.Name} · {(ex is OperationCanceledException ? "истекло время ожидания" : ex.Message)}";
            }
            finally
            {
                limiter.Release();
                Report(index, 1);
            }
        }

        try { await Task.WhenAll(Board.All.Select(Fetch)); }
        catch (Exception) when (closing.IsCancellationRequested) { return; }
        finally { downloading = false; limiter.Dispose(); }
        if (closing.IsCancellationRequested) return;
        serverProgress.Visibility = Visibility.Collapsed;
        var missing = Board.All.Where(b => !releases.ContainsKey(b.Name)).Select(b => b.Name);
        serverStatus.Text = $"Сервер · {releases.Count} из {Board.All.Length}" +
            (missing.Any() ? "   |   Недоступны " + string.Join(", ", missing) : " · все образы проверены");
        serverPanel.ToolTip = string.Join(Environment.NewLine, details);
        if (flashing) refreshPending = true;
        else RefreshCatalog();
        foreach (var detail in details) AppendLog("[Сервер] " + detail);
    }

    private void LocalFactory_Click(object sender, RoutedEventArgs e) => RefreshCatalog();

    private void SetBusy(bool busy)
    {
        flashing = busy;
        queuePanel.IsEnabled = writeOptions.IsEnabled = Update.IsEnabled = !busy;
        if (busy) return;
        if (refreshPending)
        {
            refreshPending = false;
            RefreshCatalog();
        }
        StartNextAutomatic();
    }
}
