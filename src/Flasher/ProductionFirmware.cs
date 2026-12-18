using System;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Http;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;

namespace WpfApp1;

internal sealed record Board(string Name, string Type, string Host, string Test = null, string ChildType = null)
{
    internal const string Smart = "smart.giulianovars.ru";
    private const string Aventa = "aventasmartsys.ru";
    internal static readonly Board[] All =
    {
        new("fenster2", "fenster", Aventa, "testfenster", "fensteropen"),
        new("Teplica", "teplica2", Aventa, "testteplica", "teplica"),
        new("Fan", "fan", Aventa),
        new("SmartKitchen2", "SmartKitchen2", Smart),
        new("SmartKitchen", "esp", Smart),
        new("Green2", "green2", Aventa),
        new("Co2Sta", "co2sta", Aventa)
    };

    internal static Board ForTest(string key) => key == null ? null : All.FirstOrDefault(b => b.Test == key);
}

internal sealed record ReleaseImage(Board Board, string FilePath, string Hash, string Version)
{
    internal string Tag => Version ?? $"SHA {Hash[..8]}";
}

internal sealed class ProductionFirmware(HttpClient http, string cache)
{
    internal static HttpClient CreateClient() => new(new HttpClientHandler { AllowAutoRedirect = false })
    {
        Timeout = TimeSpan.FromSeconds(35),
        MaxResponseContentBufferSize = 64 * 1024
    };

    internal async Task<ReleaseImage> DownloadAsync(Board board, Action<double> progress, CancellationToken token)
    {
        using var limit = CancellationTokenSource.CreateLinkedTokenSource(token);
        limit.CancelAfter(TimeSpan.FromSeconds(45));
        token = limit.Token;
        using var response = await http.GetAsync($"https://{board.Host}/ota/legacy/{board.Type}.bin",
            HttpCompletionOption.ResponseHeadersRead, token).ConfigureAwait(false);
        if (response.StatusCode != HttpStatusCode.OK)
            throw new InvalidDataException($"HTTP {(int)response.StatusCode}");
        long length = response.Content.Headers.ContentLength ?? 0;
        if (length < 32 || length > (board.Type == "green2" ? 0x330000 : 0x1e0000))
            throw new InvalidDataException("Нет размера образа или образ не помещается в раздел.");
        if (!response.Headers.TryGetValues("X-SHA256", out var hashes) ||
            hashes.SingleOrDefault() is not { Length: 64 } expected || !expected.All(Uri.IsHexDigit))
            throw new InvalidDataException("Нет корректного X-SHA256.");
        var data = new byte[length];
        using var stream = await response.Content.ReadAsStreamAsync(token).ConfigureAwait(false);
        for (int position = 0; position < length;)
        {
            int read = await stream.ReadAsync(data.AsMemory(position, Math.Min(65536, data.Length - position)), token).ConfigureAwait(false);
            if (read == 0) throw new InvalidDataException("Загрузка прервана.");
            position += read;
            progress((double)position / length);
        }
        var hash = Convert.ToHexString(SHA256.HashData(data));
        if (!hash.Equals(expected, StringComparison.OrdinalIgnoreCase))
            throw new InvalidDataException("Не совпал SHA-256 сервера.");
        FlashPackage.ValidateImage(data, board.Type == "green2" ? 13 : 0);
        string version = CheckBoard(data, board);

        Directory.CreateDirectory(cache);
        var path = Path.Combine(cache, board.Type + ".bin");
        var temp = path + "." + Guid.NewGuid().ToString("N") + ".tmp";
        try
        {
            await File.WriteAllBytesAsync(temp, data, token).ConfigureAwait(false);
            token.ThrowIfCancellationRequested();
            File.Move(temp, path, true);
        }
        finally { File.Delete(temp); }
        return new ReleaseImage(board, path, hash, version);
    }

    // Same board and host markers as LegacyOtaPublisher. Old images have no unique version field.
    private static string CheckBoard(byte[] data, Board board)
    {
        int Find(string text) => data.AsSpan().IndexOf(Encoding.ASCII.GetBytes(text));
        const string prefix = "/ota/first-binding/";
        if (Find(board.Host + "\0") < 0 || (board.Type == "esp" && Find("SmartKitchen2\0") >= 0))
            throw new InvalidDataException("Образ другого проекта.");
        if (Find(prefix) < 0)
        {
            if (Find(board.Type + "\0") < 0 || Find("/ota/legacy/\0") < 0)
                throw new InvalidDataException("Модель в образе не подтверждена.");
            return null;
        }
        var marker = $"{prefix}{board.Type}.bin?build=";
        int offset = Find(marker);
        if (offset < 0) throw new InvalidDataException("Образ для другой модели.");
        offset += marker.Length;
        int size = data.AsSpan(offset).IndexOf((byte)0);
        if (size is < 1 or > 48) throw new InvalidDataException("Повреждена версия образа.");
        var version = Encoding.ASCII.GetString(data, offset, size);
        if (!version.All(c => char.IsAsciiLetterOrDigit(c) || c is '.' or '-' or '+' or '_'))
            throw new InvalidDataException("Некорректная версия образа.");
        return version;
    }

    internal async Task VerifyConfigAsync(Board board, string mac, CancellationToken token)
    {
        if (board.ChildType == null || !LocalPreset.ValidMac(mac))
            throw new InvalidDataException("Нет типа устройства или MAC для проверки conf.");
        var parent = "GN_" + mac.ToLowerInvariant();
        var child = parent + "_1";
        // The shipped tests register on Smart. The production firmware reads from its own API.
        foreach (var host in new[] { Board.Smart, board.Host }.Distinct())
        {
            using var response = await http.GetAsync($"https://{host}/api/app/v1.0/device/getConfig?id={parent}", token).ConfigureAwait(false);
            if (response.StatusCode != HttpStatusCode.OK)
                throw new InvalidDataException($"{host} — HTTP {(int)response.StatusCode}");
            using var document = JsonDocument.Parse(await response.Content.ReadAsByteArrayAsync(token).ConfigureAwait(false));
            var root = document.RootElement;
            if (root.ValueKind != JsonValueKind.Object || root.EnumerateObject().Count() != 1 ||
                !root.TryGetProperty(child, out var item) || item.ValueKind != JsonValueKind.Object ||
                !item.TryGetProperty("id", out var id) || !id.ValueEquals(child) ||
                !item.TryGetProperty("type", out var type) || !type.ValueEquals(board.ChildType) ||
                !item.TryGetProperty("parameters", out var parameters) ||
                !(parameters.ValueKind == JsonValueKind.Object ||
                  parameters.ValueKind == JsonValueKind.Array && parameters.GetArrayLength() == 0))
                throw new InvalidDataException($"{host} — нет ожидаемой conf для {child} ({board.ChildType}).");
        }
    }
}
