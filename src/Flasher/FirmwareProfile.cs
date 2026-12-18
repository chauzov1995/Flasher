using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Text.Json;
using System.Text.Json.Serialization;

namespace WpfApp1;

public sealed class FirmwareProfile
{
    public string NameDir { get; set; }
    public string Desc { get; set; }
    public string Kind { get; set; }
    public string BinName { get; set; }
    public string Bootloader { get; set; }
    public string Partitions { get; set; }
    public string Layout { get; set; }
    public string Chip { get; set; } = "esp32";
    public string FlashSize { get; set; } = "4MB";
    public bool Erase { get; set; }

    [JsonIgnore] internal ReleaseImage Release { get; set; }
    [JsonIgnore] internal bool FromServer { get; set; }
    [JsonIgnore] internal string AutomaticBlock { get; set; }
    [JsonIgnore] public string DisplayName => NameDir switch
    {
        "testfenster" => "fenster2_test",
        "testteplica" => "Teplica_test",
        "testgreen2" => "Green2_test",
        "testirovanieFan" => "Fan_test",
        "TEST" => "ESP32_test",
        _ => NameDir
    };

    [JsonIgnore]
    public string Title => Kind switch
    {
        "test" => $"Тест · {DisplayName}",
        "factory" when FromServer => $"{NameDir} · сервер · {Release?.Tag ?? "недоступно"}",
        "factory" => $"{Desc ?? NameDir} · локальная",
        _ => Desc ?? NameDir
    };

    [JsonIgnore] public string Label => Title + (NameDir switch
        {
            "testgreen2" => " · регистрация без проверки моторов",
            "testirovanieFan" => " · плата сама обновляет Fan по HTTP",
            _ => ""
        }) + (Erase ? " (полное стирание)" : "") +
        (ValidationError == null ? "" : " (комплект недоступен)");
    [JsonIgnore] public string ValidationError { get; internal set; }

    private string directory;
    private static readonly JsonSerializerOptions Options = new()
    {
        PropertyNameCaseInsensitive = true,
        AllowTrailingCommas = true
    };

    public static FirmwareProfile Load(string directory)
    {
        var manifest = Path.Combine(directory, "ino.json");
        var profile = JsonSerializer.Deserialize<FirmwareProfile>(File.ReadAllText(manifest), Options);
        if (profile == null || !string.Equals(profile.NameDir, Path.GetFileName(directory), StringComparison.OrdinalIgnoreCase))
            throw new InvalidDataException($"Поле nameDir должно совпадать с именем папки: {manifest}");
        profile.directory = directory;
        return profile;
    }

    private static string RequiredFile(string folder, string name)
    {
        if (string.IsNullOrWhiteSpace(name) || Path.GetFileName(name) != name ||
            name.IndexOfAny(Path.GetInvalidFileNameChars()) >= 0)
            throw new InvalidDataException($"Некорректное имя файла «{name}» в комплекте {folder}");
        var path = Path.Combine(folder, name);
        if (!File.Exists(path) || new FileInfo(path).Length == 0)
            throw new FileNotFoundException($"Отсутствует или пуст файл: {path}", path);
        return path;
    }

    public ProcessStartInfo CreateFlashCommand(string root, string port, bool erase)
    {
        using var package = Prepare(root, port, erase);
        return package.Command;
    }

    internal FlashPackage Prepare(string root, string port, bool erase, ReleaseImage afterTest = null)
    {
        if (FromServer && Release == null) throw new InvalidDataException("Нет проверенной прошивки с сервера.");
        if (afterTest != null && (afterTest.Board != Board.ForTest(NameDir) || Kind != "test" || erase) ||
            Release != null && (Release.Board.Name != NameDir || Kind != "factory"))
            throw new InvalidDataException("Образ не соответствует профилю.");
        var image = afterTest ?? Release;
        var tools = Path.Combine(root, "partsheme");
        bool c6 = Chip == "esp32c6";
        if (!(Chip == "esp32" && FlashSize == "4MB") && !(c6 && FlashSize == "8MB"))
            throw new InvalidDataException($"Неподдерживаемая плата: {Chip}, flash {FlashSize}");
        if (c6 && !string.IsNullOrEmpty(Layout))
            throw new InvalidDataException("ESP32-C6 требует собственную таблицу и загрузчик комплекта");
        var layoutDir = Layout switch
        {
            null or "" => directory,
            "1.0.4.rc1" => Path.Combine(root, "partsheme 1.0.4.rc1"),
            _ => throw new InvalidDataException($"Неизвестная схема: {Layout}")
        };

        var command = new ProcessStartInfo(RequiredFile(tools, c6 ? "esptool-c6.exe" : "esptool.exe"))
        {
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true
        };
        var args = new List<string>
        {
            "--chip", Chip, "--port", port, "--baud", "921600", "--before", c6 ? "default-reset" : "default_reset",
            "--after", c6 ? "hard-reset" : "hard_reset", c6 ? "write-flash" : "write_flash", "-z",
            c6 ? "--flash-mode" : "--flash_mode", "dio", c6 ? "--flash-freq" : "--flash_freq", "80m",
            c6 ? "--flash-size" : "--flash_size", FlashSize
        };
        if (afterTest == null && (Erase || erase)) args.Add("--erase-all");
        foreach (var arg in args) command.ArgumentList.Add(arg);
        return new FlashPackage(command, RequiredFile(layoutDir, Bootloader), RequiredFile(layoutDir, Partitions),
            RequiredFile(tools, "boot_app0.bin"), image?.FilePath ?? RequiredFile(directory, BinName), c6,
            image?.Hash, afterTest != null);
    }
}
