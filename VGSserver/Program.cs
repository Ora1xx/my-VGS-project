using System.Net;
using System.Net.NetworkInformation;
using System.Net.Sockets;
using System.Text;
using System.Text.Json;

const int Port = 5000;

Console.Title = "VGS Phase 1 UDP Receiver";
Console.WriteLine("VGS Phase 1 UDP Receiver");
Console.WriteLine($"Listening for Android UDP input packets on port {Port}");
Console.WriteLine();
Console.WriteLine("Local IPv4 addresses:");

foreach (var address in GetLocalIPv4Addresses())
{
    Console.WriteLine($"  {address}");
}

Console.WriteLine();
Console.WriteLine("Enter the Windows PC IPv4 address in the Android sender.");
Console.WriteLine("Waiting for packets...");
Console.WriteLine();

using var udp = new UdpClient(Port);

while (true)
{
    var latest = await udp.ReceiveAsync();

    while (udp.Available > 0)
    {
        latest = await udp.ReceiveAsync();
    }

    var receivedAt = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
    var message = Encoding.UTF8.GetString(latest.Buffer);

    if (!TryDecodePacket(message, out var packet, out var error))
    {
        Console.WriteLine($"Rejected packet from {latest.RemoteEndPoint.Address}: {error}");
        continue;
    }

    var latency = receivedAt - packet.Timestamp;
    Console.WriteLine(
        $"steering={packet.Steering,4} accelerator={packet.Accelerator} brake={packet.Brake} latency={latency,4} ms from={latest.RemoteEndPoint.Address}"
    );
}

static bool TryDecodePacket(string json, out InputPacket packet, out string error)
{
    packet = default;
    error = "";

    try
    {
        using var document = JsonDocument.Parse(json);
        var root = document.RootElement;

        if (!root.TryGetProperty("type", out var typeElement) || typeElement.GetString() != "input")
        {
            error = "missing or invalid type";
            return false;
        }

        if (!TryGetInt(root, "steering", out var steering))
        {
            error = "missing or invalid steering";
            return false;
        }

        if (steering < -100 || steering > 100)
        {
            error = $"steering out of range: {steering}";
            return false;
        }

        if (!TryGetInt(root, "accelerator", out var accelerator))
        {
            error = "missing or invalid accelerator";
            return false;
        }

        if (!TryGetInt(root, "brake", out var brake))
        {
            error = "missing or invalid brake";
            return false;
        }

        if (!TryGetBool(root, "gearUp", out var gearUp))
        {
            error = "missing or invalid gearUp";
            return false;
        }

        if (!TryGetBool(root, "gearDown", out var gearDown))
        {
            error = "missing or invalid gearDown";
            return false;
        }
       if (!TryGetLong(root, "timestamp", out var timestamp))
        {
            error = "missing or invalid timestamp";
            return false;
        }

        packet = new InputPacket(
            steering,
            accelerator,
            brake,
            gearUp,
            gearDown,
            timestamp
        );
        return true;
    }
    catch (JsonException exception)
    {
        error = $"invalid JSON: {exception.Message}";
        return false;
    }
}

static bool TryGetInt(JsonElement root, string propertyName, out int value)
{
    value = 0;
    return root.TryGetProperty(propertyName, out var element) &&
        element.ValueKind == JsonValueKind.Number &&
        element.TryGetInt32(out value);
}

static bool TryGetLong(JsonElement root, string propertyName, out long value)
{
    value = 0;
    return root.TryGetProperty(propertyName, out var element) &&
        element.ValueKind == JsonValueKind.Number &&
        element.TryGetInt64(out value);
}

static bool TryGetBool(JsonElement root, string propertyName, out bool value)
{
    value = false;
    if (!root.TryGetProperty(propertyName, out var element) ||
        (element.ValueKind != JsonValueKind.True && element.ValueKind != JsonValueKind.False))
    {
        return false;
    }

    value = element.GetBoolean();
    return true;
}

static IEnumerable<IPAddress> GetLocalIPv4Addresses()
{
    return NetworkInterface.GetAllNetworkInterfaces()
        .Where(adapter =>
            adapter.OperationalStatus == OperationalStatus.Up &&
            adapter.NetworkInterfaceType != NetworkInterfaceType.Loopback)
        .SelectMany(adapter => adapter.GetIPProperties().UnicastAddresses)
        .Where(address =>
            address.Address.AddressFamily == AddressFamily.InterNetwork &&
            !IPAddress.IsLoopback(address.Address))
        .Select(address => address.Address);
}

readonly record struct InputPacket(
    int Steering,
    int Accelerator,
    int Brake,
    bool GearUp,
    bool GearDown,
    long Timestamp
);