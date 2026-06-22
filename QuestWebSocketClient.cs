using System;
using System.Net.WebSockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;

public enum QuestWebSocketState
{
    None,
    Connecting,
    Open,
    Closing,
    Closed
}

public sealed class QuestWebSocketClient : IDisposable
{
    private const int ReceiveBufferSize = 4096;

    private ClientWebSocket socket;
    private CancellationTokenSource cancellation;
    private Task receiveTask;
    private readonly SemaphoreSlim sendLock = new SemaphoreSlim(1, 1);

    public QuestWebSocketState State { get; private set; } = QuestWebSocketState.None;
    public bool IsOpen => socket != null && socket.State == WebSocketState.Open;
    public event Action<string> MessageReceived;

    public async Task ConnectAsync(string url)
    {
        if (State == QuestWebSocketState.Open || State == QuestWebSocketState.Connecting)
        {
            QuestDebug.Log($"QuestWebSocketClient ConnectAsync skip state={State}");
            return;
        }

        DisposeSocket();
        socket = new ClientWebSocket();
        cancellation = new CancellationTokenSource();
        State = QuestWebSocketState.Connecting;
        QuestDebug.Log($"QuestWebSocketClient ConnectAsync start url={url}");

        try
        {
            await socket.ConnectAsync(new Uri(url), cancellation.Token);
            State = QuestWebSocketState.Open;
            receiveTask = ReceiveLoopAsync(socket, cancellation.Token);
            QuestDebug.Log($"QuestWebSocketClient ConnectAsync open url={url}");
        }
        catch
        {
            DisposeSocket();
            State = QuestWebSocketState.Closed;
            QuestDebug.Warn($"QuestWebSocketClient ConnectAsync failed url={url}");
            throw;
        }
    }

    public async Task SendTextAsync(string message)
    {
        if (!IsOpen)
        {
            QuestDebug.Warn($"QuestWebSocketClient SendTextAsync skip socketState={(socket != null ? socket.State.ToString() : "null")}");
            return;
        }

        var tokenSource = cancellation;
        if (tokenSource == null)
        {
            QuestDebug.Warn("QuestWebSocketClient SendTextAsync skip cancellation=null");
            return;
        }

        var token = tokenSource.Token;
        var bytes = Encoding.UTF8.GetBytes(message);
        await sendLock.WaitAsync(token);

        try
        {
            if (!IsOpen)
            {
                QuestDebug.Warn($"QuestWebSocketClient SendTextAsync skip after wait socketState={(socket != null ? socket.State.ToString() : "null")}");
                return;
            }

            await socket.SendAsync(new ArraySegment<byte>(bytes), WebSocketMessageType.Text, true, token);
        }
        catch
        {
            State = QuestWebSocketState.Closed;
            DisposeSocket();
            throw;
        }
        finally
        {
            sendLock.Release();
        }
    }

    public async Task CloseAsync()
    {
        if (socket == null)
        {
            QuestDebug.Log("QuestWebSocketClient CloseAsync skip socket=null");
            return;
        }

        State = QuestWebSocketState.Closing;
        QuestDebug.Log($"QuestWebSocketClient CloseAsync start socketState={socket.State}");

        if (socket.State == WebSocketState.Open || socket.State == WebSocketState.CloseReceived)
        {
            await socket.CloseOutputAsync(WebSocketCloseStatus.NormalClosure, string.Empty, CancellationToken.None);
        }

        DisposeSocket();
        State = QuestWebSocketState.Closed;
        QuestDebug.Log("QuestWebSocketClient CloseAsync closed");
    }

    public void Dispose()
    {
        DisposeSocket();
        State = QuestWebSocketState.Closed;
    }

    private void DisposeSocket()
    {
        cancellation?.Cancel();
        cancellation?.Dispose();
        cancellation = null;

        socket?.Dispose();
        socket = null;
        receiveTask = null;
    }

    private async Task ReceiveLoopAsync(ClientWebSocket receivingSocket, CancellationToken token)
    {
        var buffer = new byte[ReceiveBufferSize];
        var builder = new StringBuilder();

        try
        {
            while (receivingSocket.State == WebSocketState.Open && !token.IsCancellationRequested)
            {
                var result = await receivingSocket.ReceiveAsync(new ArraySegment<byte>(buffer), token);

                if (result.MessageType == WebSocketMessageType.Close)
                {
                    State = QuestWebSocketState.Closed;
                    return;
                }

                builder.Append(Encoding.UTF8.GetString(buffer, 0, result.Count));

                if (!result.EndOfMessage)
                {
                    continue;
                }

                var message = builder.ToString();
                builder.Length = 0;
                MessageReceived?.Invoke(message);
            }
        }
        catch (OperationCanceledException)
        {
        }
        catch (ObjectDisposedException)
        {
        }
        catch (Exception exception)
        {
            QuestDebug.Warn($"QuestWebSocketClient receive loop stopped error={exception.GetType().Name}: {exception.Message}");
            State = QuestWebSocketState.Closed;
        }
    }
}
